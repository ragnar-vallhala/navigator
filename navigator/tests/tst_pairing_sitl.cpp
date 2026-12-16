/*
 * Copyright (C) 2026 NAVRobotec Pvt Ltd
 * Author: Ragnar Vallhala
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
// USB pairing against the real firmware (the KEYED SITL test module only).
// Navigator's own PairingService, SecureLink, DroneProtocol and key store talk
// to the firmware's key service through SitlModule: KEY_GEN in, KEY_RESULT out,
// the handshake, then sealed telemetry. The module is built with
//   cmake -S sim/host -B bk -DVAYU_SITL_RTOS_BUILD=ON -DVAYU_SITL_KEYED=ON
// and loaded through VAYU_SITL_MODULE. Skips, saying why, with any other module
// (the keyed build carries the string VAYU_SITL_KEYED_TEST_BUILD).
#include "DroneProtocol.h"
#include "KeyProvisioning.h"
#include "KeyVault.h"
#include "LinkKeyStore.h"
#include "PairingService.h"
#include "SimWorker.h"
#include "SitlModule.h"
#include "VfsTestEnv.h"

#include <QMutex>
#include <QSignalSpy>
#include <QTemporaryDir>
#include <QtTest>
#include <cstring>

namespace {

// The firmware's fixed test UID (vayu PR 264), bytes in this order.
constexpr uint8_t kUid[12] = {0x5A, 0x17, 0x10, 0x0E, 0x41, 0x59,
                              0x53, 0x49, 0x54, 0x4C, 0x00, 0x01};

// The telemetry sink runs on the engine's thread; the test reads on its own.
QMutex g_mu;
QByteArray g_rx;
void onUart2(void *, const uint8_t *d, size_t n) {
  QMutexLocker l(&g_mu);
  g_rx.append(reinterpret_cast<const char *>(d), int(n));
}
QByteArray takeRx() {
  QMutexLocker l(&g_mu);
  QByteArray r;
  r.swap(g_rx);
  return r;
}

bool moduleIsKeyed(const QString &path) {
  QFile f(path);
  return f.open(QIODevice::ReadOnly) &&
         f.readAll().contains("VAYU_SITL_KEYED_TEST_BUILD");
}

} // namespace

class TstPairingSitl : public QObject {
  Q_OBJECT
private slots:
  void pairsWithTheFirmwareThenTalksSealed();
};

void TstPairingSitl::pairsWithTheFirmwareThenTalksSealed() {
  testenv::isolateVfs();
  qputenv("VAYU_SITL_TEST_SEED", "navigator-pairing-test-seed");
  if (!SitlModule::instance().available())
    QSKIP(
        qPrintable("no SITL engine module: " + SitlModule::instance().error()));
  if (!moduleIsKeyed(SitlModule::instance().path()))
    QSKIP("the SITL module is not the keyed test build");

  QTemporaryDir dir;
  QVERIFY(dir.isValid());
  DroneProtocol proto;
  LinkKeyStore store(dir.filePath("keys"));
  KeyVault vault(&store);
  PairingService pairing(&proto, &vault);
  // What we write goes to the firmware's UART2, through its own parser.
  auto toFirmware = [](const QByteArray &f) { SitlModule::instance().send(f); };
  connect(&pairing, &PairingService::sendFrame, this, toFirmware);
  connect(&proto, &DroneProtocol::secureFrameToSend, this, toFirmware);

  QSignalSpy done(&pairing, &PairingService::finished);

  vsim::SimWorker sim;
  sim.setTelemetrySink(&onUart2, nullptr);
  QSignalSpy online(&sim, &vsim::SimWorker::online);
  sim.start();
  QVERIFY2(online.wait(15000), "engine never came online");

  // Feed what the firmware says to the parser, on this thread.
  QTimer pump;
  connect(&pump, &QTimer::timeout, this, [&] {
    const QByteArray b = takeRx();
    if (!b.isEmpty())
      proto.processData(b);
  });
  pump.start(5);

  QTest::qWait(1500); // let the firmware boot its tasks
  pairing.startPairing(true);
  QTRY_COMPARE_WITH_TIMEOUT(done.count(), 1, 15000);
  QCOMPARE(done.at(0).at(0).value<PairingService::Outcome>(),
           PairingService::Outcome::Paired);

  // The key is stored under the firmware's UID, with a boot counter.
  SecureLink::Uid uid;
  std::memcpy(uid.data(), kUid, 12);
  const auto rec = store.load(uid);
  if (!rec.has_value())
    QFAIL("the pairing did not store a record under the firmware's UID");
  QCOMPARE(SecureLink::keyIdFor(rec->key), proto.secureLink().keyId());

  // Sealed telemetry opens, and the link reaches Secured.
  QTRY_COMPARE_WITH_TIMEOUT(proto.secureLink().state(),
                            SecureLink::State::Secured, 15000);
  QTRY_VERIFY_WITH_TIMEOUT(proto.secureLink().counters().opened > 3, 10000);
  QCOMPARE(proto.secureLink().counters().badTag, 0u);

  // A second pairing while the session is live is refused by the firmware.
  pairing.startPairing(true);
  QTRY_COMPARE_WITH_TIMEOUT(done.count(), 2, 10000);
  QCOMPARE(done.at(1).at(0).value<PairingService::Outcome>(),
           PairingService::Outcome::SessionLive);
  // ...and the link is still up on the first key.
  QCOMPARE(proto.secureLink().state(), SecureLink::State::Secured);

  pump.stop();
  sim.requestStop();
  QVERIFY(sim.wait(5000));
  SitlModule::shutdownIfLoaded();
}

QTEST_MAIN(TstPairingSitl)
#include "tst_pairing_sitl.moc"
