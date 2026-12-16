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
// USB pairing (KEY_GEN / KEY_RESULT) against a fake vehicle built on navlink's
// own navlink_fc_* half: refusals, a good key, a key that does not match its
// id, a key reply nobody asked for, and that the key never leaves the sink.
#include "DroneProtocol.h"
#include "KeyProvisioning.h"
#include "LinkKeyStore.h"
#include "PairingService.h"

#include <QRandomGenerator>
#include <QSignalSpy>
#include <QTemporaryDir>
#include <QtTest>
#include <cstring>

extern "C" {
#include "navlink_msgs.h"
#include "navlink_sess.h"
}

namespace {

QByteArray keyResultFrame(uint8_t status, uint32_t keyId, uint16_t window,
                          const uint8_t key[32]) {
  navlink_key_result_t m{};
  m.status = status;
  m.key_id = keyId;
  m.window_left_s = window;
  if (key)
    std::memcpy(m.key, key, 32);
  uint8_t f[NAVLINK_MAX_FRAME];
  const size_t n = navlink_key_result_encode(f, &m, 1, 1, 1);
  return QByteArray(reinterpret_cast<const char *>(f), int(n));
}

} // namespace

class TstPairing : public QObject {
  Q_OBJECT

  struct Rig {
    QTemporaryDir dir;
    DroneProtocol proto;
    LinkKeyStore store;
    KeyVault vault;
    PairingService pairing;
    QByteArrayList sent; // what the service asked to write
    Rig()
        : store(dir.filePath("keys")), vault(&store), pairing(&proto, &vault) {
      QObject::connect(&pairing, &PairingService::sendFrame,
                       [this](const QByteArray &f) { sent << f; });
    }
  };

  static std::array<uint8_t, 32> randomKey() {
    std::array<uint8_t, 32> k;
    QRandomGenerator::system()->generate(k.data(), k.data() + 32);
    k[31] |= 1; // never all zero
    return k;
  }

private slots:
  void aGoodPairingStoresTheKeyWithTheVehiclesUid() {
    Rig r;
    QSignalSpy done(&r.pairing, &PairingService::finished);
    QSignalSpy pk(&r.proto, &DroneProtocol::packetReceived);
    QSignalSpy hello(&r.proto, &DroneProtocol::secureFrameToSend);

    r.pairing.startPairing(true);
    QVERIFY(r.pairing.quiet());
    QCOMPARE(r.sent.size(), 1);
    QCOMPARE(uint8_t(r.sent[0][7]), uint8_t(NAVLINK_MSGID_KEY_GEN));

    // The vehicle makes K and answers once.
    const auto k = randomKey();
    const uint32_t kid = SecureLink::keyIdFor(k);
    const uint8_t uidBytes[12] = {9, 8, 7, 6, 5, 4, 3, 2, 1, 0, 11, 12};
    r.proto.processData(keyResultFrame(0, kid, 41, k.data()));
    QVERIFY(!r.pairing.quiet()); // the answer is in
    QCOMPARE(done.count(), 0);   // waiting for the handshake

    // The handshake runs on the same cable, with no expected UID.
    QTRY_VERIFY_WITH_TIMEOUT(hello.count() >= 1, 3000);
    const QByteArray h = hello.at(0).at(0).toByteArray();
    navlink_fc_t fc;
    QVERIFY(navlink_fc_init(&fc, k.data(), uidBytes, 5) == 0);
    uint8_t nonce[16] = {0};
    std::memcpy(nonce, h.constData() + 10, std::min<int>(uint8_t(h[2]), 16));
    uint8_t reply[NAVLINK_HS_REPLY_LEN];
    QCOMPARE(navlink_fc_hello(&fc, 100, nonce, reply),
             int(NAVLINK_HS_REPLY_LEN));
    uint8_t rf[NAVLINK_MAX_FRAME];
    const size_t rn =
        navlink_frame(rf, NAVLINK_MSGID_HS_REPLY, reply, sizeof reply, 1, 1, 1);
    r.proto.processData(
        QByteArray(reinterpret_cast<const char *>(rf), int(rn)));

    QTRY_COMPARE_WITH_TIMEOUT(done.count(), 1, 2000);
    QCOMPARE(done.at(0).at(0).value<PairingService::Outcome>(),
             PairingService::Outcome::Paired);
    QCOMPARE(done.at(0).at(2).toString(), LinkKeyStore::keyIdText(kid));
    QCOMPARE(done.at(0).at(3).toString().split('-').size(), 4);

    SecureLink::Uid uid;
    std::memcpy(uid.data(), uidBytes, 12);
    const auto rec = r.store.load(uid);
    if (!rec.has_value())
      QFAIL("the pairing did not store a record under the vehicle's UID");
    QCOMPARE(rec->key, k);
    QCOMPARE(rec->lastBootCtr, 5u);
    QCOMPARE(pk.count(), 0); // the key frame never reached the packet signal
    QVERIFY(!r.proto.secureLink().pairing());
    navlink_fc_wipe(&fc);
  }

  void notOnAUsbCableSendsNothing() {
    Rig r;
    QSignalSpy done(&r.pairing, &PairingService::finished);
    r.pairing.startPairing(false);
    QCOMPARE(done.count(), 1);
    QCOMPARE(done.at(0).at(0).value<PairingService::Outcome>(),
             PairingService::Outcome::NotUsb);
    QVERIFY(r.sent.isEmpty());
    QVERIFY(!r.pairing.quiet());
  }

  void everyRefusalIsItsOwnOutcomeAndStoresNothing() {
    struct Row {
      uint8_t status;
      PairingService::Outcome out;
    };
    const Row rows[] = {
        {1, PairingService::Outcome::WrongChannel},
        {2, PairingService::Outcome::Armed},
        {3, PairingService::Outcome::WindowExpired},
        {4, PairingService::Outcome::SessionLive},
        {5, PairingService::Outcome::BadVersion},
        {6, PairingService::Outcome::EntropyFault},
        {7, PairingService::Outcome::StorageFault},
        {99, PairingService::Outcome::BadReply},
    };
    for (const Row &row : rows) {
      Rig r;
      QSignalSpy done(&r.pairing, &PairingService::finished);
      r.pairing.startPairing(true);
      r.proto.processData(keyResultFrame(row.status, 0, 12, nullptr));
      QCOMPARE(done.count(), 1);
      QCOMPARE(done.at(0).at(0).value<PairingService::Outcome>(), row.out);
      QCOMPARE(int(done.at(0).at(1).toUInt()), 12);
      QVERIFY(r.store.vehicles().isEmpty());
      QVERIFY(!r.proto.secureLink().hasKey());
      QVERIFY(!r.pairing.quiet());
    }
  }

  void aKeyThatDoesNotMatchItsIdIsRefused() {
    Rig r;
    QSignalSpy done(&r.pairing, &PairingService::finished);
    r.pairing.startPairing(true);
    const auto k = randomKey();
    r.proto.processData(
        keyResultFrame(0, SecureLink::keyIdFor(k) ^ 1u, 30, k.data()));
    QCOMPARE(done.count(), 1);
    QCOMPARE(done.at(0).at(0).value<PairingService::Outcome>(),
             PairingService::Outcome::BadReply);
    QVERIFY(!r.proto.secureLink().hasKey());
  }

  void anAllZeroKeyIsRefused() {
    Rig r;
    QSignalSpy done(&r.pairing, &PairingService::finished);
    r.pairing.startPairing(true);
    const std::array<uint8_t, 32> zero{};
    r.proto.processData(
        keyResultFrame(0, SecureLink::keyIdFor(zero), 30, zero.data()));
    QCOMPARE(done.at(0).at(0).value<PairingService::Outcome>(),
             PairingService::Outcome::BadReply);
  }

  void aKeyResultNobodyAskedForIsDropped() {
    Rig r;
    QSignalSpy done(&r.pairing, &PairingService::finished);
    QSignalSpy pk(&r.proto, &DroneProtocol::packetReceived);
    QSignalSpy unk(&r.proto, &DroneProtocol::unknownPacket);
    const auto k = randomKey();
    r.proto.processData(
        keyResultFrame(0, SecureLink::keyIdFor(k), 30, k.data()));
    QCOMPARE(done.count(), 0);
    QCOMPARE(pk.count(), 0);
    QCOMPARE(unk.count(), 0);
    QVERIFY(r.store.vehicles().isEmpty());
    QVERIFY(!r.proto.secureLink().hasKey());
  }

  void aDamagedKeyResultIsIgnoredAndTimesOut() {
    Rig r;
    r.pairing.setTimeouts(150, 150);
    QSignalSpy done(&r.pairing, &PairingService::finished);
    r.pairing.startPairing(true);
    const auto k = randomKey();
    QByteArray f = keyResultFrame(0, SecureLink::keyIdFor(k), 30, k.data());
    f[f.size() - 1] = char(f[f.size() - 1] ^ 0x55); // CRC broken
    r.proto.processData(f);
    QCOMPARE(done.count(), 0);
    QTRY_COMPARE_WITH_TIMEOUT(done.count(), 1, 1000);
    QCOMPARE(done.at(0).at(0).value<PairingService::Outcome>(),
             PairingService::Outcome::NoAnswer);
  }

  void noAnswerAtAllTimesOut() {
    Rig r;
    r.pairing.setTimeouts(100, 100);
    QSignalSpy done(&r.pairing, &PairingService::finished);
    r.pairing.startPairing(true);
    QTRY_COMPARE_WITH_TIMEOUT(done.count(), 1, 1000);
    QCOMPARE(done.at(0).at(0).value<PairingService::Outcome>(),
             PairingService::Outcome::NoAnswer);
    QVERIFY(!r.pairing.quiet());
  }

  void aKeyWithNoHandshakeAnswerIsForgotten() {
    Rig r;
    r.pairing.setTimeouts(1000, 200);
    QSignalSpy done(&r.pairing, &PairingService::finished);
    r.pairing.startPairing(true);
    const auto k = randomKey();
    r.proto.processData(
        keyResultFrame(0, SecureLink::keyIdFor(k), 30, k.data()));
    QTRY_COMPARE_WITH_TIMEOUT(done.count(), 1, 1500);
    QCOMPARE(done.at(0).at(0).value<PairingService::Outcome>(),
             PairingService::Outcome::HandshakeFailed);
    QVERIFY(!r.proto.secureLink().hasKey());
    QVERIFY(r.store.vehicles().isEmpty());
  }

  void aSecondRequestWhileBusyIsRefused() {
    Rig r;
    QSignalSpy done(&r.pairing, &PairingService::finished);
    r.pairing.startPairing(true);
    r.pairing.startPairing(true);
    QCOMPARE(done.count(), 1);
    QCOMPARE(done.at(0).at(0).value<PairingService::Outcome>(),
             PairingService::Outcome::Busy);
    QCOMPARE(r.sent.size(), 1);
  }

  void keyClearIsConfirmedByAKeylessResult() {
    Rig r;
    QSignalSpy done(&r.pairing, &PairingService::finished);
    r.pairing.startClear(true);
    QCOMPARE(uint8_t(r.sent[0][7]), uint8_t(NAVLINK_MSGID_KEY_CLEAR));
    r.proto.processData(keyResultFrame(0, 0, 50, nullptr));
    QCOMPARE(done.at(0).at(0).value<PairingService::Outcome>(),
             PairingService::Outcome::Cleared);
  }

  void theKeyIsNotInTheRequestWeSend() {
    Rig r;
    r.pairing.startPairing(true);
    // KEY_GEN carries only our random half, 32 bytes plus the version.
    QCOMPARE(int(uint8_t(r.sent[0][2])), 33);
  }
};

QTEST_MAIN(TstPairing)
#include "tst_pairing.moc"
