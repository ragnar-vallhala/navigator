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
// SecureLink wired into the parser: a keyed vehicle's sealed frames reach the
// router, framing handles the longer sealed trailer across chunks, an unkeyed
// vehicle behaves exactly as before. The vehicle is navlink's own fc half.
#include "DroneProtocol.h"

#include <QRandomGenerator>
#include <QSignalSpy>
#include <QtTest>
#include <cstring>

extern "C" {
#include "navlink_msgs.h"
#include "navlink_sess.h"
}

namespace {
QByteArray hbFrame(uint8_t seq) {
  const uint8_t pl[8] = {1, 0, 0, 0, 0, 0, 0, 0};
  uint8_t f[NAVLINK_MAX_FRAME];
  const size_t n =
      navlink_frame(f, NAVLINK_MSGID_HEARTBEAT, pl, sizeof pl, seq, 1, 1);
  return QByteArray(reinterpret_cast<const char *>(f), int(n));
}
QByteArray capsFrame(uint8_t modes, uint32_t keyId) {
  navlink_capabilities_t c{};
  c.protocol_version = 2;
  c.sec_modes = modes;
  c.key_id = keyId;
  uint8_t f[NAVLINK_MAX_FRAME];
  const size_t n = navlink_capabilities_encode(f, &c, 1, 1, 1);
  return QByteArray(reinterpret_cast<const char *>(f), int(n));
}
} // namespace

class TstSecureWiring : public QObject {
  Q_OBJECT
private slots:
  void anUnkeyedVehicleIsUnchanged() {
    DroneProtocol p;
    QSignalSpy hb(&p, &DroneProtocol::heartbeatReceived);
    QSignalSpy pkt(&p, &DroneProtocol::packetReceived);
    p.processData(capsFrame(SecureLink::kModeNone, 0));
    p.processData(hbFrame(1));
    QCOMPARE(hb.count(), 1);
    QCOMPARE(pkt.count(), 2);
    // and what we send passes through untouched
    const QByteArray f = hbFrame(2);
    QCOMPARE(p.secureTransmit(f), f);
  }

  void aKeyedVehicleWithoutAKeyShowsNothingAndGetsNothing() {
    DroneProtocol p;
    QSignalSpy st(&p, &DroneProtocol::linkSecurityChanged);
    QSignalSpy hb(&p, &DroneProtocol::heartbeatReceived);
    p.processData(capsFrame(SecureLink::kModeEncrypt, 0xA1B2C3D4));
    QCOMPARE(st.count(), 1);
    QCOMPARE(st.at(0).at(0).toInt(), int(SecureLink::State::KeyMissing));
    // a forged cleartext non-exempt frame never reaches the router
    uint8_t f[NAVLINK_MAX_FRAME];
    const uint8_t pl[4] = {1, 2, 3, 4};
    const size_t n = navlink_frame(f, NAVLINK_MSGID_PING, pl, 4, 3, 1, 1);
    QSignalSpy pk(&p, &DroneProtocol::packetReceived);
    p.processData(QByteArray(reinterpret_cast<const char *>(f), int(n)));
    QCOMPARE(pk.count(), 0);
    // and nothing leaves in the clear
    QVERIFY(p.secureTransmit(hbFrame(1)) == hbFrame(1)); // HEARTBEAT is exempt
    QVERIFY(
        p.secureTransmit(QByteArray(reinterpret_cast<const char *>(f), int(n)))
            .isEmpty());
  }

  void sealedFramesReachTheRouterEvenWhenSplitIntoSingleBytes() {
    SecureLink::Key key;
    QRandomGenerator::system()->fillRange(
        reinterpret_cast<quint32 *>(key.data()), 8);
    SecureLink::Uid uid;
    uid.fill(5);
    DroneProtocol p;
    p.secureLink().setKey(key, uid, 0);
    QSignalSpy hb(&p, &DroneProtocol::heartbeatReceived);
    QSignalSpy out(&p, &DroneProtocol::secureFrameToSend);

    navlink_fc_t fc;
    QVERIFY(navlink_fc_init(&fc, key.data(), uid.data(), 4) == 0);

    p.processData(capsFrame(SecureLink::kModeEncrypt, p.secureLink().keyId()));
    // The 1 s timer sends a HELLO.
    QTRY_VERIFY_WITH_TIMEOUT(out.count() >= 1, 3000);
    const QByteArray hello = out.at(0).at(0).toByteArray();
    // Zero-extend the payload as a real receiver does (spec 5.6).
    uint8_t nonce[NAVLINK_HS_HELLO_LEN] = {0};
    std::memcpy(nonce, hello.constData() + 10,
                std::min<int>(uint8_t(hello[2]), NAVLINK_HS_HELLO_LEN));
    uint8_t reply[NAVLINK_HS_REPLY_LEN];
    QCOMPARE(navlink_fc_hello(&fc, 100, nonce, reply),
             int(NAVLINK_HS_REPLY_LEN));
    uint8_t rf[NAVLINK_MAX_FRAME];
    const size_t rn =
        navlink_frame(rf, NAVLINK_MSGID_HS_REPLY, reply, sizeof reply, 1, 1, 1);
    p.processData(QByteArray(reinterpret_cast<const char *>(rf), int(rn)));
    // The promoting PING comes out on the next tick, sealed.
    QTRY_VERIFY_WITH_TIMEOUT(out.count() >= 2, 3000);
    const QByteArray ping = out.at(1).at(0).toByteArray();
    QCOMPARE(uint8_t(ping[3]), uint8_t(NAVLINK_SEC_IFLAG_ENCRYPTED));
    navlink_sec_hdr_t h;
    uint8_t pl[255];
    QVERIFY(navlink_fc_open(&fc, 200,
                            reinterpret_cast<const uint8_t *>(ping.constData()),
                            size_t(ping.size()), &h, pl) >= 0);

    // The vehicle now seals a HEARTBEAT; feed it one byte at a time.
    const QByteArray clear = hbFrame(9);
    const auto *cb = reinterpret_cast<const uint8_t *>(clear.constData());
    navlink_sec_hdr_t sh{cb[4], cb[5], cb[6], NAVLINK_MSGID_HEARTBEAT, cb[2]};
    uint8_t sealed[NAVLINK_SEC_MAX_FRAME];
    const int sn = navlink_fc_seal(&fc, sealed, sizeof sealed,
                                   NAVLINK_SEC_IFLAG_ENCRYPTED, &sh, cb + 10);
    QVERIFY(sn > 0);
    for (int i = 0; i < sn; ++i)
      p.processData(QByteArray(reinterpret_cast<const char *>(sealed + i), 1));
    QCOMPARE(hb.count(), 1);
    QCOMPARE(int(p.secureLink().state()), int(SecureLink::State::Secured));
    navlink_fc_wipe(&fc);
  }
};

QTEST_MAIN(TstSecureWiring)
#include "tst_secure_wiring.moc"
