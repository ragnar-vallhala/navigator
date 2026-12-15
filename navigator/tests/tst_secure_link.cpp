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
// SecureLink against an in-process vehicle built from navlink's own
// navlink_fc_* (the real handshake and sealing, no mock crypto). The key used
// here is drawn from the system RNG on every run: nothing is committed.
#include "SecureLink.h"

#include <QRandomGenerator>
#include <QtTest>
#include <cstring>

extern "C" {
#include "navlink_msgs.h"
#include "navlink_sess.h"
}

namespace {

SecureLink::Key randomKey() {
  SecureLink::Key k;
  QRandomGenerator::system()->fillRange(reinterpret_cast<quint32 *>(k.data()),
                                        k.size() / sizeof(quint32));
  return k;
}

SecureLink::Uid uidOf(uint8_t v) {
  SecureLink::Uid u;
  u.fill(v);
  return u;
}

QByteArray frameOf(uint32_t msgid, const uint8_t *pl, size_t n, uint8_t seq) {
  uint8_t f[NAVLINK_MAX_FRAME];
  const size_t len = navlink_frame(f, msgid, pl, n, seq, 1, 1);
  return QByteArray(reinterpret_cast<const char *>(f), int(len));
}

QByteArray pingFrame(uint8_t seq) {
  navlink_ping_t p{};
  p.seq = seq;
  uint8_t f[NAVLINK_MAX_FRAME];
  const size_t n = navlink_ping_encode(f, &p, seq, 0xFF, 1);
  return QByteArray(reinterpret_cast<const char *>(f), int(n));
}

QByteArray capsFrame(uint8_t modes, uint32_t keyId) {
  navlink_capabilities_t c{};
  c.protocol_version = 2;
  c.sec_modes = modes;
  c.incompat_supported = 0x02;
  c.key_id = keyId;
  uint8_t f[NAVLINK_MAX_FRAME];
  const size_t n = navlink_capabilities_encode(f, &c, 1, 1, 1);
  return QByteArray(reinterpret_cast<const char *>(f), int(n));
}

// The vehicle: navlink's FC half, one live and one pending session.
struct Vehicle {
  navlink_fc_t fc;
  explicit Vehicle(const SecureLink::Key &k, const SecureLink::Uid &uid,
                   uint32_t boot) {
    QVERIFY2(navlink_fc_init(&fc, k.data(), uid.data(), boot) == 0, "fc init");
  }
  ~Vehicle() { navlink_fc_wipe(&fc); }

  // HELLO frame in, HS_REPLY frame out.
  QByteArray answer(const QByteArray &hello, uint32_t now) {
    // The payload comes off the wire zero-truncated (spec 5.6): zero-extend.
    const auto *b = reinterpret_cast<const uint8_t *>(hello.constData());
    uint8_t nonce[NAVLINK_HS_HELLO_LEN] = {0};
    std::memcpy(nonce, b + 10, std::min<int>(b[2], NAVLINK_HS_HELLO_LEN));
    uint8_t reply[NAVLINK_HS_REPLY_LEN];
    const int n = navlink_fc_hello(&fc, now, nonce, reply);
    if (n != NAVLINK_HS_REPLY_LEN)
      return {};
    return frameOf(NAVLINK_MSGID_HS_REPLY, reply, sizeof reply, 1);
  }
  // Open a sealed frame from the GCS; true when it verified.
  bool open(const QByteArray &f, uint32_t now) {
    navlink_sec_hdr_t h;
    uint8_t out[255];
    return navlink_fc_open(&fc, now,
                           reinterpret_cast<const uint8_t *>(f.constData()),
                           size_t(f.size()), &h, out) >= 0;
  }
  // Seal a cleartext frame (ping) as the vehicle would.
  QByteArray seal(const QByteArray &clear) {
    const auto *b = reinterpret_cast<const uint8_t *>(clear.constData());
    navlink_sec_hdr_t h{
        b[4], b[5], b[6],
        uint32_t(b[7]) | uint32_t(b[8]) << 8 | uint32_t(b[9]) << 16, b[2]};
    uint8_t out[NAVLINK_SEC_MAX_FRAME];
    const int n = navlink_fc_seal(&fc, out, sizeof out,
                                  NAVLINK_SEC_IFLAG_ENCRYPTED, &h, b + 10);
    return n > 0 ? QByteArray(reinterpret_cast<const char *>(out), n)
                 : QByteArray();
  }
};

} // namespace

class TstSecureLink : public QObject {
  Q_OBJECT
  SecureLink::Key key = randomKey();
  SecureLink::Uid uid = uidOf(7);
  uint32_t now = 1000;

  static void fillRandom(uint8_t *p, size_t n) {
    QRandomGenerator::system()->generate(p, p + n);
  }

  // Run a full connect to Secured; returns the vehicle for further traffic.
  void connect(SecureLink &l, Vehicle &v) {
    l.onCapabilities(SecureLink::kModeEncrypt, l.keyId());
    QCOMPARE(l.state(), SecureLink::State::Handshaking);
    const QByteArrayList hello = l.tick(now);
    QCOMPARE(hello.size(), 1);
    const QByteArray reply = v.answer(hello[0], now);
    QVERIFY(!reply.isEmpty());
    QVERIFY(l.receive(reply, now).isEmpty()); // the reply is consumed
    now += 20;
    const QByteArrayList sealed = l.tick(now); // the promoting frame
    QCOMPARE(sealed.size(), 1);
    QVERIFY(v.open(sealed[0], now));
    // The vehicle's first secured frame completes it on our side.
    const QByteArray ping = pingFrame(9);
    const QByteArray back = l.receive(v.seal(ping), now);
    QCOMPARE(back, ping);
    QCOMPARE(l.state(), SecureLink::State::Secured);
  }

private slots:
  void init() {
    key = randomKey();
    now = 1000;
  }

  void unsecuredVehiclePassesThrough() {
    SecureLink l;
    l.onCapabilities(SecureLink::kModeNone, 0);
    QCOMPARE(l.state(), SecureLink::State::Unsecured);
    const QByteArray f = pingFrame(1);
    QCOMPARE(l.transmit(f, now), f);
    QCOMPARE(l.receive(f, now), f);
  }

  void keyedVehicleWithoutKeyIsKeyMissing() {
    SecureLink l;
    l.onCapabilities(SecureLink::kModeEncrypt, 0xAABBCCDD);
    QCOMPARE(l.state(), SecureLink::State::KeyMissing);
    QVERIFY(l.transmit(pingFrame(1), now).isEmpty()); // never in the clear
    QVERIFY(l.tick(now).isEmpty());
    QCOMPARE(l.counters().unsent, 1u);
  }

  void aDamagedKeyRecordIsReportedAndNeverHandshaken() {
    SecureLink l;
    l.setRandom(fillRandom);
    l.setKey(key, uid, 0);
    l.onCapabilities(SecureLink::kModeEncrypt, 0xFFFFFFFFu);
    QCOMPARE(l.state(), SecureLink::State::KeyDamaged);
    QVERIFY(l.tick(now).isEmpty()); // it answers no HELLO: do not send one
    QVERIFY(l.transmit(pingFrame(1), now).isEmpty());
    // a later CAPABILITIES with a sane id recovers (re-keyed, key held)
    l.onCapabilities(SecureLink::kModeEncrypt, l.keyId());
    QCOMPARE(l.state(), SecureLink::State::Handshaking);
  }

  void differentKeyIdIsKeyMismatch() {
    SecureLink l;
    l.setRandom(fillRandom);
    l.setKey(key, uid, 0);
    l.onCapabilities(SecureLink::kModeEncrypt, l.keyId() ^ 1u);
    QCOMPARE(l.state(), SecureLink::State::KeyMismatch);
    QVERIFY(l.transmit(pingFrame(1), now).isEmpty());
  }

  void capabilitiesPayloadMatchesTheCodec() {
    SecureLink l;
    l.setRandom(fillRandom);
    l.setKey(key, uid, 0);
    // Through receive(), as it arrives off the wire, built by the codec.
    const QByteArray c = capsFrame(SecureLink::kModeEncrypt, l.keyId());
    QCOMPARE(l.receive(c, now), c);
    QCOMPARE(l.state(), SecureLink::State::Handshaking);
  }

  void fullHandshakeThenSealedTrafficBothWays() {
    SecureLink l;
    l.setRandom(fillRandom);
    l.setKey(key, uid, 0);
    Vehicle v(key, uid, 3);
    connect(l, v);
    // GCS -> vehicle, sealed and opened.
    const QByteArray out = l.transmit(pingFrame(20), now);
    QVERIFY(!out.isEmpty());
    QCOMPARE(uint8_t(out[3]), uint8_t(NAVLINK_SEC_IFLAG_ENCRYPTED));
    QVERIFY(v.open(out, now));
    QCOMPARE(l.vehicleUid(), uid);
    QVERIFY(l.counters().sealed >= 2u);
  }

  void aReplayedFrameIsDropped() {
    SecureLink l;
    l.setRandom(fillRandom);
    l.setKey(key, uid, 0);
    Vehicle v(key, uid, 3);
    connect(l, v);
    const QByteArray sealed = v.seal(pingFrame(30));
    QVERIFY(!l.receive(sealed, now).isEmpty());
    QVERIFY(l.receive(sealed, now).isEmpty());
    QCOMPARE(l.counters().replays, 1u);
    QCOMPARE(l.state(), SecureLink::State::Secured);
  }

  void aTamperedFrameIsDroppedAndCounted() {
    SecureLink l;
    l.setRandom(fillRandom);
    l.setKey(key, uid, 0);
    Vehicle v(key, uid, 3);
    connect(l, v);
    QByteArray sealed = v.seal(pingFrame(31));
    sealed[12] = char(sealed[12] ^ 0x40);
    QVERIFY(l.receive(sealed, now).isEmpty());
    QCOMPARE(l.counters().badTag, 1u);
    QCOMPARE(l.state(), SecureLink::State::Secured);
  }

  void aCleartextCommandOnASecuredLinkIsRefused() {
    SecureLink l;
    l.setRandom(fillRandom);
    l.setKey(key, uid, 0);
    Vehicle v(key, uid, 3);
    connect(l, v);
    const uint32_t before = l.counters().dropped;
    QVERIFY(l.receive(pingFrame(40), now).isEmpty()); // forged, unsealed
    QCOMPARE(l.counters().dropped, before + 1);
  }

  void aClearHeartbeatIsTakenUntilTheFirstSealedFrameVerifies() {
    SecureLink l;
    l.setRandom(fillRandom);
    l.setKey(key, uid, 0);
    const uint8_t hb[8] = {1, 0, 0, 0, 0, 0, 0, 0};
    const QByteArray beat = frameOf(NAVLINK_MSGID_HEARTBEAT, hb, sizeof hb, 5);
    Vehicle v(key, uid, 3);
    l.onCapabilities(SecureLink::kModeEncrypt, l.keyId());
    const QByteArrayList hello = l.tick(now);
    l.receive(v.answer(hello[0], now), now);
    // Reply taken, no sealed vehicle frame yet: the vehicle still sends in the
    // clear (navlink spec 11.8), so it is not live and the heartbeat is taken.
    QCOMPARE(l.receive(beat, now), beat);
    QCOMPARE(l.counters().heartbeatsDropped, 0u);
  }

  void aClearHeartbeatIsDroppedOnceTheSessionIsLive() {
    SecureLink l;
    l.setRandom(fillRandom);
    l.setKey(key, uid, 0);
    const uint8_t hb[8] = {1, 0, 0, 0, 0, 0, 0, 0};
    const QByteArray beat = frameOf(NAVLINK_MSGID_HEARTBEAT, hb, sizeof hb, 5);
    // Not secured yet: it passes (the vehicle may not have a session).
    QCOMPARE(l.receive(beat, now), beat);
    Vehicle v(key, uid, 3);
    connect(l, v);
    QVERIFY(l.receive(beat, now).isEmpty());
    QCOMPARE(l.counters().heartbeatsDropped, 1u);
    // The sealed one is taken.
    QCOMPARE(l.receive(v.seal(beat), now), beat);
    // CAPABILITIES stays allowed in the clear.
    const QByteArray caps = capsFrame(SecureLink::kModeEncrypt, l.keyId());
    QCOMPARE(l.receive(caps, now), caps);
  }

  void ourOwnHeartbeatIsSealedOnceTheSessionIsLive() {
    SecureLink l;
    l.setRandom(fillRandom);
    l.setKey(key, uid, 0);
    const uint8_t hb[8] = {1, 0, 0, 0, 0, 0, 0, 0};
    const QByteArray beat = frameOf(NAVLINK_MSGID_HEARTBEAT, hb, sizeof hb, 5);
    // Before a session: in the clear, with the handshake.
    QCOMPARE(l.transmit(beat, now), beat);
    Vehicle v(key, uid, 3);
    connect(l, v);
    const QByteArray out = l.transmit(beat, now);
    QVERIFY(out != beat);
    QCOMPARE(uint8_t(out[3]), uint8_t(NAVLINK_SEC_IFLAG_ENCRYPTED));
    QVERIFY(v.open(out, now));
    // CAPABILITIES (and the handshake) are still sent in the clear.
    const QByteArray caps = capsFrame(SecureLink::kModeEncrypt, l.keyId());
    QCOMPARE(l.transmit(caps, now), caps);
  }

  void aHelloIsNeverSentShortWhateverTheRandomBytes() {
    // A random source that ends every nonce in zero for the first draws: the
    // frame must still carry all 16 bytes.
    SecureLink l;
    int draws = 0;
    l.setRandom([&](uint8_t *p, size_t n) {
      for (size_t i = 0; i < n; ++i)
        p[i] = uint8_t(i + 1);
      if (++draws < 4)
        p[n - 1] = 0;
    });
    l.setKey(key, uid, 0);
    const QByteArrayList h = l.tick(now);
    QCOMPARE(h.size(), 1);
    QCOMPARE(int(uint8_t(h[0][2])), 16);
  }

  void aWrongKeyVehicleEndsAsKeyMismatchOnlyAfterRepeats() {
    SecureLink l;
    l.setRandom(fillRandom);
    l.setKey(key, uid, 0);
    Vehicle other(randomKey(), uid, 3);
    l.onCapabilities(SecureLink::kModeEncrypt, l.keyId());
    for (int i = 0; i < 3; ++i) {
      const QByteArrayList h = l.tick(now);
      QCOMPARE(h.size(), 1);
      QVERIFY(l.receive(other.answer(h[0], now), now).isEmpty());
      // one bad reply must not stop us from talking yet
      if (i < 2)
        QCOMPARE(l.state(), SecureLink::State::Handshaking);
      now += 2500; // past our retry and the vehicle's rate limit
    }
    QCOMPARE(l.state(), SecureLink::State::KeyMismatch);
    QVERIFY(l.transmit(pingFrame(1), now).isEmpty());
    // it still tries: the right vehicle appearing recovers the link
    QCOMPARE(l.tick(now).size(), 1);
  }

  void anotherVehicleWithTheRightKeyIsWrongVehicle() {
    SecureLink l;
    l.setRandom(fillRandom);
    l.setKey(key, uid, 0);
    Vehicle imposter(key, uidOf(99), 3);
    l.onCapabilities(SecureLink::kModeEncrypt, l.keyId());
    const QByteArrayList h = l.tick(now);
    QVERIFY(l.receive(imposter.answer(h[0], now), now).isEmpty());
    QCOMPARE(l.state(), SecureLink::State::WrongVehicle);
    QVERIFY(l.transmit(pingFrame(1), now).isEmpty());
  }

  void aLowerBootCounterIsRefused() {
    SecureLink l;
    l.setRandom(fillRandom);
    l.setKey(key, uid, /*lastBootCtr=*/10);
    Vehicle v(key, uid, /*boot=*/5);
    l.onCapabilities(SecureLink::kModeEncrypt, l.keyId());
    const QByteArrayList h = l.tick(now);
    QVERIFY(l.receive(v.answer(h[0], now), now).isEmpty());
    QCOMPARE(l.state(), SecureLink::State::Rollback);
    QVERIFY(l.transmit(pingFrame(1), now).isEmpty());
    QVERIFY(l.tick(now + 5000).isEmpty());
  }

  void theBootCounterWatermarkIsReportedForStorage() {
    SecureLink l;
    l.setRandom(fillRandom);
    l.setKey(key, uid, 2);
    uint32_t seen = 0;
    l.onBootCounter = [&](uint32_t b) { seen = b; };
    Vehicle v(key, uid, 8);
    l.onCapabilities(SecureLink::kModeEncrypt, l.keyId());
    const QByteArrayList h = l.tick(now);
    l.receive(v.answer(h[0], now), now);
    QCOMPARE(seen, 8u);
  }

  void aVehicleThatForgetsItsKeyIsNeverTalkedToInTheClear() {
    SecureLink l;
    l.setRandom(fillRandom);
    l.setKey(key, uid, 0);
    Vehicle v(key, uid, 3);
    connect(l, v);
    l.onCapabilities(SecureLink::kModeNone, 0); // now claims to be unkeyed
    QVERIFY(l.downgradeSeen());
    QVERIFY(l.transmit(pingFrame(1), now).isEmpty());
    QVERIFY(l.state() != SecureLink::State::Unsecured);
    // removing the key on purpose clears the memory
    l.clearKey();
    l.onCapabilities(SecureLink::kModeNone, 0);
    QCOMPARE(l.state(), SecureLink::State::Unsecured);
    QVERIFY(!l.downgradeSeen());
  }

  void aKeyHeldMeansDowngradeAfterARestart() {
    // A fresh process: key loaded from the store, no CAPABILITIES heard yet.
    SecureLink l;
    l.setRandom(fillRandom);
    l.setKey(key, uid, 0);
    QCOMPARE(l.state(), SecureLink::State::Handshaking);
    QVERIFY(l.transmit(pingFrame(1), now).isEmpty()); // nothing in the clear
    // One forged cleartext CAPABILITIES claiming "unkeyed".
    const QByteArray forged = capsFrame(SecureLink::kModeNone, 0);
    QCOMPARE(l.receive(forged, now), forged);
    QVERIFY(l.downgradeSeen());
    QVERIFY(l.state() != SecureLink::State::Unsecured);
    QCOMPARE(l.state(), SecureLink::State::KeyMismatch);
    QVERIFY(l.transmit(pingFrame(1), now).isEmpty());
    // and a forged cleartext non-exempt frame never reaches the UI
    QVERIFY(l.receive(pingFrame(2), now).isEmpty());
  }

  void aForgedCapabilitiesDoesNotKillALiveSession() {
    SecureLink l;
    l.setRandom(fillRandom);
    l.setKey(key, uid, 0);
    Vehicle v(key, uid, 3);
    connect(l, v);
    now += 500;
    QVERIFY(!l.receive(v.seal(pingFrame(60)), now).isEmpty()); // live now
    const QByteArray unkeyed = capsFrame(SecureLink::kModeNone, 0);
    const QByteArray other =
        capsFrame(SecureLink::kModeEncrypt, l.keyId() ^ 1u);
    now += 500;
    l.receive(unkeyed, now);
    l.receive(other, now);
    QCOMPARE(l.state(), SecureLink::State::Secured);
    QCOMPARE(l.counters().capsContradicted, 2u);
    QVERIFY(!l.transmit(pingFrame(61), now).isEmpty()); // still sending
    // A caps that agrees changes nothing and is not counted.
    l.receive(capsFrame(SecureLink::kModeEncrypt, l.keyId()), now);
    QCOMPARE(l.counters().capsContradicted, 2u);
    // Once the session has lapsed (no sealed frame for 3 s) it is acted on.
    now += 3500;
    l.receive(unkeyed, now);
    QCOMPARE(l.state(), SecureLink::State::KeyMismatch);
    QVERIFY(l.downgradeSeen());
  }

  void aLostPromotingFrameTriggersANewHello() {
    SecureLink l;
    l.setRandom(fillRandom);
    l.setKey(key, uid, 0);
    Vehicle v(key, uid, 3);
    l.onCapabilities(SecureLink::kModeEncrypt, l.keyId());
    const QByteArrayList h = l.tick(now);
    l.receive(v.answer(h[0], now), now);
    const uint32_t t0 = now;
    // the sealed frame(s) are lost: never delivered to the vehicle
    now += 1100;
    QVERIFY(!l.tick(now).isEmpty());
    now = t0 + 1100 + 3100; // 3 s after the first sealed frame (GCS_RESYNC_MS)
    const QByteArrayList again = l.tick(now);
    bool hello = false;
    for (const QByteArray &f : again)
      hello |=
          (uint8_t(f[3]) == 0 && (uint8_t(f[7]) == NAVLINK_MSGID_HS_HELLO));
    QVERIFY2(hello, "a new HELLO after the switch did not take");
  }

  void aRestartedGcsGetsAFreshSessionNotTheOldOne() {
    Vehicle v(key, uid, 3);
    SecureLink a;
    a.setRandom(fillRandom);
    a.setKey(key, uid, 0);
    connect(a, v);
    // The GCS restarts: new object, counters from zero, same vehicle.
    SecureLink b;
    b.setRandom(fillRandom);
    b.setKey(key, uid, 3);
    now += 5000;
    connect(b, v);
    QCOMPARE(b.state(), SecureLink::State::Secured);
  }

  void theKeyNeverAppearsInTheOutput() {
    SecureLink l;
    l.setRandom(fillRandom);
    l.setKey(key, uid, 0);
    Vehicle v(key, uid, 3);
    connect(l, v);
    const QByteArray out = l.transmit(pingFrame(50), now);
    const QByteArray k(reinterpret_cast<const char *>(key.data()), 32);
    QVERIFY(!out.contains(k));
    QVERIFY(!SecureLink::describe(l.state()).contains(
        QString::fromLatin1(k.toHex())));
  }
};

QTEST_APPLESS_MAIN(TstSecureLink)
#include "tst_secure_link.moc"
