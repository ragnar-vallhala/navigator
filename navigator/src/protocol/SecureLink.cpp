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
#include "SecureLink.h"

#include "TxSeq.h"

extern "C" {
#include "navlink_msgs.h"
#include "navlink_sess.h"
}

#include <cstring>

namespace {

constexpr uint8_t kGcsSys = 0xFF; // same as every CommandCodec frame
constexpr uint8_t kGcsComp = 1;
constexpr int kHdr = 10;
constexpr uint32_t kHelloRetryMs = 2000;
constexpr uint32_t kPingRetryMs = 1000;
constexpr int kBadRepliesToMismatch = 3;
// A verified session counts as live this long after its last sealed frame.
constexpr uint32_t kSessionLapseMs = 3000;

// The messages that never travel sealed (spec 11): the handshake itself and the
// two a peer needs before it has a session.
bool exemptMsgid(uint32_t id) {
  return id == NAVLINK_MSGID_HEARTBEAT || id == NAVLINK_MSGID_CAPABILITIES ||
         id == NAVLINK_MSGID_HS_HELLO || id == NAVLINK_MSGID_HS_REPLY;
}

uint32_t msgidOf(const QByteArray &f) {
  const auto *b = reinterpret_cast<const uint8_t *>(f.constData());
  return uint32_t(b[7]) | (uint32_t(b[8]) << 8) | (uint32_t(b[9]) << 16);
}

void secureZero(void *p, size_t n) {
  volatile uint8_t *v = static_cast<volatile uint8_t *>(p);
  while (n--)
    *v++ = 0;
}

} // namespace

struct SecureLink::Impl {
  navlink_gcs_t g{};
  bool gReady = false;
  Key key{};
  Uid uid{};
  bool haveKey = false;
  bool pairing = false; // handshaking for the first time, UID not pinned yet
  uint32_t lastBoot = 0;

  State st = State::Unsecured;
  bool vehicleKeyed = false;
  bool capsSeen = false;   // a CAPABILITIES has been taken this run
  uint32_t lastOpenMs = 0; // when a sealed frame last verified
  bool haveOpen = false;
  bool everKeyed = false;
  bool downgrade = false;
  Uid vuid{};

  RandomFn rnd;
  bool wantHello = false; // a HELLO is due (no reply taken for the last one)
  bool haveHello = false;
  uint32_t lastHelloMs = 0;
  bool awaitingPromote = false; // reply taken, no vehicle frame verified yet
  uint32_t lastPingMs = 0;
  bool havePing = false;
  int badReplies = 0;
  Counters c;

  ~Impl() {
    wipeSession();
    secureZero(key.data(), key.size());
  }

  void wipeSession() {
    if (gReady)
      navlink_gcs_wipe(&g);
    gReady = false;
    secureZero(&g, sizeof g);
  }
};

SecureLink::SecureLink() : d(std::make_unique<Impl>()) {}
SecureLink::~SecureLink() = default;

void SecureLink::setRandom(RandomFn fn) { d->rnd = std::move(fn); }

static void setState(SecureLink *self, SecureLink::State &cur,
                     SecureLink::State next,
                     const std::function<void(SecureLink::State)> &cb) {
  (void)self;
  if (cur == next)
    return;
  cur = next;
  if (cb)
    cb(next);
}

#define SET_STATE(s) setState(this, d->st, (s), onStateChanged)

void SecureLink::setKey(const Key &key, const Uid &uid, uint32_t lastBootCtr) {
  d->wipeSession();
  d->key = key;
  d->uid = uid;
  d->haveKey = true;
  d->lastBoot = lastBootCtr;
  d->awaitingPromote = false;
  d->wantHello = false;
  d->haveHello = false;
  d->badReplies = 0;
  // Holding a key for this vehicle means it was keyed: a cleartext CAPABILITIES
  // that says otherwise (forged, or a vehicle that lost its key) is a downgrade,
  // never a reason to talk in the clear. Only clearKey(), the user's own act,
  // forgets that. Until a CAPABILITIES has been heard, assume the vehicle is
  // keyed and handshake.
  d->everKeyed = true;
  d->haveOpen = false;
  if (!d->capsSeen)
    d->vehicleKeyed = true;
  SET_STATE(d->vehicleKeyed ? State::Handshaking : State::Unsecured);
  if (d->vehicleKeyed)
    d->wantHello = true;
}

uint32_t SecureLink::keyIdFor(const Key &key) {
  return navlink_sec_key_id(key.data());
}

bool SecureLink::pairing() const { return d->pairing; }

void SecureLink::beginPairing(const Key &key) {
  d->wipeSession();
  d->key = key;
  d->uid.fill(0);
  d->haveKey = true;
  d->pairing = true;
  d->lastBoot = 0;
  d->everKeyed = true;
  d->vehicleKeyed = true;
  d->capsSeen = true;
  d->haveOpen = false;
  d->awaitingPromote = false;
  d->haveHello = false;
  d->badReplies = 0;
  d->wantHello = true;
  SET_STATE(State::Handshaking);
}

void SecureLink::abortPairing() {
  if (!d->pairing)
    return;
  d->pairing = false;
  clearKey();
}

void SecureLink::clearKey() {
  d->pairing = false;
  d->wipeSession();
  secureZero(d->key.data(), d->key.size());
  d->haveKey = false;
  d->awaitingPromote = false;
  d->wantHello = false;
  // The user removed the key on purpose: the downgrade memory goes with it.
  d->everKeyed = false;
  d->downgrade = false;
  SET_STATE(d->vehicleKeyed ? State::KeyMissing : State::Unsecured);
}

bool SecureLink::hasKey() const { return d->haveKey; }

uint32_t SecureLink::keyId() const {
  return d->haveKey ? navlink_sec_key_id(d->key.data()) : 0;
}

void SecureLink::onCapabilities(uint8_t secModes, uint32_t keyId) {
  const bool keyed = (secModes & kModeEncrypt) != 0 &&
                     (secModes & kModeNone) == 0 && keyId != 0;
  d->capsSeen = true;
  d->vehicleKeyed = keyed;
  if (!keyed) {
    if (d->everKeyed) {
      // Was keyed, now says it is not: a reset vehicle, or someone answering
      // for it. Never fall back to talking in the clear.
      d->downgrade = true;
      SET_STATE(State::KeyMismatch);
    } else {
      SET_STATE(State::Unsecured);
    }
    return;
  }
  d->everKeyed = true;
  if (keyId == 0xFFFFFFFFu) {
    // The vehicle's CLOSED marker: keyed, record damaged, no handshake possible.
    SET_STATE(State::KeyDamaged);
    return;
  }
  if ((!d->haveKey || keyId != this->keyId()) && onKeyWanted)
    onKeyWanted(keyId); // may call setKey() with the matching key
  if (!d->haveKey) {
    SET_STATE(State::KeyMissing);
    return;
  }
  if (keyId != this->keyId()) {
    SET_STATE(State::KeyMismatch);
    return;
  }
  if (d->st == State::Handshaking || d->st == State::Secured)
    return; // already on it
  d->badReplies = 0;
  d->wantHello = true;
  SET_STATE(State::Handshaking);
}

QByteArray SecureLink::receive(const QByteArray &frame, uint32_t nowMs) {
  if (frame.size() < kHdr)
    return {};
  const auto *b = reinterpret_cast<const uint8_t *>(frame.constData());
  if (b[0] != NAVLINK_SEC_SYNC || b[1] != NAVLINK_SEC_VERSION)
    return {};

  // ---- a sealed frame ----
  if (b[3] == NAVLINK_SEC_IFLAG_ENCRYPTED) {
    if (!d->gReady) {
      ++d->c.dropped;
      return {};
    }
    navlink_sec_hdr_t h;
    uint8_t payload[255];
    const int rc =
        navlink_gcs_open(&d->g, b, size_t(frame.size()), &h, payload);
    if (rc < 0) {
      ++d->c.dropped;
      if (rc == NAVLINK_SEC_ERR_COUNTER)
        ++d->c.replays;
      else if (rc == NAVLINK_SEC_ERR_TAG)
        ++d->c.badTag;
      return {};
    }
    ++d->c.opened;
    d->lastOpenMs = nowMs;
    d->haveOpen = true;
    if (d->awaitingPromote || d->st == State::Handshaking) {
      d->awaitingPromote = false;
      d->badReplies = 0;
      SET_STATE(State::Secured);
    }
    uint8_t out[NAVLINK_MAX_FRAME];
    const size_t n = navlink_frame(out, h.msgid, payload, size_t(rc), h.seq,
                                   h.sysid, h.compid);
    return n ? QByteArray(reinterpret_cast<const char *>(out), int(n))
             : QByteArray();
  }

  // ---- a cleartext frame ----
  const uint32_t id = msgidOf(frame);

  if (id == NAVLINK_MSGID_HS_REPLY) {
    if (!d->gReady || !d->wantHello)
      return {}; // nothing to answer; a stray reply
    uint8_t rep[NAVLINK_HS_REPLY_LEN] = {0};
    const int plen = b[2];
    if (plen > NAVLINK_HS_REPLY_LEN || frame.size() < kHdr + plen)
      return {};
    std::memcpy(rep, b + kHdr, size_t(plen)); // zero-extend a truncated tail
    navlink_hs_info_t info;
    const int rc = navlink_gcs_reply(&d->g, rep, NAVLINK_HS_REPLY_LEN, &info);
    if (rc == NAVLINK_SESS_ERR_UID) {
      // Authentic (the mac verified) but another vehicle: safe to show.
      std::memcpy(d->vuid.data(), info.uid, 12);
      SET_STATE(State::WrongVehicle);
      return {};
    }
    if (rc != 0) {
      // Unauthenticated noise must not stop us sending, so it never changes the
      // sending state on its own; only a run of them shows as a mismatch.
      if (++d->badReplies >= kBadRepliesToMismatch)
        SET_STATE(State::KeyMismatch);
      return {};
    }
    if (info.fc_boot_ctr < d->lastBoot) {
      // Authentic, but older than a boot already seen: restored or replayed.
      std::memcpy(d->vuid.data(), info.uid, 12);
      d->wipeSession();
      d->wantHello = false;
      SET_STATE(State::Rollback);
      return {};
    }
    std::memcpy(d->vuid.data(), info.uid, 12);
    if (d->pairing) {
      // First authentic reply on the pairing cable: this is the vehicle.
      std::memcpy(d->uid.data(), info.uid, 12);
      d->pairing = false;
      if (onPaired)
        onPaired(d->uid, info.fc_boot_ctr);
    }
    d->lastBoot = info.fc_boot_ctr;
    if (onBootCounter)
      onBootCounter(info.fc_boot_ctr);
    d->wantHello = false;
    d->badReplies = 0;
    d->awaitingPromote = true;
    d->havePing = false;
    SET_STATE(State::Handshaking);
    return {};
  }

  if (id == NAVLINK_MSGID_CAPABILITIES) {
    uint8_t p[12] = {0};
    const int plen = std::min<int>(b[2], 12);
    if (frame.size() >= kHdr + plen)
      std::memcpy(p, b + kHdr, size_t(plen));
    // protocol_version u8, sec_modes u8, _pad u16, incompat u32, key_id u32.
    const uint32_t kid = uint32_t(p[8]) | (uint32_t(p[9]) << 8) |
                         (uint32_t(p[10]) << 16) | (uint32_t(p[11]) << 24);
    // While a verified session is live, an unauthenticated CAPABILITIES that
    // contradicts it must not end it: count it and carry on. It is acted on once
    // the session has lapsed.
    if (d->st == State::Secured && d->haveOpen &&
        nowMs - d->lastOpenMs < kSessionLapseMs) {
      const bool keyedNow = (p[1] & kModeEncrypt) != 0 &&
                            (p[1] & kModeNone) == 0 && kid != 0 &&
                            kid != 0xFFFFFFFFu;
      if (!keyedNow || kid != keyId()) {
        ++d->c.capsContradicted;
        return frame;
      }
    }
    onCapabilities(p[1], kid);
    return frame;
  }

  // Once a session is live (a sealed vehicle frame has verified under it; until
  // then the vehicle still sends in the clear, navlink spec 11.8) it seals its
  // HEARTBEAT:
  // a cleartext one is forged or stale and could fake the state the UI shows.
  if (id == NAVLINK_MSGID_HEARTBEAT && d->st == State::Secured) {
    ++d->c.heartbeatsDropped;
    return {};
  }
  // Anything unsealed beyond what is exempt is refused whenever the vehicle is
  // keyed or was (strict mode, spec 11.8), so a forged cleartext frame cannot
  // reach the UI. Only a vehicle never seen keyed gets plain traffic.
  if (d->st != State::Unsecured && !exemptMsgid(id)) {
    ++d->c.dropped;
    return {};
  }
  return frame;
}

QByteArray SecureLink::transmit(const QByteArray &clearFrame, uint32_t nowMs) {
  if (clearFrame.size() < kHdr)
    return d->st == State::Unsecured ? clearFrame : QByteArray();
  const auto *b = reinterpret_cast<const uint8_t *>(clearFrame.constData());
  const uint32_t id = msgidOf(clearFrame);
  // Once a session is live (or about to be) our own HEARTBEAT is sealed like
  // every other frame: the vehicle drops a cleartext one and would count it as
  // no link activity. Before that it goes in the clear with the handshake.
  const bool sessionLive = d->st == State::Secured || d->awaitingPromote;
  if (exemptMsgid(id) && !(id == NAVLINK_MSGID_HEARTBEAT && sessionLive))
    return clearFrame;
  if (d->st == State::Unsecured)
    return clearFrame;

  const bool live =
      d->gReady && (d->st == State::Secured || d->awaitingPromote ||
                    d->st == State::Handshaking);
  if (!live) {
    ++d->c.unsent;
    return {};
  }
  navlink_sec_hdr_t h;
  h.seq = b[4];
  h.sysid = b[5];
  h.compid = b[6];
  h.msgid = id;
  h.payload_len = b[2];
  if (clearFrame.size() < kHdr + int(h.payload_len)) {
    ++d->c.unsent;
    return {};
  }
  uint8_t out[NAVLINK_SEC_MAX_FRAME];
  const int n = navlink_gcs_seal(&d->g, nowMs, out, sizeof out,
                                 NAVLINK_SEC_IFLAG_ENCRYPTED, &h, b + kHdr);
  if (n <= 0) {
    ++d->c.unsent; // NOSESSION until a reply is taken, or the counter is spent
    return {};
  }
  ++d->c.sealed;
  return QByteArray(reinterpret_cast<const char *>(out), n);
}

QByteArrayList SecureLink::tick(uint32_t nowMs) {
  QByteArrayList out;
  if (!d->haveKey || !d->vehicleKeyed)
    return out;
  if (d->st == State::KeyMissing || d->st == State::Rollback ||
      d->st == State::KeyDamaged)
    return out;

  // The switch did not take: the vehicle never saw a sealed frame it could use.
  if (d->gReady && !d->wantHello && !d->awaitingPromote &&
      d->st == State::Secured && navlink_gcs_needs_hello(&d->g, nowMs)) {
    d->wantHello = true;
    SET_STATE(State::Handshaking);
  }
  if (d->gReady && d->awaitingPromote && !d->wantHello &&
      navlink_gcs_needs_hello(&d->g, nowMs)) {
    d->awaitingPromote = false;
    d->wantHello = true;
  }

  if (d->wantHello &&
      (!d->haveHello || nowMs - d->lastHelloMs >= kHelloRetryMs)) {
    if (!d->rnd)
      return out;
    if (!d->gReady) {
      if (navlink_gcs_init(&d->g, d->key.data()) != 0)
        return out;
      d->gReady = true;
    }
    uint8_t nonce[16];
    d->rnd(nonce, sizeof nonce);
    // navlink_frame() drops trailing zero bytes from a payload (spec 5.6), so a
    // nonce ending in 0x00 would go out shorter than 16 bytes. Receivers must
    // zero-extend, but do not depend on it: draw again until the last byte is
    // set. Costs under one bit of the 128.
    for (int i = 0; nonce[15] == 0 && i < 16; ++i)
      d->rnd(nonce, sizeof nonce);
    uint8_t hello[NAVLINK_HS_HELLO_LEN];
    if (navlink_gcs_hello(&d->g, nonce, d->pairing ? nullptr : d->uid.data(),
                          hello) == NAVLINK_HS_HELLO_LEN) {
      uint8_t f[NAVLINK_MAX_FRAME];
      const size_t n =
          navlink_frame(f, NAVLINK_MSGID_HS_HELLO, hello, NAVLINK_HS_HELLO_LEN,
                        TxSeq::next(), kGcsSys, kGcsComp);
      if (n) {
        out.append(QByteArray(reinterpret_cast<const char *>(f), int(n)));
        d->haveHello = true;
        d->lastHelloMs = nowMs;
        ++d->c.handshakes;
      }
    }
    secureZero(nonce, sizeof nonce);
  }

  if (d->awaitingPromote && d->gReady &&
      (!d->havePing || nowMs - d->lastPingMs >= kPingRetryMs)) {
    navlink_ping_t ping{};
    ping.seq = d->c.sealed;
    ping.target = 0;
    uint8_t f[NAVLINK_MAX_FRAME];
    const size_t n =
        navlink_ping_encode(f, &ping, TxSeq::next(), kGcsSys, kGcsComp);
    if (n) {
      const QByteArray sealed = transmit(
          QByteArray(reinterpret_cast<const char *>(f), int(n)), nowMs);
      if (!sealed.isEmpty()) {
        out.append(sealed);
        d->havePing = true;
        d->lastPingMs = nowMs;
      }
    }
  }
  return out;
}

SecureLink::State SecureLink::state() const { return d->st; }
bool SecureLink::downgradeSeen() const { return d->downgrade; }
SecureLink::Uid SecureLink::vehicleUid() const { return d->vuid; }
SecureLink::Counters SecureLink::counters() const { return d->c; }

QString SecureLink::describe(State s) {
  switch (s) {
  case State::Unsecured:
    return QStringLiteral("Unsecured link");
  case State::KeyMissing:
    return QStringLiteral("Vehicle is keyed: no key for it on this PC. "
                          "Commands unavailable.");
  case State::KeyMismatch:
    return QStringLiteral("Key mismatch: the vehicle does not accept this key. "
                          "Commands unavailable.");
  case State::KeyDamaged:
    return QStringLiteral("Vehicle is keyed but its key is damaged: re-key it "
                          "over USB. Commands unavailable.");
  case State::WrongVehicle:
    return QStringLiteral(
        "A different vehicle answered. Commands unavailable.");
  case State::Rollback:
    return QStringLiteral("Vehicle reports an older boot than seen before: "
                          "refused. Commands unavailable.");
  case State::Handshaking:
    return QStringLiteral("Securing the link...");
  case State::Secured:
    return QStringLiteral("Secured link");
  }
  return {};
}
