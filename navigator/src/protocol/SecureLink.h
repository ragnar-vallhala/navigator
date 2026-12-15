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
#pragma once

#include <QByteArray>
#include <QByteArrayList>
#include <QString>
#include <array>
#include <cstdint>
#include <functional>
#include <memory>

// The GCS end of the NavLink secured link (navlink spec section 11). It sits
// between the transport and NavlinkRouter: frames the vehicle sealed are opened
// here and handed on as ordinary cleartext frames, and frames the GCS built are
// sealed here on their way out. It is the ONLY translation unit that includes
// navlink_sec/navlink_sess; no crypto is written here, every primitive is
// navlink's (navlink_gcs_* over Monocypher).
//
// No clock and no randomness of its own: the caller passes `nowMs` (any 32-bit
// millisecond counter, only differences matter) and a random source, so the
// whole class runs under test with fixed inputs. Not thread-safe: one thread
// feeds it (the one that owns the link).
//
// Failing closed applies to the link only: a bad frame is dropped and counted;
// nothing here touches arm state or failsafes.
class SecureLink {
public:
  using Key = std::array<uint8_t, 32>;
  using Uid = std::array<uint8_t, 12>;

  // What the pilot sees. Anything but Unsecured and Secured means commands are
  // NOT being sent (transmit() returns an empty frame for them).
  enum class State {
    Unsecured,    // vehicle not keyed: frames pass through unchanged
    KeyMissing,   // vehicle keyed, no key for it on this PC
    KeyMismatch,  // vehicle keyed under a different key id, or its reply
                  // does not authenticate under ours
    WrongVehicle, // authentic reply, but not the vehicle this key is paired to
    Rollback,     // authentic reply with a boot counter below the last seen:
                  // a replayed or restored vehicle; refused
    KeyDamaged, // keyed, but its key record is damaged (answers no HELLO): re-key
                // over USB
    Handshaking, // HELLO sent, no secured frame verified yet
    Secured,     // frames verify both ways
  };

  // The vehicle's side of CAPABILITIES: sec_modes bitmask (spec 17) and key id.
  static constexpr uint8_t kModeNone = 1, kModeSign = 2, kModeEncrypt = 4;

  SecureLink();
  ~SecureLink();
  SecureLink(const SecureLink &) = delete;
  SecureLink &operator=(const SecureLink &) = delete;

  // The key paired to the vehicle and that vehicle's UID. The UID MUST come from
  // the USB pairing step, never from a frame that arrived over a radio (a
  // spoofed vehicle could otherwise pin itself). `lastBootCtr` is the highest
  // boot counter ever seen from this vehicle (0 if none); a REPLY below it is
  // refused (state Rollback).
  void setKey(const Key &key, const Uid &uid, uint32_t lastBootCtr);
  void clearKey();
  // Pairing: a key the vehicle has just generated over USB, UID not known yet.
  // The handshake runs without an expected UID (the USB cable is the trust:
  // only the vehicle on the cable can have answered), the first authentic reply
  // pins its UID and onPaired fires. Only call this from the USB pairing flow.
  void beginPairing(const Key &key);
  // Give up a pairing that did not complete: forget the key.
  void abortPairing();
  bool pairing() const;
  // The key id of any key (navlink_sec_key_id).
  static uint32_t keyIdFor(const Key &key);
  std::function<void(const Uid &uid, uint32_t bootCtr)> onPaired;
  // The vehicle is keyed under a key id we do not hold (or not the held one):
  // the owner may look one up and call setKey() from inside this hook.
  std::function<void(uint32_t keyId)> onKeyWanted;
  bool hasKey() const;
  // The non-secret id of the key held (navlink_sec_key_id), or 0 with no key.
  uint32_t keyId() const;

  // 16 fresh random bytes for each HELLO. Required before the first handshake.
  using RandomFn = std::function<void(uint8_t *out, size_t n)>;
  void setRandom(RandomFn fn);

  // Called with every boot counter an authentic reply carries, so the owner can
  // persist the watermark (per vehicle, across restarts).
  std::function<void(uint32_t bootCtr)> onBootCounter;
  // Called on every state change.
  std::function<void(State)> onStateChanged;

  // The vehicle's CAPABILITIES. Decides Unsecured / KeyMissing / KeyMismatch /
  // start of the handshake. A vehicle that was keyed and now reports unkeyed
  // does NOT fall back: see downgradeSeen().
  void onCapabilities(uint8_t secModes, uint32_t keyId);

  // RX: one whole wire frame (secured or not). Returns the cleartext frame for
  // the router, or an empty array when the frame was consumed (a handshake
  // reply) or dropped (bad tag, replay, secured frame with no session...).
  QByteArray receive(const QByteArray &frame, uint32_t nowMs);

  // TX: one cleartext frame the GCS built. Returns what to write: the sealed
  // frame, the frame unchanged (unsecured vehicle, or an exempt message), or an
  // empty array when it must NOT be sent (no session yet, key problem).
  QByteArray transmit(const QByteArray &clearFrame, uint32_t nowMs);

  // Call about once a second. Returns the frames to write now, each ready for
  // the wire: a HS_HELLO (retried every 2 s until a reply is taken, and again
  // if a new session did not take) and, once a reply is taken, a sealed PING
  // that promotes the new session on the vehicle (HEARTBEAT is exempt from
  // sealing, so nothing else would).
  QByteArrayList tick(uint32_t nowMs);

  State state() const;
  // The pilot-facing text for the state ("Secured", "Key mismatch: ...").
  static QString describe(State s);
  // True once this vehicle has been seen keyed and later reported unkeyed. The
  // GCS never goes back to Unsecured for it; the UI shows a warning.
  bool downgradeSeen() const;
  // The vehicle's UID from its last authentic reply (all zero before).
  Uid vehicleUid() const;

  struct Counters {
    uint32_t dropped = 0;    // secured frames that failed to open
    uint32_t replays = 0;    // of those: counter already seen
    uint32_t badTag = 0;     // of those: authentication failed
    uint32_t unsent = 0;     // frames transmit() refused to send
    uint32_t handshakes = 0; // HELLOs sent
    uint32_t sealed = 0;
    uint32_t opened = 0;
    uint32_t heartbeatsDropped = 0; // cleartext HEARTBEAT on a live session
    uint32_t capsContradicted =
        0; // unsealed CAPABILITIES ignored: live session
  };
  Counters counters() const;

private:
  struct Impl;
  std::unique_ptr<Impl> d;
};
