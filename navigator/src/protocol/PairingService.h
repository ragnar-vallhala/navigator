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

#include "KeyProvisioning.h"
#include "KeyVault.h"
#include "LinkKeyStore.h"

#include <QObject>
#include <QString>
#include <QTimer>

class DroneProtocol;

// The USB pairing flow (navlink spec 11.7): the vehicle makes the key.
//
//   start():   KEY_GEN with 32 bytes from the OS random source, on the USB
//              cable only.
//   KEY_RESULT OK: the key is checked (non-zero, key_id equals navlink's id of
//              it), handed to SecureLink, which handshakes over the same cable
//              WITHOUT an expected UID; the first authentic reply pins the
//              vehicle's UID; only then is the key stored, with that UID.
//   Every refusal is its own Outcome. The key is wiped from every buffer the
//   moment SecureLink holds it, and the KEY_RESULT frame never leaves this
//   class: DroneProtocol gives it to onKeyResult(), nobody else sees it.
//
// Not thread-safe; lives on the engine's worker thread with DroneProtocol.
class PairingService : public QObject {
  Q_OBJECT
public:
  enum class Outcome {
    Paired,       // key stored, UID pinned
    WrongChannel, // the vehicle says this is not its USB channel
    Armed,
    WindowExpired, // power-cycle the vehicle and try again within the window
    SessionLive,   // a secured session is up on the vehicle
    BadVersion,
    EntropyFault,
    StorageFault,
    Cleared,         // KEY_CLEAR done, the vehicle is unsecured again
    NoAnswer,        // nothing came back in time (no key support, or no cable)
    BadReply,        // a key that does not match its id, or an all-zero key
    HandshakeFailed, // the vehicle gave a key but never answered the handshake
    StoreFailed,     // could not write the key file
    NotUsb,          // not on a serial cable: refused before sending anything
    Busy,
    // Paired and secured, but the OS keychain did not answer, so the key was
    // saved in the protected file; it moves to the keychain at the next start.
    PairedKeychainFailed,
  };
  Q_ENUM(Outcome)

  PairingService(DroneProtocol *protocol, KeyVault *vault,
                 QObject *parent = nullptr);

  // `usbCable`: the engine's serial port is open and UDP is not. The caller
  // (the user) has said the cable goes straight to the vehicle.
  void startPairing(bool usbCable);
  void startClear(bool usbCable);
  // Where keys are kept (the engine owns it).
  void setVault(KeyVault *vault) { m_vault = vault; }
  bool busy() const { return m_step != Step::Idle; }

  // While true the engine must not tee raw bytes anywhere (the recorder).
  bool quiet() const {
    return m_step == Step::WaitKey || m_step == Step::WaitClear;
  }

  static QString describe(Outcome o);

  // Timeouts, settable for tests.
  void setTimeouts(int requestMs, int handshakeMs) {
    m_requestMs = requestMs;
    m_handshakeMs = handshakeMs;
  }

signals:
  // The frame to write raw (KEY_GEN / KEY_CLEAR).
  void sendFrame(const QByteArray &frame);
  void quietChanged(bool quiet);
  void finished(PairingService::Outcome outcome, quint16 windowLeftS,
                const QString &keyId, const QString &fingerprint);

private:
  enum class Step { Idle, WaitKey, WaitClear, Handshake, Storing };
  void onKeyResult(const QByteArray &frame);
  void finish(Outcome o, quint16 windowLeftS = 0, uint32_t keyId = 0,
              const SecureLink::Uid *uid = nullptr);
  void setStep(Step s);
  void completePairing();

  DroneProtocol *m_protocol;
  KeyVault *m_vault;
  QTimer m_timer;
  Step m_step = Step::Idle;
  int m_requestMs = 2500;
  int m_handshakeMs = 8000;
  uint32_t m_keyId = 0;
  SecureLink::Key m_pendingKey{};
  SecureLink::Uid m_pairedUid{};
  uint32_t m_pairedBoot = 0;
  quint16 m_window = 0;
};
