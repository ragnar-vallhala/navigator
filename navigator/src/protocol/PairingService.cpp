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
#include "PairingService.h"
#include <QPointer>

#include "DroneProtocol.h"

extern "C" {
#include "monocypher.h"
}

#include <QRandomGenerator>

PairingService::PairingService(DroneProtocol *protocol, KeyVault *vault,
                               QObject *parent)
    : QObject(parent), m_protocol(protocol), m_vault(vault) {
  m_timer.setSingleShot(true);
  connect(&m_timer, &QTimer::timeout, this, [this] {
    if (m_step == Step::WaitKey || m_step == Step::WaitClear) {
      finish(Outcome::NoAnswer);
    } else if (m_step == Step::Handshake) {
      m_protocol->secureLink().abortPairing();
      finish(Outcome::HandshakeFailed);
    }
  });
  m_protocol->keyResultSink = [this](const QByteArray &f) { onKeyResult(f); };
  m_protocol->secureLink().onPaired = [this](const SecureLink::Uid &uid,
                                             uint32_t boot) {
    if (m_step != Step::Handshake)
      return;
    m_pairedUid = uid;
    m_pairedBoot = boot;
    // Not inside SecureLink::receive(): finish from the event loop.
    QTimer::singleShot(0, this, [this] { completePairing(); });
  };
}

void PairingService::setStep(Step s) {
  const bool wasQuiet = quiet();
  m_step = s;
  if (wasQuiet != quiet())
    emit quietChanged(quiet());
}

void PairingService::startPairing(bool usbCable) {
  if (busy()) {
    emit finished(Outcome::Busy, 0, QString(), QString());
    return;
  }
  if (!usbCable) {
    emit finished(Outcome::NotUsb, 0, QString(), QString());
    return;
  }
  std::array<uint8_t, 32> rnd{};
  QRandomGenerator::system()->generate(rnd.data(), rnd.data() + rnd.size());
  QByteArray frame = KeyProvisioning::buildKeyGen(rnd);
  crypto_wipe(rnd.data(), rnd.size());
  setStep(Step::WaitKey);
  m_timer.start(m_requestMs);
  emit sendFrame(frame);
  KeyProvisioning::wipe(&frame);
}

void PairingService::startClear(bool usbCable) {
  if (busy()) {
    emit finished(Outcome::Busy, 0, QString(), QString());
    return;
  }
  if (!usbCable) {
    emit finished(Outcome::NotUsb, 0, QString(), QString());
    return;
  }
  setStep(Step::WaitClear);
  m_timer.start(m_requestMs);
  emit sendFrame(KeyProvisioning::buildKeyClear());
}

void PairingService::onKeyResult(const QByteArray &frame) {
  // Only an answer to a request we have outstanding is taken, and only
  // unsealed on the cable the request went out on; anything else is dropped.
  if (m_step != Step::WaitKey && m_step != Step::WaitClear)
    return;
  KeyProvisioning::Result r;
  if (!KeyProvisioning::parseKeyResult(frame, &r))
    return;

  using S = KeyProvisioning::Status;
  Outcome refusal = Outcome::Paired;
  switch (static_cast<S>(r.status)) {
  case S::Ok:
    break;
  case S::WrongChannel:
    refusal = Outcome::WrongChannel;
    break;
  case S::Armed:
    refusal = Outcome::Armed;
    break;
  case S::WindowExpired:
    refusal = Outcome::WindowExpired;
    break;
  case S::SessionLive:
    refusal = Outcome::SessionLive;
    break;
  case S::BadVersion:
    refusal = Outcome::BadVersion;
    break;
  case S::EntropyFault:
    refusal = Outcome::EntropyFault;
    break;
  case S::StorageFault:
    refusal = Outcome::StorageFault;
    break;
  default:
    refusal = Outcome::BadReply;
    break;
  }
  if (refusal != Outcome::Paired) {
    const quint16 w = r.windowLeftS;
    KeyProvisioning::wipe(&r);
    finish(refusal, w);
    return;
  }

  if (m_step == Step::WaitClear) {
    // The vehicle is unkeyed again: forget the key for it here too.
    const SecureLink::Uid uid = m_protocol->secureLink().vehicleUid();
    m_protocol->secureLink().clearKey();
    SecureLink::Uid none{};
    if (uid != none)
      m_vault->forget(uid);
    const quint16 w = r.windowLeftS;
    KeyProvisioning::wipe(&r);
    finish(Outcome::Cleared, w);
    return;
  }

  // A good KEY_GEN reply: a key that is not zero and matches its own id.
  SecureLink::Key none{};
  const bool zero = r.key == none;
  if (zero || r.keyId == 0 || SecureLink::keyIdFor(r.key) != r.keyId) {
    KeyProvisioning::wipe(&r);
    finish(Outcome::BadReply);
    return;
  }
  m_keyId = r.keyId;
  m_window = r.windowLeftS;
  m_pendingKey = r.key;
  KeyProvisioning::wipe(&r);
  setStep(Step::Handshake);
  m_timer.start(m_handshakeMs);
  m_protocol->secureLink().beginPairing(m_pendingKey);
}

void PairingService::completePairing() {
  if (m_step != Step::Handshake)
    return;
  LinkKeyStore::Record rec;
  rec.key = m_pendingKey;
  rec.uid = m_pairedUid;
  rec.lastBootCtr = m_pairedBoot;
  // The keychain may take a long while (an unlock prompt): wait for it without
  // the handshake timer, and without blocking anything.
  m_timer.stop();
  setStep(Step::Storing);
  QPointer<PairingService> self(this);
  const SecureLink::Uid uid = m_pairedUid;
  m_vault->store(rec, [self, uid](KeyVault::StoreResult r) {
    if (!self)
      return;
    if (r == KeyVault::StoreResult::Failed) {
      self->m_protocol->secureLink().clearKey();
      self->finish(Outcome::StoreFailed);
      return;
    }
    self->finish(r == KeyVault::StoreResult::FileKeychainFailed
                     ? Outcome::PairedKeychainFailed
                     : Outcome::Paired,
                 self->m_window, self->m_keyId, &uid);
  });
  crypto_wipe(rec.key.data(), rec.key.size());
}

void PairingService::finish(Outcome o, quint16 windowLeftS, uint32_t keyId,
                            const SecureLink::Uid *uid) {
  m_timer.stop();
  crypto_wipe(m_pendingKey.data(), m_pendingKey.size());
  setStep(Step::Idle);
  const QString id = keyId ? LinkKeyStore::keyIdText(keyId) : QString();
  const QString fp =
      (keyId && uid) ? LinkKeyStore::fingerprint(keyId, *uid) : QString();
  emit finished(o, windowLeftS, id, fp);
}

QString PairingService::describe(Outcome o) {
  switch (o) {
  case Outcome::Paired:
    return QStringLiteral("Paired. The vehicle's key is stored on this PC.");
  case Outcome::PairedKeychainFailed:
    return QStringLiteral("Paired. The OS keychain did not answer (locked or "
                          "refused), so the key was saved in a protected file "
                          "instead. It moves to the keychain the next time "
                          "Navigator starts.");
  case Outcome::WrongChannel:
    return QStringLiteral("The vehicle refused: keys can only be set over its "
                          "USB cable. Connect the USB cable directly.");
  case Outcome::Armed:
    return QStringLiteral("The vehicle is armed. Disarm it first.");
  case Outcome::WindowExpired:
    return QStringLiteral("The key window has closed. Power-cycle the vehicle "
                          "and try again within a minute of power-up.");
  case Outcome::SessionLive:
    return QStringLiteral("A secured session is open on the vehicle. Close the "
                          "link and reconnect, then try again.");
  case Outcome::BadVersion:
    return QStringLiteral("The vehicle does not understand this key request. "
                          "Update the vehicle firmware.");
  case Outcome::EntropyFault:
    return QStringLiteral("The vehicle could not make a safe random key. Try "
                          "again; if it repeats, the vehicle needs service.");
  case Outcome::StorageFault:
    return QStringLiteral("The vehicle could not store the key. Nothing was "
                          "changed.");
  case Outcome::Cleared:
    return QStringLiteral("The vehicle's key was removed. The link is "
                          "unsecured.");
  case Outcome::NoAnswer:
    return QStringLiteral("No answer from the vehicle. Check the USB cable, "
                          "and that this vehicle supports link keys.");
  case Outcome::BadReply:
    return QStringLiteral("The vehicle sent a key that does not check out. "
                          "Nothing was stored.");
  case Outcome::HandshakeFailed:
    return QStringLiteral("The vehicle made a key but did not answer the "
                          "secure handshake. Generate the key again.");
  case Outcome::StoreFailed:
    return QStringLiteral("The key could not be saved on this PC. Generate "
                          "the key again after fixing the folder.");
  case Outcome::NotUsb:
    return QStringLiteral("Pairing needs a direct USB cable to the vehicle, "
                          "not a radio or network link.");
  case Outcome::Busy:
    return QStringLiteral("Another pairing step is in progress.");
  }
  return {};
}
