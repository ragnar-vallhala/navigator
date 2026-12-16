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

#include "LinkKeyStore.h"
#include "SecretBackend.h"

#include <QObject>
#include <functional>
#include <memory>
#include <optional>

// Where each vehicle's key really lives, and the moves between the key file
// and the OS keychain. Every call returns at once; the answer comes through the
// callback from the caller's event loop, so a locked keyring never stalls the
// thread that owns the link.
//
// The rules (they are the design, not details):
//  - No keychain on this machine (NoBackend): the key goes to the protected file.
//  - A keychain that did not answer (locked, prompt unanswered, denied, slow):
//    READING says Locked (the key may be in there: unlock and retry); WRITING a
//    new pairing stores the key in the file and says so, and the next start
//    moves it into the keychain. A slow unlock is never taken as consent to
//    leave keys on disk silently.
//  - A key already in the keychain is never copied to a file.
class KeyVault : public QObject {
  Q_OBJECT

public:
  using Key = SecureLink::Key;
  using Uid = SecureLink::Uid;
  using Record = LinkKeyStore::Record;

  enum class StoreResult {
    Backend,            // key in the keychain, meta in the file
    FileNoKeychain,     // no keychain here: key in the protected file
    FileKeychainFailed, // a keychain exists but did not answer: key in the file,
                        // to move to the keychain at the next start; say so
    Failed,             // nothing stored
  };
  enum class FetchResult {
    Ok,
    Missing,     // no record, or the keychain has no entry for it
    Locked,      // the keychain did not answer: unlock it and retry
    Unavailable, // the key is in a keychain this machine does not have
  };
  struct MigrateReport {
    int moved = 0;
    int failed = 0;
    bool stoppedEarly = false; // keychain absent or locked: try next start
  };

  using StoreDone = std::function<void(StoreResult)>;
  using FetchDone = std::function<void(FetchResult, std::optional<Record>)>;
  using MigrateDone = std::function<void(MigrateReport)>;

  explicit KeyVault(LinkKeyStore *store, QObject *parent = nullptr);
  ~KeyVault() override;

  void setStore(LinkKeyStore *store) { m_store = store; }
  // Not owned. Null = file only.
  void setBackend(SecretBackend *backend) { m_backend = backend; }
  SecretBackend *backend() const { return m_backend; }
  LinkKeyStore *store() const { return m_store; }

  // "OS keychain" / "protected file" / empty when there is no record.
  QString whereText(const Uid &uid) const;

  void store(const Record &r, StoreDone done);
  void fetch(const Uid &uid, FetchDone done);
  // Remove the key and its record, wherever they are.
  void forget(const Uid &uid, std::function<void(bool)> done = {});
  // Move every file-held key into the keychain: write, read back, compare, and
  // only then reduce the file to meta. Any failure leaves that file untouched.
  void migrate(MigrateDone done);

  static QString describe(StoreResult r);
  static QString describe(FetchResult r);

private:
  void migrateNext(std::shared_ptr<QList<LinkKeyStore::Meta>> todo,
                   std::shared_ptr<MigrateReport> rep, MigrateDone done);
  static QString account(const Uid &uid) { return LinkKeyStore::uidText(uid); }

  LinkKeyStore *m_store;
  SecretBackend *m_backend = nullptr;
  // Callbacks from a backend may arrive after this object is gone.
  std::shared_ptr<bool> m_alive = std::make_shared<bool>(true);
};
