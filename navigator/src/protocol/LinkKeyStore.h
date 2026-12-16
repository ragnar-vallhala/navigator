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

#include "SecureLink.h"

#include <QString>
#include <QStringList>
#include <optional>

// The link keys this PC holds, one per vehicle, and what the pilot reads to tell
// them apart. Qt Core only; no crypto of its own (the key id and the fingerprint
// come from navlink's BLAKE2b).
//
// STORAGE. One file per vehicle in `dir` (the caller passes a folder under
// AppConfigLocation), mode 0600 in a 0700 folder, replaced atomically so a crash
// never leaves half a key. protection() says plainly what guards it: today the
// file permissions only. The OS keychain backend wraps the key at rest and lands
// as its own change; until then the UI must show protection() and never claim
// more. A key is never written to a log, a signal, or an error string.
class LinkKeyStore {
public:
  using Key = SecureLink::Key;
  using Uid = SecureLink::Uid;

  struct Record {
    Key key{};
    Uid uid{};
    // Highest boot counter seen from this vehicle (rollback watermark).
    uint32_t lastBootCtr = 0;
  };

  // What the store knows about a vehicle without reading its secret. The key
  // id is not secret (it is shown to the pilot); `inFile` says where the key is:
  // in this record (version 1), or in the OS keychain (version 2, meta only).
  struct Meta {
    Uid uid{};
    uint32_t keyId = 0;
    uint32_t lastBootCtr = 0;
    bool inFile = true;
  };

  enum class Protection { FilePermissionsOnly };

  explicit LinkKeyStore(const QString &dir);
  ~LinkKeyStore() = default;

  Protection protection() const { return Protection::FilePermissionsOnly; }
  static QString describe(Protection p);

  // Store (or replace) the key for a vehicle. False on any I/O failure, with
  // the old record untouched.
  bool save(const Record &r);
  // The record WITH its key: only for a key held in the file. A meta-only
  // record (key in the keychain) gives nullopt here: ask the vault.
  std::optional<Record> load(const Uid &uid) const;
  // Either kind of record, without touching a key.
  std::optional<Meta> meta(const Uid &uid) const;
  QList<Meta> metas() const;
  // Write a meta-only record (the key is in the keychain). Replaces a file
  // record that held the key: the key bytes are overwritten, not left behind.
  bool saveMeta(const Meta &m);
  // Every vehicle that has a key here, as UIDs.
  QList<Uid> vehicles() const;
  // Raise the stored boot counter. Never lowers it. False if no such record.
  bool noteBootCounter(const Uid &uid, uint32_t bootCtr);
  // Overwrite then delete. True if it is gone afterwards. This is NOT a secure
  // erase: SSDs and copy-on-write filesystems may keep old blocks, so the UI
  // must not promise one.
  bool remove(const Uid &uid);

  // What the pilot reads. keyIdText: "A1B2-C3D4". fingerprint: four words from a
  // fixed 256-word list, from the first four bytes of BLAKE2b(key_id || uid), so
  // two vehicles that share one key still look different.
  static QString keyIdText(uint32_t keyId);
  static QString fingerprint(uint32_t keyId, const Uid &uid);
  static QString uidText(const Uid &uid); // 24 hex chars

private:
  QString pathFor(const Uid &uid) const;
  QString m_dir;
};
