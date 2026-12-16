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
#include "KeyVault.h"

extern "C" {
#include "monocypher.h"
}

#include <cstring>

namespace {
void wipe(SecretBackend::Key &k) { crypto_wipe(k.data(), k.size()); }
void wipe(KeyVault::Record &r) { wipe(r.key); }
} // namespace

KeyVault::KeyVault(LinkKeyStore *store, QObject *parent)
    : QObject(parent), m_store(store) {}

KeyVault::~KeyVault() { *m_alive = false; }

QString KeyVault::whereText(const Uid &uid) const {
  const auto m = m_store->meta(uid);
  if (!m)
    return {};
  if (m->inFile)
    return QStringLiteral("protected file");
  return m_backend ? m_backend->name() : QStringLiteral("OS keychain");
}

void KeyVault::store(const Record &r, StoreDone done) {
  if (!m_backend) {
    const bool ok = m_store->save(r);
    done(ok ? StoreResult::FileNoKeychain : StoreResult::Failed);
    return;
  }
  LinkKeyStore::Meta meta;
  meta.uid = r.uid;
  meta.keyId = SecureLink::keyIdFor(r.key);
  meta.lastBootCtr = r.lastBootCtr;
  meta.inFile = false;
  auto rec = std::make_shared<Record>(r); // the key waits here until answered
  auto alive = m_alive;
  m_backend->write(
      account(r.uid), r.key,
      [this, alive, rec, meta, done](SecretBackend::Status s) {
        if (!*alive) {
          wipe(*rec);
          return;
        }
        StoreResult out = StoreResult::Failed;
        switch (s) {
        case SecretBackend::Status::Ok:
          if (m_store->saveMeta(meta)) {
            out = StoreResult::Backend;
          } else {
            // No record to find it by: take it back out of the keychain. This
            // also deletes an older keychain entry for the same vehicle; that
            // is fine, the vehicle holds the new key now, so the old one can
            // no longer open anything.
            m_backend->remove(account(rec->uid), [](SecretBackend::Status) {});
          }
          break;
        case SecretBackend::Status::NoBackend:
          out = m_store->save(*rec) ? StoreResult::FileNoKeychain
                                    : StoreResult::Failed;
          break;
        case SecretBackend::Status::NotFound:
        case SecretBackend::Status::Locked:
        case SecretBackend::Status::Error:
          out = m_store->save(*rec) ? StoreResult::FileKeychainFailed
                                    : StoreResult::Failed;
          break;
        }
        wipe(*rec);
        done(out);
      });
}

void KeyVault::fetch(const Uid &uid, FetchDone done) {
  const std::optional<LinkKeyStore::Meta> meta = m_store->meta(uid);
  if (!meta) {
    done(FetchResult::Missing, std::nullopt);
    return;
  }
  if (meta->inFile) {
    std::optional<Record> r = m_store->load(uid);
    if (!r) {
      done(FetchResult::Missing, std::nullopt);
      return;
    }
    done(FetchResult::Ok, r);
    wipe(*r);
    return;
  }
  if (!m_backend) {
    done(FetchResult::Unavailable, std::nullopt);
    return;
  }
  auto alive = m_alive;
  const LinkKeyStore::Meta m = *meta;
  m_backend->read(account(uid), [this, alive, m, done](SecretBackend::Status s,
                                                       const Key &key) {
    if (!*alive)
      return;
    switch (s) {
    case SecretBackend::Status::Ok: {
      Record r;
      r.key = key;
      r.uid = m.uid;
      r.lastBootCtr = m.lastBootCtr;
      if (SecureLink::keyIdFor(r.key) != m.keyId) {
        wipe(r); // not the key this record was made for
        done(FetchResult::Missing, std::nullopt);
        return;
      }
      done(FetchResult::Ok, r);
      wipe(r);
      return;
    }
    case SecretBackend::Status::NotFound:
      done(FetchResult::Missing, std::nullopt);
      return;
    case SecretBackend::Status::Locked:
      done(FetchResult::Locked, std::nullopt);
      return;
    case SecretBackend::Status::NoBackend:
    case SecretBackend::Status::Error:
      done(FetchResult::Unavailable, std::nullopt);
      return;
    }
  });
}

void KeyVault::forget(const Uid &uid, std::function<void(bool)> done) {
  auto finish = [this, uid, done]() {
    const bool ok = m_store->remove(uid);
    if (done)
      done(ok);
  };
  if (!m_backend) {
    finish();
    return;
  }
  auto alive = m_alive;
  m_backend->remove(account(uid), [alive, finish](SecretBackend::Status) {
    if (*alive)
      finish(); // the record goes even if the keychain could not be reached
  });
}

void KeyVault::migrate(MigrateDone done) {
  auto todo = std::make_shared<QList<LinkKeyStore::Meta>>();
  auto rep = std::make_shared<MigrateReport>();
  if (m_backend) {
    for (const LinkKeyStore::Meta &m : m_store->metas())
      if (m.inFile)
        todo->append(m);
  }
  migrateNext(todo, rep, std::move(done));
}

void KeyVault::migrateNext(std::shared_ptr<QList<LinkKeyStore::Meta>> todo,
                           std::shared_ptr<MigrateReport> rep,
                           MigrateDone done) {
  if (todo->isEmpty()) {
    done(*rep);
    return;
  }
  const LinkKeyStore::Meta m = todo->takeFirst();
  std::optional<Record> loaded = m_store->load(m.uid);
  if (!loaded.has_value()) {
    ++rep->failed;
    migrateNext(todo, rep, std::move(done));
    return;
  }
  auto rec = std::make_shared<Record>(*loaded);
  wipe(*loaded);
  auto alive = m_alive;
  auto next = [this, alive, todo, rep, done, rec]() {
    wipe(*rec);
    if (*alive)
      migrateNext(todo, rep, done);
  };
  auto stop = [alive, rep, done, rec]() {
    wipe(*rec);
    rep->stoppedEarly = true;
    if (*alive)
      done(*rep);
  };
  Key key = rec->key;
  m_backend->write(
      account(m.uid), key,
      [this, alive, m, rec, rep, next, stop](SecretBackend::Status s) {
        if (!*alive)
          return;
        if (s == SecretBackend::Status::NoBackend ||
            s == SecretBackend::Status::Locked) {
          stop();
          return;
        }
        if (s != SecretBackend::Status::Ok) {
          ++rep->failed;
          next();
          return;
        }
        // Read it back: the file is reduced only when the keychain really holds it.
        m_backend->read(account(m.uid), [this, alive, m, rec, rep, next,
                                         stop](SecretBackend::Status rs,
                                               const Key &back) {
          if (!*alive)
            return;
          if (rs == SecretBackend::Status::Locked ||
              rs == SecretBackend::Status::NoBackend) {
            stop();
            return;
          }
          const bool same = rs == SecretBackend::Status::Ok &&
                            crypto_verify32(back.data(), rec->key.data()) == 0;
          if (!same) {
            ++rep->failed;
            m_backend->remove(account(m.uid), [](SecretBackend::Status) {});
            next();
            return;
          }
          LinkKeyStore::Meta nm = m;
          nm.inFile = false;
          if (m_store->saveMeta(nm)) {
            ++rep->moved;
          } else {
            ++rep->failed; // file untouched; the keychain copy is harmless
          }
          next();
        });
      });
  wipe(key); // a backend copies the key before write() returns
}

QString KeyVault::describe(StoreResult r) {
  switch (r) {
  case StoreResult::Backend:
    return QStringLiteral("Key stored in the OS keychain.");
  case StoreResult::FileNoKeychain:
    return QStringLiteral("Key stored in a protected file (no OS keychain is "
                          "available).");
  case StoreResult::FileKeychainFailed:
    return QStringLiteral("The OS keychain did not answer (locked or "
                          "refused), so the key was saved in a protected file "
                          "instead. It moves to the keychain the next time "
                          "Navigator starts.");
  case StoreResult::Failed:
    return QStringLiteral("The key could not be stored.");
  }
  return {};
}

QString KeyVault::describe(FetchResult r) {
  switch (r) {
  case FetchResult::Ok:
    return {};
  case FetchResult::Missing:
    return QStringLiteral("No key for this vehicle on this PC.");
  case FetchResult::Locked:
    return QStringLiteral("The OS keychain did not give the key. Unlock your "
                          "keyring, then retry.");
  case FetchResult::Unavailable:
    return QStringLiteral("The key is in an OS keychain this PC cannot reach "
                          "now.");
  }
  return {};
}
