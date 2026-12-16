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
// KeyVault and the engine's key loading against a fake keychain: where keys
// land for each answer a keychain can give, the move from file to keychain,
// that nothing waits on the keychain, and that key bytes never reach a file
// that should not hold them nor a log line.
#include "KeyVault.h"
#include "LinkKeyStore.h"
#include "SecretBackend.h"

#include "navlink_msgs.h"

#include <QDir>
#include <QDirIterator>
#include <QFile>
#include <QRandomGenerator>
#include <QSignalSpy>
#include <QTemporaryDir>
#include <QTimer>
#include <QtTest>
#include <map>

namespace {

SecretBackend::Key randomKey() {
  SecretBackend::Key k;
  QRandomGenerator::system()->generate(k.data(), k.data() + k.size());
  k[0] |= 1;
  return k;
}

QByteArray raw(const SecretBackend::Key &k) {
  return QByteArray(reinterpret_cast<const char *>(k.data()), int(k.size()));
}

// The key as it could appear: raw, hex, base64 (for files and log text).
bool appearsIn(const SecretBackend::Key &k, const QByteArray &hay) {
  const QByteArray r = raw(k);
  return hay.contains(r) || hay.toLower().contains(r.toHex()) ||
         hay.contains(r.toBase64());
}

bool anyFileHolds(const QString &dir, const SecretBackend::Key &k) {
  QDirIterator it(dir, QDir::Files, QDirIterator::Subdirectories);
  while (it.hasNext()) {
    QFile f(it.next());
    if (f.open(QIODevice::ReadOnly) && appearsIn(k, f.readAll()))
      return true;
  }
  return false;
}

// A keychain that answers as told, from the event loop and never inside the
// call, or only when flush() is called (a locked keyring waiting for a prompt).
class FakeBackend : public SecretBackend {
public:
  QString name() const override { return QStringLiteral("fake keychain"); }
  Status writeStatus = Status::Ok;
  Status readStatus = Status::Ok;
  bool deferred = false;
  std::map<QString, Key> items;
  int writes = 0, reads = 0, removes = 0;

  void read(const QString &a, ReadDone done) override {
    ++reads;
    run([this, a, done] {
      Key k{};
      Status s = readStatus;
      if (s == Status::Ok) {
        auto it = items.find(a);
        if (it == items.end())
          s = Status::NotFound;
        else
          k = it->second;
      }
      done(s, k);
    });
  }
  void write(const QString &a, const Key &key, WriteDone done) override {
    ++writes;
    const Key k = key; // a backend copies before returning
    run([this, a, k, done] {
      if (writeStatus == Status::Ok)
        items[a] = k;
      done(writeStatus);
    });
  }
  void remove(const QString &a, WriteDone done) override {
    ++removes;
    run([this, a, done] {
      items.erase(a);
      done(Status::Ok);
    });
  }
  void flush() {
    auto q = pending;
    pending.clear();
    for (auto &f : q)
      f();
  }

private:
  std::vector<std::function<void()>> pending;
  void run(std::function<void()> f) {
    if (deferred)
      pending.push_back(std::move(f));
    else
      QTimer::singleShot(0, std::move(f));
  }
};

LinkKeyStore::Uid uidOf(uint8_t seed) {
  LinkKeyStore::Uid u;
  for (size_t i = 0; i < u.size(); ++i)
    u[i] = uint8_t(seed + i);
  return u;
}

KeyVault::Record recordOf(const SecretBackend::Key &k, uint8_t uidSeed,
                          uint32_t boot = 7) {
  KeyVault::Record r;
  r.key = k;
  r.uid = uidOf(uidSeed);
  r.lastBootCtr = boot;
  return r;
}

// Store through the vault and wait for the answer.
KeyVault::StoreResult storeNow(KeyVault &v, const KeyVault::Record &r) {
  bool got = false;
  KeyVault::StoreResult res = KeyVault::StoreResult::Failed;
  v.store(r, [&](KeyVault::StoreResult s) {
    res = s;
    got = true;
  });
  if (!QTest::qWaitFor([&] { return got; }, 2000))
    qWarning("store never answered");
  return res;
}

struct Fetched {
  KeyVault::FetchResult r = KeyVault::FetchResult::Missing;
  std::optional<KeyVault::Record> rec;
};
Fetched fetchNow(KeyVault &v, const LinkKeyStore::Uid &u) {
  bool got = false;
  Fetched f;
  v.fetch(u, [&](KeyVault::FetchResult r, std::optional<KeyVault::Record> rec) {
    f.r = r;
    f.rec = rec;
    got = true;
  });
  if (!QTest::qWaitFor([&] { return got; }, 2000))
    qWarning("fetch never answered");
  return f;
}

QStringList g_log;
void capture(QtMsgType, const QMessageLogContext &, const QString &m) {
  g_log << m;
}

} // namespace

class TstKeyVault : public QObject {
  Q_OBJECT

  struct Rig {
    QTemporaryDir dir;
    LinkKeyStore store;
    KeyVault vault;
    FakeBackend fake;
    explicit Rig(bool backend = true)
        : store(dir.filePath("keys")), vault(&store) {
      if (backend)
        vault.setBackend(&fake);
    }
  };

private slots:
  void aKeyInTheKeychainLeavesOnlyMetaInTheFile() {
    Rig r;
    const auto k = randomKey();
    QCOMPARE(storeNow(r.vault, recordOf(k, 1)), KeyVault::StoreResult::Backend);
    QCOMPARE(r.fake.items.size(), size_t(1));
    QVERIFY(!anyFileHolds(r.dir.path(), k));
    const auto m = r.store.meta(uidOf(1));
    if (!m.has_value())
      QFAIL("no meta record");
    QVERIFY(!m->inFile);
    QCOMPARE(m->keyId, SecureLink::keyIdFor(k));
    QCOMPARE(m->lastBootCtr, 7u);
    QVERIFY(!r.store.load(uidOf(1)).has_value()); // no key in the file
    QCOMPARE(r.vault.whereText(uidOf(1)), QString("fake keychain"));
    const Fetched f = fetchNow(r.vault, uidOf(1));
    QCOMPARE(f.r, KeyVault::FetchResult::Ok);
    if (!f.rec.has_value())
      QFAIL("no record");
    QCOMPARE(f.rec->key, k);
    QCOMPARE(f.rec->lastBootCtr, 7u);
  }

  void withNoKeychainConfiguredTheKeyIsInTheProtectedFile() {
    Rig r(false);
    const auto k = randomKey();
    QCOMPARE(storeNow(r.vault, recordOf(k, 2)),
             KeyVault::StoreResult::FileNoKeychain);
    QVERIFY(r.store.load(uidOf(2)).has_value());
    QCOMPARE(r.vault.whereText(uidOf(2)), QString("protected file"));
    QCOMPARE(fetchNow(r.vault, uidOf(2)).r, KeyVault::FetchResult::Ok);
  }

  void noBackendFallsBackToTheFileQuietly() {
    Rig r;
    r.fake.writeStatus = SecretBackend::Status::NoBackend;
    QCOMPARE(storeNow(r.vault, recordOf(randomKey(), 3)),
             KeyVault::StoreResult::FileNoKeychain);
    QVERIFY(r.store.load(uidOf(3)).has_value());
  }

  void aKeychainThatDidNotAnswerFallsBackToTheFileAndSaysSo() {
    for (auto s :
         {SecretBackend::Status::Locked, SecretBackend::Status::Error}) {
      Rig r;
      r.fake.writeStatus = s;
      QCOMPARE(storeNow(r.vault, recordOf(randomKey(), 4)),
               KeyVault::StoreResult::FileKeychainFailed);
      QVERIFY(r.store.load(uidOf(4)).has_value());
      QVERIFY(KeyVault::describe(KeyVault::StoreResult::FileKeychainFailed)
                  .contains("next time"));
    }
  }

  void aLockedReadIsLockedNotMissingAndRetryWorks() {
    Rig r;
    const auto k = randomKey();
    QCOMPARE(storeNow(r.vault, recordOf(k, 5)), KeyVault::StoreResult::Backend);
    r.fake.readStatus = SecretBackend::Status::Locked;
    const Fetched locked = fetchNow(r.vault, uidOf(5));
    QCOMPARE(locked.r, KeyVault::FetchResult::Locked);
    QVERIFY(!locked.rec.has_value());
    QVERIFY(KeyVault::describe(locked.r).contains("Unlock"));
    // Nothing was copied to a file because of it.
    QVERIFY(!anyFileHolds(r.dir.path(), k));
    r.fake.readStatus = SecretBackend::Status::Ok;
    QCOMPARE(fetchNow(r.vault, uidOf(5)).r, KeyVault::FetchResult::Ok);
  }

  void otherReadAnswers() {
    Rig r;
    QCOMPARE(storeNow(r.vault, recordOf(randomKey(), 6)),
             KeyVault::StoreResult::Backend);
    r.fake.items.clear();
    QCOMPARE(fetchNow(r.vault, uidOf(6)).r, KeyVault::FetchResult::Missing);
    r.fake.readStatus = SecretBackend::Status::NoBackend;
    QCOMPARE(fetchNow(r.vault, uidOf(6)).r, KeyVault::FetchResult::Unavailable);
    // The record is in a keychain but this PC has none configured.
    r.vault.setBackend(nullptr);
    QCOMPARE(fetchNow(r.vault, uidOf(6)).r, KeyVault::FetchResult::Unavailable);
    QCOMPARE(fetchNow(r.vault, uidOf(99)).r, KeyVault::FetchResult::Missing);
  }

  void aKeyThatIsNotTheRecordsKeyIsMissing() {
    Rig r;
    QCOMPARE(storeNow(r.vault, recordOf(randomKey(), 7)),
             KeyVault::StoreResult::Backend);
    r.fake.items.begin()->second = randomKey(); // someone else's key
    QCOMPARE(fetchNow(r.vault, uidOf(7)).r, KeyVault::FetchResult::Missing);
  }

  void migrationMovesFileKeysAndLeavesNoKeyInTheFile() {
    Rig r(false);
    const auto k1 = randomKey(), k2 = randomKey();
    QCOMPARE(storeNow(r.vault, recordOf(k1, 10)),
             KeyVault::StoreResult::FileNoKeychain);
    QCOMPARE(storeNow(r.vault, recordOf(k2, 20, 9)),
             KeyVault::StoreResult::FileNoKeychain);
    QVERIFY(anyFileHolds(r.dir.path(), k1));
    r.vault.setBackend(&r.fake);
    bool done = false;
    KeyVault::MigrateReport rep;
    r.vault.migrate([&](KeyVault::MigrateReport m) {
      rep = m;
      done = true;
    });
    QTRY_VERIFY_WITH_TIMEOUT(done, 3000);
    QCOMPARE(rep.moved, 2);
    QCOMPARE(rep.failed, 0);
    QVERIFY(!anyFileHolds(r.dir.path(), k1));
    QVERIFY(!anyFileHolds(r.dir.path(), k2));
    QCOMPARE(r.fake.items.size(), size_t(2));
    const Fetched f = fetchNow(r.vault, uidOf(20));
    QCOMPARE(f.r, KeyVault::FetchResult::Ok);
    if (!f.rec.has_value())
      QFAIL("no record");
    QCOMPARE(f.rec->key, k2);
    QCOMPARE(f.rec->lastBootCtr, 9u);
    // Idempotent: a second run has nothing to do.
    done = false;
    r.vault.migrate([&](KeyVault::MigrateReport m) {
      rep = m;
      done = true;
    });
    QTRY_VERIFY_WITH_TIMEOUT(done, 2000);
    QCOMPARE(rep.moved, 0);
  }

  void aFailedMigrationLeavesTheFileAlone() {
    struct Case {
      SecretBackend::Status write;
      bool corruptReadBack;
      bool stopped;
      int failed;
    };
    const Case cases[] = {
        {SecretBackend::Status::Error, false, false, 1},
        {SecretBackend::Status::Locked, false, true, 0},
        {SecretBackend::Status::NoBackend, false, true, 0},
        {SecretBackend::Status::Ok, true, false, 1},
    };
    for (const Case &c : cases) {
      Rig r(false);
      const auto k = randomKey();
      QCOMPARE(storeNow(r.vault, recordOf(k, 30)),
               KeyVault::StoreResult::FileNoKeychain);
      r.vault.setBackend(&r.fake);
      r.fake.writeStatus = c.write;
      bool done = false;
      KeyVault::MigrateReport rep;
      QTimer corrupt; // flips what the keychain stores, after the write
      if (c.corruptReadBack) {
        QObject::connect(&corrupt, &QTimer::timeout, [&] {
          for (auto &it : r.fake.items)
            it.second[0] ^= 0xFF;
        });
        corrupt.start(0);
      }
      r.vault.migrate([&](KeyVault::MigrateReport m) {
        rep = m;
        done = true;
      });
      QTRY_VERIFY_WITH_TIMEOUT(done, 3000);
      QCOMPARE(rep.moved, 0);
      QCOMPARE(rep.failed, c.failed);
      QCOMPARE(rep.stoppedEarly, c.stopped);
      // The key is still in the file, readable as before.
      const auto still = r.store.load(uidOf(30));
      if (!still.has_value())
        QFAIL("migration lost the file record");
      QCOMPARE(still->key, k);
    }
  }

  void forgetRemovesTheKeyAndTheRecord() {
    Rig r;
    const auto k = randomKey();
    QCOMPARE(storeNow(r.vault, recordOf(k, 40)),
             KeyVault::StoreResult::Backend);
    bool done = false;
    r.vault.forget(uidOf(40), [&](bool ok) {
      QVERIFY(ok);
      done = true;
    });
    QTRY_VERIFY_WITH_TIMEOUT(done, 2000);
    QVERIFY(r.fake.items.empty());
    QVERIFY(!r.store.meta(uidOf(40)).has_value());
  }

  void nothingWaitsOnTheKeychain() {
    Rig r;
    r.fake.deferred = true; // a locked keyring: no answer until flush()
    const auto k = randomKey();
    bool stored = false;
    r.vault.store(recordOf(k, 50), [&](KeyVault::StoreResult s) {
      QCOMPARE(s, KeyVault::StoreResult::Backend);
      stored = true;
    });
    // store() returned; the answer has not come; the event loop still runs.
    QVERIFY(!stored);
    int ticks = 0;
    QTimer t;
    QObject::connect(&t, &QTimer::timeout, [&] { ++ticks; });
    t.start(5);
    // Wait for the ticks instead of a fixed time: a slow runner may need longer.
    QVERIFY(QTest::qWaitFor([&] { return ticks >= 3; }, 5000));
    QVERIFY(!stored);
    r.fake.flush();
    QTRY_VERIFY_WITH_TIMEOUT(stored, 1000);

    bool fetched = false;
    r.vault.fetch(uidOf(50), [&](KeyVault::FetchResult f,
                                 std::optional<KeyVault::Record>) {
      QCOMPARE(f, KeyVault::FetchResult::Ok);
      fetched = true;
    });
    QVERIFY(!fetched);
    r.fake.flush();
    QTRY_VERIFY_WITH_TIMEOUT(fetched, 1000);
  }

  void ananswerAfterTheVaultIsGoneIsHarmless() {
    QTemporaryDir dir;
    LinkKeyStore store(dir.filePath("keys"));
    FakeBackend fake;
    fake.deferred = true;
    bool called = false;
    {
      KeyVault vault(&store);
      vault.setBackend(&fake);
      vault.store(recordOf(randomKey(), 60),
                  [&](KeyVault::StoreResult) { called = true; });
    }
    fake.flush(); // the callback finds the vault gone
    QVERIFY(!called);
  }

  void noKeyBytesInLogsOrSettings() {
    QTemporaryDir cfg;
    QSettings::setPath(QSettings::NativeFormat, QSettings::UserScope,
                       cfg.path());
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, cfg.path());
    g_log.clear();
    QtMessageHandler old = qInstallMessageHandler(capture);
    {
      Rig r;
      const auto k = randomKey();
      QSettings s("navtest", "keys");
      s.setValue("last", "x");
      s.sync();
      storeNow(r.vault, recordOf(k, 70));
      r.fake.readStatus = SecretBackend::Status::Locked;
      fetchNow(r.vault, uidOf(70));
      r.fake.readStatus = SecretBackend::Status::Ok;
      fetchNow(r.vault, uidOf(70));
      r.fake.writeStatus = SecretBackend::Status::Locked;
      storeNow(r.vault, recordOf(k, 71)); // lands in the file, by design
      bool done = false;
      r.vault.forget(uidOf(70), [&](bool) { done = true; });
      QTRY_VERIFY_WITH_TIMEOUT(done, 2000);
      qInstallMessageHandler(old);
      QVERIFY(!appearsIn(k, g_log.join('\n').toUtf8()));
      QVERIFY(!anyFileHolds(cfg.path(), k)); // QSettings and anything else
      // What a human reads for each outcome never carries a key either.
      for (auto sr : {KeyVault::StoreResult::Backend,
                      KeyVault::StoreResult::FileNoKeychain,
                      KeyVault::StoreResult::FileKeychainFailed,
                      KeyVault::StoreResult::Failed})
        QVERIFY(!appearsIn(k, KeyVault::describe(sr).toUtf8()));
    }
    qInstallMessageHandler(old);
  }
};

QTEST_MAIN(TstKeyVault)
#include "tst_key_vault.moc"
