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
// The engine's key loading against a fake keychain: a keyed vehicle announces
// its key id, the key comes from the keychain without the engine waiting, a
// locked keychain leaves the link without a key and says so (and is not asked
// again on every CAPABILITIES), and Retry gets it once the keyring is open.
#include "KeyVault.h"
#include "LinkKeyStore.h"
#include "SecretBackend.h"
#include "TelemetryEngine.h"

#include "navlink_msgs.h"

#include <QRandomGenerator>
#include <QSignalSpy>
#include <QTemporaryDir>
#include <QTimer>
#include <QtTest>
#include <map>

namespace {

// Answers as told; with `deferred` only when flush() is called.
class FakeBackend : public SecretBackend {
public:
  QString name() const override { return QStringLiteral("fake keychain"); }
  Status readStatus = Status::Ok;
  bool deferred = false;
  std::map<QString, Key> items;
  int reads = 0;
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
    const Key k = key;
    run([this, a, k, done] {
      items[a] = k;
      done(Status::Ok);
    });
  }
  void remove(const QString &, WriteDone done) override {
    run([done] { done(Status::Ok); });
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

QByteArray capsFrame(uint32_t keyId) {
  navlink_capabilities_t c{};
  c.protocol_version = 2;
  c.sec_modes = 4; // encrypt only
  c.key_id = keyId;
  uint8_t f[NAVLINK_MAX_FRAME];
  const size_t n = navlink_capabilities_encode(f, &c, 1, 1, 1);
  return QByteArray(reinterpret_cast<const char *>(f), int(n));
}

} // namespace

class TstKeyEngine : public QObject {
  Q_OBJECT

  struct Rig {
    QTemporaryDir dir;
    FakeBackend fake;
    TelemetryEngine engine;
    SecureLink::Key key{};
    SecureLink::Uid uid{};
    uint32_t keyId = 0;
    Rig() {
      QRandomGenerator::system()->generate(key.data(), key.data() + 32);
      key[0] |= 1;
      for (size_t i = 0; i < uid.size(); ++i)
        uid[i] = uint8_t(0x30 + i);
      keyId = SecureLink::keyIdFor(key);
      const QString path = dir.filePath("keys");
      engine.setKeyStoreDir(path);
      // A key paired earlier: meta in the file, the key in the keychain.
      LinkKeyStore store(path);
      LinkKeyStore::Meta m;
      m.uid = uid;
      m.keyId = keyId;
      m.lastBootCtr = 3;
      m.inFile = false;
      store.saveMeta(m);
      fake.items[LinkKeyStore::uidText(uid)] = key;
      engine.setSecretBackend(&fake);
    }
    bool hasKey() { return engine.protocol()->secureLink().hasKey(); }
  };

private slots:
  void theKeyComesFromTheKeychainWithoutTheEngineWaiting() {
    Rig r;
    r.fake.deferred = true; // the keyring is slow to answer
    QSignalSpy status(&r.engine, &TelemetryEngine::keyStoreStatus);
    QElapsedTimer t;
    t.start();
    r.engine.feedBytes(capsFrame(r.keyId)); // keyed vehicle announces its key
    QVERIFY(t.elapsed() < 200);             // returned at once
    QVERIFY(!r.hasKey());                   // "no key / loading" meanwhile
    QCOMPARE(r.fake.reads, 1);
    QVERIFY(status.count() >= 1);
    QCOMPARE(status.last().at(0).toInt(), -1);
    // Telemetry keeps flowing while it waits: another frame is accepted.
    r.engine.feedBytes(capsFrame(r.keyId));
    QCOMPARE(r.fake.reads, 1); // not asked twice
    r.fake.flush();
    QTRY_VERIFY_WITH_TIMEOUT(r.hasKey(), 1000);
    QCOMPARE(r.engine.protocol()->secureLink().keyId(), r.keyId);
    QCOMPARE(status.last().at(0).toInt(),
             static_cast<int>(KeyVault::FetchResult::Ok));
  }

  void aLockedKeyringLeavesNoKeySaysSoAndIsAskedOnceUntilRetry() {
    Rig r;
    r.fake.readStatus = SecretBackend::Status::Locked;
    QSignalSpy status(&r.engine, &TelemetryEngine::keyStoreStatus);
    r.engine.feedBytes(capsFrame(r.keyId));
    QTRY_VERIFY_WITH_TIMEOUT(
        status.count() >= 2 &&
            status.last().at(0).toInt() ==
                static_cast<int>(KeyVault::FetchResult::Locked),
        1000);
    QVERIFY(status.last().at(1).toString().contains("Unlock"));
    QVERIFY(!r.hasKey());
    QCOMPARE(r.fake.reads, 1);
    // The vehicle announces its key every second: not one prompt per frame.
    for (int i = 0; i < 5; ++i)
      r.engine.feedBytes(capsFrame(r.keyId));
    QTest::qWait(50);
    QCOMPARE(r.fake.reads, 1);
    // The user unlocks the keyring and presses Retry.
    r.fake.readStatus = SecretBackend::Status::Ok;
    r.engine.retryKeyLoad();
    QTRY_VERIFY_WITH_TIMEOUT(r.hasKey(), 1000);
    QCOMPARE(r.fake.reads, 2);
  }

  void aKeyIdWeHaveNoRecordForReadsNothing() {
    Rig r;
    r.engine.feedBytes(capsFrame(r.keyId ^ 0x1234u));
    QTest::qWait(50);
    QCOMPARE(r.fake.reads, 0);
    QVERIFY(!r.hasKey());
  }
};

QTEST_MAIN(TstKeyEngine)
#include "tst_key_engine.moc"
