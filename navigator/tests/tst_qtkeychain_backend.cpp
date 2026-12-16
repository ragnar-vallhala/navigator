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
// The QtKeychain backend: how errors map, what a machine with no keyring does
// (the CI case: the Secret Service is unreachable, so every call must come back
// NoBackend, which makes the vault fall back to the key file), the timeout, and
// a real round trip when a keyring is running (NAVIGATOR_TEST_KEYRING=1, for
// example under `dbus-run-session -- sh -c 'echo -n | gnome-keyring-daemon
// --unlock >/dev/null; NAVIGATOR_TEST_KEYRING=1 tst_qtkeychain_backend'`).
#include "KeyVault.h"
#include "LinkKeyStore.h"
#include "QtKeychainBackend.h"

#include <QDir>
#include <QDirIterator>
#include <QRandomGenerator>
#include <QTemporaryDir>
#include <QtTest>
#ifdef Q_OS_LINUX
#include <unistd.h>
#endif
#include <qtkeychain/keychain.h>

namespace {
using S = SecretBackend::Status;
SecretBackend::Key randomKey() {
  SecretBackend::Key k;
  QRandomGenerator::system()->generate(k.data(), k.data() + k.size());
  return k;
}
} // namespace

class TstQtKeychainBackend : public QObject {
  Q_OBJECT
private slots:
  // These cases talk to a keychain. They must never reach the keyring of the
  // person running them: refuse when the session bus is the user's own (the
  // default /run/user/<uid>/bus, or no bus set at all so Qt would find it).
  // Run under `dbus-run-session` with its own XDG_DATA_HOME/XDG_RUNTIME_DIR,
  // in a container, or let ctest point the bus at nothing (tests/CMakeLists).
  void initTestCase() {
#ifdef Q_OS_LINUX
    const QString mine =
        QStringLiteral("/run/user/%1").arg(unsigned(::geteuid()));
    const QString addr = qEnvironmentVariable("DBUS_SESSION_BUS_ADDRESS");
    const QString xdg = qEnvironmentVariable("XDG_RUNTIME_DIR");
    const bool userBus =
        (addr.isEmpty() && QFile::exists(mine + QStringLiteral("/bus"))) ||
        addr.contains(mine + QStringLiteral("/bus")) ||
        (addr.isEmpty() && xdg == mine);
    if (userBus)
      QFAIL("refusing to run: the session bus is the user's own. Use "
            "dbus-run-session with a private XDG_DATA_HOME/XDG_RUNTIME_DIR, a "
            "container, or DBUS_SESSION_BUS_ADDRESS=unix:path=/nonexistent");
#endif
  }

  void errorsMapTheWayTheVaultNeedsThem() {
    QCOMPARE(QtKeychainBackend::mapError(QKeychain::NoError), S::Ok);
    QCOMPARE(QtKeychainBackend::mapError(QKeychain::EntryNotFound),
             S::NotFound);
    // A keychain that is there but did not give the secret is Locked, so the
    // vault does not mistake it for "no keychain" and write keys to a file.
    QCOMPARE(QtKeychainBackend::mapError(QKeychain::AccessDenied), S::Locked);
    QCOMPARE(QtKeychainBackend::mapError(QKeychain::AccessDeniedByUser),
             S::Locked);
    QCOMPARE(QtKeychainBackend::mapError(QKeychain::NoBackendAvailable),
             S::NoBackend);
    QCOMPARE(QtKeychainBackend::mapError(QKeychain::NotImplemented),
             S::NoBackend);
    QCOMPARE(QtKeychainBackend::mapError(QKeychain::OtherError), S::Error);
    QCOMPARE(QtKeychainBackend::mapError(QKeychain::CouldNotDeleteEntry),
             S::Error);
  }

  void withNoKeyringEveryCallSaysNoBackend() {
#ifndef Q_OS_LINUX
    QSKIP("macOS and Windows always have a keychain; only Linux can lack one");
#endif
    if (qEnvironmentVariableIsSet("NAVIGATOR_TEST_KEYRING"))
      QSKIP("a real keyring is being tested");
    QtKeychainBackend b(nullptr, 5000);
    const QString acct = QStringLiteral("00112233445566778899aabb");
    bool got = false;
    S s = S::Ok;
    b.write(acct, randomKey(), [&](S st) {
      s = st;
      got = true;
    });
    QVERIFY(!got); // never inside the call
    QTRY_VERIFY_WITH_TIMEOUT(got, 8000);
    QCOMPARE(s, S::NoBackend);

    got = false;
    b.read(acct, [&](S st, const SecretBackend::Key &) {
      s = st;
      got = true;
    });
    QTRY_VERIFY_WITH_TIMEOUT(got, 8000);
    QCOMPARE(s, S::NoBackend);

    got = false;
    b.remove(acct, [&](S st) {
      s = st;
      got = true;
    });
    QTRY_VERIFY_WITH_TIMEOUT(got, 8000);
    QCOMPARE(s, S::NoBackend);
  }

  void anAnswerThatNeverComesIsLockedAfterTheTimeout() {
    // A zero timeout beats any real answer: it must report Locked once, and a
    // late real answer must not call back a second time.
    QtKeychainBackend::setReachableForTest(1);
    QtKeychainBackend b(nullptr, 0);
    int calls = 0;
    S s = S::Ok;
    b.read(QStringLiteral("00112233445566778899aabb"),
           [&](S st, const SecretBackend::Key &) {
             s = st;
             ++calls;
           });
    QTRY_COMPARE_WITH_TIMEOUT(calls, 1, 2000);
    QCOMPARE(s, S::Locked);
    QTest::qWait(300);
    QCOMPARE(calls, 1);
    QtKeychainBackend::setReachableForTest(-1);
  }

  void realKeyringRoundTrip() {
    if (!qEnvironmentVariableIsSet("NAVIGATOR_TEST_KEYRING"))
      QSKIP("set NAVIGATOR_TEST_KEYRING=1 with a running, unlocked keyring");
    QtKeychainBackend b(nullptr, 20000);
    const QString acct = QStringLiteral("a1b2c3d4e5f60718293a4b5c");
    const SecretBackend::Key k = randomKey();
    auto wait = [&](bool &flag) {
      QVERIFY(QTest::qWaitFor([&] { return flag; }, 25000));
    };
    bool done = false;
    S s = S::Error;
    b.write(acct, k, [&](S st) {
      s = st;
      done = true;
    });
    wait(done);
    QCOMPARE(s, S::Ok);

    done = false;
    SecretBackend::Key back{};
    b.read(acct, [&](S st, const SecretBackend::Key &got) {
      s = st;
      back = got;
      done = true;
    });
    wait(done);
    QCOMPARE(s, S::Ok);
    QCOMPARE(back, k);

    done = false;
    b.remove(acct, [&](S st) {
      s = st;
      done = true;
    });
    wait(done);
    QCOMPARE(s, S::Ok);

    done = false;
    b.read(acct, [&](S st, const SecretBackend::Key &) {
      s = st;
      done = true;
    });
    wait(done);
    QCOMPARE(s, S::NotFound);
    // Removing what is not there is fine.
    done = false;
    b.remove(acct, [&](S st) {
      s = st;
      done = true;
    });
    wait(done);
    QCOMPARE(s, S::Ok);
  }

  // The point of it all, against a real keyring: a key that sits in a file is
  // moved into the keychain, the file keeps no key bytes, and the key reads back.
  void vaultMovesAFileKeyIntoTheRealKeyring() {
    if (!qEnvironmentVariableIsSet("NAVIGATOR_TEST_KEYRING"))
      QSKIP("set NAVIGATOR_TEST_KEYRING=1 with a running, unlocked keyring");
    QTemporaryDir t;
    LinkKeyStore store(t.filePath("keys"));
    LinkKeyStore::Record rec;
    rec.key = randomKey();
    rec.uid.fill(0x5A);
    rec.lastBootCtr = 9;
    QVERIFY(store.save(rec));
    const QByteArray keyBytes(reinterpret_cast<const char *>(rec.key.data()),
                              int(rec.key.size()));
    QtKeychainBackend backend(nullptr, 20000);
    KeyVault vault(&store);
    vault.setBackend(&backend);
    bool done = false;
    KeyVault::MigrateReport rep;
    vault.migrate([&](KeyVault::MigrateReport r) {
      rep = r;
      done = true;
    });
    QVERIFY(QTest::qWaitFor([&] { return done; }, 25000));
    QCOMPARE(rep.moved, 1);
    QCOMPARE(rep.failed, 0);

    QDirIterator it(t.path(), QDir::Files | QDir::Hidden,
                    QDirIterator::Subdirectories);
    while (it.hasNext()) {
      QFile f(it.next());
      QVERIFY(f.open(QIODevice::ReadOnly));
      QVERIFY2(!f.readAll().contains(keyBytes), qPrintable(f.fileName()));
    }
    done = false;
    KeyVault::FetchResult fr = KeyVault::FetchResult::Missing;
    std::optional<LinkKeyStore::Record> back;
    vault.fetch(rec.uid, [&](KeyVault::FetchResult r,
                             std::optional<LinkKeyStore::Record> got) {
      fr = r;
      back = got;
      done = true;
    });
    QVERIFY(QTest::qWaitFor([&] { return done; }, 25000));
    QCOMPARE(fr, KeyVault::FetchResult::Ok);
    if (!back.has_value())
      QFAIL("no record came back");
    QCOMPARE(back->key, rec.key);
    QCOMPARE(vault.whereText(rec.uid), backend.name());
    done = false;
    vault.forget(rec.uid, [&](bool) { done = true; });
    QVERIFY(QTest::qWaitFor([&] { return done; }, 25000));
  }
};

QTEST_MAIN(TstQtKeychainBackend)
#include "tst_qtkeychain_backend.moc"
