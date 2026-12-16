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
// LinkKeyStore: the per-vehicle key files and the id / fingerprint the pilot
// reads. Keys here are drawn from the system RNG on every run.
#include "LinkKeyStore.h"

#include <QDir>
#include <QDirIterator>
#include <QFile>
#include <QRandomGenerator>
#include <QTemporaryDir>
#include <QtTest>
#ifdef Q_OS_UNIX
#include <unistd.h>
#endif

namespace {
LinkKeyStore::Key randomKey() {
  LinkKeyStore::Key k;
  QRandomGenerator::system()->fillRange(reinterpret_cast<quint32 *>(k.data()),
                                        k.size() / sizeof(quint32));
  return k;
}
LinkKeyStore::Uid uidOf(uint8_t v) {
  LinkKeyStore::Uid u;
  u.fill(v);
  return u;
}
} // namespace

class TstLinkKeyStore : public QObject {
  Q_OBJECT
private slots:
  void saveAndLoadRoundTrip() {
    QTemporaryDir t;
    LinkKeyStore s(t.filePath("keys"));
    LinkKeyStore::Record r{randomKey(), uidOf(3), 7};
    QVERIFY(s.save(r));
    const auto got = s.load(uidOf(3));
    if (!got.has_value())
      QFAIL("the saved record did not load");
    QCOMPARE(got->key, r.key);
    QCOMPARE(got->uid, r.uid);
    QCOMPARE(got->lastBootCtr, 7u);
    QVERIFY(!s.load(uidOf(4)).has_value());
  }

#ifndef Q_OS_WIN
  void fileIsOwnerOnlyAndFolderToo() {
    QTemporaryDir t;
    LinkKeyStore s(t.filePath("keys"));
    QVERIFY(s.save({randomKey(), uidOf(1), 0}));
    const QString f =
        t.filePath("keys/" + LinkKeyStore::uidText(uidOf(1)) + ".key");
    // Qt reports owner rights twice (Owner and User flags); group and other
    // (0x0077) must be empty.
    const auto pf = QFile::permissions(f);
    QVERIFY(pf & QFileDevice::ReadOwner && pf & QFileDevice::WriteOwner);
    QCOMPARE(int(pf) & 0x0077, 0);
    const auto pd = QFile::permissions(t.filePath("keys"));
    QVERIFY(pd & QFileDevice::ExeOwner);
    QCOMPARE(int(pd) & 0x0077, 0);
  }
#endif

  void saveReplacesAndKeepsOneFile() {
    QTemporaryDir t;
    LinkKeyStore s(t.filePath("keys"));
    const auto k2 = randomKey();
    QVERIFY(s.save({randomKey(), uidOf(1), 1}));
    QVERIFY(s.save({k2, uidOf(1), 2}));
    const auto again = s.load(uidOf(1));
    if (!again.has_value())
      QFAIL("the replaced record did not load");
    QCOMPARE(again->key, k2);
    QCOMPARE(s.vehicles().size(), 1);
  }

  // Turning a key file into a meta-only record (the key moved to the keychain)
  // must leave the key nowhere on disk: not in the new file, not in a leftover
  // temp file, and not in the bytes of the old file, which a hard link (a backup
  // or snapshot tool) would keep alive after the rename.
  void metaOnlyRewriteLeavesNoKeyBytesBehind() {
    QTemporaryDir t;
    const QString dir = t.filePath("keys");
    LinkKeyStore s(dir);
    const auto key = randomKey();
    QVERIFY(s.save({key, uidOf(7), 3}));
    const QString path =
        dir + "/" + QDir(dir).entryList({"*.key"}, QDir::Files).value(0);
    QVERIFY(QFile::exists(path));
    const QByteArray keyBytes(reinterpret_cast<const char *>(key.data()),
                              int(key.size()));
    {
      QFile f(path);
      QVERIFY(f.open(QIODevice::ReadOnly));
      QVERIFY2(f.readAll().contains(keyBytes), "the v1 record holds the key");
    }
#ifdef Q_OS_UNIX
    const QString pinned = t.filePath("snapshot-of-old-file");
    QVERIFY(::link(QFile::encodeName(path).constData(),
                   QFile::encodeName(pinned).constData()) == 0);
#endif
    LinkKeyStore::Meta m;
    m.uid = uidOf(7);
    m.keyId = 0x1234;
    m.lastBootCtr = 3;
    QVERIFY(s.saveMeta(m));

    QDirIterator it(t.path(), QDir::Files | QDir::Hidden,
                    QDirIterator::Subdirectories);
    int files = 0;
    while (it.hasNext()) {
      QFile f(it.next());
      QVERIFY(f.open(QIODevice::ReadOnly));
      ++files;
      QVERIFY2(!f.readAll().contains(keyBytes),
               qPrintable("key bytes found in " + f.fileName()));
    }
    QVERIFY(files >= 1);
    QVERIFY(!s.load(uidOf(7)).has_value()); // meta-only: no key to load
    const auto back = s.meta(uidOf(7));
    if (!back.has_value())
      QFAIL("the meta-only record did not load");
    QCOMPARE(back->keyId, uint32_t(0x1234));
  }

  void aDamagedFileIsRefusedNotMisread() {
    QTemporaryDir t;
    LinkKeyStore s(t.filePath("keys"));
    QVERIFY(s.save({randomKey(), uidOf(1), 1}));
    const QString f =
        t.filePath("keys/" + LinkKeyStore::uidText(uidOf(1)) + ".key");
    QFile file(f);
    QVERIFY(file.open(QIODevice::ReadWrite));
    file.seek(20);
    file.write("\xff");
    file.close();
    QVERIFY(!s.load(uidOf(1)).has_value());
    QVERIFY(s.vehicles().isEmpty());
    QFile::resize(f, 10); // truncated
    QVERIFY(!s.load(uidOf(1)).has_value());
  }

  void bootCounterOnlyGoesUp() {
    QTemporaryDir t;
    LinkKeyStore s(t.filePath("keys"));
    QVERIFY(s.save({randomKey(), uidOf(1), 5}));
    QVERIFY(s.noteBootCounter(uidOf(1), 9));
    const auto up = s.load(uidOf(1));
    if (!up.has_value())
      QFAIL("record missing after noteBootCounter");
    QCOMPARE(up->lastBootCtr, 9u);
    QVERIFY(s.noteBootCounter(uidOf(1), 3));
    const auto kept = s.load(uidOf(1));
    if (!kept.has_value())
      QFAIL("record missing after a lower boot counter");
    QCOMPARE(kept->lastBootCtr, 9u);
    QVERIFY(!s.noteBootCounter(uidOf(2), 1)); // no such vehicle
  }

  void removeDeletesTheFile() {
    QTemporaryDir t;
    LinkKeyStore s(t.filePath("keys"));
    QVERIFY(s.save({randomKey(), uidOf(1), 1}));
    QVERIFY(s.remove(uidOf(1)));
    QVERIFY(!s.load(uidOf(1)).has_value());
    QVERIFY(s.remove(uidOf(1))); // already gone is fine
  }

  void severalVehiclesAreListed() {
    QTemporaryDir t;
    LinkKeyStore s(t.filePath("keys"));
    QVERIFY(s.save({randomKey(), uidOf(1), 1}));
    QVERIFY(s.save({randomKey(), uidOf(2), 1}));
    QCOMPARE(s.vehicles().size(), 2);
  }

  void keyIdIsShownAsTwoHexGroups() {
    QCOMPARE(LinkKeyStore::keyIdText(0xA1B2C3D4), QStringLiteral("A1B2-C3D4"));
    QCOMPARE(LinkKeyStore::keyIdText(0x0000000F), QStringLiteral("0000-000F"));
  }

  void fingerprintIsFourWordsAndSeparatesVehiclesSharingAKey() {
    const QString a = LinkKeyStore::fingerprint(0xA1B2C3D4, uidOf(1));
    const QString b = LinkKeyStore::fingerprint(0xA1B2C3D4, uidOf(2));
    QCOMPARE(a.split('-').size(), 4);
    QCOMPARE(a, LinkKeyStore::fingerprint(0xA1B2C3D4, uidOf(1))); // stable
    QVERIFY(a != b);
    QVERIFY(a != LinkKeyStore::fingerprint(0xA1B2C3D5, uidOf(1)));
  }

  void protectionIsStatedPlainly() {
    LinkKeyStore s("x");
    QVERIFY(LinkKeyStore::describe(s.protection()).contains("not encrypted"));
  }
};

QTEST_APPLESS_MAIN(TstLinkKeyStore)
#include "tst_link_key_store.moc"
