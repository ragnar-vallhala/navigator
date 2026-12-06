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

#include <QtTest>
#include <limits>

#include "TileCache.h"

#include <QDir>
#include <QFile>
#include <QElapsedTimer>
#include <QTemporaryDir>

namespace {
QByteArray blob(int n, char c) { return QByteArray(n, c); }
TileCache::Meta meta(qint64 stored = 1000, qint64 expires = 0,
                     QByteArray etag = {}) {
  TileCache::Meta m;
  m.storedMs = stored;
  m.expiresMs = expires;
  m.etag = etag;
  return m;
}

// Readers that cannot dereference an empty result.
bool isFresh(TileCache &c, const QString &key, qint64 now) {
  const auto e = c.get(key, now);
  return e.has_value() && e->fresh;
}
QByteArray dataOf(TileCache &c, const QString &key, qint64 now = 0) {
  const auto e = c.get(key, now);
  return e.has_value() ? e->data : QByteArray("<missing>");
}
QByteArray etagOf(TileCache &c, const QString &key) {
  const auto e = c.get(key, 0);
  return e.has_value() ? e->meta.etag : QByteArray("<missing>");
}
} // namespace

class TstTileCache : public QObject {
  Q_OBJECT
private slots:
  void aStoredEntryComesBackWithItsMeta() {
    QTemporaryDir t;
    TileCache c(t.path(), 1 << 20);
    QVERIFY(c.open());
    QVERIFY(!c.get("a", 0));
    QVERIFY(c.put("a", "hello", meta(5, 9000, "\"v1\"")));
    const auto e = c.get("a", 100);
    QVERIFY(e.has_value());
    if (!e)
      return;
    QCOMPARE(e->data, QByteArray("hello"));
    QCOMPARE(e->meta.storedMs, qint64(5));
    QCOMPARE(e->meta.expiresMs, qint64(9000));
    QCOMPARE(e->meta.etag, QByteArray("\"v1\""));
    QVERIFY(e->fresh);
    QCOMPARE(c.count(), 1);
  }

  void freshnessFollowsTheExpiry() {
    QTemporaryDir t;
    TileCache c(t.path(), 1 << 20);
    QVERIFY(c.open());
    c.put("a", "x", meta(0, 5000));
    c.put("never", "x", meta(0, 0));
    QVERIFY(isFresh(c, "a", 4999));
    QVERIFY(!isFresh(c, "a", 5000)); // stale, but still returned
    QCOMPARE(dataOf(c, "a", 5000), QByteArray("x"));
    QVERIFY(isFresh(c, "never", 1LL << 50)); // 0 = no expiry given
  }

  void theOldestEntryGoesFirstWhenOverTheCap() {
    QTemporaryDir t;
    TileCache c(t.path(), 3000);
    QVERIFY(c.open());
    QVERIFY(c.put("a", blob(1000, 'a'), meta()));
    QVERIFY(c.put("b", blob(1000, 'b'), meta()));
    QVERIFY(c.get("a", 0).has_value());           // a is now more recent than b
    QVERIFY(c.put("c", blob(1000, 'c'), meta())); // over the cap
    QVERIFY(c.size() <= 3000);
    QVERIFY(c.get("a", 0).has_value());
    QVERIFY(!c.get("b", 0).has_value()); // the least recently used
    QVERIFY(c.get("c", 0).has_value());
  }

  void anEntryBiggerThanTheWholeCapIsRefused() {
    QTemporaryDir t;
    TileCache c(t.path(), 1000);
    QVERIFY(c.open());
    QVERIFY(c.put("a", blob(100, 'a'), meta()));
    QVERIFY(!c.put("a", blob(5000, 'x'), meta())); // refused, old copy gone
    QVERIFY(!c.get("a", 0).has_value());
    QCOMPARE(c.size(), qint64(0));
  }

  void replacingAnEntryDoesNotDoubleCountIt() {
    QTemporaryDir t;
    TileCache c(t.path(), 1 << 20);
    QVERIFY(c.open());
    c.put("a", blob(1000, 'a'), meta());
    const qint64 one = c.size();
    c.put("a", blob(1000, 'b'), meta());
    QCOMPARE(c.size(), one);
    QCOMPARE(c.count(), 1);
    QCOMPARE(dataOf(c, "a"), blob(1000, 'b'));
  }

  void theCacheSurvivesARestartInUseOrder() {
    QTemporaryDir t;
    {
      TileCache c(t.path(), 1 << 20);
      QVERIFY(c.open());
      c.put("a", blob(1000, 'a'), meta(1, 0, "e1"));
      QTest::qWait(30);
      c.put("b", blob(1000, 'b'), meta());
      QTest::qWait(30);
      c.get("a", 0); // a used last
    }
    TileCache d(t.path(), 1 << 20);
    QVERIFY(d.open());
    QCOMPARE(d.count(), 2);
    QCOMPARE(etagOf(d, "a"), QByteArray("e1"));
    // A smaller cap now drops b (older use) and keeps a.
    d.setCap(1500);
    QVERIFY(d.overCap()); // lowering the cap deletes nothing by itself
    while (d.trim(1)) {
    }
    QVERIFY(d.get("a", 0).has_value());
    QVERIFY(!d.get("b", 0).has_value());
  }

  void aDamagedFileIsDroppedNotTrusted() {
    QTemporaryDir t;
    {
      TileCache c(t.path(), 1 << 20);
      QVERIFY(c.open());
      c.put("a", blob(500, 'a'), meta());
      c.put("b", blob(500, 'b'), meta());
    }
    // Truncate one file in place and plant a foreign one with the right name.
    const QDir root(t.path());
    int hit = 0;
    for (const QString &sub : root.entryList(QDir::Dirs | QDir::NoDotAndDotDot))
      for (const QString &f : QDir(root.filePath(sub)).entryList(QDir::Files)) {
        QFile file(root.filePath(sub) + "/" + f);
        if (hit++ == 0 && file.open(QIODevice::ReadWrite))
          file.resize(10);
      }
    QCOMPARE(hit, 2);
    TileCache d(t.path(), 1 << 20);
    QVERIFY(d.open());
    QCOMPARE(d.count(), 2); // the scan only lists; the read finds the damage
    int alive = 0;
    alive += d.get("a", 0).has_value();
    alive += d.get("b", 0).has_value();
    QCOMPARE(alive, 1);
    QCOMPARE(d.count(), 1); // and the broken one is gone for good
  }

  void aFileOfAnotherKeyUnderTheNameIsNotReturned() {
    QTemporaryDir t;
    TileCache c(t.path(), 1 << 20);
    QVERIFY(c.open());
    c.put("a", "AAA", meta());
    // Copy a's file over b's name: the key inside no longer matches.
    QString from, to;
    {
      TileCache probe(t.path() + "/probe", 1 << 20);
      QVERIFY(probe.open());
      probe.put("b", "BBB", meta());
    }
    for (const QString &sub :
         QDir(t.path() + "/probe").entryList(QDir::Dirs | QDir::NoDotAndDotDot))
      for (const QString &f :
           QDir(t.path() + "/probe/" + sub).entryList(QDir::Files))
        to = QStringLiteral("%1/%2/%3").arg(t.path(), sub, f);
    for (const QString &sub :
         QDir(t.path()).entryList(QDir::Dirs | QDir::NoDotAndDotDot))
      if (sub != "probe")
        for (const QString &f :
             QDir(t.path() + "/" + sub).entryList(QDir::Files))
          from = QStringLiteral("%1/%2/%3").arg(t.path(), sub, f);
    QVERIFY(!from.isEmpty() && !to.isEmpty());
    QDir().mkpath(QFileInfo(to).absolutePath());
    QFile::remove(to);
    QVERIFY(QFile::copy(from, to));
    TileCache d(t.path(), 1 << 20);
    QVERIFY(d.open()); // the planted file is dropped at scan
    QVERIFY(!d.get("b", 0).has_value());
    QVERIFY(d.get("a", 0).has_value());
  }

  void loweringTheCapOnAHugeCacheDoesNotStall() {
    QTemporaryDir t;
    TileCache c(t.path(), qint64(1) << 30);
    QVERIFY(c.open());
    constexpr int kN = 4000;
    for (int i = 0; i < kN; ++i)
      QVERIFY(c.put(QStringLiteral("k%1").arg(i), QByteArray(20, 'x'), meta()));
    QCOMPARE(c.count(), kN);
    const qint64 kCap = 100 * qint64(1000);
    c.setCap(kCap); // a few hundred entries may stay
    QElapsedTimer timer;
    timer.start();
    // Each pass is bounded; the whole drain is not quadratic in the count.
    int passes = 0;
    while (c.trim(500))
      ++passes;
    QVERIFY2(timer.elapsed() < qint64(20000), "draining took too long");
    QVERIFY(passes >= 2); // it was spread over several bounded calls
    QVERIFY(!c.overCap());
    QVERIFY(c.size() <= kCap);
    // The newest survive, the oldest are gone.
    QVERIFY(c.get(QStringLiteral("k%1").arg(kN - 1), 0).has_value());
    QVERIFY(!c.get(QStringLiteral("k0"), 0).has_value());
  }

  void clearAndRemoveDeleteFiles() {
    QTemporaryDir t;
    TileCache c(t.path(), 1 << 20);
    QVERIFY(c.open());
    c.put("a", "1", meta());
    c.put("b", "2", meta());
    c.remove("a");
    QVERIFY(!c.get("a", 0));
    QVERIFY(c.get("b", 0));
    c.clear();
    QCOMPARE(c.count(), 0);
    QCOMPARE(c.size(), qint64(0));
    TileCache d(t.path(), 1 << 20);
    QVERIFY(d.open());
    QCOMPARE(d.count(), 0);
  }

  void aSteppedClearHidesEverythingAtOnceAndKeepsLaterWrites() {
    QTemporaryDir t;
    TileCache c(t.path(), 1 << 20);
    QVERIFY(c.open());
    for (int i = 0; i < 50; ++i)
      c.put(QStringLiteral("k%1").arg(i), "x", meta());
    c.beginClear();
    QVERIFY(c.clearing());
    QCOMPARE(c.count(), 50);              // the files are still there ...
    QVERIFY(!c.get("k7", 0).has_value()); // ... but a read misses
    c.put("later", "y", meta());
    int steps = 0;
    while (c.clearStep(20))
      ++steps;
    QVERIFY(steps >= 2); // bounded: several calls
    QVERIFY(!c.clearing());
    QCOMPARE(c.count(), 1);
    QVERIFY(c.get("later", 0).has_value());
    TileCache d(t.path(), 1 << 20); // and on disk only the later write is left
    QVERIFY(d.open());
    QCOMPARE(d.count(), 1);
  }

  void aClearCutShortGoesOnAfterARestart() {
    QTemporaryDir t;
    const QString marker = t.path() + "/clear-pending";
    {
      TileCache c(t.path(), 1 << 20);
      QVERIFY(c.open());
      for (int i = 0; i < 40; ++i)
        c.put(QStringLiteral("k%1").arg(i), "x", meta());
      QVERIFY(!QFile::exists(marker));
      c.beginClear();
      QVERIFY(QFile::exists(marker)); // written before any file goes
      QVERIFY(c.clearStep(10));
      QCOMPARE(c.count(), 30);
    } // the app ended with 30 files still to go
    TileCache d(t.path(), 1 << 20);
    QVERIFY(d.open());
    QVERIFY(d.clearing());
    QVERIFY(!d.get("k35", 0).has_value()); // a read misses at once
    while (d.clearStep(10)) {
    }
    QCOMPARE(d.count(), 0);
    QVERIFY(!QFile::exists(marker)); // done: nothing left to resume
    TileCache e(t.path(), 1 << 20);
    QVERIFY(e.open());
    QVERIFY(!e.clearing());
  }

  void whatWasStoredAfterTheClearSurvivesTheRestart() {
    QTemporaryDir t;
    {
      TileCache c(t.path(), 1 << 20);
      QVERIFY(c.open());
      for (int i = 0; i < 10; ++i)
        c.put(QStringLiteral("old%1").arg(i), "x", meta());
      c.beginClear();
      QTest::qWait(20); // so the new file is stamped after the marker
      c.put("later", "y", meta());
    }
    TileCache d(t.path(), 1 << 20);
    QVERIFY(d.open());
    QVERIFY(d.clearing());
    QVERIFY(d.get("later", 0).has_value());
    while (d.clearStep(4)) {
    }
    QCOMPARE(d.count(), 1);
    QVERIFY(d.get("later", 0).has_value());
  }

  void clearingAnEmptyCacheLeavesNoMarker() {
    QTemporaryDir t;
    TileCache c(t.path(), 1 << 20);
    QVERIFY(c.open());
    c.beginClear();
    QVERIFY(!QFile::exists(t.path() + "/clear-pending"));
    c.put("a", "x", meta());
    c.clear(); // a whole clear in one go leaves none behind either
    QVERIFY(!QFile::exists(t.path() + "/clear-pending"));
    QCOMPARE(c.count(), 0);
  }

  void refreshExtendsTheLifeAndKeepsTheData() {
    QTemporaryDir t;
    TileCache c(t.path(), 1 << 20);
    QVERIFY(c.open());
    c.put("a", "data", meta(0, 1000, "e"));
    QVERIFY(!isFresh(c, "a", 2000));
    c.refresh("a", 2000, 9000);
    const auto e = c.get("a", 2001);
    QVERIFY(e.has_value());
    if (!e)
      return;
    QVERIFY(e->fresh);
    QCOMPARE(e->data, QByteArray("data"));
    QCOMPARE(e->meta.etag, QByteArray("e"));
    QCOMPARE(e->meta.storedMs, qint64(2000));
  }

  void anUnwritableDirectoryFailsToOpen() {
    QTemporaryDir t;
    QFile blocker(t.path() + "/file");
    QVERIFY(blocker.open(QIODevice::WriteOnly));
    blocker.close();
    TileCache c(t.path() + "/file/sub", 1000); // under a regular file
    QVERIFY(!c.open());
  }

  void cacheControlIsReducedToWhatMatters() {
    auto a = parseCacheControl("public, max-age=3600");
    QCOMPARE(a.maxAgeSec.value_or(-1), qint64(3600));
    QVERIFY(!a.noStore && !a.noCache && !a.immutable);
    auto b = parseCacheControl("No-Store");
    QVERIFY(b.noStore);
    auto c = parseCacheControl("max-age=31536000, IMMUTABLE");
    QVERIFY(c.immutable && c.maxAgeSec.value_or(-1) == 31536000);
    auto d = parseCacheControl("max-age=abc, max-age=-5, no-cache");
    QVERIFY(!d.maxAgeSec && d.noCache);
    QVERIFY(!parseCacheControl("").maxAgeSec);
  }

  void expiryFollowsTheHeaderThenTheFallback() {
    CacheControl none;
    QCOMPARE(expiryFor(none, 1000, 0), qint64(0));             // no rule: never
    QCOMPARE(expiryFor(none, 1000, 60), qint64(1000 + 60000)); // fallback
    CacheControl age;
    age.maxAgeSec = 10;
    QCOMPARE(expiryFor(age, 1000, 0), qint64(11000));
    CacheControl zero;
    zero.maxAgeSec = 0;
    QCOMPARE(expiryFor(zero, 1000, 60), qint64(1000)); // stale at once
    CacheControl imm;
    imm.immutable = true;
    imm.maxAgeSec = 5;
    QCOMPARE(expiryFor(imm, 1000, 60), qint64(0));
    CacheControl nc;
    nc.noCache = true;
    QCOMPARE(expiryFor(nc, 1000, 60), qint64(1000)); // revalidate every time
    CacheControl huge;
    huge.maxAgeSec = std::numeric_limits<qint64>::max();
    const qint64 e = expiryFor(huge, 1000, 60); // must not wrap negative
    QVERIFY(e > 1000);
  }
};

QTEST_APPLESS_MAIN(TstTileCache)
#include "tst_tilecache.moc"
