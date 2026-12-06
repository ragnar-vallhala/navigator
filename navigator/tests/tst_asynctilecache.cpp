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
// AsyncTileCache: the disk cache on its own thread.
#include "AsyncTileCache.h"

#include <QFile>
#include <QTemporaryDir>
#include <QThread>
#include <QtTest>

namespace {
TileCache::Meta metaNow() {
  TileCache::Meta m;
  m.storedMs = 1000;
  m.expiresMs = 1000000;
  m.etag = "\"v1\"";
  return m;
}
struct Got {
  bool done = false;
  std::optional<TileCache::Entry> e;
  QThread *thread = nullptr;
};
AsyncTileCache::GetDone into(Got &g) {
  return [&g](std::optional<TileCache::Entry> e) {
    g.e = std::move(e);
    g.thread = QThread::currentThread();
    g.done = true;
  };
}
} // namespace

class TstAsyncTileCache : public QObject {
  Q_OBJECT
private slots:
  void aGetAfterAPutSeesIt() {
    QTemporaryDir t;
    AsyncTileCache c(t.path(), 1 << 20);
    c.put("k", QByteArray(50, 'a'), metaNow());
    Got g;
    c.get(this, "k", 2000, into(g));
    QTRY_VERIFY(g.done);
    if (!g.e)
      QFAIL("the put was not seen by the get");
    const TileCache::Entry e = *g.e;
    QCOMPARE(e.data, QByteArray(50, 'a'));
    QVERIFY(e.fresh);
  }

  void aMissAnswersEmpty() {
    QTemporaryDir t;
    AsyncTileCache c(t.path(), 1 << 20);
    Got g;
    c.get(this, "nothing", 2000, into(g));
    QTRY_VERIFY(g.done);
    QVERIFY(!g.e.has_value());
  }

  void theAnswerComesBackOnTheCreatingThreadAndTheWorkIsElsewhere() {
    QTemporaryDir t;
    AsyncTileCache c(t.path(), 1 << 20);
    Got g;
    c.get(this, "k", 2000, into(g));
    QTRY_VERIFY(g.done);
    QCOMPARE(g.thread, QThread::currentThread());
    QThread *worker = nullptr;
    c.onWorker([&](TileCache &) { worker = QThread::currentThread(); });
    QVERIFY(worker);
    QVERIFY(worker != QThread::currentThread());
  }

  void aDestroyedContextGetsNoAnswer() {
    QTemporaryDir t;
    AsyncTileCache c(t.path(), 1 << 20);
    c.put("k", QByteArray(10, 'a'), metaNow());
    auto *ctx = new QObject;
    bool called = false;
    c.get(ctx, "k", 2000,
          [&called](std::optional<TileCache::Entry>) { called = true; });
    delete ctx; // gone before the answer arrives
    c.flush();
    QTest::qWait(50); // let a queued answer be delivered, if one would be
    QVERIFY(!called);
  }

  void clearIsInOrderWithTheOtherWork() {
    QTemporaryDir t;
    AsyncTileCache c(t.path(), 1 << 20);
    c.put("a", QByteArray(10, 'a'), metaNow());
    c.put("b", QByteArray(10, 'b'), metaNow());
    c.clear();
    c.put("c", QByteArray(10, 'c'), metaNow());
    Got ga, gc;
    c.get(this, "a", 2000, into(ga));
    c.get(this, "c", 2000, into(gc));
    QTRY_VERIFY(ga.done && gc.done);
    QVERIFY(!ga.e.has_value());
    QVERIFY(gc.e.has_value());
    // The files of a and b go in the background, a step at a time.
    QTRY_COMPARE(c.count(), 1);
  }

  void clearHidesWhatWasHeldAtOnceAndDeletesInSteps() {
    QTemporaryDir t;
    AsyncTileCache c(t.path(), 1 << 24);
    for (int i = 0; i < 700; ++i)
      c.put(QString("k%1").arg(i), QByteArray(200, 'x'), metaNow());
    c.flush();
    QCOMPARE(c.count(), 700);
    c.clear();
    // A read queued right after the clear misses, whether or not the files
    // are gone yet, and a write after it is kept.
    c.put("new", QByteArray(10, 'n'), metaNow());
    Got old, fresh;
    c.get(this, "k5", 2000, into(old));
    c.get(this, "new", 2000, into(fresh));
    QTRY_VERIFY(old.done && fresh.done);
    QVERIFY(!old.e.has_value());
    QVERIFY(fresh.e.has_value());
    QTRY_COMPARE_WITH_TIMEOUT(c.count(), 1, 10000);
  }

  void aPendingClearIsCarriedOverToTheNextStart() {
    QTemporaryDir t;
    {
      AsyncTileCache c(t.path(), 1 << 24);
      for (int i = 0; i < 700; ++i)
        c.put(QString("k%1").arg(i), QByteArray(200, 'x'), metaNow());
      c.clear();
    } // ended at once: the exit does not wait for the files to go
    TileCache again(t.path(), 1 << 24);
    QVERIFY(again.open());
    while (again.clearStep(300)) {
    } // whatever was left is still marked, and goes
    QCOMPARE(again.count(), 0);
    QVERIFY(!QFile::exists(t.path() + "/clear-pending"));
  }

  void aClearCutShortIsFinishedInStepsByTheNextCache() {
    QTemporaryDir t;
    {
      TileCache pre(t.path(), 1 << 24);
      QVERIFY(pre.open());
      for (int i = 0; i < 700; ++i)
        pre.put(QString("k%1").arg(i), QByteArray(200, 'x'), metaNow());
      pre.beginClear(); // and the app ended before any file went
    }
    QVERIFY(QFile::exists(t.path() + "/clear-pending"));
    QTest::qWait(20);
    AsyncTileCache c(t.path(), 1 << 24);
    c.put("new", QByteArray(10, 'n'), metaNow()); // after the start: kept
    Got old, fresh;
    c.get(this, "k5", 2000, into(old));
    c.get(this, "new", 2000, into(fresh));
    QTRY_VERIFY(old.done && fresh.done);
    QVERIFY(!old.e.has_value()); // gone at once, though its file may be there
    QVERIFY(fresh.e.has_value());
    QTRY_COMPARE_WITH_TIMEOUT(c.count(), 1, 10000);
    QTRY_VERIFY(!QFile::exists(t.path() + "/clear-pending"));
  }

  void theScanHappensOnTheWorkerAndFindsWhatIsThere() {
    QTemporaryDir t;
    {
      TileCache pre(t.path(), 1 << 20);
      QVERIFY(pre.open());
      for (int i = 0; i < 25; ++i)
        pre.put(QString("k%1").arg(i), QByteArray(100, 'x'), metaNow());
    }
    AsyncTileCache c(t.path(), 1 << 20);
    QVERIFY(!c.ready());
    c.warm();
    QTRY_VERIFY(c.ready());
    QCOMPARE(c.count(), 25);
    QVERIFY(c.size() > 2500);
  }

  void loweringTheCapDeletesInTheBackground() {
    QTemporaryDir t;
    AsyncTileCache c(t.path(), 1 << 24);
    for (int i = 0; i < 400; ++i)
      c.put(QString("k%1").arg(i), QByteArray(1000, 'x'), metaNow());
    c.flush();
    QCOMPARE(c.count(), 400);
    const qint64 cap = 100000; // far below what is held
    c.setCap(cap);
    QTRY_VERIFY_WITH_TIMEOUT(c.size() <= cap, 10000);
    QVERIFY(c.count() > 0);
    QVERIFY(c.count() < 400);
  }

  void anUnusableDirectoryAnswersNotCachedAndDoesNotCrash() {
    QTemporaryDir t;
    QFile f(t.filePath("file"));
    QVERIFY(f.open(QIODevice::WriteOnly)); // a file where a directory belongs
    f.close();
    AsyncTileCache c(t.filePath("file/sub"), 1 << 20);
    c.put("k", QByteArray(10, 'a'), metaNow());
    Got g;
    c.get(this, "k", 2000, into(g));
    QTRY_VERIFY(g.done);
    QVERIFY(!g.e.has_value());
    c.flush();
    QVERIFY(!c.ready());
  }

  void theDestructorFinishesQueuedWrites() {
    QTemporaryDir t;
    {
      AsyncTileCache c(t.path(), 1 << 24);
      for (int i = 0; i < 100; ++i)
        c.put(QString("k%1").arg(i), QByteArray(500, 'x'), metaNow());
    } // destroyed with writes still queued
    TileCache again(t.path(), 1 << 24);
    QVERIFY(again.open());
    QCOMPARE(again.count(), 100);
  }
};

QTEST_MAIN(TstAsyncTileCache)
#include "tst_asynctilecache.moc"
