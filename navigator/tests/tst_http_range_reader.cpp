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

#include "HttpRangeReader.h"
#include "PmTiles.h"
#include "AsyncTileCache.h"

#include <QElapsedTimer>
#include <QNetworkAccessManager>
#include <QSet>
#include <QTcpServer>
#include <QTcpSocket>
#include <QTemporaryDir>
#include <QTimer>

namespace {

// A small HTTP/1.1 server that serves one blob with Range, ETag and
// Cache-Control, and counts what it was asked.
class Server : public QObject {
public:
  QByteArray body, etag = "\"v1\"", cacheControl = "max-age=3600";
  bool honourRange = true;
  bool badContentRange = false, multipart = false;
  int requests = 0, conditional = 0;
  int failStatus = 0;        // answer every request with this status
  QByteArray failRetryAfter; // and this Retry-After value, when not empty
  QByteArray lastRange, lastIfRange;
  qint64 writtenAtClose = -1; // bytes the server got out before the client left
  qint64 written = 0;
  int delayMs = 0; // hold every answer back this long

  Server() {
    connect(&m_srv, &QTcpServer::newConnection, this, [this] {
      while (QTcpSocket *s = m_srv.nextPendingConnection()) {
        connect(s, &QTcpSocket::readyRead, this, [this, s] { onData(s); });
        connect(s, &QTcpSocket::bytesWritten, this,
                [this](qint64 n) { written += n; });
        connect(s, &QTcpSocket::disconnected, this, [this, s] {
          writtenAtClose = written;
          s->deleteLater();
        });
      }
    });
    m_srv.listen(QHostAddress::LocalHost, 0);
  }
  QUrl url() const {
    return QUrl(QStringLiteral("http://127.0.0.1:%1/a.pmtiles")
                    .arg(m_srv.serverPort()));
  }

private:
  void onData(QTcpSocket *s) {
    m_buf[s] += s->readAll();
    if (!m_buf[s].contains("\r\n\r\n"))
      return;
    if (delayMs > 0 && !m_late.contains(s)) {
      m_late.insert(s);
      QTimer::singleShot(delayMs, s, [this, s] { onData(s); });
      return;
    }
    m_late.remove(s);
    const QByteArray req = m_buf.take(s);
    ++requests;
    QByteArray range, inm, ifr;
    for (const QByteArray &line : req.split('\n')) {
      const QByteArray l = line.trimmed();
      if (l.toLower().startsWith("range:"))
        range = l.mid(6).trimmed();
      if (l.toLower().startsWith("if-none-match:"))
        inm = l.mid(14).trimmed();
      if (l.toLower().startsWith("if-range:"))
        ifr = l.mid(9).trimmed();
    }
    lastRange = range;
    lastIfRange = ifr;
    QByteArray head, out;
    if (failStatus != 0) {
      head = "HTTP/1.1 " + QByteArray::number(failStatus) + " Error\r\n" +
             (failRetryAfter.isEmpty()
                  ? QByteArray()
                  : "Retry-After: " + failRetryAfter + "\r\n");
    } else if (!inm.isEmpty() && inm == etag) {
      ++conditional;
      head = "HTTP/1.1 304 Not Modified\r\nETag: " + etag +
             "\r\nCache-Control: " + cacheControl + "\r\n";
    } else if (honourRange && range.startsWith("bytes=") &&
               (ifr.isEmpty() || ifr == etag)) {
      const QList<QByteArray> p = range.mid(6).split('-');
      const qint64 a = p[0].toLongLong();
      const qint64 b = std::min<qint64>(p[1].toLongLong(), body.size() - 1);
      out = body.mid(int(a), int(b - a + 1));
      const qint64 shift = badContentRange ? 1 : 0;
      head = "HTTP/1.1 206 Partial Content\r\nETag: " + etag +
             "\r\nCache-Control: " + cacheControl +
             "\r\nContent-Range: bytes " + QByteArray::number(a + shift) + "-" +
             QByteArray::number(b + shift) + "/" +
             QByteArray::number(body.size()) + "\r\n";
      if (multipart)
        head += "Content-Type: multipart/byteranges; boundary=x\r\n";
    } else {
      out = body;
      head = "HTTP/1.1 200 OK\r\nETag: " + etag + "\r\n";
    }
    head += "Content-Length: " + QByteArray::number(out.size()) +
            "\r\nConnection: close\r\n\r\n";
    constexpr qsizetype kKiB = 1024;
    if (out.size() <= 256 * kKiB) {
      s->write(head + out);
      s->disconnectFromHost();
      return;
    }
    // A big body goes out in pieces, so how much was sent when the client
    // left does not depend on how large the kernel's buffers happen to be.
    s->write(head);
    auto *pos = new qint64(0);
    auto *tick = new QTimer(s);
    connect(tick, &QTimer::timeout, s, [this, s, tick, pos, out] {
      if (s->state() != QAbstractSocket::ConnectedState) {
        delete pos;
        tick->stop();
        return;
      }
      const qint64 n = std::min<qint64>(64 * kKiB, out.size() - *pos);
      s->write(out.constData() + *pos, n);
      *pos += n;
      if (*pos >= out.size()) {
        delete pos;
        tick->stop();
        s->disconnectFromHost();
      }
    });
    tick->start(2);
  }
  QTcpServer m_srv;
  QHash<QTcpSocket *, QByteArray> m_buf;
  QSet<QTcpSocket *> m_late; // sockets whose answer is being held back
};

struct Got {
  bool done = false;
  RangeResult r;
};
RangeDone into(Got &g) {
  return [&g](const RangeResult &r) {
    g.r = r;
    g.done = true;
  };
}
QByteArray pattern(int n) {
  QByteArray b(n, 0);
  for (int i = 0; i < n; ++i)
    b[i] = char('a' + i % 26);
  return b;
}

} // namespace

// Whether the cache holds `key`, asked on the cache's own thread.
static bool hasEntry(AsyncTileCache &c, const QString &key) {
  bool r = false;
  c.onWorker([&](TileCache &t) { r = t.get(key, 0).has_value(); });
  return r;
}

class TstHttpRangeReader : public QObject {
  Q_OBJECT
private slots:
  void aRangeComesBackAndIsCached() {
    Server srv;
    srv.body = pattern(100000);
    QTemporaryDir t;
    AsyncTileCache cache(t.path(), 1 << 20);
    QNetworkAccessManager nam;
    HttpRangeReader rd(&nam, &cache, srv.url(), "test");
    Got g;
    rd.read(10, 20, into(g));
    QTRY_VERIFY(g.done);
    QVERIFY(g.r.ok);
    QCOMPARE(g.r.data, srv.body.mid(10, 20));
    QCOMPARE(srv.lastRange, QByteArray("bytes=10-29"));
    QCOMPARE(srv.requests, 1);
    Got h; // fresh in the cache: no second request
    rd.read(10, 20, into(h));
    QTRY_VERIFY(h.done);
    QCOMPARE(h.r.data, srv.body.mid(10, 20));
    QCOMPARE(srv.requests, 1);
  }

  void theHeadIsTheFirstSixteenKib() {
    Server srv;
    srv.body = pattern(100000);
    QNetworkAccessManager nam;
    HttpRangeReader rd(&nam, nullptr, srv.url(), "test");
    Got g;
    rd.readHead(into(g));
    QTRY_VERIFY(g.done);
    QVERIFY(g.r.ok);
    QCOMPARE(g.r.data.size(), pmtiles::kInitialFetch);
  }

  void aStaleEntryIsRevalidatedWithItsEtag() {
    Server srv;
    srv.body = pattern(5000);
    srv.cacheControl = "max-age=0";
    QTemporaryDir t;
    AsyncTileCache cache(t.path(), 1 << 20);
    QNetworkAccessManager nam;
    HttpRangeReader rd(&nam, &cache, srv.url(), "test");
    Got g;
    rd.read(0, 100, into(g));
    QTRY_VERIFY(g.done);
    QVERIFY(g.r.ok);
    Got h;
    rd.read(0, 100, into(h));
    QTRY_VERIFY(h.done);
    QVERIFY(h.r.ok);
    QCOMPARE(h.r.data, srv.body.left(100));
    QCOMPARE(srv.requests, 2);
    QCOMPARE(srv.conditional, 1); // answered 304, no body re-sent
  }

  // The tiles of one archive version never change, so a cached range is not
  // asked for again, however short a life the server gives it; the head (which
  // says which version is current) still is.
  void aRangeOfAKnownVersionStaysFreshWhateverTheServerSays() {
    Server srv;
    srv.body = pattern(5000);
    srv.cacheControl = "max-age=0"; // stale at once, by the server's word
    QTemporaryDir t;
    AsyncTileCache cache(t.path(), 1 << 20);
    QNetworkAccessManager nam;
    HttpRangeReader rd(&nam, &cache, srv.url(), "test");
    Got h, g;
    rd.readHead(into(h));
    QTRY_VERIFY(h.done);
    QVERIFY(h.r.ok);
    rd.read(100, 20, into(g));
    QTRY_VERIFY(g.done);
    QVERIFY(g.r.ok);
    QCOMPARE(srv.requests, 2); // the head and the range
    Got g2;
    rd.read(100, 20, into(g2));
    QTRY_VERIFY(g2.done);
    QCOMPARE(g2.r.data, srv.body.mid(100, 20));
    QCOMPARE(srv.requests, 2); // the range came from the cache
    Got h2;
    rd.readHead(into(h2));
    QTRY_VERIFY(h2.done);
    QCOMPARE(srv.requests, 3); // the head was asked about again
    QCOMPARE(srv.conditional, 1);
  }

  void noStoreIsNotKept() {
    Server srv;
    srv.body = pattern(5000);
    srv.cacheControl = "no-store";
    QTemporaryDir t;
    AsyncTileCache cache(t.path(), 1 << 20);
    QNetworkAccessManager nam;
    HttpRangeReader rd(&nam, &cache, srv.url(), "test");
    Got g;
    rd.read(0, 100, into(g));
    QTRY_VERIFY(g.done);
    cache.flush();
    QCOMPARE(cache.count(), 0);
  }

  void aServerThatIgnoresRangeIsCutOff() {
    Server srv;
    srv.body = pattern(16 * 1024 * 1024);
    srv.honourRange = false;
    QNetworkAccessManager nam;
    HttpRangeReader rd(&nam, nullptr, srv.url(), "test");
    Got g;
    rd.read(0, 100, into(g));
    QTRY_VERIFY_WITH_TIMEOUT(g.done, 10000);
    QVERIFY(!g.r.ok);
    QVERIFY(!g.r.error.isEmpty());
    // The client hung up with most of the file still unsent.
    QTRY_VERIFY_WITH_TIMEOUT(srv.writtenAtClose >= 0, 5000);
    QVERIFY2(srv.writtenAtClose < qint64(srv.body.size()) / 2,
             qPrintable(QString::number(srv.writtenAtClose)));
  }

  void aWrongContentRangeIsRefused() {
    Server srv;
    srv.body = pattern(5000);
    srv.badContentRange = true;
    QTemporaryDir t;
    AsyncTileCache cache(t.path(), 1 << 20);
    QNetworkAccessManager nam;
    HttpRangeReader rd(&nam, &cache, srv.url(), "test");
    Got g;
    rd.read(10, 20, into(g));
    QTRY_VERIFY(g.done);
    QVERIFY(!g.r.ok);
    cache.flush();
    QCOMPARE(cache.count(), 0); // and nothing wrong was cached
  }

  void aMultipartAnswerIsRefused() {
    Server srv;
    srv.body = pattern(5000);
    srv.multipart = true;
    QNetworkAccessManager nam;
    HttpRangeReader rd(&nam, nullptr, srv.url(), "test");
    Got g;
    rd.read(10, 20, into(g));
    QTRY_VERIFY(g.done);
    QVERIFY(!g.r.ok);
  }

  void rangesCarryTheArchiveEtagInIfRange() {
    Server srv;
    srv.body = pattern(5000);
    QNetworkAccessManager nam;
    HttpRangeReader rd(&nam, nullptr, srv.url(), "test");
    Got h, g;
    rd.readHead(into(h));
    QTRY_VERIFY(h.done);
    rd.read(10, 20, into(g));
    QTRY_VERIFY(g.done);
    QVERIFY(g.r.ok);
    QCOMPARE(srv.lastIfRange, QByteArray("\"v1\""));
  }

  void aCachedRangeOfAnOlderArchiveIsNeverServedForANewOne() {
    Server srv;
    srv.body = pattern(5000);
    srv.cacheControl = "max-age=3600"; // everything stays fresh
    QTemporaryDir t;
    AsyncTileCache cache(t.path(), 1 << 20);
    QNetworkAccessManager nam;
    {
      HttpRangeReader rd(&nam, &cache, srv.url(), "test");
      Got h, g;
      rd.readHead(into(h));
      QTRY_VERIFY(h.done);
      rd.read(100, 20, into(g));
      QTRY_VERIFY(g.done);
      QCOMPARE(g.r.data, srv.body.mid(100, 20));
    }
    // The file is replaced; its head is no longer fresh in the cache.
    srv.body = QByteArray(5000, 'Z');
    srv.etag = "\"v2\"";
    cache.remove(srv.url().toString() + "#head");
    HttpRangeReader rd2(&nam, &cache, srv.url(), "test");
    Got h2, g2;
    rd2.readHead(into(h2));
    QTRY_VERIFY(h2.done);
    QVERIFY(h2.r.ok);
    rd2.read(100, 20, into(g2));
    QTRY_VERIFY(g2.done);
    QVERIFY(g2.r.ok);
    QCOMPARE(g2.r.data, QByteArray(20, 'Z')); // not the v1 bytes still cached
  }

  void aChangedArchiveForgetsItsHeadAndRecovers() {
    Server srv;
    srv.body = pattern(5000);
    srv.cacheControl = "max-age=3600"; // the head stays fresh in the cache
    QTemporaryDir t;
    AsyncTileCache cache(t.path(), 1 << 20);
    QNetworkAccessManager nam;
    HttpRangeReader rd(&nam, &cache, srv.url(), "test");
    Got h, g;
    rd.readHead(into(h));
    QTRY_VERIFY(h.done);
    rd.read(100, 20, into(g));
    QTRY_VERIFY(g.done);
    QCOMPARE(g.r.data, srv.body.mid(100, 20));
    // The file is replaced. A range not yet cached finds out.
    srv.body = QByteArray(5000, 'Z');
    srv.etag = "\"v2\"";
    Got c;
    rd.read(300, 20, into(c));
    QTRY_VERIFY(c.done);
    QVERIFY(!c.r.ok);
    QVERIFY(c.r.changed);
    // The old head is gone from the cache: it would come back fresh forever.
    QVERIFY(!hasEntry(cache, srv.url().toString() + "#head"));
    // After reset the reader serves the new file.
    rd.reset();
    Got h2, g2;
    rd.readHead(into(h2));
    QTRY_VERIFY(h2.done);
    QVERIFY(h2.r.ok);
    QCOMPARE(h2.r.data.left(10), QByteArray(10, 'Z'));
    rd.read(300, 20, into(g2));
    QTRY_VERIFY(g2.done);
    QVERIFY(g2.r.ok);
    QCOMPARE(g2.r.data, QByteArray(20, 'Z'));
    // And a new reader on the same cache (a restart) starts from v2 too.
    HttpRangeReader rd2(&nam, &cache, srv.url(), "test");
    Got h3;
    rd2.readHead(into(h3));
    QTRY_VERIFY(h3.done);
    QCOMPARE(h3.r.data.left(10), QByteArray(10, 'Z'));
  }

  void aReplacedArchiveIsNoticed() {
    Server srv;
    srv.body = pattern(5000);
    srv.cacheControl = "no-store"; // force the network every time
    QNetworkAccessManager nam;
    HttpRangeReader rd(&nam, nullptr, srv.url(), "test");
    Got g;
    rd.readHead(into(g));
    QTRY_VERIFY(g.done);
    QVERIFY(g.r.ok);
    srv.etag = "\"v2\""; // the file was replaced
    Got h;
    rd.read(0, 100, into(h));
    QTRY_VERIFY(h.done);
    QVERIFY(!h.r.ok);
    Got i; // and stays refused
    rd.read(0, 100, into(i));
    QTRY_VERIFY(i.done);
    QVERIFY(!i.r.ok);
  }

  // A 429 or 503 says how long to leave the server alone: the read fails and
  // carries that wait (capped), so the map can hold the host. Other statuses and
  // a header that is not a number of seconds carry none.
  void aRetryAfterIsCarriedOnTheFailure() {
    struct Case {
      int status;
      const char *header;
      qint64 wantMs;
    };
    const Case cases[] = {
        {429, "7", 7000},       // rate limited, with a wait
        {503, "30", 30000},     // busy, with a wait
        {503, "99999", 300000}, // an absurd wait is capped
        {503, "", 0},           // no header: the usual wait applies
        {503, "soon", 0},       // not a number of seconds
        {404, "7", 0},          // not a status that asks for a wait
    };
    for (const Case &c : cases) {
      Server srv;
      srv.body = pattern(4096);
      srv.failStatus = c.status;
      srv.failRetryAfter = c.header;
      QNetworkAccessManager nam;
      HttpRangeReader rd(&nam, nullptr, srv.url(), "test");
      Got g;
      rd.read(0, 100, into(g));
      QTRY_VERIFY_WITH_TIMEOUT(g.done, 10000);
      QVERIFY(!g.r.ok);
      QVERIFY2(g.r.retryAfterMs == c.wantMs,
               qPrintable(QStringLiteral("%1 '%2': %3")
                              .arg(c.status)
                              .arg(QString::fromLatin1(c.header))
                              .arg(g.r.retryAfterMs)));
    }
  }

  void anUnreachableServerFailsWithoutACache() {
    QNetworkAccessManager nam;
    HttpRangeReader rd(&nam, nullptr, QUrl("http://127.0.0.1:1/x.pmtiles"),
                       "test");
    Got g;
    rd.read(0, 100, into(g));
    QTRY_VERIFY_WITH_TIMEOUT(g.done,
                             5000); // the reader gives up in about a second
    QVERIFY(!g.r.ok);
  }

  // A refused connection must fail well before the reader's own 15 s timeout
  // (on macOS Qt's network stack does not report it, so it used to take that
  // long, and a stale cached copy waited the same).
  void aRefusedConnectionFailsFast() {
    QNetworkAccessManager nam;
    HttpRangeReader rd(&nam, nullptr, QUrl("http://127.0.0.1:1/x.pmtiles"),
                       "test");
    Got g;
    QElapsedTimer t;
    t.start();
    rd.read(0, 100, into(g));
    QTRY_VERIFY_WITH_TIMEOUT(g.done, 5000);
    QVERIFY(!g.r.ok);
    QVERIFY2(t.elapsed() < 5000, qPrintable(QString::number(t.elapsed())));
  }

  // The probe must not cut off a server that is alive and only slow.
  void aSlowServerIsNotCutOff() {
    Server srv;
    srv.body = pattern(4096);
    srv.delayMs = 2500;
    QNetworkAccessManager nam;
    HttpRangeReader rd(&nam, nullptr, srv.url(), "test");
    Got g;
    rd.read(0, 100, into(g));
    QTRY_VERIFY_WITH_TIMEOUT(g.done, 10000);
    QVERIFY2(g.r.ok, qPrintable(g.r.error));
    QCOMPARE(g.r.data, srv.body.left(100));
  }

  void aResetWhileTheCacheIsBeingReadDropsThatAnswer() {
    Server srv;
    srv.body = pattern(5000);
    srv.cacheControl =
        "max-age=3600"; // fresh in the cache after the first read
    QTemporaryDir t;
    AsyncTileCache cache(t.path(), 1 << 20);
    QNetworkAccessManager nam;
    HttpRangeReader rd(&nam, &cache, srv.url(), "test");
    Got h, g0;
    rd.readHead(into(h));
    QTRY_VERIFY(h.done);
    rd.read(100, 20, into(g0));
    QTRY_VERIFY(g0.done);
    // Asked again (a fresh cache hit, answered later) and reset in between:
    // the hit is of the archive before the reset and must not be served.
    Got g;
    rd.read(100, 20, into(g));
    rd.reset();
    QTRY_VERIFY(g.done);
    QVERIFY(!g.r.ok);
    // The same for a request that goes to the network.
    Got n;
    rd.read(900, 20, into(n));
    rd.reset();
    QTRY_VERIFY(n.done);
    QVERIFY(!n.r.ok);
    // After the reset the reader works again from the server's head.
    Got h2, g2;
    rd.readHead(into(h2));
    QTRY_VERIFY(h2.done);
    QVERIFY(h2.r.ok);
    rd.read(100, 20, into(g2));
    QTRY_VERIFY(g2.done);
    QVERIFY(g2.r.ok);
    QCOMPARE(g2.r.data, srv.body.mid(100, 20));
  }

  void aReaderDestroyedWhileItsCacheReadIsQueuedIsNotAnswered() {
    Server srv;
    srv.body = pattern(5000);
    QTemporaryDir t;
    AsyncTileCache cache(t.path(), 1 << 20);
    QNetworkAccessManager nam;
    Got g;
    {
      HttpRangeReader rd(&nam, &cache, srv.url(), "test");
      rd.read(100, 20, into(g));
    } // gone before the cache answers
    cache.flush();
    QTest::qWait(100); // a queued answer would be delivered by now
    QVERIFY(!g.done);
  }

  void aStaleCopyServesWhenTheServerIsGone() {
    QTemporaryDir t;
    AsyncTileCache cache(t.path(), 1 << 20);
    TileCache::Meta m;
    m.storedMs = 1;
    m.expiresMs = 2; // long stale
    m.etag = "\"v1\"";
    cache.put("http://127.0.0.1:1/x.pmtiles@#0+100", QByteArray(100, 'z'), m);
    QNetworkAccessManager nam;
    HttpRangeReader rd(&nam, &cache, QUrl("http://127.0.0.1:1/x.pmtiles"),
                       "test");
    Got g;
    rd.read(0, 100, into(g));
    QTRY_VERIFY_WITH_TIMEOUT(g.done,
                             5000); // the reader gives up in about a second
    QVERIFY(g.r.ok);
    QCOMPARE(g.r.data, QByteArray(100, 'z'));
  }
};

QTEST_MAIN(TstHttpRangeReader)
#include "tst_http_range_reader.moc"
