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
// The map panel's tile retry. A tile whose fetch failed (the server dropped the
// connection) left a hole that stayed until something repainted the map; it is
// now asked for again on its own, after a growing wait. Run against a local
// tile server that drops the first request of every tile, so no real map
// server is used.

#include "TileRetry.h"
#include "ui/widgets/MapWidget.h"

#include <QBuffer>
#include <QCoreApplication>
#include <QHash>
#include <QHostAddress>
#include <QImage>
#include <QStandardPaths>
#include <QTcpServer>
#include <QTcpSocket>
#include <QtTest>

namespace {

// A tile server on localhost. The first `dropFirst` requests of every tile
// path are answered by closing the connection (what an HTTP/2 "Connection
// closed" looks like to the client); the rest get a solid red PNG, or a 404
// when `notFound` is set.
class TileServer : public QObject {
public:
  TileServer(int dropFirst, bool notFound = false, int retryAfterSec = 0)
      : m_dropFirst(dropFirst), m_notFound(notFound),
        m_retryAfter(retryAfterSec) {
    QImage img(256, 256, QImage::Format_RGB32);
    img.fill(QColor(200, 30, 30));
    QBuffer buf(&m_png);
    buf.open(QIODevice::WriteOnly);
    img.save(&buf, "PNG");
    connect(&m_srv, &QTcpServer::newConnection, this, [this] {
      while (QTcpSocket *s = m_srv.nextPendingConnection()) {
        connect(s, &QTcpSocket::readyRead, this, [this, s] { onData(s); });
        connect(s, &QTcpSocket::disconnected, s, &QObject::deleteLater);
      }
    });
  }
  bool listen() { return m_srv.listen(QHostAddress::LocalHost, 0); }
  QString urlTemplate() const {
    return QStringLiteral("http://127.0.0.1:%1/{z}/{x}/{y}.png")
        .arg(m_srv.serverPort());
  }
  int totalRequests() const {
    int n = 0;
    for (const int h : m_hits)
      n += h;
    return n;
  }
  int distinctTiles() const { return m_hits.size(); }
  int maxHitsOfATile() const {
    int m = 0;
    for (const int h : m_hits)
      m = std::max(m, h);
    return m;
  }

private:
  void onData(QTcpSocket *s) {
    m_buf[s].append(s->readAll());
    const int end = m_buf[s].indexOf("\r\n\r\n");
    if (end < 0)
      return;
    const QList<QByteArray> line =
        m_buf[s].left(end).split('\n').first().split(' ');
    m_buf.remove(s);
    const QString path =
        line.size() > 1 ? QString::fromLatin1(line[1]) : QString();
    const int n = ++m_hits[path];
    if (n <= m_dropFirst) {
      s->disconnectFromHost(); // no answer at all
      return;
    }
    if (m_retryAfter > 0) { // rate limited, with the wait the server asks
      s->write("HTTP/1.1 429 Too Many Requests\r\nRetry-After: " +
               QByteArray::number(m_retryAfter) +
               "\r\nContent-Length: 0\r\nCache-Control: no-store\r\n"
               "Connection: close\r\n\r\n");
    } else if (m_notFound) {
      s->write("HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\n"
               "Cache-Control: no-store\r\nConnection: close\r\n\r\n");
    } else {
      s->write("HTTP/1.1 200 OK\r\nContent-Type: image/png\r\n"
               "Content-Length: " +
               QByteArray::number(m_png.size()) +
               "\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n");
      s->write(m_png);
    }
    s->disconnectFromHost();
  }

  QTcpServer m_srv;
  QByteArray m_png;
  QHash<QString, int> m_hits;
  QHash<QTcpSocket *, QByteArray> m_buf;
  int m_dropFirst;
  bool m_notFound;
  int m_retryAfter;
};

// Share of the widget's pixels that are the server's red.
double redShare(MapWidget &w) {
  const QImage img = w.grab().toImage();
  qint64 red = 0;
  for (int y = 0; y < img.height(); ++y)
    for (int x = 0; x < img.width(); ++x) {
      const QColor c = img.pixelColor(x, y);
      if (c.red() > 180 && c.green() < 60 && c.blue() < 60)
        ++red;
    }
  return double(red) / double(img.width() * img.height());
}

} // namespace

class TstMapTileRetry : public QObject {
  Q_OBJECT
private slots:
  void initTestCase() {
    // Settings and the tile cache go to the test locations, not the user's.
    QStandardPaths::setTestModeEnabled(true);
    QCoreApplication::setOrganizationName(QStringLiteral("navigator-test"));
    QCoreApplication::setApplicationName(QStringLiteral("tst_map_tile_retry"));
  }

  // --- the wait rules ------------------------------------------------------
  void transientFailuresBackOffThenStop() {
    using tileretry::delayMs;
    QCOMPARE(delayMs(1, false), 1000LL);
    QCOMPARE(delayMs(2, false), 2000LL);
    QCOMPARE(delayMs(3, false), 4000LL);
    QCOMPARE(delayMs(4, false), 8000LL);
    QCOMPARE(delayMs(5, false), 16000LL);
    QCOMPARE(delayMs(6, false), tileretry::kMaxMs);
    QCOMPARE(delayMs(1000, false), tileretry::kMaxMs);
  }
  void aBadCountCountsAsTheFirstFailure() {
    QCOMPARE(tileretry::delayMs(0, false), tileretry::kFirstMs);
    QCOMPARE(tileretry::delayMs(-7, false), tileretry::kFirstMs);
  }
  void aTileThatWillNotGetBetterWaitsTheLongest() {
    for (const int n : {1, 2, 9})
      QCOMPARE(tileretry::delayMs(n, true), tileretry::kMaxMs);
  }
  void theWaitNeverShrinksAndNeverPassesTheMaximum() {
    long long prev = 0;
    for (int n = 1; n < 40; ++n) {
      const long long d = tileretry::delayMs(n, false);
      QVERIFY(d >= prev);
      QVERIFY(d <= tileretry::kMaxMs);
      prev = d;
    }
  }

  // --- the widget ----------------------------------------------------------
  // The hole: every tile fails once; nothing touches the map afterwards. The
  // tiles must come in on their own.
  void tilesThatFailOnceFillInWithoutAnyInput() {
    // Qt itself sends a request again, twice, when the connection closes before
    // any answer, so the first request and both resends are dropped for the
    // failure to reach the map.
    TileServer srv(/*dropFirst=*/3);
    QVERIFY(srv.listen());
    qputenv("NAVIGATOR_MAP_TILE_URL", srv.urlTemplate().toUtf8());
    MapWidget w;
    w.resize(420, 320);
    w.show();
    QVERIFY(QTest::qWaitForWindowExposed(&w));
    QTRY_VERIFY_WITH_TIMEOUT(redShare(w) > 0.4, 15000);
    // Each tile: three dropped tries (one request, Qt's two resends), then the
    // map's own retry, which is answered.
    QVERIFY(srv.distinctTiles() >= 1);
    QCOMPARE(srv.maxHitsOfATile(), 4);
    qunsetenv("NAVIGATOR_MAP_TILE_URL");
  }

  // A server that keeps failing is not asked for every tile every second: after
  // a run of failures the whole server waits.
  void aDeadServerIsAskedLessAndLessOften() {
    TileServer srv(/*dropFirst=*/1000000);
    QVERIFY(srv.listen());
    qputenv("NAVIGATOR_MAP_TILE_URL", srv.urlTemplate().toUtf8());
    MapWidget w;
    w.resize(420, 320);
    w.show();
    QVERIFY(QTest::qWaitForWindowExposed(&w));
    QTest::qWait(10000);
    const int total = srv.totalRequests();
    qInfo() << "requests in 10 s:" << total;
    // Measured here: 12 with the server waiting, 26 with each tile backing
    // off on its own.
    QVERIFY2(total <= 19, qPrintable(QString::number(total)));
    qunsetenv("NAVIGATOR_MAP_TILE_URL");
  }

  // 429 with Retry-After: 3 leaves the server alone for 3 s, not the 1 s or so
  // the usual wait would, and the map then asks again.
  void aRetryAfterIsHonoured() {
    TileServer srv(/*dropFirst=*/0, /*notFound=*/false, /*retryAfterSec=*/3);
    QVERIFY(srv.listen());
    qputenv("NAVIGATOR_MAP_TILE_URL", srv.urlTemplate().toUtf8());
    MapWidget w;
    w.resize(420, 320);
    w.show();
    QVERIFY(QTest::qWaitForWindowExposed(&w));
    QTRY_VERIFY_WITH_TIMEOUT(srv.totalRequests() >= 3, 10000);
    QTest::qWait(300); // the first burst is over
    const int burst = srv.totalRequests();
    QTest::qWait(2000); // inside the 3 s the server asked for
    QCOMPARE(srv.totalRequests(), burst);
    // And after it, the map asks again by itself.
    QTRY_VERIFY_WITH_TIMEOUT(srv.totalRequests() > burst, 6000);
    qunsetenv("NAVIGATOR_MAP_TILE_URL");
  }

  // A tile the server says does not exist is not asked for again at once.
  void aMissingTileIsNotHammered() {
    TileServer srv(/*dropFirst=*/0, /*notFound=*/true);
    QVERIFY(srv.listen());
    qputenv("NAVIGATOR_MAP_TILE_URL", srv.urlTemplate().toUtf8());
    MapWidget w;
    w.resize(420, 320);
    w.show();
    QVERIFY(QTest::qWaitForWindowExposed(&w));
    QTRY_VERIFY_WITH_TIMEOUT(srv.totalRequests() >= 1, 10000);
    QTest::qWait(3500); // far longer than the first transient retry (1 s)
    QCOMPARE(srv.maxHitsOfATile(), 1);
    qunsetenv("NAVIGATOR_MAP_TILE_URL");
  }
};

QTEST_MAIN(TstMapTileRetry)
#include "tst_map_tile_retry.moc"
