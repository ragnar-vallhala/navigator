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
// The map panel when its own archive host is down: the hybrid Street layer is
// drawn from the outside layer, one probe goes to the archive when its wait is
// over, and an answer brings the archive back. Run against two local servers
// (the archive, and the Esri tiles), so no real map server is used.

#include "PmTiles.h"
#include "ui/widgets/MapWidget.h"

#include <QApplication>
#include <QBuffer>
#include <QCoreApplication>
#include <QHash>
#include <QHostAddress>
#include <QImage>
#include <QStandardPaths>
#include <QTcpServer>
#include <QTcpSocket>
#include <QWheelEvent>
#include <QtTest>
#include <algorithm>
#include <cstring>

using namespace pmtiles;

namespace {

QByteArray solidPng(const QColor &c) {
  QImage img(256, 256, QImage::Format_RGB32);
  img.fill(c);
  QByteArray b;
  QBuffer buf(&b);
  buf.open(QIODevice::WriteOnly);
  img.save(&buf, "PNG");
  return b;
}

void putVarint(QByteArray &b, uint64_t v) {
  while (v >= 0x80) {
    b.append(char((v & 0x7F) | 0x80));
    v >>= 7;
  }
  b.append(char(v));
}

QByteArray encodeDir(const Directory &d) {
  QByteArray b;
  putVarint(b, uint64_t(d.size()));
  uint64_t last = 0;
  for (const auto &e : d) {
    putVarint(b, e.tileId - last);
    last = e.tileId;
  }
  for (const auto &e : d)
    putVarint(b, e.runLength);
  for (const auto &e : d)
    putVarint(b, e.length);
  for (const auto &e : d)
    putVarint(b, e.offset + 1);
  return b;
}

void put64(QByteArray &b, int at, uint64_t v) {
  for (int i = 0; i < 8; ++i)
    b[at + i] = char((v >> (8 * i)) & 0xFF);
}

// A PMTiles archive (z13, PNG tiles) holding the same tile for every tile in
// a square around (cx, cy). Layout: header, root directory, tile data.
QByteArray buildArchive(int cx, int cy, int radius, const QByteArray &png,
                        qint64 &dataStart) {
  Directory dir;
  for (int dx = -radius; dx <= radius; ++dx)
    for (int dy = -radius; dy <= radius; ++dy) {
      Entry e;
      e.tileId = tileId(13, uint32_t(cx + dx), uint32_t(cy + dy));
      e.offset = 0;
      e.length = uint32_t(png.size());
      e.runLength = 1;
      dir.push_back(e);
    }
  std::sort(dir.begin(), dir.end(),
            [](const Entry &a, const Entry &b) { return a.tileId < b.tileId; });
  const QByteArray root = encodeDir(dir);
  QByteArray h(kHeaderBytes, 0);
  std::memcpy(h.data(), "PMTiles", 7);
  h[7] = 3;
  put64(h, 8, kHeaderBytes);
  put64(h, 16, uint64_t(root.size()));
  put64(h, 24, uint64_t(kHeaderBytes + root.size())); // empty metadata
  put64(h, 32, 0);
  put64(h, 40, uint64_t(kHeaderBytes + root.size())); // no leaves
  put64(h, 48, 0);
  put64(h, 56, uint64_t(kHeaderBytes + root.size()));
  put64(h, 64, uint64_t(png.size()));
  h[97] = 1; // directories plain
  h[98] = 1; // tiles plain
  h[99] = 2; // png
  h[100] = 0;
  h[101] = 13;
  dataStart = kHeaderBytes + root.size();
  return h + root + png;
}

// Serves the archive with Range. In tileReadsFail mode the header and the
// directory are still served, but a read of the tile data is answered 503.
class ArchiveServer : public QObject {
public:
  ArchiveServer(const QByteArray &body, qint64 dataStart)
      : m_body(body), m_dataStart(dataStart) {
    connect(&m_srv, &QTcpServer::newConnection, this, [this] {
      while (QTcpSocket *s = m_srv.nextPendingConnection()) {
        connect(s, &QTcpSocket::readyRead, this, [this, s] { onData(s); });
        connect(s, &QTcpSocket::disconnected, s, &QObject::deleteLater);
      }
    });
  }
  bool listen() { return m_srv.listen(QHostAddress::LocalHost, 0); }
  QString url() const {
    return QStringLiteral("http://127.0.0.1:%1/a.pmtiles")
        .arg(m_srv.serverPort());
  }
  bool tileReadsFail = true;
  int retryAfterSec = 0; // sent with the 503 when above 0
  int tileReads() const { return m_tileReads; }

private:
  void onData(QTcpSocket *s) {
    m_buf[s].append(s->readAll());
    if (!m_buf[s].contains("\r\n\r\n"))
      return;
    const QByteArray req = m_buf.take(s);
    QByteArray range;
    for (const QByteArray &line : req.split('\n')) {
      const QByteArray l = line.trimmed();
      if (l.toLower().startsWith("range:"))
        range = l.mid(6).trimmed();
    }
    const QList<QByteArray> p = range.mid(6).split('-');
    const qint64 a = p.size() > 0 ? p[0].toLongLong() : 0;
    const qint64 b = std::min<qint64>(p.size() > 1 ? p[1].toLongLong() : 0,
                                      m_body.size() - 1);
    const bool tile = a >= m_dataStart;
    if (tile)
      ++m_tileReads;
    if (tile && tileReadsFail) {
      s->write(
          "HTTP/1.1 503 Service Unavailable\r\n" +
          (retryAfterSec > 0
               ? "Retry-After: " + QByteArray::number(retryAfterSec) + "\r\n"
               : QByteArray()) +
          "Content-Length: 0\r\n"
          "Cache-Control: no-store\r\nConnection: close\r\n\r\n");
    } else {
      const QByteArray out = m_body.mid(int(a), int(b - a + 1));
      s->write("HTTP/1.1 206 Partial Content\r\nETag: \"v1\"\r\n"
               "Cache-Control: no-store\r\nContent-Range: bytes " +
               QByteArray::number(a) + "-" + QByteArray::number(b) + "/" +
               QByteArray::number(m_body.size()) +
               "\r\nContent-Length: " + QByteArray::number(out.size()) +
               "\r\nConnection: close\r\n\r\n" + out);
    }
    s->disconnectFromHost();
  }

  QTcpServer m_srv;
  QByteArray m_body;
  qint64 m_dataStart;
  QHash<QTcpSocket *, QByteArray> m_buf;
  int m_tileReads = 0;
};

// Esri's tiles: one solid colour for every tile. On another loopback address
// than the archive: the map keeps a server's trouble per host name, and an
// answer from the Esri host must not end the archive host's.
class EsriServer : public QObject {
public:
  explicit EsriServer(const QByteArray &png) : m_png(png) {
    connect(&m_srv, &QTcpServer::newConnection, this, [this] {
      while (QTcpSocket *s = m_srv.nextPendingConnection()) {
        connect(s, &QTcpSocket::readyRead, this, [this, s] {
          m_buf[s].append(s->readAll());
          if (!m_buf[s].contains("\r\n\r\n"))
            return;
          m_buf.remove(s);
          s->write("HTTP/1.1 200 OK\r\nContent-Type: image/png\r\n"
                   "Content-Length: " +
                   QByteArray::number(m_png.size()) +
                   "\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n" +
                   m_png);
          s->disconnectFromHost();
        });
        connect(s, &QTcpSocket::disconnected, s, &QObject::deleteLater);
      }
    });
  }
  bool listen() {
    return m_srv.listen(QHostAddress(QStringLiteral("127.0.0.2")), 0);
  }
  QString urlTemplate() const {
    return QStringLiteral("http://127.0.0.2:%1/{z}/{y}/{x}.png")
        .arg(m_srv.serverPort());
  }

private:
  QTcpServer m_srv;
  QByteArray m_png;
  QHash<QTcpSocket *, QByteArray> m_buf;
};

// Share of the widget's pixels that are `c` (a solid-colour tile).
double share(MapWidget &w, const QColor &c) {
  const QImage img = w.grab().toImage();
  qint64 n = 0;
  for (int y = 0; y < img.height(); ++y)
    for (int x = 0; x < img.width(); ++x) {
      const QColor p = img.pixelColor(x, y);
      if (std::abs(p.red() - c.red()) < 40 &&
          std::abs(p.green() - c.green()) < 40 &&
          std::abs(p.blue() - c.blue()) < 40)
        ++n;
    }
  return double(n) / double(img.width() * img.height());
}

const QColor kArchive(200, 30, 30); // our archive's tiles: red
const QColor kEsri(30, 30, 200);    // Esri's tiles: blue

} // namespace

class TstMapArchiveDown : public QObject {
  Q_OBJECT
private slots:
  void initTestCase() {
    QStandardPaths::setTestModeEnabled(true);
    QCoreApplication::setOrganizationName(QStringLiteral("navigator-test"));
    QCoreApplication::setApplicationName(
        QStringLiteral("tst_map_archive_down"));
  }

  // The archive host fails: Street is drawn from Esri. When its wait is over
  // exactly one tile is asked of it (not one for every tile on screen); once
  // it answers, the archive is drawn again.
  void aDownArchiveFallsBackToEsriAndComesBack() {
    // Jammu (the start) at z13.
    const double n = double(1 << 13);
    const double pi = 3.14159265358979323846;
    const int cx = int((74.8959 + 180.0) / 360.0 * n);
    const int cy =
        int((1.0 - std::asinh(std::tan(32.8037 * pi / 180.0)) / pi) / 2.0 * n);
    qint64 dataStart = 0;
    const QByteArray body =
        buildArchive(cx, cy, 3, solidPng(kArchive), dataStart);
    ArchiveServer arch(body, dataStart);
    EsriServer esri(solidPng(kEsri));
    QVERIFY(arch.listen());
    QVERIFY(esri.listen());
    qputenv("NAVIGATOR_MAP_ARCHIVE_URL", arch.url().toUtf8());
    qputenv("NAVIGATOR_ESRI_TILE_URL", esri.urlTemplate().toUtf8());
    qputenv("NAVIGATOR_ESRI_API_KEY", "test-key");
    MapWidget w;
    w.resize(420, 320);
    w.show();
    QVERIFY(QTest::qWaitForWindowExposed(&w));
    const QPointF at(w.width() / 2.0, w.height() / 2.0);
    for (int i = 0; i < 2; ++i) { // z15 to z13, where the archive is used
      QWheelEvent e(at, w.mapToGlobal(at), QPoint(), QPoint(0, -120),
                    Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
      QApplication::sendEvent(&w, &e);
    }
    QCOMPARE(w.zoom(), 13);

    // 1. Every tile read fails: after a run of failures Esri fills the map.
    QTRY_VERIFY_WITH_TIMEOUT(share(w, kEsri) > 0.4, 15000);
    QVERIFY(share(w, kArchive) < 0.05);

    // 2. When the wait is over one probe goes out, not one per visible tile.
    // First the reads of the opening burst, still arriving, are over.
    int seen = -1;
    for (int quiet = 0; quiet < 5;) {
      QTest::qWait(100);
      quiet = arch.tileReads() == seen ? quiet + 1 : 0;
      seen = arch.tileReads();
    }
    const int before = arch.tileReads();
    QTRY_VERIFY_WITH_TIMEOUT(arch.tileReads() > before, 10000);
    QTest::qWait(400); // anything else queued with it would arrive by now
    QCOMPARE(arch.tileReads() - before, 1);
    QVERIFY(share(w, kEsri) > 0.4); // still Esri while it keeps failing

    // 3. The archive answers: at the next probe it is drawn again.
    arch.tileReadsFail = false;
    QTRY_VERIFY_WITH_TIMEOUT(share(w, kArchive) > 0.4, 15000);

    qunsetenv("NAVIGATOR_MAP_ARCHIVE_URL");
    qunsetenv("NAVIGATOR_ESRI_TILE_URL");
    qunsetenv("NAVIGATOR_ESRI_API_KEY");
  }

  // A 503 with Retry-After on the archive's tile reads: the archive host is
  // left alone for the wait it asks (the tile path already did this), not
  // asked again after the usual second or two.
  void aRetryAfterFromTheArchiveIsHonoured() {
    const double n = double(1 << 13);
    const double pi = 3.14159265358979323846;
    const int cx = int((74.8959 + 180.0) / 360.0 * n);
    const int cy =
        int((1.0 - std::asinh(std::tan(32.8037 * pi / 180.0)) / pi) / 2.0 * n);
    qint64 dataStart = 0;
    const QByteArray body =
        buildArchive(cx, cy, 3, solidPng(kArchive), dataStart);
    ArchiveServer arch(body, dataStart);
    arch.retryAfterSec = 6;
    EsriServer esri(solidPng(kEsri));
    QVERIFY(arch.listen());
    QVERIFY(esri.listen());
    qputenv("NAVIGATOR_MAP_ARCHIVE_URL", arch.url().toUtf8());
    qputenv("NAVIGATOR_ESRI_TILE_URL", esri.urlTemplate().toUtf8());
    qputenv("NAVIGATOR_ESRI_API_KEY", "test-key");
    MapWidget w;
    w.resize(420, 320);
    w.show();
    QVERIFY(QTest::qWaitForWindowExposed(&w));
    const QPointF at(w.width() / 2.0, w.height() / 2.0);
    for (int i = 0; i < 2; ++i) {
      QWheelEvent e(at, w.mapToGlobal(at), QPoint(), QPoint(0, -120),
                    Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
      QApplication::sendEvent(&w, &e);
    }
    QCOMPARE(w.zoom(), 13);
    QTRY_VERIFY_WITH_TIMEOUT(arch.tileReads() >= 1, 10000);
    // The opening burst is over (nothing new for half a second).
    int seen = -1;
    for (int quiet = 0; quiet < 5;) {
      QTest::qWait(100);
      quiet = arch.tileReads() == seen ? quiet + 1 : 0;
      seen = arch.tileReads();
    }
    const int burst = arch.tileReads();
    QTest::qWait(3000); // inside the 6 s asked for; the usual wait is 1-4 s
    QCOMPARE(arch.tileReads(), burst);
    // The archive counts as down while it asked for the wait: the tiles in view
    // come from the outside layer, not holes.
    QTRY_VERIFY_WITH_TIMEOUT(share(w, kEsri) > 0.4, 5000);
    QVERIFY(share(w, kArchive) < 0.05);
    // After the wait, one probe is asked; once it answers the archive is back.
    arch.tileReadsFail = false;
    QTRY_VERIFY_WITH_TIMEOUT(arch.tileReads() > burst, 10000);
    QTRY_VERIFY_WITH_TIMEOUT(share(w, kArchive) > 0.4, 15000);

    qunsetenv("NAVIGATOR_MAP_ARCHIVE_URL");
    qunsetenv("NAVIGATOR_ESRI_TILE_URL");
    qunsetenv("NAVIGATOR_ESRI_API_KEY");
  }
};

QTEST_MAIN(TstMapArchiveDown)
#include "tst_map_archive_down.moc"
