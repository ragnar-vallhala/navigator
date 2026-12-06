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
// The hybrid map layers and the Esri API key. The keyed Esri tile server is
// replaced by a local one (NAVIGATOR_ESRI_TILE_URL), so no real server is used
// and the key is a made-up one. What is checked: the key travels to the tile
// server (that is what it is for), and it appears nowhere the user or a log
// could see it: not in the map's error text, whether the server answers with
// something that is not a tile or with an error that quotes the request URL.

#include "MapLayers.h"
#include "ui/widgets/MapWidget.h"

#include <QBuffer>
#include <QCoreApplication>
#include <QImage>
#include <QHash>
#include <QHostAddress>
#include <QHelpEvent>
#include <QStandardPaths>
#include <QTcpServer>
#include <QTcpSocket>
#include <QToolTip>
#include <QtTest>

namespace {

const char *const kKey = "TESTKEY-abc123_def.456";

// A tile server on localhost that answers every request the same way.
class OneAnswerServer : public QObject {
public:
  // `status` 200 sends a JSON body (what a keyed host sends for a bad key);
  // anything else sends that status with no body.
  explicit OneAnswerServer(int status) : m_status(status) {
    connect(&m_srv, &QTcpServer::newConnection, this, [this] {
      while (QTcpSocket *s = m_srv.nextPendingConnection()) {
        connect(s, &QTcpSocket::readyRead, this, [this, s] { onData(s); });
        connect(s, &QTcpSocket::disconnected, s, &QObject::deleteLater);
      }
    });
  }
  ~OneAnswerServer() override {
    qDeleteAll(m_srv.findChildren<QTcpSocket *>());
  }
  bool listen() { return m_srv.listen(QHostAddress::LocalHost, 0); }
  QString urlTemplate() const {
    return QStringLiteral("http://127.0.0.1:%1/tile/{z}/{y}/{x}?token={key}")
        .arg(m_srv.serverPort());
  }
  const QStringList &paths() const { return m_paths; }
  int maxHitsOfATile() const {
    int m = 0;
    for (const int h : m_hits)
      m = std::max(m, h);
    return m;
  }

private:
  void onData(QTcpSocket *s) {
    m_buf[s].append(s->readAll());
    if (m_buf[s].indexOf("\r\n\r\n") < 0)
      return;
    const QList<QByteArray> line = m_buf[s].split('\n').first().split(' ');
    m_buf.remove(s);
    const QString path =
        line.size() > 1 ? QString::fromLatin1(line[1]) : QString();
    m_paths.append(path);
    ++m_hits[path];
    if (m_status == 201) { // a 512 px solid red PNG (Esri's static tiles)
      QImage img(512, 512, QImage::Format_RGB32);
      img.fill(QColor(200, 30, 30));
      QByteArray png;
      QBuffer buf(&png);
      buf.open(QIODevice::WriteOnly);
      img.save(&buf, "PNG");
      s->write("HTTP/1.1 200 OK\r\nContent-Type: image/png\r\n"
               "Content-Length: " +
               QByteArray::number(png.size()) +
               "\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n" +
               png);
    } else if (m_status == 200) {
      const QByteArray body =
          R"({"error":{"code":498,"message":"Invalid token."}})";
      s->write("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n"
               "Content-Length: " +
               QByteArray::number(body.size()) +
               "\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n" +
               body);
    } else {
      s->write("HTTP/1.1 " + QByteArray::number(m_status) +
               " Server Error\r\nContent-Length: 0\r\n"
               "Cache-Control: no-store\r\nConnection: close\r\n\r\n");
    }
    s->disconnectFromHost();
  }

  QTcpServer m_srv;
  QHash<QTcpSocket *, QByteArray> m_buf;
  QHash<QString, int> m_hits;
  QStringList m_paths;
  int m_status;
};

// True when the middle of the widget (clear of the buttons on top) is nearly
// all the server's red.
bool mostlyRed(MapWidget &w) {
  const QImage img = w.grab().toImage();
  qint64 red = 0;
  const int top = 60, bottom = img.height() - 60;
  for (int y = top; y < bottom; y++) {
    for (int x = 0; x < img.width(); x++) {
      const QColor c = img.pixelColor(x, y);
      if (c.red() > 180 && c.green() < 60 && c.blue() < 60)
        red += 1;
    }
  }
  const qint64 all = qint64(img.width()) * (bottom - top);
  return red * 10 > all * 9;
}

} // namespace

class TstMapHybrid : public QObject {
  Q_OBJECT
private slots:
  void initTestCase() {
    QStandardPaths::setTestModeEnabled(true);
    QCoreApplication::setOrganizationName(QStringLiteral("navigator-test"));
    QCoreApplication::setApplicationName(QStringLiteral("tst_map_hybrid"));
  }
  void cleanup() {
    qunsetenv("NAVIGATOR_ESRI_API_KEY");
    qunsetenv("NAVIGATOR_ESRI_TILE_URL");
    qunsetenv("NAVIGATOR_MAP_TILE_URL");
  }

  // Satellite at the start view (Jammu, z15) is deeper than the archive, so
  // it is drawn from Esri: the key goes in the request.
  void theKeyIsSentToTheTileServer() {
    OneAnswerServer srv(200);
    QVERIFY(srv.listen());
    qputenv("NAVIGATOR_ESRI_API_KEY", kKey);
    qputenv("NAVIGATOR_ESRI_TILE_URL", srv.urlTemplate().toUtf8());
    MapWidget w;
    w.setBaseLayer(maplayers::findBase("satellite-india"));
    w.resize(420, 320);
    w.show();
    QVERIFY(QTest::qWaitForWindowExposed(&w));
    QTRY_VERIFY_WITH_TIMEOUT(srv.paths().size() >= 1, 10000);
    for (const QString &p : srv.paths()) {
      QVERIFY2(p.startsWith("/tile/15/"), qPrintable(p));
      QVERIFY2(p.endsWith(QStringLiteral("token=") + kKey), qPrintable(p));
    }
  }

  // A 200 with a JSON body (a bad key on the real keyed host) is not a tile:
  // it is a failed tile, said so without the key, and not asked for again at
  // once.
  void aJsonAnswerIsAFailedTileAndTheErrorHasNoKey() {
    OneAnswerServer srv(200);
    QVERIFY(srv.listen());
    qputenv("NAVIGATOR_ESRI_API_KEY", kKey);
    qputenv("NAVIGATOR_ESRI_TILE_URL", srv.urlTemplate().toUtf8());
    MapWidget w;
    w.setBaseLayer(maplayers::findBase("satellite-india"));
    w.resize(420, 320);
    w.show();
    QVERIFY(QTest::qWaitForWindowExposed(&w));
    QTRY_VERIFY_WITH_TIMEOUT(!w.tileError().isEmpty(), 10000);
    QVERIFY(!w.tileError().contains(kKey));
    QVERIFY(w.tileError().contains("decoded"));
    QTest::qWait(2500); // longer than the first transient retry (1 s)
    QCOMPARE(srv.maxHitsOfATile(), 1);
  }

  // Qt's own error text for a failed request quotes the URL, key included.
  void anErrorThatQuotesTheUrlHasNoKey() {
    OneAnswerServer srv(500);
    QVERIFY(srv.listen());
    qputenv("NAVIGATOR_ESRI_API_KEY", kKey);
    qputenv("NAVIGATOR_ESRI_TILE_URL", srv.urlTemplate().toUtf8());
    MapWidget w;
    w.setBaseLayer(maplayers::findBase("satellite-india"));
    w.resize(420, 320);
    w.show();
    QVERIFY(QTest::qWaitForWindowExposed(&w));
    QTRY_VERIFY_WITH_TIMEOUT(!w.tileError().isEmpty(), 10000);
    // Qt names the URL in this error: the key must have been masked.
    QVERIFY2(w.tileError().contains("127.0.0.1") ||
                 w.tileError().contains("Server Error"),
             qPrintable(w.tileError()));
    QVERIFY2(!w.tileError().contains(kKey), qPrintable(w.tileError()));
  }

  // Esri's street tiles are 512 px: one fills the 256 px slot of the grid.
  void aBigTileFillsItsSlot() {
    OneAnswerServer srv(201);
    QVERIFY(srv.listen());
    qputenv("NAVIGATOR_ESRI_API_KEY", kKey);
    qputenv("NAVIGATOR_ESRI_TILE_URL", srv.urlTemplate().toUtf8());
    MapWidget w;
    w.setBaseLayer(maplayers::findBase("street-india"));
    w.resize(420, 320);
    w.show();
    QVERIFY(QTest::qWaitForWindowExposed(&w));
    QTRY_VERIFY_WITH_TIMEOUT(mostlyRed(w), 15000);
  }

  // The long Esri credit is cut to two lines; its full text is the tooltip
  // over it, and over nothing else.
  void aCutCreditHasItsFullTextAsATooltip() {
    OneAnswerServer srv(201);
    QVERIFY(srv.listen());
    qputenv("NAVIGATOR_ESRI_API_KEY", kKey);
    qputenv("NAVIGATOR_ESRI_TILE_URL", srv.urlTemplate().toUtf8());
    MapWidget w;
    w.setBaseLayer(maplayers::findBase("street-india"));
    w.resize(420, 320);
    w.show();
    QVERIFY(QTest::qWaitForWindowExposed(&w));
    QTRY_VERIFY_WITH_TIMEOUT(mostlyRed(w), 15000); // tiles drawn: Esri credit
    const QPoint onCredit(w.width() - 30, w.height() - 8);
    // A real hover (no buttons) shows the tooltip without mouse tracking.
    QTest::mouseMove(&w, QPoint(10, 10));
    QTest::mouseMove(&w, onCredit);
    QTRY_VERIFY_WITH_TIMEOUT(QToolTip::isVisible(), 5000);
    QToolTip::hideText();
    QHelpEvent over(QEvent::ToolTip, onCredit, w.mapToGlobal(onCredit));
    QCoreApplication::sendEvent(&w, &over);
    QVERIFY(QToolTip::isVisible());
    QVERIFY2(
        QToolTip::text().contains("Powered by Esri | Sources: Esri, TomTom"),
        qPrintable(QToolTip::text()));
    QVERIFY(QToolTip::text().contains("GIS User Community"));
    // Over the map elsewhere there is none.
    const QPoint onMap(60, 160);
    QHelpEvent away(QEvent::ToolTip, onMap, w.mapToGlobal(onMap));
    QCoreApplication::sendEvent(&w, &away);
    QTRY_VERIFY_WITH_TIMEOUT(!QToolTip::isVisible(),
                             3000); // hides after a beat
  }

  // A key that cannot be one (white space inside) is no key: the keyed
  // template is not used and nothing is sent to the keyed server.
  void anUnusableKeyIsNotSent() {
    OneAnswerServer srv(200);
    QVERIFY(srv.listen());
    qputenv("NAVIGATOR_ESRI_API_KEY", "two words");
    qputenv("NAVIGATOR_ESRI_TILE_URL", srv.urlTemplate().toUtf8());
    // Street (no key) draws OpenStreetMap deeper than the archive: point that
    // at the same local server so the check needs no network.
    qputenv("NAVIGATOR_MAP_TILE_URL",
            srv.urlTemplate().replace("?token={key}", "").toUtf8());
    MapWidget w;
    w.setBaseLayer(maplayers::findBase("street-india"));
    w.resize(420, 320);
    w.show();
    QVERIFY(QTest::qWaitForWindowExposed(&w));
    QTRY_VERIFY_WITH_TIMEOUT(srv.paths().size() >= 1, 10000);
    for (const QString &p : srv.paths())
      QVERIFY2(!p.contains("token"), qPrintable(p));
  }
};

QTEST_MAIN(TstMapHybrid)
#include "tst_map_hybrid.moc"
