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
// The map panel's request order. The tiles at the centre of the view are asked
// for first, and online tiles still in flight for a view that was left (a
// zoom or a pan) are cancelled, so they do not hold the two connection slots
// the tiles now wanted need. Run against a local server that never answers.

#include "WebMercator.h"
#include "ui/widgets/MapWidget.h"

#include <QApplication>
#include <QHostAddress>
#include <QStandardPaths>
#include <QTcpServer>
#include <QTcpSocket>
#include <QWheelEvent>
#include <QtTest>

namespace {

// Reads each request, remembers its path, and holds the connection open.
class HoldServer : public QObject {
public:
  HoldServer() {
    connect(&m_srv, &QTcpServer::newConnection, this, [this] {
      while (QTcpSocket *s = m_srv.nextPendingConnection()) {
        connect(s, &QTcpSocket::readyRead, this, [this, s] {
          m_buf[s].append(s->readAll());
          if (!m_buf[s].contains("\r\n\r\n"))
            return;
          const QList<QByteArray> line =
              m_buf[s].split('\n').first().split(' ');
          m_buf.remove(s);
          if (line.size() > 1)
            m_paths.append(QString::fromLatin1(line[1]));
        });
        connect(s, &QTcpSocket::disconnected, this, [this, s] {
          ++m_closed;
          m_buf.remove(s);
          s->deleteLater();
        });
      }
    });
  }
  // The sockets are the server's children: close them while the members their
  // slots use are still alive.
  ~HoldServer() override { qDeleteAll(m_srv.findChildren<QTcpSocket *>()); }
  bool listen() { return m_srv.listen(QHostAddress::LocalHost, 0); }
  QString urlTemplate() const {
    return QStringLiteral("http://127.0.0.1:%1/{z}/{x}/{y}.png")
        .arg(m_srv.serverPort());
  }
  const QStringList &paths() const { return m_paths; }
  int closed() const { return m_closed; }

private:
  QTcpServer m_srv;
  QStringList m_paths; // in the order they arrived
  QHash<QTcpSocket *, QByteArray> m_buf;
  int m_closed = 0;
};

// Where a request path "/z/x/y.png" is, as the tile's distance in pixels from
// the centre of the view, which is at zoom `w.zoom()`. -1 when it is not at
// that zoom.
double distanceOf(const MapWidget &w, const QString &path) {
  const QStringList p = path.split('/', Qt::SkipEmptyParts);
  if (p.size() != 3 || p[0].toInt() != w.zoom())
    return -1.0;
  const int tx = p[1].toInt(), ty = p[2].section('.', 0, 0).toInt();
  const auto c = webmerc::lonLatToWorld(w.centerLon(), w.centerLat(), w.zoom());
  const double ts = webmerc::kTileSize;
  return std::hypot((tx + 0.5) * ts - c.x, (ty + 0.5) * ts - c.y);
}

// The distance of the second nearest tile to the centre of the view. The
// widget starts as many requests at once as it has free connections (two), and
// which of two requests started together reaches the server first is up to
// the network, so what can be checked is that the two nearest tiles are the
// two asked for, not which of the two comes first.
double secondNearest(const MapWidget &w) {
  const auto c = webmerc::lonLatToWorld(w.centerLon(), w.centerLat(), w.zoom());
  const double ts = webmerc::kTileSize;
  const int cx = int(std::floor(c.x / ts)), cy = int(std::floor(c.y / ts));
  QList<double> d;
  for (int dx = -2; dx <= 2; ++dx)
    for (int dy = -2; dy <= 2; ++dy)
      d.append(
          std::hypot((cx + dx + 0.5) * ts - c.x, (cy + dy + 0.5) * ts - c.y));
  std::sort(d.begin(), d.end());
  return d[1];
}

// The first two requests (from index `from` on) for tiles at the view's zoom.
QStringList firstTwoAtZoom(const MapWidget &w, const QStringList &paths,
                           int from) {
  QStringList out;
  for (int i = from; i < paths.size() && out.size() < 2; ++i)
    if (distanceOf(w, paths[i]) >= 0.0)
      out.append(paths[i]);
  return out;
}

// True when both are different tiles and each is one of the two nearest.
bool areTheTwoNearest(const MapWidget &w, const QStringList &two) {
  return two.size() == 2 && two[0] != two[1] &&
         distanceOf(w, two[0]) <= secondNearest(w) + 1e-6 &&
         distanceOf(w, two[1]) <= secondNearest(w) + 1e-6;
}

} // namespace

class TstMapTileOrder : public QObject {
  Q_OBJECT
private slots:
  void initTestCase() {
    QStandardPaths::setTestModeEnabled(true);
    QCoreApplication::setOrganizationName(QStringLiteral("navigator-test"));
    QCoreApplication::setApplicationName(QStringLiteral("tst_map_tile_order"));
  }

  // The two tiles asked for first are the two nearest the centre of the view,
  // wherever the view starts.
  void theCentreIsAskedForFirst() {
    HoldServer srv;
    QVERIFY(srv.listen());
    qputenv("NAVIGATOR_MAP_TILE_URL", srv.urlTemplate().toUtf8());
    MapWidget w;
    w.resize(420, 320);
    w.show();
    QVERIFY(QTest::qWaitForWindowExposed(&w));
    QTRY_VERIFY_WITH_TIMEOUT(srv.paths().size() >= 2, 10000);
    const QStringList two = firstTwoAtZoom(w, srv.paths(), 0);
    QVERIFY2(areTheTwoNearest(w, two),
             qPrintable(srv.paths().mid(0, 2).join(' ')));
    qunsetenv("NAVIGATOR_MAP_TILE_URL");
  }

  // Both slots are held by requests that never answer. A zoom to a view that
  // wants other tiles must cancel them and ask for the new ones.
  void tilesOfALeftViewAreCancelled() {
    HoldServer srv;
    QVERIFY(srv.listen());
    qputenv("NAVIGATOR_MAP_TILE_URL", srv.urlTemplate().toUtf8());
    MapWidget w;
    w.resize(420, 320);
    w.show();
    QVERIFY(QTest::qWaitForWindowExposed(&w));
    QTRY_VERIFY_WITH_TIMEOUT(srv.paths().size() >= 2, 10000);
    QCOMPARE(srv.closed(), 0);
    const int before = srv.paths().size();
    const QPointF at(w.width() / 2.0, w.height() / 2.0);
    const int zoomBefore = w.zoom();
    for (int i = 0; i < 3; ++i) { // three zoom steps in
      QWheelEvent e(at, w.mapToGlobal(at), QPoint(), QPoint(0, 120),
                    Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
      QApplication::sendEvent(&w, &e);
    }
    QCOMPARE(w.zoom(), zoomBefore + 3);
    QTRY_VERIFY_WITH_TIMEOUT(srv.closed() >= 2, 20000);
    QTRY_VERIFY_WITH_TIMEOUT(srv.paths().size() > before, 20000);
    // The first two tiles asked for in the new view are the two nearest its
    // centre, not the ones at its top-left corner.
    QTRY_VERIFY_WITH_TIMEOUT(firstTwoAtZoom(w, srv.paths(), before).size() == 2,
                             20000);
    const QStringList two = firstTwoAtZoom(w, srv.paths(), before);
    QVERIFY2(areTheTwoNearest(w, two), qPrintable(two.join(' ')));
    qunsetenv("NAVIGATOR_MAP_TILE_URL");
  }
};

QTEST_MAIN(TstMapTileOrder)
#include "tst_map_tile_order.moc"
