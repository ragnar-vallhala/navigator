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

} // namespace

class TstMapTileOrder : public QObject {
  Q_OBJECT
private slots:
  void initTestCase() {
    QStandardPaths::setTestModeEnabled(true);
    QCoreApplication::setOrganizationName(QStringLiteral("navigator-test"));
    QCoreApplication::setApplicationName(QStringLiteral("tst_map_tile_order"));
  }

  // The view starts at lon 0, lat 20, zoom 2: the centre is on the edge
  // between tiles 2/1/1 and 2/2/1, so one of the two is asked for first.
  void theCentreIsAskedForFirst() {
    HoldServer srv;
    QVERIFY(srv.listen());
    qputenv("NAVIGATOR_MAP_TILE_URL", srv.urlTemplate().toUtf8());
    MapWidget w;
    w.resize(420, 320);
    w.show();
    QVERIFY(QTest::qWaitForWindowExposed(&w));
    QTRY_VERIFY_WITH_TIMEOUT(srv.paths().size() >= 2, 10000);
    const QStringList firstTwo = srv.paths().mid(0, 2);
    const QStringList centre = {QStringLiteral("/2/1/1.png"),
                                QStringLiteral("/2/2/1.png")};
    QVERIFY2(centre.contains(firstTwo[0]) && centre.contains(firstTwo[1]),
             qPrintable(firstTwo.join(' ')));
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
    for (int i = 0; i < 3; ++i) { // zoom 2 -> 5
      QWheelEvent e(at, w.mapToGlobal(at), QPoint(), QPoint(0, 120),
                    Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
      QApplication::sendEvent(&w, &e);
    }
    QCOMPARE(w.zoom(), 5);
    QTRY_VERIFY_WITH_TIMEOUT(srv.closed() >= 2, 20000);
    QTRY_VERIFY_WITH_TIMEOUT(srv.paths().size() > before, 20000);
    // The new view (zoom 5, centre on tile row 14, columns 15 and 16 beside
    // it) shows tile rows 13 and 14: the first one asked for is in the centre
    // row, not the top-left corner.
    QString first;
    for (int i = before; i < srv.paths().size() && first.isEmpty(); ++i)
      if (srv.paths()[i].startsWith(QLatin1String("/5/")))
        first = srv.paths()[i];
    QVERIFY(!first.isEmpty());
    QVERIFY2(first.endsWith(QLatin1String("/14.png")), qPrintable(first));
    qunsetenv("NAVIGATOR_MAP_TILE_URL");
  }
};

QTEST_MAIN(TstMapTileOrder)
#include "tst_map_tile_order.moc"
