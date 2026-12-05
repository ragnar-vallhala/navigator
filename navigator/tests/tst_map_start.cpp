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
// Where the map panel opens: on IIT Jammu until a vehicle position is known,
// then on the vehicle.

#include "MapLayers.h"
#include "ui/widgets/MapWidget.h"

#include <QCoreApplication>
#include <QStandardPaths>
#include <QtTest>

class TstMapStart : public QObject {
  Q_OBJECT
private slots:
  void initTestCase() {
    // Settings and the tile cache go to the test locations, not the user's.
    QStandardPaths::setTestModeEnabled(true);
    QCoreApplication::setOrganizationName(QStringLiteral("navigator-test"));
    QCoreApplication::setApplicationName(QStringLiteral("tst_map_start"));
    qputenv("NAVIGATOR_MAP_TILE_URL", "http://127.0.0.1:9/{z}/{x}/{y}.png");
  }

  // The constant is a point in Jammu, at a zoom that shows a campus.
  void theStartIsInJammuAtCampusZoom() {
    QVERIFY(maplayers::kStartLat > 32.5 && maplayers::kStartLat < 33.1);
    QVERIFY(maplayers::kStartLon > 74.6 && maplayers::kStartLon < 75.2);
    QVERIFY(maplayers::kStartZoom >= 14 && maplayers::kStartZoom <= 16);
  }

  // A map that has not heard from a vehicle looks at the start, not the world.
  void aFreshMapOpensOnTheStart() {
    MapWidget w;
    QCOMPARE(w.zoom(), maplayers::kStartZoom);
    QCOMPARE(w.centerLat(), maplayers::kStartLat);
    QCOMPARE(w.centerLon(), maplayers::kStartLon);
  }

  // Dropping the vehicle again leaves the view where it was, it does not
  // send the map back to the world.
  void noVehicleKeepsTheStart() {
    MapWidget w;
    w.clearVehicle(QStringLiteral("no GPS"));
    QCOMPARE(w.zoom(), maplayers::kStartZoom);
    QCOMPARE(w.centerLat(), maplayers::kStartLat);
  }

  // The first fix takes the view to the vehicle, wherever it is.
  void theFirstFixMovesTheViewToTheVehicle() {
    MapWidget w;
    w.setVehicle(12.9716, 77.5946, 90.0, QStringLiteral("3D fix"));
    QCOMPARE(w.centerLat(), 12.9716);
    QCOMPARE(w.centerLon(), 77.5946);
    QVERIFY(w.zoom() >= 14);
  }
};

QTEST_MAIN(TstMapStart)
#include "tst_map_start.moc"
