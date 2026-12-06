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
// The order the map panel asks for tiles in: nearest the centre of the view
// first, ties in the order they were added.

#include "TileOrder.h"

#include <QList>
#include <QtTest>

namespace {
struct Wanted {
  int id;
  double dist;
};
QList<int> ids(const QList<Wanted> &w) {
  QList<int> out;
  for (const Wanted &x : w)
    out.append(x.id);
  return out;
}
} // namespace

class TstTileOrder : public QObject {
  Q_OBJECT
private slots:
  void theCentreOfTheViewIsAtDistanceZero() {
    QCOMPARE(tileorder::centreDistance(210.0, 160.0, 420.0, 320.0), 0.0);
  }
  void distanceIsInPixelsFromTheCentre() {
    // 3 right and 4 below the centre of a 100 x 100 view: 5.
    QCOMPARE(tileorder::centreDistance(53.0, 54.0, 100.0, 100.0), 5.0);
    // Left and above is the same distance as right and below.
    QCOMPARE(tileorder::centreDistance(47.0, 46.0, 100.0, 100.0), 5.0);
  }
  void nearestComesFirst() {
    QList<Wanted> w = {{1, 300.0}, {2, 10.0}, {3, 120.0}, {4, 0.5}};
    tileorder::nearestFirst(w);
    QCOMPARE(ids(w), (QList<int>{4, 2, 3, 1}));
  }
  void tilesAtTheSameDistanceKeepTheirOrder() {
    QList<Wanted> w = {{1, 50.0}, {2, 20.0}, {3, 50.0}, {4, 20.0}, {5, 50.0}};
    tileorder::nearestFirst(w);
    QCOMPARE(ids(w), (QList<int>{2, 4, 1, 3, 5}));
  }
  void anEmptyOrOneTileQueueIsLeftAlone() {
    QList<Wanted> none;
    tileorder::nearestFirst(none);
    QVERIFY(none.isEmpty());
    QList<Wanted> one = {{7, 99.0}};
    tileorder::nearestFirst(one);
    QCOMPARE(ids(one), (QList<int>{7}));
  }
  // Added top-left first (the order the map used to ask in), the tile at the
  // centre still comes out first and the one in the corner last.
  void aCornerComesAfterTheCentre() {
    const double w = 420.0, h = 320.0;
    QList<Wanted> v = {
        {1, tileorder::centreDistance(10.0, 10.0, w, h)},   // corner
        {2, tileorder::centreDistance(210.0, 10.0, w, h)},  // middle of the top
        {3, tileorder::centreDistance(210.0, 160.0, w, h)}, // centre
    };
    tileorder::nearestFirst(v);
    QCOMPARE(ids(v), (QList<int>{3, 2, 1}));
  }
};

QTEST_APPLESS_MAIN(TstTileOrder)
#include "tst_tile_order.moc"
