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
// The IMU panel with nothing to show says why, once, instead of drawing five
// tiles that each read NA; the first telemetry brings the graphs back.

#include "Types.h"
#include "ui/widgets/ImuPanel.h"
#include "ui/widgets/RealTimeGraph.h"

#include <QLabel>
#include <QtTest>

namespace {
QLabel *noData(ImuPanel &p) {
  return p.findChild<QLabel *>(QStringLiteral("imuNoData"));
}
bool graphsShown(ImuPanel &p) {
  const auto gs = p.findChildren<RealTimeGraph *>();
  if (gs.isEmpty())
    return false;
  for (RealTimeGraph *g : gs)
    if (!g->isVisible())
      return false;
  return true;
}
} // namespace

class TstImuNoData : public QObject {
  Q_OBJECT
private slots:
  void disconnectedItSaysWhyAndShowsNoGraphs() {
    ImuPanel p;
    p.resize(800, 500);
    p.show();
    QVERIFY(noData(p));
    QVERIFY(noData(p)->isVisible());
    QCOMPARE(noData(p)->text(), QStringLiteral("No IMU data: not connected"));
    QVERIFY(!graphsShown(p));
  }
  void connectedButSilentItWaitsForTelemetry() {
    ImuPanel p;
    p.show();
    p.setLinkUp(true);
    QCOMPARE(noData(p)->text(),
             QStringLiteral("No IMU data yet: waiting for telemetry"));
    QVERIFY(noData(p)->isVisible());
    p.setLinkUp(false);
    QCOMPARE(noData(p)->text(), QStringLiteral("No IMU data: not connected"));
  }
  void staleSamplesDoNotBringTheGraphsBack() {
    ImuPanel p;
    p.show();
    p.updateImu(ImuData{}, /*available=*/false);
    p.setBaroAltitude(0.f, 0.f, /*available=*/false);
    QVERIFY(noData(p)->isVisible());
    QVERIFY(!graphsShown(p));
  }
  void liveDataBringsTheGraphsBackAndTheyStay() {
    ImuPanel p;
    p.resize(800, 500);
    p.show();
    p.setLinkUp(true);
    p.updateImu(ImuData{}, /*available=*/true);
    QVERIFY(!noData(p)->isVisible());
    QVERIFY(graphsShown(p));
    // the link drops: the history stays on screen (the traces age out to NA)
    p.setLinkUp(false);
    QVERIFY(!noData(p)->isVisible());
    QVERIFY(graphsShown(p));
  }
  void baroAloneAlsoBringsThemBack() {
    ImuPanel p;
    p.resize(800, 500);
    p.show();
    p.setBaroAltitude(480.f, 1.f, /*available=*/true);
    QVERIFY(!noData(p)->isVisible());
    QVERIFY(graphsShown(p));
  }
};

QTEST_MAIN(TstImuNoData)
#include "tst_imu_no_data.moc"
