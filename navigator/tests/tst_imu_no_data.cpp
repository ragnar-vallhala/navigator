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
// The IMU panel always shows its five plots; with no telemetry each one is
// blank and says "No data".

#include "Types.h"
#include "ui/widgets/ImuPanel.h"
#include "ui/widgets/RealTimeGraph.h"

#include <QtTest>

class TstImuNoData : public QObject {
  Q_OBJECT
private slots:
  void silentPanelShowsBlankPlotsThatSayNoData() {
    ImuPanel p;
    p.resize(800, 500);
    p.show();
    p.updateImu(ImuData{}, /*available=*/false);
    const auto plots = p.findChildren<RealTimeGraph *>();
    QCOMPARE(plots.size(), 5);
    for (RealTimeGraph *g : plots) {
      QVERIFY(g->isVisible());
      QCOMPARE(g->noDataText(), QStringLiteral("No data"));
    }
  }
};

QTEST_MAIN(TstImuNoData)
#include "tst_imu_no_data.moc"
