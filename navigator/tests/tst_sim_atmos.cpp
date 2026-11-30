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
// A geometry push carries the body drag: SimWorker::sendGeometry must call the
// engine's set_geometry and then set_atmos with the airframe's CdA (Aero.h), so
// every start, edit and re-assert sets both. Runs against a stub engine api, so
// it needs no engine module and no GPU.

#include "Aero.h"
#include "SimWorker.h"
#include "SitlModule.h"

#include <QtTest>

#include <vector>

using vsim::GeometryConfig;
using vsim::SimWorker;

namespace {
struct Calls {
  std::vector<int> order; // 1 = set_geometry, 2 = set_atmos
  vsim_ctl_atmos_t atmos{};
  float radius = 0.0f;
} g_calls;

void stubSetGeometry(const vsim_ctl_geometry_t *g) {
  g_calls.order.push_back(1);
  g_calls.radius = g->prop_radius;
}
void stubSetAtmos(const vsim_ctl_atmos_t *a) {
  g_calls.order.push_back(2);
  g_calls.atmos = *a;
}
} // namespace

class TstSimAtmos : public QObject {
  Q_OBJECT
  vayu_sitl_api_t stub_{};

private slots:
  void init() {
    g_calls = Calls();
    stub_ = vayu_sitl_api_t{};
    stub_.set_geometry = stubSetGeometry;
    stub_.set_atmos = stubSetAtmos;
    SitlModule::instance().setApiForTest(&stub_);
  }
  void cleanup() { SitlModule::instance().setApiForTest(nullptr); }

  void geometryPushSetsBodyDrag();
  void bodyDragFollowsThePropRadius();
};

void TstSimAtmos::geometryPushSetsBodyDrag() {
  SimWorker w;
  GeometryConfig g; // the 5in defaults
  w.sendGeometry(g);
  QVERIFY(g_calls.order.empty()); // queued, not applied from the GUI thread
  w.runQueuedForTest();
  QCOMPARE(int(g_calls.order.size()), 2);
  QCOMPARE(g_calls.order[0], 1); // geometry first, then the drag
  QCOMPARE(g_calls.order[1], 2);
  const auto cda = vsim::bodyCdA(g.propRadius);
  for (int i = 0; i < 3; ++i)
    QCOMPARE(g_calls.atmos.cd_a[i], cda[size_t(i)]);
  QCOMPARE(g_calls.atmos.origin_elevation_m, 0.0f); // the engine's default ISA
  QCOMPARE(g_calls.atmos.density_override, 0.0f);
}

void TstSimAtmos::bodyDragFollowsThePropRadius() {
  SimWorker w;
  GeometryConfig whoop;
  whoop.propRadius = 0.0157f;
  w.sendGeometry(whoop);
  w.runQueuedForTest();
  QCOMPARE(g_calls.radius, 0.0157f);
  QVERIFY2(std::abs(g_calls.atmos.cd_a[0] - 0.0019f) < 0.0001f,
           qPrintable(QString::number(double(g_calls.atmos.cd_a[0]))));
  // A second push (the 800 ms re-assert) sends it again.
  g_calls.order.clear();
  w.sendGeometry(whoop);
  w.runQueuedForTest();
  QCOMPARE(int(g_calls.order.size()), 2);
}

QTEST_MAIN(TstSimAtmos)
#include "tst_sim_atmos.moc"
