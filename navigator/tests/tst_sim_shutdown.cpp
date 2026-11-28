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
// Engine shutdown at exit: stop_and_join runs once, only after every worker has
// stopped stepping (the SDK requires it be called from the stepping thread or
// once that thread has stopped), and never twice. Stub engine api, no module
// needed.

#include "SimWorker.h"
#include "SitlModule.h"

#include <QtTest>

using vsim::SimWorker;

namespace {
int g_stops = 0;
void stubStopAndJoin() { ++g_stops; }
} // namespace

class TstSimShutdown : public QObject {
  Q_OBJECT
  vayu_sitl_api_t stub_{};

private slots:
  void init() {
    g_stops = 0;
    stub_ = vayu_sitl_api_t{};
    stub_.stop_and_join = stubStopAndJoin;
    SitlModule::instance().setApiForTest(&stub_);
    SimWorker::setSteppingForTest(0);
  }
  void cleanup() {
    SimWorker::setSteppingForTest(0);
    SitlModule::instance().setApiForTest(nullptr);
  }

  void stopsTheEngineOnce();
  void waitsForTheWorkerToStop();
  void noModuleIsANoOp();
};

void TstSimShutdown::stopsTheEngineOnce() {
  QVERIFY(SimWorker::shutdownEngine());
  QCOMPARE(g_stops, 1);
  QVERIFY(SimWorker::shutdownEngine()); // idempotent: not a second call
  QCOMPARE(g_stops, 1);
}

void TstSimShutdown::waitsForTheWorkerToStop() {
  SimWorker::setSteppingForTest(1); // a worker is still stepping
  QTest::ignoreMessage(QtWarningMsg,
                       "[sitl] engine not stopped at exit: a worker is still stepping");
  QVERIFY(!SimWorker::shutdownEngine());
  QCOMPARE(g_stops, 0); // not called from under a stepping thread
  SimWorker::setSteppingForTest(0);
  QVERIFY(SimWorker::shutdownEngine());
  QCOMPARE(g_stops, 1); // runs once it has stopped
}

void TstSimShutdown::noModuleIsANoOp() {
  SitlModule::instance().setApiForTest(nullptr);
  QVERIFY(SimWorker::shutdownEngine());
  QCOMPARE(g_stops, 0);
}

QTEST_MAIN(TstSimShutdown)
#include "tst_sim_shutdown.moc"
