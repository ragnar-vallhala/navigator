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
//
// The arm refusal latch, end to end through the real firmware and the app's
// own text for it. Flown the way the Simulator page does (SimWorker +
// SitlModule), with the arm switch on a pty like RcBridge's.
//
// The FC decides an arm on the switch's UP EDGE only. A refusal latches until
// the switch goes down and up again, so an arm switch left up from before the
// FC was ready must NOT arm it later, by itself:
//
//   1. switch down; Start; wait for the FC's "preflight checks starting"
//   2. raise the switch inside that window: the app's text for the refusal is
//      "preflight checks starting"
//   3. keep it UP well past the window: the FC never arms on its own
//   4. switch down, wait until the FC reports no refusal (the wait helper)
//   5. switch up again: ARMED; down again: no longer armed
//
// Wall-clock paced (about 20 s). Skips, saying why, when no engine module can
// be loaded; set VAYU_VFS_DIR / VSIM_FIFO_SUFFIX to private values when running
// it so it cannot touch another sim's state.

#include "FailsafeStatus.h"
#include "SimWorker.h"
#include "SitlArmReady.h"
#include "SitlModule.h"
#include "SitlRcPty.h"

#include "navlink_msgs.h"

#include <QDir>
#include <QSignalSpy>
#include <QTemporaryDir>
#include <QtTest>

#include <atomic>
#include <mutex>
#include <stdlib.h>
#include <unistd.h>

namespace {

navlink_parser_t g_parser;
navlink_handlers_t g_handlers;
std::mutex g_parserMtx;
std::atomic<int> g_navState{-1};      // last HEARTBEAT.nav_state; -1 until one
std::atomic<bool> g_everArmed{false}; // ARMED or IN_AIR seen since the reset

constexpr int kNavArmed = NAVLINK_NAV_STATE_ARMED,
              kNavInAir = NAVLINK_NAV_STATE_IN_AIR;

void onHeartbeat(void *, const navlink_frame_hdr_t *,
                 const navlink_heartbeat_t *m) {
  g_navState.store(int(m->nav_state));
  if (m->nav_state == kNavArmed || m->nav_state == kNavInAir)
    g_everArmed.store(true);
}
void onUart2(void *, const uint8_t *data, size_t n) {
  std::lock_guard<std::mutex> lk(g_parserMtx);
  navlink_parser_push(&g_parser, &g_handlers, data, n);
}

bool isArmed(int s) { return s == kNavArmed || s == kNavInAir; }

// Poll until pred() or the timeout; the heartbeat and status arrive on the
// engine's thread.
template <class P> bool waitFor(P pred, int timeoutMs) {
  QElapsedTimer t;
  t.start();
  while (!pred()) {
    if (t.elapsed() > timeoutMs)
      return false;
    QTest::qWait(10);
  }
  return true;
}

} // namespace

class TstSimArmRefusal : public QObject {
  Q_OBJECT
private slots:
  void initTestCase();
  void cleanupTestCase();
  void refusalLatchesUntilTheSwitchFlicks();

private:
  bool ready_ = false;
  QTemporaryDir vfs_;
  sitltest::RcPty rc_;
  QString slave_;
};

void TstSimArmRefusal::initTestCase() {
  QString vfs = qEnvironmentVariable("VAYU_VFS_DIR");
  if (vfs.isEmpty()) {
    QVERIFY(vfs_.isValid());
    vfs = vfs_.path();
    qputenv("VAYU_VFS_DIR", vfs.toLocal8Bit());
  }
  QVERIFY2(QDir(vfs).isEmpty(), qPrintable("VAYU_VFS_DIR not empty: " + vfs));
  if (qEnvironmentVariableIsEmpty("VSIM_FIFO_SUFFIX"))
    qputenv("VSIM_FIFO_SUFFIX", "_tstar" + QByteArray::number(::getpid()));
  if (!SitlModule::instance().available())
    return; // the slot skips with the loader's reason
  QVERIFY(rc_.open(&slave_));
  qputenv("VAYU_UART_RC_PATH", slave_.toLocal8Bit());

  navlink_parser_init(&g_parser);
  g_handlers = navlink_handlers_t{};
  g_handlers.on_heartbeat = &onHeartbeat;
  g_handlers.on_failsafe_status = &sitltest::onFailsafeStatus;
  ready_ = true;
}

void TstSimArmRefusal::cleanupTestCase() {
  if (SitlModule::instance().available())
    SitlModule::instance().api()->set_telemetry_sink(nullptr, nullptr);
}

void TstSimArmRefusal::refusalLatchesUntilTheSwitchFlicks() {
  if (!ready_)
    QSKIP(
        qPrintable("no SITL engine module: " + SitlModule::instance().error()));

  rc_.arm.store(1000);
  rc_.thr.store(1000);
  sitltest::g_armRefusal.store(-1);
  g_navState.store(-1);
  g_everArmed.store(false);

  SitlModule::instance().api()->set_telemetry_sink(&onUart2, nullptr);
  auto *sim = new vsim::SimWorker;
  sim->setTelemetrySink(&onUart2, nullptr);
  QSignalSpy online(sim, &vsim::SimWorker::online);
  sim->start();
  QVERIFY2(online.wait(15000), "engine never came online");
  sim->sendResetPose(0.0f, 0.0f, -0.05f); // Start's spawn reset

  // 1-2. The FC says it is still starting its preflight checks (before that
  // it reports "arm switch not down" until it has seen the switch low): raise
  // the switch now, inside that window, so the up edge is refused and latches.
  using sitltest::g_armRefusal;
  const bool inWindow = waitFor(
      [] {
        return g_armRefusal.load() == NAVLINK_ARM_REFUSAL_PREFLIGHT_STARTING;
      },
      8000);
  const int first = g_armRefusal.load();
  QVERIFY2(inWindow,
           qPrintable(QStringLiteral("never saw 'preflight starting'; the last "
                                     "refusal is '%1' (code %2)")
                          .arg(failsafe::armRefusalText(uint8_t(first)))
                          .arg(first)));
  QCOMPARE(failsafe::armRefusalText(uint8_t(first)),
           QStringLiteral("preflight checks starting"));
  rc_.arm.store(2000);

  // 3. Hold it UP, far past the window (about 1 s still plus a baro sample).
  // The refusal latches: it must never arm on its own. Sample as we go.
  QTest::qWait(6000);
  QVERIFY2(!g_everArmed.load(),
           "the FC armed by itself with the switch held up since the refused "
           "edge (the latch did not hold)");
  QVERIFY2(!isArmed(g_navState.load()), "the FC is armed with no new up edge");
  QVERIFY2(g_navState.load() >= 0, "no HEARTBEAT received");

  // 4. Down: the latch clears, and the FC reports it is ready to arm.
  rc_.arm.store(1000);
  const QString why = sitltest::waitFcReadyToArm();
  QVERIFY2(why.isEmpty(), qPrintable(why));
  QVERIFY2(!g_everArmed.load(), "armed with the switch down");

  // 5. A fresh up edge now arms; down disarms.
  rc_.arm.store(2000);
  QVERIFY2(waitFor([] { return isArmed(g_navState.load()); }, 5000),
           qPrintable(QStringLiteral("a fresh up edge did not arm; nav_state "
                                     "%1, refusal %2")
                          .arg(g_navState.load())
                          .arg(sitltest::g_armRefusal.load())));
  rc_.thr.store(1000);
  rc_.arm.store(1000);
  QVERIFY2(waitFor([] { return !isArmed(g_navState.load()); }, 5000),
           "the switch down did not disarm");

  SitlModule::instance().api()->set_telemetry_sink(nullptr, nullptr);
  sim->requestStop();
  QVERIFY(sim->wait(5000));
  delete sim;
}

QTEST_MAIN(TstSimArmRefusal)
#include "tst_sim_arm_refusal.moc"
