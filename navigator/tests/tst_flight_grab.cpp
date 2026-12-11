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
// One short flight, pictured: the airframe preset flies in the real firmware
// the way tst_airframe_flight flies it (SimWorker + SitlModule, RC through a
// pty), with the 3D renderer attached and fed every pose. A picture is written
// mid-hold and another after landing, to $FLIGHT_GRAB_OUT as
// <preset>_hover.png and <preset>_landed.png. For showing that the simulator
// works end to end on a platform (the macOS port), not a check of the look; it
// only checks that the flight happened and the pictures were written.
//
// Skips without FLIGHT_GRAB_OUT, on the offscreen platform (no GL) and when no
// engine module loads. FLIGHT_GRAB_PRESET picks the airframe (default 5in),
// FLIGHT_GRAB_WORLD the world drawn under it (default flat).

#include "AirframePresets.h"
#include "ChunkStreamer.h"
#include "SimRendererWidget.h"
#include "CommandCodec.h"
#include "SimWorker.h"
#include "SitlArmReady.h"
#include "SitlModule.h"
#include "SitlRcPty.h"
#include "procgen/TerrainField.h"
#include "procgen/WorldPresets.h"

#include "navlink_msgs.h"

#include <QGuiApplication>
#include <QImage>
#include <QSignalSpy>
#include <QSurfaceFormat>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>
#include <QDir>
#include <QTemporaryDir>
#include <QtTest>

#include <atomic>
#include <memory>
#include <cmath>
#include <fcntl.h>
#include <mutex>
#include <stdlib.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace {

// ---- firmware telemetry: command acks and the time-sync handshake ---------
std::atomic<int> g_acks{0};
std::atomic<int> g_ackLast{-1};
std::mutex g_tsMtx;
struct TsResp {
  bool have = false;
  quint64 t1 = 0, t2 = 0, t3 = 0, t4 = 0;
} g_ts;
navlink_parser_t g_parser;
navlink_handlers_t g_handlers;

void onAck(void *, const navlink_frame_hdr_t *,
           const navlink_command_ack_t *m) {
  g_ackLast.store(m->result);
  g_acks.fetch_add(1);
}
void onTimeSync(void *, const navlink_frame_hdr_t *,
                const navlink_time_sync_t *m) {
  if (m->role != 1)
    return;
  std::lock_guard<std::mutex> lk(g_tsMtx);
  g_ts = {true, m->t1_gcs_tx, m->t2_fc_rx, m->t3_fc_tx,
          quint64(QDateTime::currentMSecsSinceEpoch())};
}
void onUart2(void *, const uint8_t *data, size_t n) {
  navlink_parser_push(&g_parser, &g_handlers, data, n);
}

using sitltest::RcPty; // tests/SitlRcPty.h

struct Sample {
  double t; // sim time [s]
  double x, y, alt;
  double roll, pitch, yaw; // deg
  double wz;               // body yaw rate [rad/s]
  double vz;               // climb rate [m/s]
  double duty;             // mean motor duty
  double dspread = 0;      // max-min motor duty
  double wx = 0, wy = 0;
  double stick = 0; // pilot collective stick at this sample
};

constexpr double kTick = 1e-3; // engine step

} // namespace

class TstFlightGrab : public QObject {
  Q_OBJECT
private slots:
  void initTestCase();
  void cleanupTestCase();
  void flyAndGrab();

private:
  bool ready_ = false;
  QTemporaryDir vfs_;
  RcPty rc_;
  vsim::SimWorker *sim_ = nullptr;
  std::mutex mtx_;
  std::vector<Sample> log_;
  quint64 tick0_ = 0;
  bool haveTick0_ = false;

  // The renderer and the latest pose for it (the engine thread writes, a GUI
  // timer applies).
  QWidget *host_ = nullptr;
  vsim::SimRendererWidget *view_ = nullptr;
  std::mutex snapMtx_;
  vsim::SimSnapshot snap_;
  bool haveSnap_ = false;

  Sample latest();
  void waitSim(double seconds);
  void handshake();
  void send(const QByteArray &frame) { SitlModule::instance().send(frame); }
  void configure(const vsim::AirframePreset &p);
  bool takeoff(const vsim::AirframePreset &p);
  void pilotAltitude(double target, double seconds, std::vector<Sample> *out);
  void land();
  bool picture(const QString &file);

  double stick_ = 0.5;
  double iterm_ = 0.0;
};

Sample TstFlightGrab::latest() {
  std::lock_guard<std::mutex> lk(mtx_);
  return log_.empty() ? Sample{} : log_.back();
}

void TstFlightGrab::waitSim(double seconds) {
  const double t0 = latest().t;
  QElapsedTimer wall;
  wall.start();
  while (latest().t - t0 < seconds && wall.elapsed() < seconds * 3000 + 3000)
    QTest::qWait(5);
}

void TstFlightGrab::initTestCase() {
  if (qEnvironmentVariableIsEmpty("FLIGHT_GRAB_OUT"))
    QSKIP("FLIGHT_GRAB_OUT is not set");
  if (QGuiApplication::platformName() == QLatin1String("offscreen"))
    QSKIP("needs a real GL platform (xcb on an Xvfb, cocoa on a Mac)");
  // A private persisted-gains store (0:pid.bin) and FIFO names, set BEFORE the
  // engine module is first touched so load order cannot matter. The firmware
  // loads its gains from this store at boot, so it must start empty or a stale
  // 0_pid.bin (a user's tune, another run's gains) leaks into the flight.
  // A caller may pre-set VAYU_VFS_DIR to a fresh directory of their own.
  QString vfs = qEnvironmentVariable("VAYU_VFS_DIR");
  if (vfs.isEmpty()) {
    QVERIFY(vfs_.isValid());
    vfs = vfs_.path();
    qputenv("VAYU_VFS_DIR", vfs.toLocal8Bit());
  }
  QVERIFY2(QDir(vfs).isEmpty(), qPrintable("VAYU_VFS_DIR not empty: " + vfs));
  if (qEnvironmentVariableIsEmpty("VSIM_FIFO_SUFFIX"))
    qputenv("VSIM_FIFO_SUFFIX", "_tstaf" + QByteArray::number(::getpid()));
  if (!SitlModule::instance().available())
    QSKIP(
        qPrintable("no SITL engine module: " + SitlModule::instance().error()));
  QString slave;
  QVERIFY(rc_.open(&slave));
  qputenv("VAYU_UART_RC_PATH", slave.toLocal8Bit());

  navlink_parser_init(&g_parser);
  g_handlers = navlink_handlers_t{};
  g_handlers.on_command_ack = &onAck;
  g_handlers.on_failsafe_status = &sitltest::onFailsafeStatus;
  g_handlers.on_time_sync = &onTimeSync;

  sim_ = new vsim::SimWorker;
  sim_->setTelemetrySink(&onUart2, nullptr);
  connect(
      sim_, &vsim::SimWorker::poseUpdated, this,
      [this](const vsim::SimSnapshot &s) {
        if (!haveTick0_) {
          tick0_ = s.tick_count;
          haveTick0_ = true;
        }
        float r, p, y;
        vsim::quatToEulerNED(s.att, &r, &p, &y);
        Sample m{};
        m.t = double(s.tick_count - tick0_) * kTick;
        m.x = s.pos_w.x();
        m.y = s.pos_w.y();
        m.alt = -s.pos_w.z();
        m.roll = r;
        m.pitch = p;
        m.yaw = y;
        m.wz = s.omega_b.z();
        m.vz = -s.vel_w.z();
        m.duty = (s.motor_duty[0] + s.motor_duty[1] + s.motor_duty[2] +
                  s.motor_duty[3]) /
                 4.0;
        m.dspread =
            *std::max_element(s.motor_duty.begin(), s.motor_duty.end()) -
            *std::min_element(s.motor_duty.begin(), s.motor_duty.end());
        m.wx = s.omega_b.x();
        m.wy = s.omega_b.y();
        std::lock_guard<std::mutex> lk(mtx_);
        log_.push_back(m);
      },
      Qt::DirectConnection);
  // What the app asks for in main(): core profile (macOS stops at 4.1), MSAA.
  // Without it the platform may hand out a legacy context the shaders reject.
  QSurfaceFormat fmt;
#ifdef Q_OS_MACOS
  fmt.setVersion(4, 1);
#else
  fmt.setVersion(4, 6);
#endif
  fmt.setProfile(QSurfaceFormat::CoreProfile);
  fmt.setSamples(4);
  QSurfaceFormat::setDefaultFormat(fmt);
  // The picture: the renderer in a window container, the camera a few metres
  // behind the take-off point looking at the hover.
  host_ = new QWidget;
  auto *lay = new QVBoxLayout(host_);
  lay->setContentsMargins(0, 0, 0, 0);
  view_ = new vsim::SimRendererWidget;
  view_->setGlErrorCheck(true);
  QWidget *box = QWidget::createWindowContainer(view_, host_);
  box->setFixedSize(960, 540);
  lay->addWidget(box);
  host_->show();
  QVERIFY(QTest::qWaitForWindowExposed(view_));
  // A real world under the drone, as the app sends: the cover colours drive
  // the terrain material (an all-white default reads as snow).
  {
    vsim::procgen::PresetData d;
    const QByteArray world =
        qEnvironmentVariable("FLIGHT_GRAB_WORLD", "flat").toLatin1();
    QVERIFY2(vsim::procgen::buildWorldPreset(world.constData(), 1u, d),
             "unknown FLIGHT_GRAB_WORLD");
    auto field = std::make_shared<const vsim::procgen::TerrainField>(d.field);
    view_->setTerrainField(field);
    // The engine's ground is z = 0; lower the drawn ground by the field's
    // height under the take-off point so a landed drone sits on it, not in it.
    const float lower = field->height(0.0f, 0.0f);
    const float cm = vsim::procgen::kStreamChunkM;
    for (int cx = -2; cx <= 1; ++cx)
      for (int cy = -2; cy <= 1; ++cy) {
        const vsim::procgen::ProcMesh m = vsim::procgen::meshFieldChunk(
            *field, cx, cy, cm, vsim::procgen::kStreamChunkRes);
        vsim::ChunkMeshData c =
            vsim::toChunkMeshData(vsim::ChunkStreamer::keyOf(cx, cy), m);
        for (QVector3D &v : c.positions)
          v.setZ(v.z() + lower); // NED: down is positive
        view_->setWorldChunk(c.key, c.positions, c.normals, c.colors,
                             c.splitColors, c.edge, c.edgeColors);
      }
  }
  view_->setCameraPoseForTest({-3.0f, 0.0f, -1.6f}, 0.0f, 0.12f);
  connect(
      sim_, &vsim::SimWorker::poseUpdated, this,
      [this](const vsim::SimSnapshot &s) {
        std::lock_guard<std::mutex> lk(snapMtx_);
        snap_ = s;
        haveSnap_ = true;
      },
      Qt::DirectConnection);
  auto *feed = new QTimer(this); // applies the newest pose on the GUI thread
  connect(feed, &QTimer::timeout, this, [this] {
    vsim::SimSnapshot s;
    {
      std::lock_guard<std::mutex> lk(snapMtx_);
      if (!haveSnap_)
        return;
      s = snap_;
    }
    view_->setSnapshot(s);
  });
  feed->start(16);
  QSignalSpy online(sim_, &vsim::SimWorker::online);
  sim_->start();
  QVERIFY2(online.wait(15000), "engine never came online");
  ready_ = true;
  waitSim(1.0);
  handshake();
}

void TstFlightGrab::cleanupTestCase() {
  delete host_; // the renderer goes with it
  host_ = nullptr;
  view_ = nullptr;
  if (sim_) {
    sim_->requestStop();
    sim_->wait(5000);
    delete sim_;
    sim_ = nullptr;
  }
  if (SitlModule::instance().available())
    SitlModule::instance().api()->set_telemetry_sink(nullptr, nullptr);
}

// The firmware rejects every command until its clock is disciplined (the same
// handshake MainWindow runs against the in-app sim).
void TstFlightGrab::handshake() {
  quint8 seq = 1;
  qint32 cmd = std::numeric_limits<qint32>::min();
  bool wide = false;
  qint64 wideOff = 0;
  for (int i = 0; i < 40; ++i) {
    {
      std::lock_guard<std::mutex> lk(g_tsMtx);
      g_ts.have = false;
    }
    const quint64 t1 = quint64(QDateTime::currentMSecsSinceEpoch());
    send(wide ? CommandCodec::encodeTimeSyncRequestWide(seq++, t1, wideOff)
              : CommandCodec::encodeTimeSyncRequest(seq++, t1, cmd));
    for (int w = 0; w < 100; ++w) {
      QTest::qWait(5);
      std::lock_guard<std::mutex> lk(g_tsMtx);
      if (g_ts.have)
        break;
    }
    TsResp r;
    {
      std::lock_guard<std::mutex> lk(g_tsMtx);
      r = g_ts;
    }
    if (!r.have)
      continue;
    const qint64 off =
        ((qint64(r.t2) - qint64(r.t1)) + (qint64(r.t3) - qint64(r.t4))) / 2;
    const qint64 corr = -off;
    if (std::llabs(corr) < 50) {
      cmd = std::numeric_limits<qint32>::min();
      wide = false;
      if (i > 3)
        break;
    } else if (corr > INT32_MIN && corr <= INT32_MAX) {
      wide = false;
      cmd = qint32(corr);
    } else {
      wide = true;
      wideOff = corr;
    }
  }
}

void TstFlightGrab::configure(const vsim::AirframePreset &p) {
  // Same order Start uses: mix signs to the firmware, layout to the physics,
  // then the preset's gains.
  float x[4], y[4], spin[4];
  for (int i = 0; i < 4; ++i) {
    x[i] = p.geometry.motors[i].pos.x();
    y[i] = p.geometry.motors[i].pos.y();
    spin[i] = float(p.geometry.motors[i].spin);
  }
  send(CommandCodec::encodeSetMotorGeometry(x, y, spin));
  sim_->sendGeometry(p.geometry);
  // AF_GAINS=stock: send no CMD_SET_PID at all (the firmware's own defaults).
  // AF_GS=<x>: scale the preset's rate-loop kp/ki/kd (limit-cycle onset sweeps).
  if (qEnvironmentVariable("AF_GAINS") != "stock") {
    const double gs = qEnvironmentVariable("AF_GS", "1").toDouble();
    for (const PidSetCmd &c : p.gains) {
      const double k = c.controller == 1 ? gs : 1.0;
      send(CommandCodec::encodeSetPid(c.controller, c.axis, c.kp * k, c.ki * k,
                                      c.kd * k, c.kff));
    }
  }
  waitSim(0.3);
}

bool TstFlightGrab::takeoff(const vsim::AirframePreset &p) {
  rc_.arm = 1000;
  rc_.thr = 1000;
  rc_.roll = rc_.pitch = rc_.yaw = 1500;
  sim_->sendResetPose(0, 0, -0.05f);
  configure(p);
  // The switch has been down since the top of this function. The FC decides an
  // arm on the up edge only, so raise it once the FC says it would accept it.
  const QString why = sitltest::waitFcReadyToArm();
  if (!why.isEmpty()) {
    qWarning("takeoff: %s", qPrintable(why));
    return false;
  }
  rc_.arm = 2000;
  waitSim(0.5);
  std::vector<Sample> climb;
  stick_ = 0.5;
  iterm_ = 0.0;
  pilotAltitude(1.0, 4.0, &climb);
  const Sample s = latest();
  return s.alt > 0.5 && std::isfinite(s.alt);
}

void TstFlightGrab::pilotAltitude(double target, double seconds,
                                  std::vector<Sample> *out) {
  // A climb-rate pilot: altitude error -> a bounded climb-rate demand, then a PI
  // on the rate error around mid-stick (the firmware's hover point). The
  // integral finds each airframe's own hover stick; it carries across calls.
  const double t0 = latest().t;
  double tPrev = t0;
  while (latest().t - t0 < seconds) {
    const Sample s = latest();
    const double dt = std::clamp(s.t - tPrev, 0.0, 0.1);
    tPrev = s.t;
    const double vzCmd = std::clamp(0.8 * (target - s.alt), -1.0, 1.2);
    const double verr = vzCmd - s.vz;
    iterm_ = std::clamp(iterm_ + 0.35 * verr * dt, -0.3, 0.45);
    stick_ = std::clamp(0.5 + 0.12 * verr + iterm_, 0.05, 0.95);
    rc_.thr = int(1000 + 1000 * stick_);
    out->push_back(s);
    QTest::qWait(10);
  }
}

void TstFlightGrab::land() {
  rc_.thr = 1000;
  rc_.roll = rc_.pitch = rc_.yaw = 1500;
  waitSim(1.5);
  rc_.arm = 1000;
  waitSim(0.5);
}

bool TstFlightGrab::picture(const QString &file) {
  for (int i = 0; i < 3; ++i) // let the latest pose reach a frame
    view_->grabFrame(10000);
  const QImage img = view_->grabFrame(10000);
  return !img.isNull() && img.save(file, "PNG");
}

void TstFlightGrab::flyAndGrab() {
  if (!ready_)
    QSKIP("engine not running");
  const QString out = qEnvironmentVariable("FLIGHT_GRAB_OUT");
  QVERIFY(QDir().mkpath(out));
  const QString id = qEnvironmentVariable("FLIGHT_GRAB_PRESET", "5in");
  const vsim::AirframePreset *p = vsim::findAirframePreset(id);
  QVERIFY2(p, "unknown FLIGHT_GRAB_PRESET");
  QVERIFY(takeoff(*p));

  std::vector<Sample> hold;
  pilotAltitude(1.0, 2.5, &hold); // settled in the hover
  const Sample mid = latest();
  const bool shotMid = picture(out + "/" + id + "_hover.png");
  pilotAltitude(1.0, 1.0, &hold);
  land();
  waitSim(2.0); // down and disarmed
  const Sample end = latest();
  const bool shotEnd = picture(out + "/" + id + "_landed.png");

  qInfo("RESULT flight %s: hover alt %.2f m, drift %.2f m, landed alt %.2f m",
        qPrintable(id), mid.alt, std::hypot(mid.x, mid.y), end.alt);
  QVERIFY2(shotMid, "the mid-flight picture was not written");
  QVERIFY2(shotEnd, "the after-landing picture was not written");
  QVERIFY2(mid.alt > 0.4 && mid.alt < 1.8, "not hovering at the grab");
  QVERIFY2(end.alt < 0.3, "did not come down");
}

QTEST_MAIN(TstFlightGrab)
#include "tst_flight_grab.moc"
