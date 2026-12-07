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
#include "SimWorker.h"

#include "Aero.h"
#include "CrashStatus.h"
#include "procgen/TreeColliderWindow.h"
#include "SitlModule.h" // runtime-loaded SITL engine (boot/run_step/get_pose/config)
#include "vsim_proto.h"

#include <QByteArray>
#include <QRegularExpression>

#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>

namespace {
// The loaded engine's vtable. Resolved per call rather than captured into each
// queued lambda: the module is loaded once and never unloaded, so this is a
// pointer read, and it keeps the enqueue sites free of loader plumbing.
// Only ever dereferenced on paths runEngine() has already gated on
// SitlModule::available().
std::function<void(const vsim::procgen::ColliderWindow &)> g_treeSink; // test seam
std::function<void(uint32_t, const void *, size_t)> g_ctlSink;          // test seam
std::atomic<int> g_steppingWorkers{0}; // workers inside runEngine()
inline const vayu_sitl_api_t *sitl() { return SitlModule::instance().api(); }
} // namespace

static_assert(VSIM_PROTO_VERSION >= 4,
              "air_density_ratio is a pose field from proto v4");

namespace vsim {

SimWorker::SimWorker(QObject *parent) : QThread(parent) {
  qRegisterMetaType<SimSnapshot>("vsim::SimSnapshot");
}

SimWorker::~SimWorker() {
  requestStop();
  if (isRunning())
    wait(2000);
  if (pose_fd_ >= 0) {
    ::close(pose_fd_);
    pose_fd_ = -1;
  }
}

void SimWorker::requestStop() {
  // The engine stays booted (idempotent); the worker just exits its loop.
  stop_flag_.store(true, std::memory_order_release);
}

void SimWorker::enqueue(std::function<void()> op) {
  if (attach_only_)
    return; // mirroring someone else's sim — no ctl channel
  std::lock_guard<std::mutex> lk(cmd_mtx_);
  cmds_.push_back(std::move(op));
}

void SimWorker::runQueuedForTest() {
  std::vector<std::function<void()>> batch;
  {
    std::lock_guard<std::mutex> lk(cmd_mtx_);
    batch.swap(cmds_);
  }
  for (auto &op : batch)
    op();
}

SimSnapshot SimWorker::snapshot() const {
  std::lock_guard<std::mutex> lk(snap_mtx_);
  return last_snap_;
}

bool SimWorker::moduleRestartsRcFeeder(const QString &buildId) {
  static const QRegularExpression re(
      QStringLiteral("^v(\\d+)\\.(\\d+)\\.(\\d+)"));
  const QRegularExpressionMatch m = re.match(buildId);
  if (!m.hasMatch())
    return false;
  const int ver[3] = {m.captured(1).toInt(), m.captured(2).toInt(),
                      m.captured(3).toInt()};
  const int need[3] = {0, 7, 1};
  for (int i = 0; i < 3; ++i)
    if (ver[i] != need[i])
      return ver[i] > need[i];
  return true;
}

QString SimWorker::staleFeederWarning(const QString &rcPath,
                                      const QString &feederPty) {
  if (rcPath == feederPty)
    return QString();
  return "rtos engine: WARNING: RC bridge pty is now " + rcPath +
         " but the engine's feeder still reads " + feederPty +
         "; RC will not reach the firmware until the app restarts";
}

void SimWorker::sendReset(uint32_t seed) {
  sendResetPose(0.0f, 0.0f, -0.05f, seed);
}

vsim_ctl_reset_t SimWorker::resetBody(float x, float y, float z,
                                      uint32_t seed) {
  vsim_ctl_reset_t body{};
  body.pos_w[0] = x;
  body.pos_w[1] = y;
  body.pos_w[2] = z;        // NED: more negative = higher above ground
  body.quat_wxyz[0] = 1.0f; // identity (level)
  body.seed = seed;
  return body;
}

uint32_t SimWorker::resolveResetSeed(bool randomPerStart, uint32_t fixedSeed,
                                     uint32_t entropy) {
  const uint32_t s = randomPerStart ? entropy : fixedSeed;
  return s ? s : 1u;
}

void SimWorker::sendResetPose(float x, float y, float z, uint32_t seed) {
  const vsim_ctl_reset_t body = resetBody(x, y, z, seed);
  enqueue([body] { sitl()->reset_to(&body); });
}

void SimWorker::sendTestRig(bool on) {
  vsim_ctl_testrig_t body{};
  body.enable = on ? 1 : 0;
  body.pos[2] = -0.05f;
  enqueue([body] { sitl()->set_testrig(&body); });
  emit logLine(
      QStringLiteral("rtos engine: test-rig %1").arg(on ? "ON" : "off"));
}

void SimWorker::sendRigPose(float rollDeg, float pitchDeg, float yawDeg) {
  // NED ZYX (yaw-pitch-roll) Euler -> body->world quaternion: the exact
  // inverse of quatToEulerNED() in VsimTypes.h.
  const double h = 0.017453292519943295 * 0.5; // deg -> half-radians
  const double cr = std::cos(rollDeg * h), sr = std::sin(rollDeg * h);
  const double cp = std::cos(pitchDeg * h), sp = std::sin(pitchDeg * h);
  const double cy = std::cos(yawDeg * h), sy = std::sin(yawDeg * h);
  vsim_ctl_reset_t body{};
  body.pos_w[2] = -0.05f;
  body.quat_wxyz[0] = static_cast<float>(cr * cp * cy + sr * sp * sy);
  body.quat_wxyz[1] = static_cast<float>(sr * cp * cy - cr * sp * sy);
  body.quat_wxyz[2] = static_cast<float>(cr * sp * cy + sr * cp * sy);
  body.quat_wxyz[3] = static_cast<float>(cr * cp * sy - sr * sp * cy);
  enqueue([body] { sitl()->reset_to(&body); });
  emit logLine(QStringLiteral("rig pose sent: r=%1 p=%2 y=%3")
                   .arg(rollDeg, 0, 'f', 0)
                   .arg(pitchDeg, 0, 'f', 0)
                   .arg(yawDeg, 0, 'f', 0));
}

void SimWorker::sendGeometry(const GeometryConfig &g) {
  vsim_ctl_geometry_t body{};
  body.mass = g.mass;
  body.prop_radius = g.propRadius;
  for (int i = 0; i < 9; ++i)
    body.inertia[i] = g.inertia[i];
  for (int i = 0; i < 4; ++i) {
    const auto &m = g.motors[i];
    body.motors[i].pos[0] = m.pos.x();
    body.motors[i].pos[1] = m.pos.y();
    body.motors[i].pos[2] = m.pos.z();
    body.motors[i].axis[0] = m.axis.x();
    body.motors[i].axis[1] = m.axis.y();
    body.motors[i].axis[2] = m.axis.z();
    body.motors[i].spin = static_cast<float>(m.spin);
    body.motors[i].k_thrust = m.k_thrust;
    body.motors[i].k_moment = m.k_moment;
    body.motors[i].max_omega = m.max_omega;
    body.motors[i].tau = m.tau;
  }
  enqueue([body] { sitl()->set_geometry(&body); });
  emit logLine("rtos engine: geometry pushed");
  sendAtmosphere(g.propRadius); // the body drag follows the airframe's size
}

void SimWorker::sendAtmosphere(float propRadius) {
#if VAYU_SITL_ABI_VERSION >= 5
  // Density stays the ISA from the sim origin (the engine's default); only the
  // body drag is set, per axis, from the airframe.
  vsim_ctl_atmos_t body{};
  const std::array<float, 3> cda = bodyCdA(propRadius);
  for (int i = 0; i < 3; ++i)
    body.cd_a[i] = cda[size_t(i)];
  enqueue([body] { sitl()->set_atmos(&body); });
  emit logLine(QString("rtos engine: body drag pushed (CdA %1 %2 %3 m^2)")
                   .arg(double(cda[0]), 0, 'f', 4)
                   .arg(double(cda[1]), 0, 'f', 4)
                   .arg(double(cda[2]), 0, 'f', 4));
#else
  Q_UNUSED(propRadius);
#endif
}

void SimWorker::sendFaults(const std::array<bool, 4> &motorKill,
                           bool imuDropout) {
  vsim_ctl_faults_t body{};
  for (int i = 0; i < 4; ++i)
    body.motor_kill[i] = motorKill[i] ? 1 : 0;
  body.imu_dropout = imuDropout ? 1 : 0;
  enqueue([body] { sitl()->set_faults(&body); });
  emit logLine("rtos engine: faults pushed");
}

void SimWorker::sendNoise(float accSigma, float accBiasClip, bool accEn,
                          float gyrSigma, float gyrBiasClip, bool gyrEn,
                          float magSigma, float magBiasClip, bool magEn) {
  vsim_ctl_noise_t body{};
  body.acc_sigma = accSigma;
  body.acc_bias_clip = accBiasClip;
  body.acc_enable = accEn;
  body.gyr_sigma = gyrSigma;
  body.gyr_bias_clip = gyrBiasClip;
  body.gyr_enable = gyrEn;
  body.mag_sigma = magSigma;
  body.mag_bias_clip = magBiasClip;
  body.mag_enable = magEn;
  enqueue([body] { sitl()->set_noise(&body); });
  emit logLine("rtos engine: noise pushed");
}

void SimWorker::sendWind(const WindConfig &w) {
  vsim_ctl_wind_t body{};
  body.steady[0] = w.steady.x();
  body.steady[1] = w.steady.y();
  body.steady[2] = w.steady.z();
  body.gust_amp = w.gustAmp;
  body.gust_period = w.gustPeriod;
  body.turb_sigma = w.turbSigma;
  body.turb_tau = w.turbTau;
  body.enable = w.enabled ? 1 : 0;
  enqueue([body] { sitl()->set_wind(&body); });
  emit logLine("rtos engine: wind pushed");
}

bool SimWorker::baroErrBody(const BaroErrConfig &c, vsim_ctl_baro_err_t &out,
                            QString *why) {
  auto bad = [&](const char *field) {
    if (why)
      *why = QString::fromLatin1(field);
    return false;
  };
  // Same bounds as the engine (vsim_proto.h, VSIM_CTL_SET_BARO_ERR). Written as
  // "in range" so a NaN fails every test and is refused.
  if (!(c.noisePa >= 0.0f && c.noisePa <= 500.0f))
    return bad("noise_pa (0 to 500 Pa)");
  if (!(c.walkPaPerSqrtS >= 0.0f && c.walkPaPerSqrtS <= 50.0f))
    return bad("walk_pa_per_sqrt_s (0 to 50 Pa/sqrt(s))");
  if (!(c.lagMs >= 0.0f && c.lagMs <= 2000.0f))
    return bad("lag_ms (0 to 2000 ms)");
  if (!(c.rateHz == 0.0f || (c.rateHz >= 1.0f && c.rateHz <= 1000.0f)))
    return bad("rate_hz (0, or 1 to 1000 Hz)");
  out = vsim_ctl_baro_err_t{};
  out.noise_pa = c.noisePa;
  out.walk_pa_per_sqrt_s = c.walkPaPerSqrtS;
  out.lag_ms = c.lagMs;
  out.rate_hz = c.rateHz;
  return true;
}

void SimWorker::setCtlSinkForTest(
    std::function<void(uint32_t, const void *, size_t)> sink) {
  g_ctlSink = std::move(sink);
}

bool SimWorker::sendBaroErr(const BaroErrConfig &c) {
  vsim_ctl_baro_err_t body{};
  QString why;
  if (!baroErrBody(c, body, &why)) {
    emit logLine(QStringLiteral("rtos engine: barometer error NOT sent: %1 out of range")
                     .arg(why));
    return false;
  }
  if (g_ctlSink)
    g_ctlSink(VSIM_CTL_SET_BARO_ERR, &body, sizeof body);
  enqueue([body] {
    if (const vayu_sitl_api_t *api = sitl(); api && api->ctl)
      api->ctl(VSIM_CTL_SET_BARO_ERR, &body, sizeof body);
  });
  emit logLine("rtos engine: barometer error pushed");
  return true;
}

bool SimWorker::gpsBody(const GpsConfig &c, vsim_ctl_gps_t &out, QString *why) {
  auto bad = [&](const char *field) {
    if (why)
      *why = QString::fromLatin1(field);
    return false;
  };
  vsim_ctl_gps_t b{};
  if (c.enabled) {
    // Same bounds as the engine (vsim_proto.h, VSIM_CTL_SET_GPS), written as "in
    // range" so a NaN fails every test and is refused.
    if (!(c.rateHz >= 1.0f && c.rateHz <= 50.0f))
      return bad("rate_hz (1 to 50 Hz)");
    if (!(c.posNoiseM >= 0.0f && c.posNoiseM <= 50.0f))
      return bad("pos_noise_m (0 to 50 m)");
    if (!(c.velNoiseMps >= 0.0f && c.velNoiseMps <= 5.0f))
      return bad("vel_noise_mps (0 to 5 m/s)");
    if (!(c.lagMs >= 0.0f && c.lagMs <= 1000.0f))
      return bad("lag_ms (0 to 1000 ms)");
    if (!(c.sats >= 4 && c.sats <= 32))
      return bad("sats (4 to 32)");
    b.enable = 1;
    b.rate_hz = c.rateHz;
    b.pos_noise_m = c.posNoiseM;
    b.vel_noise_mps = c.velNoiseMps;
    b.lag_ms = c.lagMs;
    b.sats = static_cast<uint32_t>(c.sats);
  }
  out = b;
  return true;
}

bool SimWorker::gpsGlitchBody(const GpsGlitchConfig &c,
                              vsim_ctl_gps_glitch_t &out, QString *why) {
  auto bad = [&](const char *field) {
    if (why)
      *why = QString::fromLatin1(field);
    return false;
  };
  const int mode = static_cast<int>(c.mode);
  if (mode < 0 || mode > 3)
    return bad("mode (0 to 3)");
  vsim_ctl_gps_glitch_t b{};
  if (mode != 0) {
    if (!(c.durationS >= 0.0f && c.durationS <= 3600.0f))
      return bad("duration_s (0 to 3600 s)");
    // The engine checks each axis, |offset_ned[i]| <= 100000 m (vsim_inproc.cpp);
    // a NaN or an infinity fails the comparison.
    const float lim = 100000.0f;
    if (!(std::fabs(c.offsetN) <= lim && std::fabs(c.offsetE) <= lim &&
          std::fabs(c.offsetD) <= lim))
      return bad("offset (each axis within 100000 m)");
    b.mode = mode;
    b.offset_ned[0] = c.offsetN;
    b.offset_ned[1] = c.offsetE;
    b.offset_ned[2] = c.offsetD;
    b.duration_s = c.durationS;
  }
  out = b;
  return true;
}

bool SimWorker::sendGps(const GpsConfig &c) {
  vsim_ctl_gps_t body{};
  QString why;
  if (!gpsBody(c, body, &why)) {
    emit logLine(QStringLiteral("rtos engine: GPS NOT sent: %1 out of range")
                     .arg(why));
    return false;
  }
  if (g_ctlSink)
    g_ctlSink(VSIM_CTL_SET_GPS, &body, sizeof body);
  enqueue([body] {
    if (const vayu_sitl_api_t *api = sitl(); api && api->ctl)
      api->ctl(VSIM_CTL_SET_GPS, &body, sizeof body);
  });
  emit logLine(c.enabled ? "rtos engine: GPS receiver pushed"
                         : "rtos engine: GPS receiver off pushed");
  return true;
}

bool SimWorker::sendGpsGlitch(const GpsGlitchConfig &c) {
  vsim_ctl_gps_glitch_t body{};
  QString why;
  if (!gpsGlitchBody(c, body, &why)) {
    emit logLine(
        QStringLiteral("rtos engine: GPS glitch NOT sent: %1 out of range")
            .arg(why));
    return false;
  }
  if (g_ctlSink)
    g_ctlSink(VSIM_CTL_SET_GPS_GLITCH, &body, sizeof body);
  enqueue([body] {
    if (const vayu_sitl_api_t *api = sitl(); api && api->ctl)
      api->ctl(VSIM_CTL_SET_GPS_GLITCH, &body, sizeof body);
  });
  emit logLine("rtos engine: GPS glitch pushed");
  return true;
}

void SimWorker::sendWorld(const WorldConfig &w) {
  vsim_ctl_world_t body{};
  body.gravity = w.gravity;
  body.ground_z = w.ground_z;
  body.restitution = w.restitution;
  body.linear_drag = w.linear_drag;
  body.angular_drag = w.angular_drag;
  body.ground_right_gain = w.ground_right_gain;
  body.ground_right_damp = w.ground_right_damp;
  enqueue([body] { sitl()->set_world(&body); });
  emit logLine("rtos engine: world pushed");
}

void SimWorker::sendObstacles(const QVector<Obstacle> &obs) {
  // Clear, then append each shape — as separate queued ops so they apply in
  // order on the worker thread (CLEAR before each ADD).
  enqueue([] { sitl()->clear_obstacles(); });
  for (const Obstacle &o : obs) {
    vsim_ctl_obstacle_t b{};
    b.type = o.type;
    b.pos[0] = o.pos.x();
    b.pos[1] = o.pos.y();
    b.pos[2] = o.pos.z();
    b.size[0] = o.size.x();
    b.size[1] = o.size.y();
    b.size[2] = o.size.z();
    b.rot_deg[0] = o.rotate.x();
    b.rot_deg[1] = o.rotate.y();
    b.rot_deg[2] = o.rotate.z();
    b.restitution = o.restitution;
    enqueue([b] { sitl()->add_obstacle(&b); });
  }
  emit logLine(QString("rtos engine: %1 obstacles pushed").arg(obs.size()));
}

#if VAYU_SITL_ABI_VERSION >= 5 && defined(VSIM_ENV_CAP)
// The local ENV constants and wire sizes (TreeColliderWindow.h/.cpp) against the
// SDK's own, wherever the SDK has them: a change on the engine side stops this
// build instead of silently sending frames the engine drops.
static_assert(vsim::procgen::kEnvBegin == std::uint32_t(VSIM_CTL_ENV_BEGIN),
              "ENV_BEGIN subtype differs from the SDK's");
static_assert(vsim::procgen::kEnvAdd == std::uint32_t(VSIM_CTL_ENV_ADD),
              "ENV_ADD subtype differs from the SDK's");
static_assert(vsim::procgen::kEnvCommit == std::uint32_t(VSIM_CTL_ENV_COMMIT),
              "ENV_COMMIT subtype differs from the SDK's");
static_assert(vsim::procgen::kEnvClear == std::uint32_t(VSIM_CTL_ENV_CLEAR),
              "ENV_CLEAR subtype differs from the SDK's");
static_assert(vsim::procgen::kEnvAddMax == VSIM_ENV_ADD_MAX,
              "cylinders per ENV_ADD differ from the SDK's");
static_assert(vsim::procgen::kEnvCap == VSIM_ENV_CAP,
              "ENV cap differs from the SDK's");
static_assert(sizeof(vsim_env_cyl_t) == 5 * sizeof(float) &&
                  offsetof(vsim_env_cyl_t, z) == 2 * sizeof(float) &&
                  offsetof(vsim_env_cyl_t, radius) == 3 * sizeof(float) &&
                  offsetof(vsim_env_cyl_t, height) == 4 * sizeof(float),
              "vsim_env_cyl_t is not x, y, z, radius, height as floats");
static_assert(sizeof(std::uint32_t) + vsim::procgen::kEnvAddMax * sizeof(vsim_env_cyl_t) ==
                  sizeof(vsim_ctl_env_add_t),
              "ENV_ADD wire size (4 + 20 n, n up to 12) differs from the SDK's");
static_assert(sizeof(float) == sizeof(vsim_ctl_env_commit_t),
              "ENV_COMMIT body is not one float");
#endif

bool SimWorker::envCollidersAvailable() {
#if VAYU_SITL_ABI_VERSION >= 5 && defined(VSIM_ENV_CAP)
  return true;
#else
  return false;
#endif
}

bool SimWorker::applyEnvSet(const vayu_sitl_api_t *api,
                            const std::vector<std::vector<uint8_t>> &adds,
                            const std::vector<uint8_t> &commit) {
#if VAYU_SITL_ABI_VERSION >= 5 && defined(VSIM_ENV_CAP)
  if (!api || !api->ctl)
    return false;
  using namespace vsim::procgen;
  api->ctl(kEnvBegin, nullptr, 0);
  for (const auto &m : adds)
    api->ctl(kEnvAdd, m.data(), m.size());
  api->ctl(kEnvCommit, commit.data(), commit.size());
  return true;
#else
  (void)api;
  (void)adds;
  (void)commit;
  return false;
#endif
}

bool SimWorker::applyEnvClear(const vayu_sitl_api_t *api) {
#if VAYU_SITL_ABI_VERSION >= 5 && defined(VSIM_ENV_CAP)
  if (!api || !api->ctl)
    return false;
  api->ctl(vsim::procgen::kEnvClear, nullptr, 0);
  return true;
#else
  (void)api;
  return false;
#endif
}

void SimWorker::setTreeColliderSinkForTest(
    std::function<void(const procgen::ColliderWindow &)> sink) {
  g_treeSink = std::move(sink);
}

void SimWorker::sendTreeColliders(const procgen::ColliderWindow &w) {
  if (g_treeSink)
    g_treeSink(w);
  if (!envCollidersAvailable()) {
    if (!env_unsupported_logged_) {
      env_unsupported_logged_ = true;
      qWarning("tree colliders disabled: the engine SDK this Navigator was built "
               "against has no environment cylinders (needs ABI >= 5 with ENV); "
               "trees will not collide");
      emit logLine("rtos engine: tree colliders disabled (SDK has no ENV support)");
    }
    return;
  }
  if (w.dropped > 0) {
    qWarning("tree colliders: %zu trunks over the engine cap of %zu were left out "
             "(the nearest %zu are sent)",
             w.dropped, procgen::kEnvCap, w.cylinders.size());
    emit logLine(QString("rtos engine: WARNING: %1 tree colliders over the cap of %2 "
                         "left out (farthest first)")
                     .arg(w.dropped)
                     .arg(procgen::kEnvCap));
  }
  if (w.cylinders.empty()) {
    enqueue([] { applyEnvClear(sitl()); });
    return;
  }
  auto adds = procgen::encodeEnvAdds(w.cylinders);
  auto commit = procgen::encodeEnvCommit();
  enqueue([adds = std::move(adds), commit = std::move(commit)] {
    applyEnvSet(sitl(), adds, commit);
  });
}

void SimWorker::sendRates(int imuHz, int physicsHz, int poseHz) {
  vsim_ctl_rates_t b{};
  b.imu_hz = static_cast<uint32_t>(imuHz);
  b.physics_hz = static_cast<uint32_t>(physicsHz);
  b.pose_hz = static_cast<uint32_t>(poseHz);
  enqueue([b] { sitl()->set_rates(&b); });
  emit logLine(QString("rtos engine: rates imu=%1 physics=%2 pose=%3 Hz")
                   .arg(imuHz)
                   .arg(physicsHz)
                   .arg(poseHz));
}

void SimWorker::sendWorldMesh(const QString &path, quint32 verts, quint32 tris,
                              quint32 nodes, float restitution,
                              bool doubleSided) {
  const QByteArray pb = path.toLocal8Bit();
  vsim_ctl_world_mesh_t b{};
  if (pb.size() >= int(sizeof(b.path))) {
    emit logLine("rtos engine: world-mesh path too long");
    return;
  }
  b.vertex_count = verts;
  b.triangle_count = tris;
  b.node_count = nodes;
  b.flags = doubleSided ? 1u : 0u;
  b.restitution = restitution;
  b.path_len = static_cast<uint32_t>(pb.size());
  std::memcpy(b.path, pb.constData(), pb.size());
  enqueue([b] { sitl()->set_world_mesh(&b); });
  emit logLine(
      QString("rtos engine: world mesh -> %1 (%2 tris)").arg(path).arg(tris));
}

void SimWorker::clearWorldMesh() {
  enqueue([] { sitl()->clear_world_mesh(); });
  emit logLine("rtos engine: world mesh cleared");
}

// Drive the in-process RTOS engine: boot the firmware + physics, enable the
// serial RC feeder, then loop applying queued config, stepping (1 ms paced),
// and publishing pose at ~60 Hz. The engine stays booted across Stop/Re-Start
// (boot is idempotent), so this just resumes the loop.
void SimWorker::runEngine() {
  // The module is loaded lazily, so this is where a missing or ABI-mismatched
  // firmware build surfaces. Report the loader's reason rather than a bare
  // "boot failed": missing file and version mismatch have different fixes.
  if (!SitlModule::instance().available()) {
    emit logLine("rtos engine: " + SitlModule::instance().error());
    emit stoppedCleanly();
    return;
  }
  if (sitl()->boot(telemetry_cb_, telemetry_user_) != 0) {
    emit logLine("rtos engine: boot failed");
    emit stoppedCleanly();
    return;
  }
  emit logLine("rtos engine: loaded " + SitlModule::instance().path() + " [" +
               SitlModule::instance().buildId() + "]");
  // RC from the RcBridge pty / remote transmitter. enable_serial_rc() is asked
  // for on every Start: the engine keeps ONE feeder, a new call retires the
  // previous reader and re-reads VAYU_UART_RC_PATH. Needs SDK v0.7.1 or later:
  // v0.4.0 added a reader per call (the arm switch flickered) and v0.5.0 to
  // v0.7.0 joined the old reader on this thread while it waited for the
  // stopped engine, so the second Start never came online. An older module
  // is asked once per process, as before.
  static std::atomic<bool> oldModuleFeederStarted{false};
  static QString feederPty; // the pty an older module's one feeder opened
  const QString rcPath = qEnvironmentVariable("VAYU_UART_RC_PATH");
  if (moduleRestartsRcFeeder(SitlModule::instance().buildId())) {
    sitl()->enable_serial_rc();
    emit logLine("rtos engine: RC feeder reads " + rcPath);
  } else if (!oldModuleFeederStarted.exchange(true,
                                              std::memory_order_acq_rel)) {
    feederPty = rcPath;
    sitl()->enable_serial_rc();
    emit logLine("rtos engine: RC feeder reads " + feederPty);
  } else if (const QString w = staleFeederWarning(rcPath, feederPty);
             !w.isEmpty()) {
    // The older module's feeder keeps the pty it opened first; a bridge that
    // moved to a new path leaves RC silently not reaching the firmware.
    emit logLine(w);
  }
  sitl()->run_begin();
  // Hard-contact limit: the engine's own default is off, so without this a
  // fall costs nothing. Sent here on the stepper thread, every start (the
  // module outlives Stop/Re-Start and keeps the value across a reset).
  {
    const vsim_ctl_crash_limit_t lim{vsim::crash::kLimitMps};
    sitl()->ctl(VSIM_CTL_SET_CRASH_LIMIT, &lim, sizeof lim);
  }
  emit logLine("rtos engine: online");
  emit online();

  // From here until the loop ends, host frames for the firmware UART are queued
  // and applied below, between steps, not injected from the GUI thread.
  SitlModule::instance().router().set(
      [this](std::function<void()> op) { enqueue(std::move(op)); });

  vsim_pose_frame_t pose;
  int n = 0;
  while (!stop_flag_.load(std::memory_order_acquire)) {
    // Apply config queued from the GUI thread (engine is single-threaded).
    {
      std::vector<std::function<void()>> batch;
      {
        std::lock_guard<std::mutex> lk(cmd_mtx_);
        batch.swap(cmds_);
      }
      for (auto &op : batch)
        op();
    }
    sitl()->run_step();    // one 1 ms step, wall-clock paced
    if ((++n & 15) == 0) { // ~62.5 Hz to the renderer
      // Zeroed first: an older module writes a shorter frame and would
      // otherwise leave the previous call's crash bytes in the tail.
      vsim::crash::readPose(
          [](vsim_pose_frame_t *out, size_t size) {
            return sitl()->get_pose(out, size);
          },
          pose);
      emitFromFrame(&pose);
    }
  }
  // Stop routing first; set() waits out any dispatch in flight, so this last
  // drain applies every frame queued for this run (none is left to replay at
  // the next start).
  SitlModule::instance().router().set({});
  {
    std::vector<std::function<void()>> batch;
    {
      std::lock_guard<std::mutex> lk(cmd_mtx_);
      batch.swap(cmds_);
    }
    for (auto &op : batch)
      op();
  }
  emit logLine("rtos engine: stopped");
  emit stoppedCleanly();
}

void SimWorker::emitFromFrame(const void *bytes) {
  const auto *frame = reinterpret_cast<const vsim_pose_frame_t *>(bytes);
  SimSnapshot snap;
  snap.pos_w = Vec3(frame->pos_w[0], frame->pos_w[1], frame->pos_w[2]);
  snap.att = Quat(frame->quat_wxyz[0], frame->quat_wxyz[1], frame->quat_wxyz[2],
                  frame->quat_wxyz[3]);
  snap.vel_w = Vec3(frame->vel_w[0], frame->vel_w[1], frame->vel_w[2]);
  snap.omega_b = Vec3(frame->omega_b[0], frame->omega_b[1], frame->omega_b[2]);
  for (int i = 0; i < 4; ++i) {
    snap.motor_omega[i] = frame->motor_omega[i];
    snap.motor_duty[i] = frame->motor_duty[i];
  }
  snap.tick_count =
      (static_cast<uint64_t>(frame->tick_hi) << 32) | frame->tick_lo;
  snap.wind_w = Vec3(frame->wind_w[0], frame->wind_w[1], frame->wind_w[2]);
  snap.airspeed = frame->airspeed;
  // Not under an ABI guard like sendAtmosphere: this reads the pose frame the
  // pinned header defines, and a frame without the field never reaches here (the
  // attach path skips frames older than VSIM_PROTO_VERSION or shorter than the
  // struct; the in-process path reads into a full struct).
  snap.air_density_ratio = frame->air_density_ratio;
  snap.ge_factor = frame->ge_factor;
  snap.batt_voltage = frame->batt_voltage;
  snap.batt_current = frame->batt_current;
  snap.batt_mah_used = frame->batt_mah_used;
  snap.batt_soc = frame->batt_soc;
  snap.crash_flags = frame->crash_flags;
  snap.peak_impact = frame->peak_impact;
  snap.ctl_caps = frame->ctl_caps;
  snap.ctl_unknown = frame->ctl_unknown;
  {
    std::lock_guard<std::mutex> lk(snap_mtx_);
    last_snap_ = snap;
  }
  emit poseUpdated(snap);
}

void SimWorker::startAttach(const QString &posePath) {
  attach_only_ = true;
  attach_pose_path_ = posePath;
  start();
}

void SimWorker::run() {
  stop_flag_.store(false, std::memory_order_release);
  if (attach_only_)
    runAttach(); // mirror an external sim's pose FIFO
  else {
    g_steppingWorkers.fetch_add(1);
    runEngine(); // drive the in-process RTOS engine
    g_steppingWorkers.fetch_sub(1);
  }
}

bool SimWorker::shutdownEngine() {
  if (g_steppingWorkers.load() > 0) {
    qWarning("[sitl] engine not stopped at exit: a worker is still stepping");
    return false;
  }
  SitlModule::shutdownIfLoaded();
  return true;
}

void SimWorker::setSteppingForTest(int workers) {
  g_steppingWorkers.store(workers);
}

// Viewer-only mode: read an EXISTING pose FIFO published by an external sim
// (e.g. a headless vayu_sitl_rtos run) and emit poseUpdated.
void SimWorker::runAttach() {
#ifdef _WIN32
  // The external sim publishes its pose on a POSIX FIFO; there is none to
  // attach to on Windows (the UI disables the button too).
  emit logLine("attach: an external sim needs a POSIX host -- not on Windows");
  emit stoppedCleanly();
  return;
#else
  // Wait briefly for the file to appear (the external sim may publish it a
  // moment after launch).
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(20);
  const QByteArray p = attach_pose_path_.toLocal8Bit();
  while (!stop_flag_.load(std::memory_order_acquire)) {
    pose_fd_ = ::open(p.constData(), O_RDONLY | O_NONBLOCK);
    if (pose_fd_ >= 0)
      break;
    if (std::chrono::steady_clock::now() > deadline) {
      emit logLine("attach: external pose FIFO never appeared");
      emit stoppedCleanly();
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  if (pose_fd_ < 0) {
    emit stoppedCleanly();
    return;
  }
  emit logLine("attached to external sim: " + attach_pose_path_);
  emit online();

  // Magic-resync buffer: walk to the next frame boundary on a mid-stream
  // connect / short read. Tolerate startup EOF (writer-less FIFO returns 0)
  // until the producer connects, bounded by a grace window.
  std::string buf;
  bool producer_seen = false;
  const auto startup_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!stop_flag_.load(std::memory_order_acquire)) {
    char chunk[2048];
    ssize_t r = ::read(pose_fd_, chunk, sizeof(chunk));
    if (r > 0) {
      producer_seen = true;
      buf.append(chunk, static_cast<size_t>(r));
    } else if (r == 0) {
      if (producer_seen)
        break; // producer connected, then went away
      if (std::chrono::steady_clock::now() > startup_deadline) {
        emit logLine("attach: no pose producer within startup grace");
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    } else if (r < 0 && errno != EAGAIN) {
      break; // hard error
    } else {
      producer_seen = true;
      std::this_thread::sleep_for(std::chrono::milliseconds(8));
    }

    // Emit only the LATEST complete pose frame per iteration (latest-wins).
    size_t pos = 0;
    const void *last_good = nullptr;
    while (pos + sizeof(vsim_hdr_t) <= buf.size()) {
      const auto *hdr = reinterpret_cast<const vsim_hdr_t *>(buf.data() + pos);
      if (hdr->magic != VSIM_MAGIC) {
        ++pos;
        continue;
      }
      const size_t need = sizeof(vsim_hdr_t) + hdr->payload_bytes;
      if (pos + need > buf.size())
        break; // incomplete tail
      // Append-only frame: a newer sim sends a longer tail we ignore, so accept
      // any version >= ours whose payload holds every field we read. (A frame
      // from an older sim lacks the tail and is skipped, not misread.)
      if (hdr->version >= VSIM_PROTO_VERSION && hdr->type == VSIM_FRAME_POSE &&
          need >= sizeof(vsim_pose_frame_t)) {
        last_good = buf.data() + pos;
      }
      pos += need;
    }
    if (last_good)
      emitFromFrame(last_good);
    if (pos > 0)
      buf.erase(0, pos);
  }

  if (pose_fd_ >= 0) {
    ::close(pose_fd_);
    pose_fd_ = -1;
  }
  emit logLine("detached from external sim");
  emit stoppedCleanly();
#endif
}

} // namespace vsim
