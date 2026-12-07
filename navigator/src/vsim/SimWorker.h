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
#pragma once

#include "VsimTypes.h"

#include "vayu_sitl_abi.h" // vayu_sitl_telemetry_fn
#include "vsim_proto.h"    // vsim_ctl_reset_t

#include <QObject>
#include <QString>
#include <QThread>
#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <vector>

namespace vsim::procgen {
struct ColliderWindow;
}

namespace vsim {

// Snapshot of "what the renderer needs to draw the drone". Decoded from
// a vsim_pose_frame_t coming off /tmp/vsim_pose; sent to the GUI thread
// via Qt::QueuedConnection at ~60 Hz; intentionally small + trivially
// copyable.
//
// Types here are still QVector3D / QQuaternion (aliased in VsimTypes.h)
// so SimRendererWidget keeps consuming this struct unchanged.
struct SimSnapshot {
  Vec3 pos_w = {0, 0, 0};
  Quat att = Quat(1, 0, 0, 0);
  Vec3 vel_w = {0, 0, 0};
  Vec3 omega_b = {0, 0, 0};
  std::array<float, 4> motor_omega = {0, 0, 0, 0};
  std::array<float, 4> motor_duty = {0, 0, 0, 0};
  uint64_t tick_count = 0;
  // sim-fidelity telemetry (pose proto v3); zero until each phase populates it.
  Vec3 wind_w = {0, 0, 0};    // instantaneous world wind [m/s] NED
  float airspeed = 0.0f;      // ‖v_rel‖ [m/s]
  float ge_factor = 1.0f;     // ground-effect multiplier
  float air_density_ratio = 1.0f; // live rho / rho_0 (pose proto v4)
  float batt_voltage = 0.0f;  // [V]
  float batt_current = 0.0f;  // [A]
  float batt_mah_used = 0.0f; // [mAh]
  float batt_soc = 0.0f;      // [0,1]
  // impact and crash (pose proto v5); zero from a module without the tail.
  uint32_t crash_flags = 0;   // VSIM_POSE_CRASHED
  float peak_impact = 0.0f;   // strongest contact normal speed since reset [m/s]
  // what the engine supports (pose proto v6): VSIM_CAP_* bits, and the count of
  // control messages whose subtype it did not recognise (it ignored them).
  uint32_t ctl_caps = 0;
  uint32_t ctl_unknown = 0;
};

// SimWorker -- in-process RTOS SITL engine driver (+ external pose-stream attach).
//
// The engine is the firmware compiled for the host, loaded at runtime from
// libvayu_sitl (see SitlModule) and driven through its vtable. Navigator links
// no firmware, so a module that is missing or built against another ABI leaves
// the simulator unavailable rather than breaking the build or the app.
//
// Default (engine) lifecycle:
//   1. construct on the GUI thread; setTelemetrySink(cb, user) so firmware
//      telemetry reaches the GUI.
//   2. start() -- worker thread boots the module (the REAL vaios firmware +
//      in-process vsim physics, no external daemon, no FIFO), enables the
//      serial RC feeder (RcBridge pty / remote transmitter), then loops:
//      drain queued config -> run_step (1 ms, wall-clock paced) -> get_pose ->
//      poseUpdated (~60 Hz), until requestStop().
//   3. requestStop() -- sets the stop flag; the worker exits the loop. The
//      firmware/scheduler stay booted (idempotent), so Re-Start just resumes.
//
// The engine runs firmware AND physics in one deterministic stepper. sendX()
// (GUI thread) enqueues a config op applied on the worker thread between steps
// via the module's config surface (the engine is single-threaded).
//
// startAttach() is a viewer-only mode: read an existing pose FIFO published by
// an EXTERNAL sim (e.g. a headless vayu_sitl_rtos run) and emit poseUpdated,
// mirroring a sim we don't own. No engine, no config; sendX() are no-ops.
class SimWorker : public QThread {
  Q_OBJECT
public:
  explicit SimWorker(QObject *parent = nullptr);
  ~SimWorker() override;

  // Retained for source compatibility; the engine runs in-process, so there is
  // no external binary to resolve. No-op.
  void setVsimBinary(const QString &path) { vsim_bin_ = path; }

  // Sink for firmware telemetry: the engine calls this with each run of UART2
  // bytes, from the worker thread. Set before start(); the module owns the
  // plumbing, so the GUI never holds a firmware struct.
  void setTelemetrySink(vayu_sitl_telemetry_fn cb, void *user) {
    telemetry_cb_ = cb;
    telemetry_user_ = user;
  }

  // Whether the engine module with this build id ("v0.7.1 2026-12-07") keeps ONE
  // RC feeder when enable_serial_rc() is called again and restarts it without
  // blocking: SDK v0.7.1 or later. Anything older, or an id that does not start
  // with vMAJOR.MINOR.PATCH, is taken as not. Exposed for the test.
  static bool moduleRestartsRcFeeder(const QString &buildId);
  // For a module that keeps the feeder it opened on the first Start: the log
  // warning when the RC bridge pty is now `rcPath` but the feeder still reads
  // `feederPty`; empty when they are the same. Exposed for the test.
  static QString staleFeederWarning(const QString &rcPath,
                                    const QString &feederPty);

  // Snapshot getter for pull-style consumers.
  SimSnapshot snapshot() const;

  // Viewer-only mode: read an EXISTING pose FIFO published by an external sim
  // (e.g. a headless vayu_sitl_rtos run) and emit poseUpdated, so the GCS
  // renderer can mirror a sim it doesn't own. No config channel; sendX() no-op.
  void startAttach(const QString &posePath);

  // Tell the worker to shut down (also called from destructor). The engine
  // stays booted (idempotent); attach mode just closes the pose FIFO.
  void requestStop();

  // Reset the in-process physics. With no args, respawns at level pose slightly
  // above ground (matches the engine's own initial state).
  // seed: non-zero deterministically re-seeds the engine's sensor-noise RNG and
  // zeroes the random-walk biases (identical reset => identical noise); 0 leaves
  // the noise stream free-running (legacy).
  void sendReset(uint32_t seed = 0);
  // Re-spawn at a specific NED world position, level attitude, zero velocity.
  // Used to lift the drone onto the terrain surface when a world loads.
  void sendResetPose(float x, float y, float z, uint32_t seed = 0);

  // The reset body sendResetPose enqueues (exposed so the seed plumbing is
  // testable without an engine).
  static vsim_ctl_reset_t resetBody(float x, float y, float z, uint32_t seed);
  // The seed a run uses: the configured fixed one, or `entropy` when random per
  // start. Never 0 (0 would mean "do not seed").
  static uint32_t resolveResetSeed(bool randomPerStart, uint32_t fixedSeed,
                                   uint32_t entropy);

  // Test-rig mode (VSIM_CTL_SET_TESTRIG): pin translation, leave rotation free —
  // a frictionless attitude gimbal. Pair with sendRigPose to pose the airframe.
  void sendTestRig(bool on);

  // Re-spawn at a specific orientation (NED roll/pitch/yaw in degrees). Used with
  // the test rig to tilt the vehicle on the stand for inspection.
  void sendRigPose(float rollDeg, float pitchDeg, float yawDeg);

  // Push mass properties + motor layout (VSIM_CTL_SET_GEOMETRY). The
  // mesh/scale/com fields of `g` stay GCS-side; only mass, the inertia
  // tensor, and the 4-motor params cross the wire.
  void sendGeometry(const GeometryConfig &g);
  // Body drag (VSIM_CTL_SET_ATMOS) for an airframe of this prop radius [m].
  // sendGeometry calls it, so every geometry push (start, edit, re-assert)
  // carries the drag with it.
  void sendAtmosphere(float propRadius);

  // Tests only: run the queued engine ops now, on the calling thread, as the
  // worker loop would. The engine api (SitlModule::setApiForTest) is a stub.
  void runQueuedForTest();

  // At process exit, after every worker is gone: stop the engine's own threads
  // (SitlModule::shutdownIfLoaded). The engine's stop_and_join must not run
  // while a worker is still stepping, so with one running this does nothing,
  // logs it, and returns false. Never call it on a simulator Stop: the engine
  // cannot be restarted afterwards.
  static bool shutdownEngine();
  static void setSteppingForTest(int workers); // tests only

  // Push environment + aerodynamics (VSIM_CTL_SET_WORLD).
  void sendWorld(const WorldConfig &w);

  // Replace the physics obstacle set: a CLEAR frame then one ADD per shape
  // (VSIM_CTL_CLEAR_OBSTACLES / VSIM_CTL_ADD_OBSTACLE).
  void sendObstacles(const QVector<Obstacle> &obs);

  // Replace the engine's environment-cylinder set (trunks) with `w`: ENV_BEGIN,
  // every ENV_ADD (12 per frame) and ENV_COMMIT run as ONE queued op between
  // two steps, so the engine never holds a half-built set. An empty window is
  // ENV_CLEAR. A window that was cut at the engine's cap (w.dropped > 0) is
  // logged with the count. The user obstacles of sendObstacles are separate
  // and untouched. Without ENV support in the SDK this was built against
  // (envCollidersAvailable()) it logs a warning once and sends nothing.
  void sendTreeColliders(const procgen::ColliderWindow &w);

  // Test seam: while set, every window handed to sendTreeColliders is also
  // given to `sink` (empty cylinders = a clear), before the SDK gate, so a test
  // sees what the GUI asked to send on an SDK without ENV too. GUI thread only.
  static void setTreeColliderSinkForTest(
      std::function<void(const procgen::ColliderWindow &)> sink);

  // True when this build can send the environment cylinders: the SDK headers
  // it compiled against carry the generic ctl entry (ABI >= 5) and the ENV
  // messages (VSIM_ENV_CAP). The module is loaded for exactly that ABI
  // (SitlModule), so a loaded module has the entry. The engine offers no query
  // for ENV itself, so this is a compile-time fact about the headers.
  static bool envCollidersAvailable();

  // The ctl sequences sendTreeColliders queues, run on the engine's thread.
  // Return false (and send nothing) when envCollidersAvailable() is false.
  static bool applyEnvSet(const vayu_sitl_api_t *api,
                          const std::vector<std::vector<uint8_t>> &adds,
                          const std::vector<uint8_t> &commit);
  static bool applyEnvClear(const vayu_sitl_api_t *api);

  // Set sim loop rates (VSIM_CTL_SET_RATES). imuHz = firmware loop rate;
  // physicsHz/imuHz RK4 substeps run per sample; poseHz = render rate.
  void sendRates(int imuHz, int physicsHz, int poseHz);

  // Point the physics at a serialized BVH world-mesh file to mmap, or clear it
  // (VSIM_CTL_SET_WORLD_MESH / VSIM_CTL_CLEAR_WORLD_MESH).
  void sendWorldMesh(const QString &path, quint32 verts, quint32 tris,
                     quint32 nodes, float restitution, bool doubleSided);
  void clearWorldMesh();

  // Inject/clear failures (VSIM_CTL_SET_FAULTS): per-rotor kill + IMU dropout.
  void sendFaults(const std::array<bool, 4> &motorKill, bool imuDropout);

  // Push per-sensor noise model + enable (VSIM_CTL_SET_NOISE). enable=false
  // drops that sensor's feed (channel zeroed).
  void sendNoise(float accSigma, float accBiasClip, bool accEn, float gyrSigma,
                 float gyrBiasClip, bool gyrEn, float magSigma,
                 float magBiasClip, bool magEn);

  // Push the world wind field (VSIM_CTL_SET_WIND): steady + gust + turbulence.
  void sendWind(const WindConfig &w);

  // The engine's own limits for the barometer error (VSIM_CTL_SET_BARO_ERR). A
  // field outside them, or a non-finite one, makes the engine drop the whole
  // message and only count a reject, which nothing here can read back; so the
  // check is made before sending. On success fills `out`; on failure leaves it
  // alone and, when `why` is given, says which field.
  static bool baroErrBody(const BaroErrConfig &c, vsim_ctl_baro_err_t &out,
                          QString *why = nullptr);

  // Send the barometer error, queued between steps like the other config. A
  // value the engine would drop is refused here: nothing is sent, false is
  // returned and the reason is logged. All zero is a valid "off".
  bool sendBaroErr(const BaroErrConfig &c);

  // The engine's own limits for the modelled GPS receiver (VSIM_CTL_SET_GPS).
  // With `enabled` set, a field outside them or non-finite makes the engine drop
  // the whole message and only count a reject, so the check is made here before
  // sending. Disabled is always valid and fills an all-zero body (the engine's
  // "off"; the other fields are ignored). On failure `out` is left alone and,
  // when `why` is given, says which field.
  static bool gpsBody(const GpsConfig &c, vsim_ctl_gps_t &out,
                      QString *why = nullptr);

  // Same for the receiver fault (VSIM_CTL_SET_GPS_GLITCH). Mode None clears the
  // glitch and ignores the other fields. For Offset mode each axis is held to
  // 100000 m, which is exactly what the engine checks.
  static bool gpsGlitchBody(const GpsGlitchConfig &c,
                            vsim_ctl_gps_glitch_t &out,
                            QString *why = nullptr);

  // Send the receiver setting, queued between steps. A setting the engine would
  // drop is refused: nothing is sent, false is returned and the reason is
  // logged. A valid one also ends any glitch in progress (engine behaviour).
  bool sendGps(const GpsConfig &c);

  // Send a receiver fault. Same refusal rule as sendGps.
  bool sendGpsGlitch(const GpsGlitchConfig &c);

  // Test seam: while set, every generic ctl message built by the send* calls
  // that use it (sendBaroErr, sendGps, sendGpsGlitch) is also given to `sink` (opcode and body bytes)
  // before it is queued, so a test sees what the GUI asked for without an
  // engine. GUI thread only.
  static void setCtlSinkForTest(
      std::function<void(uint32_t subtype, const void *body, size_t len)> sink);

signals:
  void poseUpdated(SimSnapshot snap);
  void logLine(QString line);
  void stoppedCleanly();
  // Emitted once the engine is booted (or the attach FIFO is open), so callers
  // can safely push initial config (e.g. geometry).
  void online();

protected:
  void run() override;

private:
  void runEngine(); // default: drive the in-process RTOS engine
  void runAttach(); // legacy: read an existing pose FIFO
  void emitFromFrame(const void *frame_bytes);
  // Queue a config op to run on the worker thread between steps (no-op in
  // attach mode). The closure typically calls a module config function.
  void enqueue(std::function<void()> op);

  QString vsim_bin_; // retained, unused (engine is in-process)
  vayu_sitl_telemetry_fn telemetry_cb_ = nullptr;
  void *telemetry_user_ = nullptr;
  bool env_unsupported_logged_ = false;
  bool attach_only_ = false; // read an existing pose FIFO, don't run engine
  QString attach_pose_path_; // pose FIFO to attach to in attach-only mode

  int pose_fd_ = -1; // attach-only: the pose FIFO read fd

  std::atomic<bool> stop_flag_{false};

  // Config ops from the GUI thread, drained + applied on the worker thread.
  std::mutex cmd_mtx_;
  std::vector<std::function<void()>> cmds_;

  // Pose latch for snapshot() pull-style readers.
  mutable std::mutex snap_mtx_;
  SimSnapshot last_snap_;
};

} // namespace vsim

Q_DECLARE_METATYPE(vsim::SimSnapshot)
