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
#include "NavlinkRouter.h"
#include "NavlinkText.h"
#include "TxSeq.h"

#include "core/MathUtils.h" // float16_to_float32 (IMU delta reconstruction)
#include <QDateTime>        // t4 capture for TIME_SYNC
#include <QtGlobal>
#include <chrono>
#include <cstring>
#include <map>
#include <utility>
#include <vector>

extern "C" {
#include "navlink_msgs.h" // the generated codec — included ONLY here (RX side)
}

namespace {
constexpr float kRad2Deg = 57.29577951308232f;

// One thunk per wired leaf: cast ctx back to the router and call its hook,
// converting the v2 message into the GCS's own struct first.
void thunkAttitude(void *ctx, const navlink_frame_hdr_t *,
                   const navlink_attitude_euler_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (r->onAttitude) {
    AttitudeData a; // v2 is radians; AttitudeData is degrees (core/Types.h)
    a.roll = m->roll * kRad2Deg;
    a.pitch = m->pitch * kRad2Deg;
    a.yaw = m->yaw * kRad2Deg;
    r->onAttitude(a);
  }
}

void thunkImuRaw(void *ctx, const navlink_frame_hdr_t *,
                 const navlink_imu_raw_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  ImuData d;
  for (int i = 0; i < 3; i++) {
    d.acc[i] = m->acc[i];
    d.gyr[i] = m->gyr[i];
    d.mag[i] = m->mag[i];
  }
  d.tempC = m->temp;
  d.timestamp = m->sample_time_us;
  r->lastImu = d; // anchor for subsequent IMU_COMPRESSED deltas
  r->hasLastImu = true;
  if (r->onImu)
    r->onImu(d);
}

void thunkImuCompressed(void *ctx, const navlink_frame_hdr_t *,
                        const navlink_imu_compressed_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (!r->hasLastImu)
    return; // no anchor yet — drop until the next IMU_RAW (as v1 did)
  ImuData d = r->lastImu;
  for (int i = 0; i < 3; i++) {
    d.acc[i] += MathUtils::float16_to_float32(m->delta[i]);
    d.gyr[i] += MathUtils::float16_to_float32(m->delta[i + 3]);
    d.mag[i] += MathUtils::float16_to_float32(m->delta[i + 6]);
  }
  d.tempC += MathUtils::float16_to_float32(m->delta[9]);
  r->lastImu = d; // deltas chain off the reconstructed sample
  if (r->onImu)
    r->onImu(d);
}

void thunkRc(void *ctx, const navlink_frame_hdr_t *,
             const navlink_rc_channels_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (!r->onRc)
    return;
  RcData d; // RcData holds 14 channels; v2 carries 18 — take the first 14
  for (int i = 0; i < 14; i++)
    d.channels[i] = m->chan[i];
  r->onRc(d);
}

void thunkMotor(void *ctx, const navlink_frame_hdr_t *,
                const navlink_motor_telemetry_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (!r->onMotor)
    return;
  MotorData d; // MotorData holds 4 motors; v2 carries 8 — take the first 4
  for (int i = 0; i < 4; i++)
    d.speeds[i] = m->cmd[i];
  r->onMotor(d);
}

void thunkControlTrace(void *ctx, const navlink_frame_hdr_t *,
                       const navlink_control_trace_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (!r->onControlLoop)
    return;
  ControlLoopData d;
  d.roll_angle_setpoint = m->roll_angle_sp;
  d.pitch_angle_setpoint = m->pitch_angle_sp;
  d.yaw_angle_setpoint = m->yaw_angle_sp;
  d.roll_angle_current = m->roll_angle_curr;
  d.pitch_angle_current = m->pitch_angle_curr;
  d.yaw_angle_current = m->yaw_angle_curr;
  d.roll_rate_setpoint = m->roll_rate_sp;
  d.pitch_rate_setpoint = m->pitch_rate_sp;
  d.yaw_rate_setpoint = m->yaw_rate_sp;
  d.roll_rate_current = m->roll_rate_curr;
  d.pitch_rate_current = m->pitch_rate_curr;
  d.yaw_rate_current = m->yaw_rate_curr;
  d.roll_output = m->roll_out;
  d.pitch_output = m->pitch_out;
  d.yaw_output = m->yaw_out;
  d.throttle_output = m->thro_out;
  d.outer_dt = m->outer_dt;
  d.inner_dt = m->inner_dt;
  r->onControlLoop(d);
}

void thunkEstPerf(void *ctx, const navlink_frame_hdr_t *,
                  const navlink_est_perf_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (!r->onEstPerf)
    return;
  EstPerfData d;
  d.peak_us = m->peak_us;
  d.mean_us = m->mean_us;
  d.decim = m->decimation;
  d.rate_hz = m->rate_hz;
  r->onEstPerf(d);
}

void thunkBaro(void *ctx, const navlink_frame_hdr_t *,
               const navlink_baro_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (!r->onBaro)
    return;
  BaroData d;
  d.pressurePa = m->pressure;
  d.temperatureC = m->temperature;
  d.humidityRh = m->humidity;
  d.altitudeM = m->altitude;
  r->onBaro(d);
}

void thunkBattery(void *ctx, const navlink_frame_hdr_t *,
                  const navlink_battery_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (!r->onBattery)
    return;
  BatteryData d;
  d.voltage = m->voltage;
  d.counts = m->counts;
  d.flags = m->flags;
  r->onBattery(d);
}

void thunkFailsafeStatus(void *ctx, const navlink_frame_hdr_t *,
                         const navlink_failsafe_status_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (!r->onFailsafeStatus)
    return;
  FailsafeStatusData d;
  d.battLevel = m->batt_level;
  d.landCause = m->land_cause;
  d.flags = m->flags;
  d.armRefusal = m->arm_refusal;
  d.cells = m->cells;
  d.chkOff = m->chk_off;
  d.landAction = m->land_action;
  r->onFailsafeStatus(d);
}

void thunkGpsRaw(void *ctx, const navlink_frame_hdr_t *,
                 const navlink_gps_raw_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (!r->onGpsRaw)
    return;
  GpsRawData d;
  d.timeUs = m->time_us;
  d.latE7 = m->lat_e7;
  d.lonE7 = m->lon_e7;
  d.altMm = m->alt_mm;
  for (int i = 0; i < 3; ++i)
    d.velNedMmS[i] = m->vel_ned_mm_s[i];
  d.hAccMm = m->h_acc_mm;
  d.vAccMm = m->v_acc_mm;
  d.sAccMmS = m->s_acc_mm_s;
  d.pdopX100 = m->pdop_x100;
  d.fixType = m->fix_type;
  d.sats = m->sats;
  d.navFlags = m->nav_flags;
  r->onGpsRaw(d);
}

void thunkNotchStatus(void *ctx, const navlink_frame_hdr_t *,
                      const navlink_notch_status_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (!r->onNotchStatus)
    return;
  NotchStatusData d;
  d.enabled = m->enabled != 0;
  d.centerHz[0][0] = m->roll_hz0;
  d.centerHz[0][1] = m->roll_hz1;
  d.centerHz[0][2] = m->roll_hz2;
  d.centerHz[1][0] = m->pitch_hz0;
  d.centerHz[1][1] = m->pitch_hz1;
  d.centerHz[1][2] = m->pitch_hz2;
  d.centerHz[2][0] = m->yaw_hz0;
  d.centerHz[2][1] = m->yaw_hz1;
  d.centerHz[2][2] = m->yaw_hz2;
  r->onNotchStatus(d);
}

void thunkHslStatus(void *ctx, const navlink_frame_hdr_t *,
                    const navlink_hsl_status_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (!r->onHslStatus)
    return;
  HslStatusData d;
  d.recording = m->recording != 0;
  d.session = m->session;
  d.headSlot = m->head_slot;
  d.ringSectors = m->ring_sectors;
  d.wraps = m->wraps;
  d.droppedSectors = m->dropped_sectors;
  d.seq = m->seq;
  r->onHslStatus(d);
}

void thunkVerticalState(void *ctx, const navlink_frame_hdr_t *,
                        const navlink_vertical_state_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (!r->onVerticalState)
    return;
  VerticalStateData d;
  d.altitudeM = m->altitude;
  d.climbRateMs = m->climb_rate;
  d.verticalAccelMs2 = m->vertical_accel;
  d.baroAltitudeM = m->baro_altitude;
  d.aglM = m->agl;
  d.accelBiasMs2 = m->accel_bias;
  d.accelUnhealthy = m->accel_unhealthy != 0;
  d.valid = m->valid != 0;
  r->onVerticalState(d);
}

void thunkFlightMode(void *ctx, const navlink_frame_hdr_t *,
                     const navlink_flight_mode_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (r->onFlightMode)
    r->onFlightMode(m->mode, m->source);
}

void thunkHeartbeat(void *ctx, const navlink_frame_hdr_t *hdr,
                    const navlink_heartbeat_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (r->onHeartbeat)
    r->onHeartbeat(m->nav_state, m->timestamp, hdr->sysid);
  if (r->onHeartbeatCaps)
    r->onHeartbeatCaps(m->nav_state, m->capabilities);
}

void thunkParamValue(void *ctx, const navlink_frame_hdr_t *,
                     const navlink_param_value_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (!r->onParamValue)
    return;
  params::ParamCodec::ValueMsg v;
  v.id = navtext::fieldLatin1(m->param_id);
  v.index = m->index;
  v.count = m->count;
  v.generation = m->generation;
  v.type = m->type;
  std::memcpy(v.raw, m->value, 8);
  v.flags = m->flags;
  r->onParamValue(v);
}

void thunkSystemHealth(void *ctx, const navlink_frame_hdr_t *,
                       const navlink_system_health_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (r->onSystemHealth)
    r->onSystemHealth(m->tx_overflow, m->imu_drop, m->log_wrap, m->cpu_load);
}

void thunkStatustext(void *ctx, const navlink_frame_hdr_t *,
                     const navlink_statustext_t *m) {
  static_cast<NavlinkRouter *>(ctx)->handleStatusText(
      m->severity, m->id, m->chunk_seq, m->text, sizeof(m->text));
}

void thunkFaultStatus(void *ctx, const navlink_frame_hdr_t *,
                      const navlink_fault_status_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (!r->onFault)
    return;
  FaultEvent e;
  e.id = m->id;
  e.severity = m->severity;
  e.active = m->active != 0;
  e.text = navtext::fieldLatin1(m->text);
  if (const navlink_fault_info_t *info = navlink_fault_info(m->id)) {
    e.name = QString::fromLatin1(info->name);
    if (e.text.isEmpty())
      e.text = QString::fromLatin1(info->text);
  }
  r->onFault(e);
}

void thunkCalibration(void *ctx, const navlink_frame_hdr_t *,
                      const navlink_calibration_status_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (!r->onCalibration)
    return;
  CalibrationUpdate u;
  u.type = static_cast<CalibUpdateType>(m->step);
  u.data = static_cast<float>(m->progress);
  u.values[0] = m->coverage[0];
  u.values[1] = m->coverage[1];
  u.values[2] = m->coverage[2];
  r->onCalibration(u);
}

void thunkPerfGlobal(void *ctx, const navlink_frame_hdr_t *,
                     const navlink_perf_global_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  PerfReport &a = r->perfAccum;
  a = PerfReport{}; // fresh report
  a.seq = m->seq;
  a.enabled = (m->flags & 0x01) != 0;
  a.uptimeTicks = m->uptime_ticks;
  a.schedSwitches = m->sched_switches;
  a.cpuCyclesLo = m->cpu_cycles_lo;
  a.idleCyclesLo = m->idle_cycles_lo;
  a.systickCount = m->systick_count;
  a.systickLastCyc = m->systick_last_cyc;
  a.systickMaxCyc = m->systick_max_cyc;
  a.systickPreemptions = m->systick_preemptions;
  a.ipcTakes = m->ipc_takes;
  a.ipcBlocked = m->ipc_takes_blocked;
  a.ipcGives = m->ipc_gives;
  a.ipcTimeouts = m->ipc_timeouts;
  a.heapAllocs = m->heap_allocs;
  a.heapFrees = m->heap_frees;
  a.heapOom = m->heap_oom;
  a.heapPeakBytes = m->heap_peak_bytes;
  a.heapTotalBytes = m->heap_total_bytes;
  r->perfPendingTasks = m->total_tasks;
  r->perfPendingFifos = m->total_fifos;
  r->perfHaveGlobal = true;
}

// Emit the report once both row sets for the open GLOBAL have arrived.
void perfMaybeComplete(NavlinkRouter *r) {
  if (!r->perfHaveGlobal)
    return;
  if (r->perfAccum.tasks.size() >= r->perfPendingTasks &&
      r->perfAccum.fifos.size() >= r->perfPendingFifos) {
    r->perfHaveGlobal = false;
    if (r->onPerf)
      r->onPerf(r->perfAccum);
  }
}

void thunkPerfTask(void *ctx, const navlink_frame_hdr_t *,
                   const navlink_perf_task_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (!r->perfHaveGlobal || m->seq != r->perfAccum.seq)
    return; // stray row without its GLOBAL
  PerfTaskRow t;
  t.id = m->task_id;
  t.priority = m->priority;
  t.state = m->state;
  t.stackPeak = m->stack_peak;
  t.stackSize = m->stack_size;
  t.cycles = m->cycles_lo;
  t.switches = m->switches_in;
  t.maxBurst = m->max_burst_cyc;
  r->perfAccum.tasks.push_back(t);
  perfMaybeComplete(r);
}

void thunkPerfFifo(void *ctx, const navlink_frame_hdr_t *,
                   const navlink_perf_fifo_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (!r->perfHaveGlobal || m->seq != r->perfAccum.seq)
    return;
  PerfFifoRow f;
  f.id = m->fifo_id;
  f.peak = m->peak;
  f.capacity = m->capacity;
  f.drops = m->drops;
  r->perfAccum.fifos.push_back(f);
  perfMaybeComplete(r);
}

void thunkPerfTaskname(void *ctx, const navlink_frame_hdr_t *,
                       const navlink_perf_taskname_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (!r->onTaskName)
    return;
  r->onTaskName(m->task_id, navtext::fieldLatin1(m->name));
}

void thunkTimeSync(void *ctx, const navlink_frame_hdr_t *,
                   const navlink_time_sync_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (m->role != 1 /* RESPONSE */ || !r->onTimeSync)
    return;
  const quint64 t4 = static_cast<quint64>(QDateTime::currentMSecsSinceEpoch());
  r->onTimeSync(m->seq, m->t1_gcs_tx, m->t2_fc_rx, m->t3_fc_tx, t4);
}

void thunkCommandAck(void *ctx, const navlink_frame_hdr_t *,
                     const navlink_command_ack_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (r->onCommandAck)
    r->onCommandAck(m->command, m->req_seq, m->result);
}

void thunkXferInfo(void *ctx, const navlink_frame_hdr_t *,
                   const navlink_xfer_info_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (r->onXferInfo)
    r->onXferInfo(m->session, m->result, m->chunk_size, m->total_size);
}

void thunkXferAck(void *ctx, const navlink_frame_hdr_t *,
                  const navlink_xfer_ack_t *m) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (r->onXferAck)
    r->onXferAck(m->session, m->flags, m->result, m->next_offset);
}

// Frame seq of each COMMAND_ACK the parser emits: the GCS's own tx counter, the
// same one every other frame it sends takes (TxSeq.h). Runs on the thread that
// calls feed(); the counter is atomic.
uint8_t thunkNextSeq(void *) { return TxSeq::next(); }

void thunkSend(void *ctx, const uint8_t *frame, uint16_t len) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (r->sendFrame)
    r->sendFrame(QByteArray(reinterpret_cast<const char *>(frame), len));
}

void thunkDefault(void *ctx, const navlink_frame_hdr_t *, uint32_t msgid,
                  const uint8_t *, size_t len) {
  auto *r = static_cast<NavlinkRouter *>(ctx);
  if (r->onDefault)
    r->onDefault(msgid, static_cast<int>(len));
}
} // namespace

namespace {
// One pending multi-chunk STATUSTEXT message.
struct StGroup {
  uint16_t id = 0;
  uint8_t severity = 0;
  qint64 firstMs = 0;
  std::map<uint8_t, QByteArray> chunks; // chunk_seq -> bytes up to the NUL
  int lastSeq = -1;                     // smallest seq whose text ended early
  int bytes = 0;
};
} // namespace

struct NavlinkRouter::Impl {
  navlink_parser_t parser;
  navlink_handlers_t handlers;
  // Pending multi-chunk STATUSTEXT groups, oldest first.
  std::vector<StGroup> st;
  int stBytes = 0;
};

QString NavlinkRouter::severityLabel(uint8_t severity) {
  switch (severity) {
  case NAVLINK_SEVERITY_EMERGENCY:
    return QStringLiteral("EMERG");
  case NAVLINK_SEVERITY_ALERT:
    return QStringLiteral("ALERT");
  case NAVLINK_SEVERITY_CRITICAL:
    return QStringLiteral("CRIT");
  case NAVLINK_SEVERITY_ERROR:
    return QStringLiteral("ERR");
  case NAVLINK_SEVERITY_WARNING:
    return QStringLiteral("WARN");
  case NAVLINK_SEVERITY_NOTICE:
    return QStringLiteral("NOTICE");
  case NAVLINK_SEVERITY_INFO:
    return QStringLiteral("INFO");
  case NAVLINK_SEVERITY_DEBUG:
    return QStringLiteral("DEBUG");
  default:
    return QStringLiteral("SEV %1").arg(severity);
  }
}

namespace {
// STATUSTEXT chunk convention. navlink/dialect.json only says `id` "groups
// multi-chunk messages" and gives `chunk_seq` (u8); it defines no "unchunked"
// id, no total, no last-chunk flag. Assumptions made here (the safest reading):
//  - id 0 is never grouped: the frame is a whole message, emitted at once
//    (also keeps firmware that leaves id/chunk_seq zeroed working);
//  - for id != 0, chunk_seq orders the chunks from 0, a chunk whose 50-byte
//    text is NUL-terminated is the last one (earlier chunks fill all 50 bytes),
//    and the message is complete when seqs 0..last are all present;
//  - a text whose length is an exact multiple of 50 ends with one extra, empty
//    (NUL-first) chunk, which is the terminating chunk (navlink ABI.md, STATUSTEXT
//    chunks); an empty chunk is accepted like any other terminating chunk;
//  - a message that never completes (lost chunk, or a sender that does not send
//    the terminating chunk) is flushed after kStatusTextStaleMs with
//    " [...]" appended; text is never dropped.
// Default time source: monotonic, immune to wall-clock steps.
qint64 monotonicMs() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}
const QString kIncomplete = QStringLiteral(" [...]");
} // namespace

static void emitStatusText(NavlinkRouter *r, uint8_t severity, uint16_t id,
                           const QString &text) {
  if (r->onStatusText)
    r->onStatusText(severity, id, text);
  if (r->onLog)
    r->onLog(QStringLiteral("[%1] %2")
                 .arg(NavlinkRouter::severityLabel(severity), text));
}

static void flushGroup(NavlinkRouter *r, const StGroup &g,
                       bool complete) {
  QByteArray joined;
  for (const auto &kv : g.chunks) {
    if (complete && g.lastSeq >= 0 && kv.first > g.lastSeq)
      break;
    joined += kv.second;
  }
  QString text = QString::fromLatin1(joined);
  if (!complete)
    text += kIncomplete;
  emitStatusText(r, g.severity, g.id, text);
}

void NavlinkRouter::handleStatusText(uint8_t severity, uint16_t id,
                                     uint8_t chunkSeq, const char *text,
                                     size_t textCap) {
  const qint64 now = clockMs ? clockMs() : monotonicMs();
  flushStale(now);
  size_t n = 0;
  while (n < textCap && text[n] != '\0')
    n++;
  const QByteArray bytes(text, static_cast<qsizetype>(n));
  const bool terminal = n < textCap;
  if (id == 0) {
    emitStatusText(this, severity, id, QString::fromLatin1(bytes));
    return;
  }
  auto &st = d_->st;
  auto it = st.begin();
  while (it != st.end() && it->id != id)
    ++it;
  if (it == st.end()) {
    if (terminal && chunkSeq == 0) { // whole message in one chunk
      emitStatusText(this, severity, id, QString::fromLatin1(bytes));
      return;
    }
    StGroup g;
    g.id = id;
    g.severity = severity;
    g.firstMs = now;
    st.push_back(g);
    it = st.end() - 1;
  }
  if (it->chunks.count(chunkSeq) != 0) // resend of a chunk we already hold
    return;
  it->chunks[chunkSeq] = bytes;
  it->bytes += static_cast<int>(n);
  d_->stBytes += static_cast<int>(n);
  if (chunkSeq == 0)
    it->severity = severity; // the first chunk's severity labels the message
  if (terminal && (it->lastSeq < 0 || chunkSeq < it->lastSeq))
    it->lastSeq = chunkSeq;
  if (it->lastSeq >= 0) {
    bool all = true;
    for (int s = 0; s <= it->lastSeq && all; s++)
      all = it->chunks.count(static_cast<uint8_t>(s)) != 0;
    if (all) {
      const StGroup g = *it;
      d_->stBytes -= g.bytes;
      st.erase(it);
      flushGroup(this, g, true);
      return;
    }
  }
  // Caps: oldest group goes first, as incomplete, never silently dropped.
  while (!st.empty() && (static_cast<int>(st.size()) > kStatusTextMaxGroups ||
                         d_->stBytes > kStatusTextMaxBytes)) {
    const StGroup g = st.front();
    d_->stBytes -= g.bytes;
    st.erase(st.begin());
    flushGroup(this, g, false);
  }
}

void NavlinkRouter::flushStale() {
  flushStale(clockMs ? clockMs() : monotonicMs());
}

void NavlinkRouter::flushAll() {
  auto &st = d_->st;
  while (!st.empty()) {
    const StGroup g = st.front();
    d_->stBytes -= g.bytes;
    st.erase(st.begin());
    flushGroup(this, g, false);
  }
}

void NavlinkRouter::flushStale(qint64 nowMs) {
  auto &st = d_->st;
  while (!st.empty() && nowMs - st.front().firstMs >= kStatusTextStaleMs) {
    const StGroup g = st.front();
    d_->stBytes -= g.bytes;
    st.erase(st.begin());
    flushGroup(this, g, false);
  }
}

NavlinkRouter::NavlinkRouter() : d_(new Impl) {
  navlink_parser_init(&d_->parser);
  d_->handlers = {};       // zero every slot
  d_->handlers.ctx = this; // shared ctx: the router itself
  // The GCS's identity on the wire (matches CommandCodec) and its tx counter.
  // `send` stays unset until setSendFrame(): without it the parser emits no
  // COMMAND_ACK, so no tx seq is consumed.
  d_->handlers.sysid = 0xFF;
  d_->handlers.compid = 1;
  d_->handlers.next_seq = thunkNextSeq;
  d_->handlers.on_default = thunkDefault;
  d_->handlers.on_attitude_euler = thunkAttitude;
  d_->handlers.on_imu_raw = thunkImuRaw;
  d_->handlers.on_imu_compressed = thunkImuCompressed;
  d_->handlers.on_rc_channels = thunkRc;
  d_->handlers.on_motor_telemetry = thunkMotor;
  d_->handlers.on_control_trace = thunkControlTrace;
  d_->handlers.on_est_perf = thunkEstPerf;
  d_->handlers.on_baro = thunkBaro;
  d_->handlers.on_battery = thunkBattery;
  d_->handlers.on_failsafe_status = thunkFailsafeStatus;
  d_->handlers.on_gps_raw = thunkGpsRaw;
  d_->handlers.on_vertical_state = thunkVerticalState;
  d_->handlers.on_notch_status = thunkNotchStatus;
  d_->handlers.on_hsl_status = thunkHslStatus;
  d_->handlers.on_flight_mode = thunkFlightMode;
  d_->handlers.on_heartbeat = thunkHeartbeat;
  d_->handlers.on_param_value = thunkParamValue;
  d_->handlers.on_system_health = thunkSystemHealth;
  d_->handlers.on_statustext = thunkStatustext;
  d_->handlers.on_fault_status = thunkFaultStatus;
  d_->handlers.on_calibration_status = thunkCalibration;
  d_->handlers.on_perf_global = thunkPerfGlobal;
  d_->handlers.on_perf_task = thunkPerfTask;
  d_->handlers.on_perf_fifo = thunkPerfFifo;
  d_->handlers.on_perf_taskname = thunkPerfTaskname;
  d_->handlers.on_time_sync = thunkTimeSync;
  d_->handlers.on_command_ack = thunkCommandAck;
  d_->handlers.on_xfer_info = thunkXferInfo;
  d_->handlers.on_xfer_ack = thunkXferAck;
  // Sensible default so an unhandled leaf is never silent, even if the owner
  // didn't override onDefault.
  onDefault = [](uint32_t msgid, int len) {
    qInfo("[navlink] unhandled v2 msgid %u (%d B)", msgid, len);
  };
}

NavlinkRouter::~NavlinkRouter() { delete d_; }

void NavlinkRouter::setSendFrame(std::function<void(const QByteArray &)> f) {
  sendFrame = std::move(f);
  d_->handlers.send = sendFrame ? thunkSend : nullptr;
}

void NavlinkRouter::feed(const QByteArray &f) {
  flushStale(clockMs ? clockMs() : monotonicMs());
  navlink_parser_push(&d_->parser, &d_->handlers,
                      reinterpret_cast<const uint8_t *>(f.constData()),
                      static_cast<size_t>(f.size()));
}
