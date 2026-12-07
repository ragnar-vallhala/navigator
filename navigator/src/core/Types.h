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

#include <QString>
#include <QVector>
#include <cstdint>

// -----------------------------------------------------------
// IMU telemetry – mirrors bmx160_all_converted_reading_t
// -----------------------------------------------------------
struct ImuData {
  float acc[3] = {0, 0, 0}; // m/s²  X Y Z
  float gyr[3] = {0, 0, 0}; // deg/s X Y Z
  float mag[3] = {0, 0, 0}; // µT    X Y Z
  float tempC = 0.0f;
  uint64_t timestamp = 0; // ms since connection open
};

// -----------------------------------------------------------
// Attitude – mirrors attitude_t from sensor_fusion.h
// -----------------------------------------------------------
struct AttitudeData {
  float roll = 0.0f;  // degrees
  float pitch = 0.0f; // degrees
  float yaw = 0.0f;   // degrees
};

// -----------------------------------------------------------
// Barometer – mirrors NavLink BARO (msgid 1039), BME280 source
// -----------------------------------------------------------
struct BaroData {
  float pressurePa = 0.0f;   // Pa
  float temperatureC = 0.0f; // °C
  float humidityRh = 0.0f;   // %RH
  float altitudeM = 0.0f;    // m (ISA, from sea-level reference)
  uint64_t timestamp = 0;
};

// -----------------------------------------------------------
// Battery – mirrors NavLink BATTERY (msgid 1050): pack voltage from the FC's
// divider ADC. `voltage` is a pack only when `flags` (battery_flags) has both
// PRESENT and CONVERTED; it is sent regardless, as evidence. battery::Estimator
// (core/BatteryEstimator.h) turns this into what the UI shows.
// -----------------------------------------------------------
struct BatteryData {
  float voltage = 0.0f; // V
  uint16_t counts = 0;  // raw ADC count the voltage came from
  uint8_t flags = 0;    // NAVLINK_BATTERY_FLAGS_* bitmask
};

// -----------------------------------------------------------
// Failsafe status – mirrors NavLink FAILSAFE_STATUS (msgid 1051): what the FC's
// own safety logic has decided (a decision, not a measurement). Raw wire values;
// core/FailsafeStatus.h turns them into the text the UI shows. A GCS that has
// never received one shows "unknown", not "OK": an older FC does not send it.
// -----------------------------------------------------------
struct FailsafeStatusData {
  uint8_t battLevel = 0;  // NAVLINK_BATT_LEVEL_* (OK/WARN/LAND/CRITICAL)
  uint8_t landCause = 0;  // NAVLINK_LANDING_CAUSE_* bitmask
  uint8_t flags = 0;      // NAVLINK_FAILSAFE_FLAGS_* bitmask
  uint8_t armRefusal = 0; // NAVLINK_ARM_REFUSAL_* (0 = nothing refuses an arm)
  uint8_t cells = 0;      // pack cell count of the board, 0 = battery logic off
  // NAVLINK_PREFLIGHT_CHECK_* bits of the preflight checks switched OFF in the
  // vehicle (0 = every check runs; an older FC that has no such field also
  // reads 0, which is why it is the inverse of PRE_CHK_EN).
  uint16_t chkOff = 0;
  // NAVLINK_FAILSAFE_ACTION_* the vehicle is running now, after any fallback
  // (FAILSAFE_STATUS.land_action). 0 = none, which is also what an older FC
  // that has no such field reads: never taken to mean "warn only" while landing.
  uint8_t landAction = 0;
};

// -----------------------------------------------------------
// GPS receiver report – mirrors NavLink GPS_RAW (msgid 1052): the u-blox NAV-PVT
// fields in the receiver's own units. It is what the receiver claims, not a
// verdict (FAILSAFE_STATUS flags GPS_UNTRUSTED is the FC's). A GCS that has never
// received one shows "no GPS": only an FC with a receiver sends it.
// -----------------------------------------------------------
struct GpsRawData {
  uint64_t timeUs = 0;    // FC clock when the report was received
  int32_t latE7 = 0;      // degrees * 1e7
  int32_t lonE7 = 0;
  int32_t altMm = 0;      // above mean sea level
  int32_t velNedMmS[3] = {0, 0, 0};
  uint32_t hAccMm = 0xFFFFFFFFu; // 0xFFFFFFFF = the receiver gave none
  uint32_t vAccMm = 0xFFFFFFFFu;
  uint32_t sAccMmS = 0xFFFFFFFFu;
  uint16_t pdopX100 = 0;
  uint8_t fixType = 0;    // NAVLINK_GPS_FIX_TYPE_*
  uint8_t sats = 0;       // satellites used in the solution
  uint8_t navFlags = 0;   // NAV-PVT flags byte (bit 0 gnssFixOK)
};

// -----------------------------------------------------------
// Vertical state – mirrors NavLink VERTICAL_STATE (msgid 1040), the fused
// 2-state baro+accel estimate (VERT). altitude/climbRate are the fused outputs;
// baroAltitude is the raw sensor altitude carried alongside so the GCS can chart
// fused-vs-raw. valid=false until the filter is seeded by the first baro fix.
// -----------------------------------------------------------
struct VerticalStateData {
  float altitudeM = 0.0f;   // fused, m (same reference as BaroData.altitudeM)
  float climbRateMs = 0.0f; // fused, m/s (positive climbing)
  float verticalAccelMs2 = 0.0f; // m/s² (up-positive)
  float baroAltitudeM = 0.0f;    // raw baro altitude, m
  float aglM = 0.0f;             // FC-authoritative height above ground ref, m
  // The vertical filter's third state: its estimate of the DC error in the
  // vertical accelerometer. Motor vibration drives this to about -1 m/s² on the
  // 5" airframe, so it doubles as a vibration read-out — but only while the
  // craft is STEADY (during real acceleration the ToF aiding transiently
  // over-drives it). accelUnhealthy means that estimate hit its ±3 m/s² clamp,
  // so climbRateMs is NOT trustworthy and the FC has vetoed the height mode.
  // See firmware/docs/plans/vertical-velocity-vibration.md.
  float accelBiasMs2 = 0.0f;
  bool accelUnhealthy = false;
  bool valid = false; // filter seeded
  uint64_t timestamp = 0;
};

// -----------------------------------------------------------
// Dynamic gyro notch – mirrors NavLink NOTCH_STATUS (msgid 1047). The FFT notch
// tracks up to 3 center frequencies per axis; 0 Hz means that slot is currently
// bypassed. enabled reflects the master gate (the notch may still be idle below
// the throttle engage threshold even when enabled).
// -----------------------------------------------------------
struct NotchStatusData {
  bool enabled = false;
  // [axis][slot], axis 0=roll 1=pitch 2=yaw; Hz, 0 = bypassed.
  float centerHz[3][3] = {{0}};
  uint64_t timestamp = 0;
};

// -----------------------------------------------------------
// HSL_STATUS – the high-speed IMU-to-SD recorder, reported so it can be checked
// from the ground instead of by pulling the card. droppedSectors is the one to
// watch in flight: non-zero means the card could not sustain the write rate and
// those samples are gone.
// -----------------------------------------------------------
struct HslStatusData {
  bool recording = false;
  uint32_t session = 0;
  uint32_t headSlot = 0;
  uint32_t ringSectors = 0;
  uint32_t wraps = 0;
  uint32_t droppedSectors = 0;
  uint32_t seq = 0;
  uint64_t timestamp = 0;

  // Sectors of the ring holding data. Once it has wrapped that is all of it.
  uint32_t usedSectors() const { return wraps > 0 ? ringSectors : headSlot; }
  double fillFraction() const {
    return ringSectors ? double(usedSectors()) / double(ringSectors) : 0.0;
  }
};

// -----------------------------------------------------------
// RC Channels – raw values (us)
// -----------------------------------------------------------
struct RcData {
  uint16_t channels[14] = {0};
  uint64_t timestamp = 0;
};

// -----------------------------------------------------------
// Connection state
// -----------------------------------------------------------
enum class ConnectionState { Disconnected, Connecting, Connected, Error };

// -----------------------------------------------------------
// Calibration Updates – mirrors SYSTEM_ORIGIN_CALIBRATION
// -----------------------------------------------------------
enum class CalibUpdateType : uint8_t {
  Progress = 0x00,
  NoseUp = 0x01,
  NoseDown = 0x02,
  RightDown = 0x03,
  LeftDown = 0x04,
  Upright = 0x05,
  UpsideDown = 0x06,
  FreeRot = 0x07,
  MagAxisCoverage = 0x08,
  // Terminal status from the FC: the routine ended. Complete = persisted OK;
  // Failed = aborted/fit failure/save failure. The wizard finishes on these
  // explicit events instead of inferring completion from a STANDBY heartbeat
  // (absent when calibration legitimately ends in FAILSAFE).
  Complete = 0x09,
  Failed = 0x0A,
  // Edge/corner accel poses (full-3x3 pose-tolerant calibration): in addition to
  // the 6 face poses, the operator rests the board on ~6 edges/corners so gravity
  // is shared between axes (needed to observe the off-diagonal terms). Mirrors the
  // firmware's CALIB_UPDATE_EDGE_* in include/comm/comm_types.h.
  Edge1 = 0x0B,
  Edge2 = 0x0C,
  Edge3 = 0x0D,
  Edge4 = 0x0E,
  Edge5 = 0x0F,
  Edge6 = 0x10,
  // Board-level / trim: "hold the frame level" prompt for the mounting-tilt
  // calibration (imu_id 4). Mirrors the firmware CALIB_UPDATE_BOARD_LEVEL and
  // navlink calib_step BOARD_LEVEL (17).
  BoardLevel = 0x11
};

struct CalibrationUpdate {
  CalibUpdateType type;
  float data;
  float values[3];
};

// -----------------------------------------------------------
// Motor Telemetry
// -----------------------------------------------------------
struct MotorData {
  float speeds[4] = {0, 0, 0, 0};
};
// -----------------------------------------------------------
// Control Loop Data  – mirrors SYSTEM_ORIGIN_CONTROL_DATA (0x05)
// -----------------------------------------------------------
struct ControlLoopData {
  float roll_angle_setpoint = 0.0f;
  float pitch_angle_setpoint = 0.0f;
  float yaw_angle_setpoint = 0.0f;

  float roll_angle_current = 0.0f;
  float pitch_angle_current = 0.0f;
  float yaw_angle_current = 0.0f;

  float roll_rate_setpoint = 0.0f;
  float pitch_rate_setpoint = 0.0f;
  float yaw_rate_setpoint = 0.0f;

  float roll_rate_current = 0.0f;
  float pitch_rate_current = 0.0f;
  float yaw_rate_current = 0.0f;

  float roll_output = 0.0f;
  float pitch_output = 0.0f;
  float yaw_output = 0.0f;
  float throttle_output = 0.0f;

  float outer_dt = 0.0f;
  float inner_dt = 0.0f;

  uint64_t timestamp = 0;
};

// -----------------------------------------------------------
// Estimator cost probe – mirrors SYSTEM_ORIGIN_EST_PERF (0x08)
//   Per-update estimator (EKF/Mahony) cost over the last ~1 s window.
//   peak_us / mean_us are microseconds; decim / rate_hz describe the
//   estimator's effective update cadence.
// -----------------------------------------------------------
struct EstPerfData {
  float peak_us = 0.0f;
  float mean_us = 0.0f;
  float decim = 0.0f;
  float rate_hz = 0.0f;
  uint64_t timestamp = 0;
};

// -----------------------------------------------------------
// Flight Mode  – mirrors SYSTEM_ORIGIN_FLIGHT_MODE (0x07)
//   mode:   0 = stabilise/angle, 1 = acro
//   source: 0 = RC switch, 1 = GCS override
// -----------------------------------------------------------
struct FlightModeStatus {
  uint8_t mode = 0;
  uint8_t source = 0;
};

// -----------------------------------------------------------
// Kernel / observability telemetry – mirrors the firmware
// PACKET_TYPE_PERF_STATS wire format (comm/perf_packet.h). A report is
// reassembled from GLOBAL + TASKS + FIFOS fragments before emission.
// -----------------------------------------------------------
struct PerfTaskRow {
  uint8_t id = 0;
  uint8_t priority = 0;
  uint8_t state = 0; // 0 READY, 1 RUNNING, 2 BLOCKED, 3 DELAYED
  uint16_t stackPeak = 0;
  uint16_t stackSize = 0;
  uint32_t cycles = 0;
  uint32_t switches = 0;
  uint32_t maxBurst = 0;
  // Name is resolved on demand (PACKET_TYPE_PERF_TASKNAME) and cached in the
  // widget, not carried in the perf report.
};

// Reply to a task-name request (PACKET_TYPE_PERF_TASKNAME, FC -> GCS).
struct TaskNameInfo {
  uint8_t id = 0;
  QString name;
};

struct PerfFifoRow {
  uint8_t id = 0; // perf_fifo_id_t
  uint16_t peak = 0;
  uint16_t capacity = 0;
  uint16_t drops = 0;
};

struct PerfReport {
  uint32_t seq = 0;
  bool enabled = false;
  uint32_t uptimeTicks = 0;
  uint32_t schedSwitches = 0;
  uint32_t cpuCyclesLo = 0;
  uint32_t idleCyclesLo = 0;
  uint32_t systickCount = 0;
  uint32_t systickLastCyc = 0;
  uint32_t systickMaxCyc = 0;
  uint32_t systickPreemptions = 0;
  uint32_t ipcTakes = 0;
  uint32_t ipcBlocked = 0;
  uint32_t ipcGives = 0;
  uint32_t ipcTimeouts = 0;
  uint32_t heapAllocs = 0;
  uint32_t heapFrees = 0;
  uint32_t heapOom = 0;
  uint32_t heapPeakBytes = 0;
  uint32_t heapTotalBytes = 0;
  QVector<PerfTaskRow> tasks;
  QVector<PerfFifoRow> fifos;
};

// -----------------------------------------------------------
// FAULT_STATUS (NavLink msgid 11): one latched fault, raised or cleared.
// `name` is the faults.json key for a known id (empty if the id is not in the
// table the GCS was built against); `text` is the frame's own text.
// -----------------------------------------------------------
struct FaultEvent {
  uint16_t id = 0;
  uint8_t severity = 6; // syslog-style: 0 EMERGENCY .. 7 DEBUG
  bool active = false;  // true = raised, false = cleared
  QString name;
  QString text;
};
