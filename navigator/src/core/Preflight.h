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

// Preflight checks: the live telemetry judged against "is it safe to arm". Pure
// (a VehicleState and a clock in, a verdict out): no GUI, no engine, so every
// rule is unit tested.
//
// The rules that matter:
//   * A feed that has not arrived, or has gone stale, is Unknown, never Pass: a
//     pilot must not read silence as "all clear".
//   * A check marked `required` that is not Pass keeps the overall verdict from
//     reading Ready. GPS is optional (many craft have none): without it the
//     check is Info, but a GPS that reports and is distrusted still fails.
//   * The flight controller's own arm refusal is the last word: whatever the
//     panel thinks, an FC that refuses an arm makes the verdict NotReady.
//   * These are measurements the GCS can see. They do not replace the
//     firmware's own arming checks, they make them visible before the attempt.

#include "ArmGate.h"
#include "FailsafeStatus.h"
#include "GpsStatus.h"
#include "Types.h"
#include "navlink_msgs.h"
#include "protocol/VehicleState.h"

#include <QString>
#include <QStringList>
#include <QVector>

#include <cmath>
#include <cstdint>

namespace preflight {

enum class Status { Pass, Warn, Fail, Unknown, Info };

struct Check {
  QString id;   // stable key ("imu", "battery", ...)
  QString name; // what is checked
  Status status = Status::Unknown;
  QString detail; // the measured value or the reason
  bool required = true;
};

enum class Verdict {
  Ready,    // every required check passes
  Caution,  // nothing fails, but something deserves a look
  NotReady, // a required check fails or cannot be judged
};

// Limits, in one place so the tests and the panel agree.
constexpr long long kFreshMs = 1000;
constexpr double kGravity = 9.80665;
constexpr double kAccelWarnMs2 = 1.0; // |a| off 1 g by more than this: warn
constexpr double kAccelFailMs2 = 2.5; // ... by more than this: fail
constexpr double kLevelWarnDeg = 5.0; // roll/pitch on the ground
constexpr double kLevelFailDeg = 15.0;
constexpr double kStillDps = 0.5; // gyro rate magnitude of a craft held still
constexpr float kBaroMinPa = 50000.0f; // plausible static pressure window
constexpr float kBaroMaxPa = 110000.0f;
constexpr int kGpsMinSats = 6;
constexpr uint32_t kGpsMaxHAccMm = 5000;

// The checks a pilot may switch off in the vehicle (PRE_CHK_EN): level, still,
// baro, RC and GPS. The others always run: link, state, IMU, battery and the
// FC's own arm permission cannot be switched off, so a bit for one of them in
// the vehicle's report is never believed. The list is the one in navlink's
// preflight_check enum; the assert keeps it equal to its FIXED set.
constexpr uint16_t kSwitchable =
    NAVLINK_PREFLIGHT_CHECK_LEVEL | NAVLINK_PREFLIGHT_CHECK_STILL |
    NAVLINK_PREFLIGHT_CHECK_BARO | NAVLINK_PREFLIGHT_CHECK_RC |
    NAVLINK_PREFLIGHT_CHECK_GPS;
constexpr uint16_t kAllChecks = 0x3FF;
static_assert(
    (kAllChecks & ~kSwitchable) == NAVLINK_PREFLIGHT_MASK_FIXED,
    "the switchable set must be the complement of navlink's FIXED set");

// The limits the checks judge against. The defaults are the vehicle's own
// (navlink PRE_* defaults); the panel replaces them with the values the vehicle
// reports, so the GCS and the flight controller judge by the same numbers.
struct Limits {
  double levelWarnDeg = kLevelWarnDeg;
  double levelFailDeg = kLevelFailDeg;
  double accWarnMs2 = kAccelWarnMs2;
  double accFailMs2 = kAccelFailMs2;
  double stillDps = kStillDps;
  int gpsMinSats = kGpsMinSats;
  double gpsMaxHAccM = kGpsMaxHAccMm / 1000.0;
};

inline bool fresh(qint64 lastMs, qint64 nowMs) {
  return lastMs != 0 && nowMs >= lastMs && (nowMs - lastMs) < kFreshMs;
}

// FAILSAFE_STATUS comes at 1 Hz (and at once on a change), so it needs a window
// longer than the 1 s the fast feeds get: a window equal to the send period
// flips every FC-derived line to "unknown" on any gap of a second (jitter, the
// sim's pacing, one dropped frame). 3.5 periods rides out two missed frames.
constexpr long long kFailsafeFreshMs = 3500;

// True while the FC's last FAILSAFE_STATUS may still be believed: one arrived
// within kFailsafeFreshMs AND the link is live, by the same 1 s ATT/IMU rule as
// everything else. The longer window never keeps a dead link reading "checks
// OK": a link that stops makes this false after about a second.
inline bool failsafeFresh(const VehicleState &v, qint64 nowMs) {
  const bool inWindow = v.lastFailsafeMs != 0 && nowMs >= v.lastFailsafeMs &&
                        (nowMs - v.lastFailsafeMs) < kFailsafeFreshMs;
  return inWindow && (fresh(v.lastAttMs, nowMs) || fresh(v.lastImuMs, nowMs));
}

inline Check make(const char *id, const QString &name, Status s,
                  const QString &detail, bool required = true) {
  return {QString::fromLatin1(id), name, s, detail, required};
}

inline Check checkLink(const VehicleState &v, qint64 now) {
  const bool a = fresh(v.lastAttMs, now), i = fresh(v.lastImuMs, now);
  if (a && i)
    return make("link", QStringLiteral("Telemetry link"), Status::Pass,
                QStringLiteral("attitude and IMU streaming"));
  if (v.lastAttMs == 0 && v.lastImuMs == 0)
    return make("link", QStringLiteral("Telemetry link"), Status::Unknown,
                QStringLiteral("no telemetry received yet"));
  return make("link", QStringLiteral("Telemetry link"), Status::Fail,
              a ? QStringLiteral("IMU stream stale")
                : QStringLiteral("attitude stream stale"));
}

inline Check checkImu(const VehicleState &v, qint64 now,
                      const Limits &lim = Limits{}) {
  const QString n = QStringLiteral("IMU");
  if (!fresh(v.lastImuMs, now))
    return make("imu", n, Status::Unknown,
                QStringLiteral("no current IMU data"));
  const double m = std::sqrt(double(v.imu.acc[0]) * v.imu.acc[0] +
                             double(v.imu.acc[1]) * v.imu.acc[1] +
                             double(v.imu.acc[2]) * v.imu.acc[2]);
  const QString d = QStringLiteral("accel %1 m/s²").arg(m, 0, 'f', 2);
  if (!std::isfinite(m))
    return make("imu", n, Status::Fail,
                QStringLiteral("accelerometer not a number"));
  const double off = std::fabs(m - kGravity);
  if (off > lim.accFailMs2)
    return make("imu", n, Status::Fail,
                d + QStringLiteral(" (expected 9.8, moving or faulty)"));
  if (off > lim.accWarnMs2)
    return make("imu", n, Status::Warn, d + QStringLiteral(" (not at rest?)"));
  return make("imu", n, Status::Pass, d);
}

inline Check checkLevel(const VehicleState &v, qint64 now,
                        const Limits &lim = Limits{}) {
  const QString n = QStringLiteral("Craft level");
  if (!fresh(v.lastAttMs, now))
    return make("level", n, Status::Unknown,
                QStringLiteral("no current attitude"));
  const double r = std::fabs(double(v.attitude.roll));
  const double p = std::fabs(double(v.attitude.pitch));
  const double worst = std::fmax(r, p);
  const QString d = QStringLiteral("roll %1°, pitch %2°")
                        .arg(double(v.attitude.roll), 0, 'f', 1)
                        .arg(double(v.attitude.pitch), 0, 'f', 1);
  if (!std::isfinite(worst) || worst > lim.levelFailDeg)
    return make("level", n, Status::Fail, d + QStringLiteral(" (not level)"));
  if (worst > lim.levelWarnDeg)
    return make("level", n, Status::Warn, d);
  return make("level", n, Status::Pass, d);
}

// "Is it being moved": the size of the gyro rate, which is what the vehicle's
// own still check measures (PRE_STILL_DPS), not the attitude noise.
inline Check checkStill(const VehicleState &v, qint64 now,
                        const Limits &lim = Limits{}) {
  const QString n = QStringLiteral("Craft still");
  if (!fresh(v.lastImuMs, now))
    return make("still", n, Status::Unknown,
                QStringLiteral("no current gyro data"));
  const double rate = std::sqrt(double(v.imu.gyr[0]) * v.imu.gyr[0] +
                                double(v.imu.gyr[1]) * v.imu.gyr[1] +
                                double(v.imu.gyr[2]) * v.imu.gyr[2]);
  const QString d = QStringLiteral("gyro %1 °/s").arg(rate, 0, 'f', 2);
  if (!std::isfinite(rate) || rate > lim.stillDps)
    return make("still", n, Status::Warn, d + QStringLiteral(" (moving)"));
  return make("still", n, Status::Pass, d);
}

inline Check checkBaro(const VehicleState &v, qint64 now) {
  const QString n = QStringLiteral("Barometer");
  if (!fresh(v.lastBaroMs, now))
    return make("baro", n, Status::Unknown,
                QStringLiteral("no current baro data"));
  const float p = v.baro.pressurePa;
  const QString d = QStringLiteral("%1 hPa").arg(double(p) / 100.0, 0, 'f', 1);
  if (!std::isfinite(p) || p < kBaroMinPa || p > kBaroMaxPa)
    return make("baro", n, Status::Fail, d + QStringLiteral(" (implausible)"));
  return make("baro", n, Status::Pass, d);
}

inline Check checkBattery(const VehicleState &v, qint64 now) {
  const QString n = QStringLiteral("Battery");
  const bool fsFresh = failsafeFresh(v, now);
  if (fsFresh && v.failsafe.cells > 0) {
    // The FC has a battery to judge: its level is the decision.
    const QString d =
        failsafe::battLevelText(v.failsafe.battLevel) +
        (fresh(v.lastBatteryMs, now) ? QStringLiteral(", %1 V").arg(
                                           double(v.battery.voltage), 0, 'f', 2)
                                     : QString());
    if (v.failsafe.battLevel == NAVLINK_BATT_LEVEL_OK)
      return make("battery", n, Status::Pass, d);
    if (v.failsafe.battLevel == NAVLINK_BATT_LEVEL_WARN)
      return make("battery", n, Status::Warn, d);
    return make("battery", n, Status::Fail, d);
  }
  if (!fresh(v.lastBatteryMs, now))
    return make("battery", n, Status::Unknown,
                QStringLiteral("no battery telemetry"));
  const uint8_t f = v.battery.flags;
  const bool ok =
      (f & NAVLINK_BATTERY_FLAGS_PRESENT) &&
      (f & NAVLINK_BATTERY_FLAGS_CONVERTED) &&
      !(f & (NAVLINK_BATTERY_FLAGS_TIMEOUT | NAVLINK_BATTERY_FLAGS_INIT_FAIL |
             NAVLINK_BATTERY_FLAGS_RAILED));
  if (!ok)
    return make("battery", n, Status::Fail,
                QStringLiteral("no trustworthy pack reading"));
  return make("battery", n, Status::Warn,
              QStringLiteral("%1 V (the FC is not judging the level)")
                  .arg(double(v.battery.voltage), 0, 'f', 2));
}

inline Check checkRc(const VehicleState &v, qint64 now) {
  const QString n = QStringLiteral("RC receiver");
  if (!fresh(v.lastRcMs, now))
    return make("rc", n, Status::Fail, QStringLiteral("no RC signal"));
  int live = 0;
  for (int i = 0; i < 4; ++i)
    if (v.rc.channels[i] > 0)
      ++live;
  if (live < 4)
    return make(
        "rc", n, Status::Warn,
        QStringLiteral("only %1 of 4 control channels have a value").arg(live));
  return make("rc", n, Status::Pass, QStringLiteral("signal present"));
}

inline Check checkGps(const VehicleState &v, qint64 now,
                      const Limits &lim = Limits{}) {
  const QString n = QStringLiteral("GPS");
  const bool gf = gpsstatus::isFresh(v.lastGpsMs, now);
  if (!gf) {
    // Never heard from: a craft without GPS, nothing to say. Heard from and
    // now silent: a receiver that went away, which a pilot about to fly a
    // GPS-using mode must not read as "no GPS" (fine).
    if (v.lastGpsMs == 0)
      return make("gps", n, Status::Info, QStringLiteral("no GPS"), false);
    const qint64 ago = now >= v.lastGpsMs ? (now - v.lastGpsMs) / 1000 : -1;
    return make("gps", n, Status::Warn,
                ago >= 0
                    ? QStringLiteral("GPS lost, last report %1 s ago").arg(ago)
                    : QStringLiteral("GPS lost"),
                false);
  }
  const QString d = gpsstatus::statusLine(true, v.gps, v.failsafe.flags);
  if (!gpsstatus::hasPosition(v.gps))
    return make("gps", n, Status::Fail, d, false);
  if (failsafeFresh(v, now) &&
      (v.failsafe.flags & NAVLINK_FAILSAFE_FLAGS_GPS_UNTRUSTED))
    return make("gps", n, Status::Fail, d, false);
  if (v.gps.sats < lim.gpsMinSats ||
      (v.gps.hAccMm != 0xFFFFFFFFu &&
       double(v.gps.hAccMm) / 1000.0 > lim.gpsMaxHAccM))
    return make("gps", n, Status::Warn, d, false);
  return make("gps", n, Status::Pass, d, false);
}

inline Check checkState(const VehicleState &v) {
  const QString n = QStringLiteral("Vehicle state");
  if (v.vehicleState.isEmpty())
    return make("state", n, Status::Unknown,
                QStringLiteral("no state received"));
  if (v.armed)
    return make("state", n, Status::Warn,
                v.vehicleState + QStringLiteral(" (already armed)"));
  if (v.vehicleState == QLatin1String("FAILSAFE") ||
      v.vehicleState == QLatin1String("TERMINATED"))
    return make("state", n, Status::Fail, v.vehicleState);
  if (armgate::calibrationStartAllowed(v.vehicleState))
    return make("state", n, Status::Pass, v.vehicleState);
  return make("state", n, Status::Warn, v.vehicleState);
}

// The FC's own verdict on an arm request, the last word.
inline Check checkArmRefusal(const VehicleState &v, qint64 now) {
  const QString n = QStringLiteral("FC arm permission");
  if (!failsafeFresh(v, now))
    return make("fcarm", n, Status::Unknown,
                QStringLiteral("no FC safety status (older firmware?)"));
  if (failsafe::isLanding(v.failsafe))
    return make("fcarm", n, Status::Fail,
                QStringLiteral("FC is landing: ") +
                    failsafe::landCauseText(v.failsafe.landCause));
  if (v.armed)
    return make("fcarm", n, Status::Info, QStringLiteral("armed"), false);
  const QString why = failsafe::armRefusalText(v.failsafe.armRefusal);
  if (!why.isEmpty())
    return make("fcarm", n, Status::Fail, QStringLiteral("refuses: ") + why);
  return make("fcarm", n, Status::Pass,
              QStringLiteral("nothing refuses an arm"));
}

// A check the vehicle has switched off: a quiet row, not a pass. It cannot hold
// an arm back (the vehicle does not run it), and it says so, so nobody reads a
// green row where there is no check.
inline Check switchedOff(const Check &c) {
  return make(c.id.toLatin1().constData(), c.name, Status::Info,
              QStringLiteral("switched off in the vehicle"), false);
}

// `chkOff` is FAILSAFE_STATUS.chk_off: the NAVLINK_PREFLIGHT_CHECK_* bits the
// vehicle has switched off. Only the switchable ones count (see kSwitchable).
// A stored failsafe setting that is less safe than the default: a warning, not
// a block (the pilot may have chosen it on purpose), and only when there is one
// to call out. `lessSafe` are the phrases of failsafe::fsBannerLines.
inline Check checkFailsafeSettings(const QStringList &lessSafe) {
  return make("failsafe", QStringLiteral("Failsafe settings"), Status::Warn,
              lessSafe.join(QStringLiteral("; ")), false);
}

inline QVector<Check> evaluate(const VehicleState &v, qint64 nowMs,
                               const Limits &lim = Limits{},
                               uint16_t chkOff = 0,
                               const QStringList &lessSafe = QStringList{}) {
  QVector<Check> c = {checkLink(v, nowMs),       checkState(v),
                      checkImu(v, nowMs, lim),   checkLevel(v, nowMs, lim),
                      checkStill(v, nowMs, lim), checkBaro(v, nowMs),
                      checkBattery(v, nowMs),    checkRc(v, nowMs),
                      checkGps(v, nowMs, lim),   checkArmRefusal(v, nowMs)};
  const uint16_t off = chkOff & kSwitchable;
  static const struct {
    const char *id;
    uint16_t bit;
  } kBits[] = {{"level", NAVLINK_PREFLIGHT_CHECK_LEVEL},
               {"still", NAVLINK_PREFLIGHT_CHECK_STILL},
               {"baro", NAVLINK_PREFLIGHT_CHECK_BARO},
               {"rc", NAVLINK_PREFLIGHT_CHECK_RC},
               {"gps", NAVLINK_PREFLIGHT_CHECK_GPS}};
  for (Check &ch : c)
    for (const auto &b : kBits)
      if ((off & b.bit) && ch.id == QLatin1String(b.id))
        ch = switchedOff(ch);
  if (!lessSafe.isEmpty())
    c.append(checkFailsafeSettings(lessSafe));
  return c;
}

// How many checks the vehicle has switched off (switchable bits only), for the
// standing "N preflight checks disabled" banner.
inline int disabledCount(uint16_t chkOff) {
  int n = 0;
  for (uint16_t m = chkOff & kSwitchable; m; m &= uint16_t(m - 1))
    ++n;
  return n;
}

// The checks the pilot may mark optional or required on this computer. The link
// and the FC's arm permission are not theirs to wave through, and the failsafe
// settings line is only ever a warning.
inline bool canBeOptional(const QString &id) {
  return id != QLatin1String("link") && id != QLatin1String("fcarm") &&
         id != QLatin1String("failsafe");
}

// Apply that choice: the ids in `optional` do not hold "Ready" back, every
// other one does. A row the vehicle has switched off stays quiet, and a GPS
// that was asked for and has never been heard reads as unknown, not as fine.
inline void applyOptional(QVector<Check> &checks, const QStringList &optional) {
  for (Check &c : checks) {
    if (!canBeOptional(c.id) ||
        c.detail == QLatin1String("switched off in the vehicle"))
      continue;
    c.required = !optional.contains(c.id);
    if (c.required && c.id == QLatin1String("gps") && c.status == Status::Info)
      c.status = Status::Unknown;
  }
}

inline Verdict verdict(const QVector<Check> &checks) {
  bool caution = false;
  for (const Check &c : checks) {
    if (c.required && (c.status == Status::Fail || c.status == Status::Unknown))
      return Verdict::NotReady;
    if (c.status == Status::Warn || c.status == Status::Fail)
      caution = true; // an optional check that fails is still worth a look
  }
  return caution ? Verdict::Caution : Verdict::Ready;
}

inline QString verdictText(Verdict v) {
  switch (v) {
  case Verdict::Ready:
    return QStringLiteral("Ready to arm");
  case Verdict::Caution:
    return QStringLiteral("Check the warnings");
  case Verdict::NotReady:
    return QStringLiteral("Not ready");
  }
  return QString();
}

} // namespace preflight
