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

// The preflight settings the vehicle holds (navlink PRE_* parameters), turned
// into the limits the checks judge by and back into the values to write. Pure:
// no GUI and no parameter client, so every rule is unit tested.
//
// The rules that matter:
//   * A value the vehicle has not reported keeps the vehicle's own default, so
//     a half-loaded table never produces a limit of zero.
//   * Only the switchable checks can be switched off. The mask written always
//     carries the fixed bits (link, state, IMU, battery, FC arm permission),
//     whatever the panel shows, so this GCS can never ask for one to go.
//   * A warn limit above its fail limit is refused before anything is sent;
//     the flight controller refuses it too, this says why in the panel first.

#include "Preflight.h"

#include <QPair>
#include <QString>
#include <QVector>

#include <functional>
#include <optional>

namespace preflight {

namespace pid {
inline const QString kChkEn = QStringLiteral("PRE_CHK_EN");
inline const QString kLevelWarn = QStringLiteral("PRE_LEVEL_WARN");
inline const QString kLevelFail = QStringLiteral("PRE_LEVEL_FAIL");
inline const QString kAccWarn = QStringLiteral("PRE_ACC_WARN");
inline const QString kAccFail = QStringLiteral("PRE_ACC_FAIL");
inline const QString kStillDps = QStringLiteral("PRE_STILL_DPS");
inline const QString kGpsSats = QStringLiteral("PRE_GPS_SATS");
inline const QString kGpsHAcc = QStringLiteral("PRE_GPS_HACC_M");
} // namespace pid

// What the vehicle reports for a parameter id; nothing when it has not (yet).
using ValueFn = std::function<std::optional<double>(const QString &)>;

inline Limits limitsFrom(const ValueFn &get) {
  Limits l;
  const auto take = [&](const QString &id, double &into) {
    if (const auto v = get(id))
      into = *v;
  };
  take(pid::kLevelWarn, l.levelWarnDeg);
  take(pid::kLevelFail, l.levelFailDeg);
  take(pid::kAccWarn, l.accWarnMs2);
  take(pid::kAccFail, l.accFailMs2);
  take(pid::kStillDps, l.stillDps);
  take(pid::kGpsHAcc, l.gpsMaxHAccM);
  if (const auto v = get(pid::kGpsSats))
    l.gpsMinSats = int(*v);
  return l;
}

// The switchable checks the vehicle runs, as NAVLINK_PREFLIGHT_CHECK_* bits
// (PRE_CHK_EN limited to kSwitchable). Every check on when it is not reported.
inline uint16_t enabledFrom(const ValueFn &get) {
  const auto v = get(pid::kChkEn);
  return v ? uint16_t(uint32_t(*v) & kSwitchable) : kSwitchable;
}

// The PRE_CHK_EN value to write for these switchable checks on: the fixed bits
// always set.
inline uint32_t maskFor(uint16_t switchableOn) {
  return uint32_t(NAVLINK_PREFLIGHT_MASK_FIXED) |
         uint32_t(switchableOn & kSwitchable);
}

// Empty when the limits can be written; otherwise what is wrong, in words.
inline QString validate(const Limits &l) {
  if (l.levelWarnDeg > l.levelFailDeg)
    return QStringLiteral(
        "the level warning must not be above the level limit");
  if (l.accWarnMs2 > l.accFailMs2)
    return QStringLiteral(
        "the accelerometer warning must not be above its limit");
  return QString();
}

// Everything the panel writes, id and value, in one list (one apply).
inline QVector<QPair<QString, double>> toValues(const Limits &l,
                                                uint16_t switchableOn) {
  return {{pid::kChkEn, double(maskFor(switchableOn))},
          {pid::kLevelWarn, l.levelWarnDeg},
          {pid::kLevelFail, l.levelFailDeg},
          {pid::kAccWarn, l.accWarnMs2},
          {pid::kAccFail, l.accFailMs2},
          {pid::kStillDps, l.stillDps},
          {pid::kGpsSats, double(l.gpsMinSats)},
          {pid::kGpsHAcc, l.gpsMaxHAccM}};
}

// The standing line when the vehicle runs without some of its checks; empty
// when it runs them all.
inline QString disabledBanner(uint16_t chkOff) {
  const int n = disabledCount(chkOff);
  if (n == 0)
    return QString();
  return n == 1 ? QStringLiteral("1 preflight check disabled")
                : QStringLiteral("%1 preflight checks disabled").arg(n);
}

// The standing line for the toolbar/status bar and the panel. A feed that is not
// current says "unknown", never "all run": a stale or missing FAILSAFE_STATUS
// cannot tell which checks are off, and an empty line would read as none. With
// no telemetry at all there is no vehicle to speak of, so nothing is shown.
inline QString standingLine(bool failsafeFresh, bool linkLive,
                            uint16_t chkOff) {
  if (failsafeFresh)
    return disabledBanner(chkOff);
  return linkLive ? QStringLiteral("disabled checks: unknown") : QString();
}

} // namespace preflight
