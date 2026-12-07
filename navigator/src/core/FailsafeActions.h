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

// Configurable failsafe actions (NavLink FS_ACT_* / FS_ALLOW_* parameters and
// FAILSAFE_STATUS.land_action) as pure rules for the pilot: which events have a
// setting, which actions the flight controller allows for each, what is less
// safe than the default, and how an action reads as text. No GUI, no engine,
// so the rules are unit tested.
//
// The rules that matter:
//   * The firmware decides what is allowed: FS_ALLOW_<event> (a bit mask, bit n
//     = action value n) is read from the vehicle. Nothing here hard-codes an
//     allowed set, so the table cannot go stale against the firmware it talks
//     to. An unknown mask or action value is shown as such, never as "OK".
//   * "Less safe than the default" uses the firmware's own order of caution:
//     LAND > RTL_LAND > RTL > HOLD > WARN. An action this build does not know
//     ranks below WARN, so it is always called out.
//   * Events with a fixed action have no parameter: they are shown locked.

#include "navlink_msgs.h" // NAVLINK_FAILSAFE_ACTION_*

#include <QList>
#include <QString>
#include <QStringList>

#include <cstdint>

namespace failsafe {

// The events that have a setting, in the order the table shows them.
enum class FsEvent { RcLoss, GcsLoss, BattLand, GpsLost, Fence };

struct FsEventInfo {
  FsEvent event;
  const char *label;       // what the pilot reads
  const char *actParam;    // the FS_ACT_* parameter id
  const char *allowParam;  // the read-only FS_ALLOW_* parameter id
  uint8_t defaultAction;   // the catalog default (NAVLINK_FAILSAFE_ACTION_*)
  bool hasSource;          // false: nothing detects it yet, the row is inert
  const char *inertReason; // shown when hasSource is false
};

// Defaults equal the navlink catalog (params.json) at the pinned release.
inline const QList<FsEventInfo> &fsEvents() {
  static const QList<FsEventInfo> k = {
      {FsEvent::RcLoss, "RC link lost", "FS_ACT_RC", "FS_ALLOW_RC",
       NAVLINK_FAILSAFE_ACTION_RTL_LAND, true, ""},
      {FsEvent::GcsLoss, "Ground station link lost", "FS_ACT_GCS",
       "FS_ALLOW_GCS", NAVLINK_FAILSAFE_ACTION_WARN, false,
       "the flight controller does not supervise the ground station link yet"},
      {FsEvent::BattLand, "Battery low", "FS_ACT_BATT", "FS_ALLOW_BATT",
       NAVLINK_FAILSAFE_ACTION_LAND, true, ""},
      {FsEvent::GpsLost, "GPS lost", "FS_ACT_GPS", "FS_ALLOW_GPS",
       NAVLINK_FAILSAFE_ACTION_WARN, true, ""},
      {FsEvent::Fence, "Geofence left", "FS_ACT_FENCE", "FS_ALLOW_FENCE",
       NAVLINK_FAILSAFE_ACTION_WARN, false, "there is no geofence source yet"},
  };
  return k;
}

// Events whose action is fixed in the firmware: nothing to set, shown locked
// with the reason.
struct FsFixedInfo {
  const char *label;
  uint8_t action;
  const char *reason;
};

inline const QList<FsFixedInfo> &fsFixedEvents() {
  static const QList<FsFixedInfo> k = {
      {"Battery critical", NAVLINK_FAILSAFE_ACTION_LAND,
       "lands at once and cannot be cancelled"},
      {"Estimator unusable", NAVLINK_FAILSAFE_ACTION_LAND,
       "every other action needs the estimator"},
      {"Fly-away detected", NAVLINK_FAILSAFE_ACTION_LAND,
       "a second return would repeat the error"},
  };
  return k;
}

// The action as a short phrase. An unknown value is named, never blank.
inline QString fsActionText(uint8_t a) {
  switch (a) {
  case NAVLINK_FAILSAFE_ACTION_WARN:
    return QStringLiteral("Warn only");
  case NAVLINK_FAILSAFE_ACTION_HOLD:
    return QStringLiteral("Hold, then land");
  case NAVLINK_FAILSAFE_ACTION_LAND:
    return QStringLiteral("Land here");
  case NAVLINK_FAILSAFE_ACTION_RTL:
    return QStringLiteral("Return, hold, then land");
  case NAVLINK_FAILSAFE_ACTION_RTL_LAND:
    return QStringLiteral("Return and land");
  default:
    return QStringLiteral("unknown action %1").arg(a);
  }
}

// How cautious an action is: higher is safer. An unknown value is below WARN.
inline int fsCaution(uint8_t a) {
  switch (a) {
  case NAVLINK_FAILSAFE_ACTION_LAND:
    return 5;
  case NAVLINK_FAILSAFE_ACTION_RTL_LAND:
    return 4;
  case NAVLINK_FAILSAFE_ACTION_RTL:
    return 3;
  case NAVLINK_FAILSAFE_ACTION_HOLD:
    return 2;
  case NAVLINK_FAILSAFE_ACTION_WARN:
    return 1;
  default:
    return 0;
  }
}

// Is `chosen` less cautious than the event's default?
inline bool fsLessSafe(const FsEventInfo &e, uint8_t chosen) {
  return fsCaution(chosen) < fsCaution(e.defaultAction);
}

// The actions a FS_ALLOW_* mask allows, in value order. Bits past the defined
// actions are ignored (a newer firmware may define more than this build knows;
// they cannot be offered by name).
inline QList<uint8_t> fsAllowed(uint32_t mask) {
  QList<uint8_t> out;
  for (uint8_t a = NAVLINK_FAILSAFE_ACTION_WARN;
       a <= NAVLINK_FAILSAFE_ACTION_RTL_LAND; ++a)
    if (mask & (1u << a))
      out << a;
  return out;
}

inline bool fsIsAllowed(uint32_t mask, uint8_t action) {
  return action <= NAVLINK_FAILSAFE_ACTION_RTL_LAND && (mask & (1u << action));
}

// The banner: one phrase per event set less cautiously than its default.
// `chosen` and `known` are indexed like fsEvents(); a setting not read yet
// (known false) is skipped, never assumed to be the default. Empty = nothing to
// call out.
inline QStringList fsLessSafeSettings(const QList<uint8_t> &chosen,
                                      const QList<bool> &known) {
  QStringList out;
  const auto &ev = fsEvents();
  for (int i = 0; i < ev.size() && i < chosen.size() && i < known.size(); ++i) {
    if (!known[i] || !ev[i].hasSource)
      continue;
    if (fsLessSafe(ev[i], chosen[i]))
      out << QStringLiteral("%1: %2 instead of %3")
                 .arg(QString::fromLatin1(ev[i].label), fsActionText(chosen[i]),
                      fsActionText(ev[i].defaultAction));
  }
  return out;
}

// "as <action>" for a landing in progress. FAILSAFE_STATUS.land_action is the
// action running after any fallback; 0 (WARN) while landing is what an older
// flight controller that never sends the field also reads, so it adds nothing
// rather than claiming "warn only" during a landing.
inline QString fsLandingSuffix(bool landing, uint8_t landAction) {
  if (!landing || landAction == NAVLINK_FAILSAFE_ACTION_WARN)
    return QString();
  return QStringLiteral(" as ") + fsActionText(landAction);
}

} // namespace failsafe
