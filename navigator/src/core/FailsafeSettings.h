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

// The failsafe settings as the pilot sees them, built from the parameters read
// from the vehicle: one row per event with its chosen action, the actions the
// firmware allows (FS_ALLOW_*), whether the choice is less safe than the
// default, and the hold time. Pure rules over a value lookup, so a test can use
// a fake parameter source. Nothing here assumes a value that was not read: a
// setting that has not arrived is "unknown", never the default.

#include "FailsafeActions.h"

#include <QList>
#include <QString>

#include <cstdint>
#include <functional>
#include <optional>

namespace failsafe {

// The hold time parameter and its range (the catalog's 5..120 s).
inline constexpr const char *kHoldParam = "FS_HOLD_S";
inline constexpr double kHoldMinS = 5.0;
inline constexpr double kHoldMaxS = 120.0;

// A parameter's value as read from the vehicle, or nothing when it has not
// arrived (or the vehicle has no such parameter).
using ValueOf = std::function<std::optional<double>(const QString &)>;

struct FsRow {
  int event = 0;          // index into fsEvents()
  bool known = false;     // the action was read
  uint8_t action = 0;     // the chosen action (valid when known)
  bool haveAllow = false; // the allowed mask was read
  uint32_t allowMask = 0; // FS_ALLOW_* (valid when haveAllow)
  QList<uint8_t> choices; // what the drop-down offers: the allowed actions
  bool lessSafe = false;  // known and less cautious than the default
  bool inert = false;     // nothing detects this event yet
  // The chosen action is not one the firmware allows (it was stored by an
  // older build, say): shown as it is, flagged, never silently replaced.
  bool notAllowed = false;
};

struct FsSettings {
  QList<FsRow> rows; // fsEvents() order
  bool haveHold = false;
  double holdS = 0;
  // At least one FS_ACT_* was read: the vehicle has configurable failsafes.
  bool supported = false;
};

inline FsSettings fsReadSettings(const ValueOf &valueOf) {
  FsSettings s;
  const auto &ev = fsEvents();
  for (int i = 0; i < ev.size(); ++i) {
    FsRow r;
    r.event = i;
    r.inert = !ev[i].hasSource;
    if (const auto a = valueOf(QString::fromLatin1(ev[i].actParam))) {
      // A value outside 0..255 cannot be an action byte: treat as unread.
      if (*a >= 0 && *a <= 255 && *a == double(uint8_t(*a))) {
        r.known = true;
        r.action = uint8_t(*a);
        s.supported = true;
      }
    }
    if (const auto m = valueOf(QString::fromLatin1(ev[i].allowParam))) {
      if (*m >= 0 && *m <= 255 && *m == double(uint8_t(*m))) {
        r.haveAllow = true;
        r.allowMask = uint32_t(*m);
        r.choices = fsAllowed(r.allowMask);
      }
    }
    r.lessSafe = r.known && fsLessSafe(ev[i], r.action);
    r.notAllowed =
        r.known && r.haveAllow && !fsIsAllowed(r.allowMask, r.action);
    s.rows << r;
  }
  if (const auto h = valueOf(QString::fromLatin1(kHoldParam))) {
    s.haveHold = true;
    s.holdS = *h;
  }
  return s;
}

// The banner phrases for the settings read (see fsLessSafeSettings).
inline QStringList fsBannerLines(const FsSettings &s) {
  QList<uint8_t> chosen;
  QList<bool> known;
  for (const FsRow &r : s.rows) {
    chosen << r.action;
    known << r.known;
  }
  return fsLessSafeSettings(chosen, known);
}

// The short line for the status bar: how many settings are less safe than the
// default. Empty when none (nothing to say).
inline QString fsStandingLine(const QStringList &lessSafe) {
  const int n = int(lessSafe.size());
  if (n == 0)
    return QString();
  return n == 1
             ? QStringLiteral("1 failsafe setting less safe than the default")
             : QStringLiteral("%1 failsafe settings less safe than the default")
                   .arg(n);
}

// Why a row's drop-down is not usable, empty when it is. `armed`: the vehicle
// is armed or in flight (every FS_ACT_* is locked then).
inline QString fsRowLockedReason(const FsRow &r, bool armed) {
  if (armed)
    return QStringLiteral("locked while armed");
  if (!r.known)
    return QStringLiteral("not read from the vehicle yet");
  if (!r.haveAllow)
    return QStringLiteral("the allowed actions were not read");
  if (r.choices.isEmpty())
    return QStringLiteral("the flight controller allows no action here");
  return QString();
}

} // namespace failsafe
