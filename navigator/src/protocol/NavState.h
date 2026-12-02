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

// HEARTBEAT.nav_state -> state name and "armed", in ONE place. The UI
// (TelemetryEngine), the parameter service and the command gates all used to
// derive "armed" separately, from the string or from the number, and disagreed
// on a state they did not know: the UI froze on the old state while the
// parameters treated it as armed.
//
// Rule: ARMED, IN_AIR and FAILSAFE are armed; UNINITIALIZED, INIT, STANDBY,
// PREARM, TERMINATED and CALIBRATING are not; any other value is UNKNOWN and
// counts as armed (fail safe: locks stay on, a disarm needs confirmation).
#include "navlink_msgs.h"

#include <QString>
#include <cstdint>

namespace navstate {

constexpr int kKnownCount = 9;
inline const char *const kNames[kKnownCount] = {
    "UNINITIALIZED", "INIT",       "STANDBY",    "PREARM",     "ARMED",
    "IN_AIR",        "FAILSAFE",   "TERMINATED", "CALIBRATING"};
inline const char *const kUnknown = "UNKNOWN";

inline bool known(uint8_t navState) { return navState < kKnownCount; }

// The state name shown to the operator; "UNKNOWN" for a value this build does
// not know.
inline const char *name(uint8_t navState) {
  return known(navState) ? kNames[navState] : kUnknown;
}

inline bool armed(uint8_t navState) {
  if (!known(navState))
    return true;
  return navState == NAVLINK_NAV_STATE_ARMED ||
         navState == NAVLINK_NAV_STATE_IN_AIR ||
         navState == NAVLINK_NAV_STATE_FAILSAFE;
}

// Same rule from a state name; `ok` is false for text that is not a state name
// at all (the status channel also carries non-state bytes), which callers must
// ignore rather than treat as armed.
inline bool armedByName(const QString &state, bool *ok = nullptr) {
  for (int i = 0; i < kKnownCount; ++i)
    if (state == QLatin1String(kNames[i])) {
      if (ok)
        *ok = true;
      return armed(uint8_t(i));
    }
  const bool unk = state == QLatin1String(kUnknown);
  if (ok)
    *ok = unk;
  return unk; // UNKNOWN is armed; anything else is not a state
}

// The state number for a state name: 0..8 for a known state, kUnknownIndex for
// "UNKNOWN", -1 for text that is not a state name at all.
constexpr int kUnknownIndex = 255;
inline int indexByName(const QString &state) {
  for (int i = 0; i < kKnownCount; ++i)
    if (state == QLatin1String(kNames[i]))
      return i;
  return state == QLatin1String(kUnknown) ? kUnknownIndex : -1;
}

// What the vehicle did, as opposed to what armed() shows the operator.
//
// armed() deliberately counts FAILSAFE as armed: DISARM stays available and
// the locks stay on, because a vehicle that loses its link in the air is still
// armed. But a vehicle that goes STANDBY -> FAILSAFE (no RC signal on the
// bench, in the sim with no joystick) never armed, and must not produce an
// "Armed" toast, an arm chime, a home point or an "arm" event in the flight
// log. This follows the state numbers to tell the two apart:
//   - armed:    the vehicle reached ARMED or IN_AIR (an edge, once per arming)
//   - disarmed: a state that is not armed, after it had armed
//   - failsafe: entered FAILSAFE; whileArmed says it was armed at that moment
// FAILSAFE and a state this build does not know keep whatever was known. Call
// update() once per state change, in the order the states arrived.
struct ArmEdges {
  bool armed = false;
  bool disarmed = false;
  bool failsafe = false;
  bool failsafeWhileArmed = false;
  bool any() const { return armed || disarmed || failsafe; }
};

class ArmTracker {
public:
  ArmEdges update(uint8_t navState) {
    ArmEdges e;
    e.failsafe = navState == NAVLINK_NAV_STATE_FAILSAFE &&
                 m_last != NAVLINK_NAV_STATE_FAILSAFE;
    if (navState == NAVLINK_NAV_STATE_ARMED ||
        navState == NAVLINK_NAV_STATE_IN_AIR) {
      e.armed = !m_armed;
      m_armed = true;
    } else if (known(navState) && navState != NAVLINK_NAV_STATE_FAILSAFE) {
      e.disarmed = m_armed;
      m_armed = false;
    }
    e.failsafeWhileArmed = e.failsafe && m_armed;
    m_last = int(navState);
    return e;
  }
  // Same, from a state name. Text that is not a state name changes nothing.
  ArmEdges updateByName(const QString &state) {
    const int i = indexByName(state);
    return i < 0 ? ArmEdges{} : update(uint8_t(i));
  }
  // Reached ARMED or IN_AIR and has not been seen disarmed since.
  bool confirmedArmed() const { return m_armed; }

private:
  bool m_armed = false;
  int m_last = -1;
};

} // namespace navstate
