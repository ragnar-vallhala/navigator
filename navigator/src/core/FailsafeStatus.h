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

// What the flight controller's own safety logic has decided (NavLink
// FAILSAFE_STATUS), as text for the pilot. Pure: no GUI, no engine, so the
// display rules are unit tested.
//
// The rules that matter:
//   * Nothing received yet (or nothing recent) reads "unknown", never "OK": an
//     older FC does not send this message, and a pilot must not read silence as
//     "all clear".
//   * The arm-refusal reason is shown only while DISARMED. In flight the FC's
//     reason reads THROTTLE_NOT_MIN, which is true but meaningless there.
//   * A refusal code this build does not know is "reason unknown (code N)",
//     never "OK": the list can grow at the end.

#include "FailsafeActions.h"
#include "Types.h"
#include "navlink_msgs.h" // NAVLINK_BATT_LEVEL_*, NAVLINK_LANDING_CAUSE_*, ...

#include <QString>
#include <QStringList>

#include <cstdint>

namespace failsafe {

// The battery level the FC decided on, as a short phrase.
inline QString battLevelText(uint8_t level) {
  switch (level) {
  case NAVLINK_BATT_LEVEL_OK:
    return QStringLiteral("Battery OK");
  case NAVLINK_BATT_LEVEL_WARN:
    return QStringLiteral("Battery low");
  case NAVLINK_BATT_LEVEL_LAND:
    return QStringLiteral("Battery low, landing");
  case NAVLINK_BATT_LEVEL_CRITICAL:
    return QStringLiteral("Battery critical, landing");
  default:
    return QStringLiteral("Battery level unknown");
  }
}

// Why the FC is landing by itself: every set bit, in a fixed order. Empty when
// it is not landing. Several can be set at once.
inline QString landCauseText(uint8_t mask) {
  QStringList c;
  if (mask & NAVLINK_LANDING_CAUSE_RC_LOSS)
    c << QStringLiteral("RC link lost");
  if (mask & NAVLINK_LANDING_CAUSE_ESTIMATOR)
    c << QStringLiteral("estimator fault");
  if (mask & NAVLINK_LANDING_CAUSE_BATT)
    c << QStringLiteral("low battery");
  if (mask & NAVLINK_LANDING_CAUSE_BATT_CRIT)
    c << QStringLiteral("critical battery");
  return c.join(QStringLiteral(", "));
}

// Why an arm request would be refused. Empty for "nothing refuses it". A code
// this build does not know is still a refusal.
inline QString armRefusalText(uint8_t code) {
  switch (code) {
  case NAVLINK_ARM_REFUSAL_NONE:
    return QString();
  case NAVLINK_ARM_REFUSAL_SWITCH_NOT_DOWN:
    return QStringLiteral("arm switch not down");
  case NAVLINK_ARM_REFUSAL_THROTTLE_NOT_MIN:
    return QStringLiteral("throttle not at minimum");
  case NAVLINK_ARM_REFUSAL_NO_RC_SIGNAL:
    return QStringLiteral("no RC signal");
  case NAVLINK_ARM_REFUSAL_ESTIMATOR_DEGRADED:
    return QStringLiteral("estimator degraded");
  case NAVLINK_ARM_REFUSAL_NO_INITIAL_ESTIMATE:
    return QStringLiteral("no initial estimate yet");
  case NAVLINK_ARM_REFUSAL_NO_IMU_SAMPLES:
    return QStringLiteral("no IMU samples");
  case NAVLINK_ARM_REFUSAL_BATTERY_LOW:
    return QStringLiteral("battery low");
  // The preflight checks, worded as the FC words them (arm_refusal_reason).
  case NAVLINK_ARM_REFUSAL_NOT_LEVEL:
    return QStringLiteral("not level");
  case NAVLINK_ARM_REFUSAL_ACC_MAGNITUDE:
    return QStringLiteral("accelerometer reads off 1 g");
  case NAVLINK_ARM_REFUSAL_NOT_STILL:
    return QStringLiteral("not still");
  case NAVLINK_ARM_REFUSAL_NO_BARO:
    return QStringLiteral("no barometer reading");
  case NAVLINK_ARM_REFUSAL_GYRO_OFFSET:
    return QStringLiteral("gyro offset not learned");
  case NAVLINK_ARM_REFUSAL_PREFLIGHT_STARTING:
    return QStringLiteral("preflight checks starting");
  case NAVLINK_ARM_REFUSAL_GPS_NOT_READY:
    return QStringLiteral("GPS not ready");
  default:
    // A newer firmware's reason: refused all the same, and the number is shown
    // so nothing is hidden (it can be looked up in the NavLink dialect).
    return QStringLiteral("reason unknown (code %1)").arg(int(code));
  }
}

// True when the FC is landing by itself, from either the flag or a cause bit.
inline bool isLanding(const FailsafeStatusData &s) {
  return (s.flags & NAVLINK_FAILSAFE_FLAGS_LANDING) != 0 || s.landCause != 0;
}

// True when something the pilot should notice is going on: a battery level
// above OK or an automatic landing. An arm refusal alone is not an alarm.
inline bool isAlarm(const FailsafeStatusData &s) {
  return s.battLevel != NAVLINK_BATT_LEVEL_OK || isLanding(s);
}

// True when the FC's own battery decision should replace the local voltage
// alert: its message is fresh AND it has a battery to judge. cells == 0 means
// the board's battery logic is off (no battery input), so its level reads OK
// whatever the pack does; muting the local alert then would silence the only
// battery warning there is.
inline bool fcOwnsBatteryAlert(bool fresh, const FailsafeStatusData &s) {
  return fresh && s.cells > 0;
}

// True when `now` is worth announcing against `before` (the last message, or
// an all-zero status for the first one): the battery level went up, an
// automatic landing started, or a landing cause appeared that was not there
// before (a second cause while already landing is news too). A cause going
// away, or the same state again, is not.
inline bool shouldAnnounce(const FailsafeStatusData &before,
                           const FailsafeStatusData &now) {
  const bool levelUp = now.battLevel > before.battLevel;
  const bool landingStarted = isLanding(now) && !isLanding(before);
  const bool newCause = (now.landCause & ~before.landCause) != 0;
  return levelUp || landingStarted || newCause;
}

// The arm-refusal code that counts right now: the vehicle's own reason while
// it is disarmed, none once it is armed (a refusal means nothing then).
inline uint8_t armRefusalInEffect(bool armed, const FailsafeStatusData &s) {
  return armed ? uint8_t(NAVLINK_ARM_REFUSAL_NONE) : s.armRefusal;
}

// True when the refusal in effect now is worth saying out loud: it just
// started, or its reason changed. The same reason again (every message while
// the switch stays up) is not news, and neither is it clearing; `last` is the
// code in effect at the previous message.
inline bool shouldAnnounceArmRefusal(uint8_t last, uint8_t now) {
  return now != NAVLINK_ARM_REFUSAL_NONE && now != last;
}

// Says why the vehicle is not ready to arm, once per change: next() gives the
// text to log when the reason starts or changes, and nothing for the same
// reason again or for it clearing. reset() when the messages stop (or are not
// live), so the next reason is news. The vehicle reports a standing condition
// ("an arm would be refused right now"), not an arm attempt, so the wording is
// "not ready", never "refused", and it is for the log, not a toast.
class ArmRefusalAnnouncer {
public:
  QString next(bool armed, const FailsafeStatusData &s) {
    const uint8_t now = armRefusalInEffect(armed, s);
    const bool say = shouldAnnounceArmRefusal(m_last, now);
    m_last = now;
    return say ? QStringLiteral("Not ready to arm: ") + armRefusalText(now)
               : QString();
  }
  void reset() { m_last = NAVLINK_ARM_REFUSAL_NONE; }

private:
  uint8_t m_last = NAVLINK_ARM_REFUSAL_NONE;
};

// One line for the status area.
//   fresh : a FAILSAFE_STATUS arrived recently (false until the first one).
//   armed : the vehicle is armed or in flight (arm refusal is hidden then).
inline QString statusLine(bool fresh, bool armed, const FailsafeStatusData &s) {
  if (!fresh)
    return QStringLiteral("Failsafe: unknown");

  QStringList parts;
  if (isLanding(s)) {
    const QString why = landCauseText(s.landCause);
    // " as <action>": what the vehicle is actually doing after any fallback.
    const QString as = fsLandingSuffix(true, s.landAction);
    parts << (why.isEmpty() ? QStringLiteral("Landing") + as
                            : QStringLiteral("Landing: ") + why + as);
  }
  if (s.battLevel != NAVLINK_BATT_LEVEL_OK)
    parts << battLevelText(s.battLevel);
  if (s.flags & NAVLINK_FAILSAFE_FLAGS_PILOT_TOOK_OVER)
    parts << QStringLiteral("pilot took over");
  if (s.flags & NAVLINK_FAILSAFE_FLAGS_BATT_UNTRUSTED)
    parts << QStringLiteral("battery reading not trusted");
  if (!armed && s.armRefusal != NAVLINK_ARM_REFUSAL_NONE)
    parts << QStringLiteral("Not ready to arm: ") +
                 armRefusalText(s.armRefusal);

  if (parts.isEmpty())
    return QStringLiteral("Failsafe: OK");
  return parts.join(QStringLiteral(" | "));
}

} // namespace failsafe
