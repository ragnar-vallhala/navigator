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
// FAILSAFE_STATUS display rules: "unknown" until the first message, the
// arm-refusal reason only while disarmed, an unknown refusal code is still a
// refusal, and every landing cause is named.

#include "FailsafeStatus.h"

#include <QtTest>

class TstFailsafeStatus : public QObject {
  Q_OBJECT
private slots:
  void unknownUntilFirstMessage();
  void okWhenNothingIsGoingOn();
  void battLevelTexts();
  void unknownBattLevelIsNotOk();
  void everyLandingCauseIsNamed();
  void aLandingSaysWhatTheVehicleIsActuallyDoing();
  void landingFlagWithoutCauseStillSaysLanding();
  void armRefusalShownOnlyWhileDisarmed();
  void armRefusalAloneIsNotAnAlarm();
  void unknownRefusalCodeIsStillARefusal();
  void everyKnownRefusalHasText();
  void preflightRefusalsAreNamedAsTheFcNamesThem();
  void pilotTookOverAndUntrustedAreShown();
  void alarmFollowsLevelOrLanding();
  void anArmRefusalIsAnnouncedOnceThenAgainOnlyWhenTheReasonChanges();
  void noRefusalIsInEffectWhileArmedAndResetMakesTheNextNews();
  void fcOwnsTheBatteryAlertOnlyWithCells();
  void announceOnLevelUpOrLandingStart();
  void announceWhenANewLandingCauseJoins();
  void doNotAnnounceTheSameOrAnEasingState();
};

void TstFailsafeStatus::unknownUntilFirstMessage() {
  // Even a status that reads "all fine" must not show OK before one arrives.
  const FailsafeStatusData ok{};
  QCOMPARE(failsafe::statusLine(false, false, ok),
           QStringLiteral("Failsafe: unknown"));
  QCOMPARE(failsafe::statusLine(false, true, ok),
           QStringLiteral("Failsafe: unknown"));
  // And a refusal in the data is not shown while unknown either.
  FailsafeStatusData r{};
  r.armRefusal = NAVLINK_ARM_REFUSAL_NO_RC_SIGNAL;
  QCOMPARE(failsafe::statusLine(false, false, r),
           QStringLiteral("Failsafe: unknown"));
}

void TstFailsafeStatus::okWhenNothingIsGoingOn() {
  const FailsafeStatusData ok{};
  QCOMPARE(failsafe::statusLine(true, false, ok),
           QStringLiteral("Failsafe: OK"));
  QCOMPARE(failsafe::statusLine(true, true, ok),
           QStringLiteral("Failsafe: OK"));
}

void TstFailsafeStatus::battLevelTexts() {
  QCOMPARE(failsafe::battLevelText(NAVLINK_BATT_LEVEL_OK),
           QStringLiteral("Battery OK"));
  QCOMPARE(failsafe::battLevelText(NAVLINK_BATT_LEVEL_WARN),
           QStringLiteral("Battery low"));
  QCOMPARE(failsafe::battLevelText(NAVLINK_BATT_LEVEL_LAND),
           QStringLiteral("Battery low, landing"));
  QCOMPARE(failsafe::battLevelText(NAVLINK_BATT_LEVEL_CRITICAL),
           QStringLiteral("Battery critical, landing"));
  FailsafeStatusData w{};
  w.battLevel = NAVLINK_BATT_LEVEL_WARN;
  QCOMPARE(failsafe::statusLine(true, true, w), QStringLiteral("Battery low"));
}

void TstFailsafeStatus::unknownBattLevelIsNotOk() {
  // A level a newer FC could add must not read as "Battery OK".
  const QString t = failsafe::battLevelText(9);
  QVERIFY(t != failsafe::battLevelText(NAVLINK_BATT_LEVEL_OK));
  QVERIFY(t.contains(QStringLiteral("unknown")));
  FailsafeStatusData s{};
  s.battLevel = 9;
  QVERIFY(failsafe::isAlarm(s));
}

void TstFailsafeStatus::everyLandingCauseIsNamed() {
  QCOMPARE(failsafe::landCauseText(0), QString());
  QCOMPARE(failsafe::landCauseText(NAVLINK_LANDING_CAUSE_RC_LOSS),
           QStringLiteral("RC link lost"));
  QCOMPARE(failsafe::landCauseText(NAVLINK_LANDING_CAUSE_ESTIMATOR),
           QStringLiteral("estimator fault"));
  QCOMPARE(failsafe::landCauseText(NAVLINK_LANDING_CAUSE_BATT),
           QStringLiteral("low battery"));
  QCOMPARE(failsafe::landCauseText(NAVLINK_LANDING_CAUSE_BATT_CRIT),
           QStringLiteral("critical battery"));
  // Several at once: all of them, in a fixed order.
  QCOMPARE(failsafe::landCauseText(NAVLINK_LANDING_CAUSE_RC_LOSS |
                                   NAVLINK_LANDING_CAUSE_BATT_CRIT),
           QStringLiteral("RC link lost, critical battery"));
  FailsafeStatusData s{};
  s.landCause = NAVLINK_LANDING_CAUSE_RC_LOSS;
  s.flags = NAVLINK_FAILSAFE_FLAGS_LANDING;
  QCOMPARE(failsafe::statusLine(true, true, s),
           QStringLiteral("Landing: RC link lost"));
}

void TstFailsafeStatus::aLandingSaysWhatTheVehicleIsActuallyDoing() {
  FailsafeStatusData s;
  s.landCause = NAVLINK_LANDING_CAUSE_RC_LOSS;
  s.flags = NAVLINK_FAILSAFE_FLAGS_LANDING;
  // An older flight controller (no field) reads 0: nothing is added.
  QCOMPARE(failsafe::statusLine(true, true, s),
           QStringLiteral("Landing: RC link lost"));
  s.landAction = NAVLINK_FAILSAFE_ACTION_RTL_LAND;
  QCOMPARE(failsafe::statusLine(true, true, s),
           QStringLiteral("Landing: RC link lost as Return and land"));
  // After a fallback the line says what runs, not what was chosen.
  s.landAction = NAVLINK_FAILSAFE_ACTION_LAND;
  QCOMPARE(failsafe::statusLine(true, true, s),
           QStringLiteral("Landing: RC link lost as Land here"));
  // An action this build does not know is named, never hidden.
  s.landAction = 77;
  QCOMPARE(failsafe::statusLine(true, true, s),
           QStringLiteral("Landing: RC link lost as unknown action 77"));
  // Without a cause bit the flag alone still reads as a landing.
  s.landCause = 0;
  s.landAction = NAVLINK_FAILSAFE_ACTION_LAND;
  QCOMPARE(failsafe::statusLine(true, true, s),
           QStringLiteral("Landing as Land here"));
  // Not landing: the field says nothing on the line.
  FailsafeStatusData idle;
  idle.landAction = NAVLINK_FAILSAFE_ACTION_RTL_LAND;
  QCOMPARE(failsafe::statusLine(true, true, idle),
           QStringLiteral("Failsafe: OK"));
}

void TstFailsafeStatus::landingFlagWithoutCauseStillSaysLanding() {
  FailsafeStatusData s{};
  s.flags = NAVLINK_FAILSAFE_FLAGS_LANDING;
  QVERIFY(failsafe::isLanding(s));
  QCOMPARE(failsafe::statusLine(true, true, s), QStringLiteral("Landing"));
  // And a cause bit alone counts too, even if the flag were missing.
  FailsafeStatusData c{};
  c.landCause = NAVLINK_LANDING_CAUSE_ESTIMATOR;
  QVERIFY(failsafe::isLanding(c));
}

void TstFailsafeStatus::armRefusalShownOnlyWhileDisarmed() {
  FailsafeStatusData s{};
  s.armRefusal = NAVLINK_ARM_REFUSAL_THROTTLE_NOT_MIN;
  // Disarmed: the pilot needs the reason.
  QCOMPARE(failsafe::statusLine(true, false, s),
           QStringLiteral("Not ready to arm: throttle not at minimum"));
  // Armed or in flight the FC always reads THROTTLE_NOT_MIN: true, useless.
  QCOMPARE(failsafe::statusLine(true, true, s), QStringLiteral("Failsafe: OK"));
}

void TstFailsafeStatus::armRefusalAloneIsNotAnAlarm() {
  FailsafeStatusData s{};
  s.armRefusal = NAVLINK_ARM_REFUSAL_NO_IMU_SAMPLES;
  QVERIFY(!failsafe::isAlarm(s));
}

void TstFailsafeStatus::unknownRefusalCodeIsStillARefusal() {
  FailsafeStatusData s{};
  s.armRefusal = 200; // a reason a newer FC added at the end of the list
  const QString line = failsafe::statusLine(true, false, s);
  QVERIFY(line != QStringLiteral("Failsafe: OK"));
  QVERIFY(line.contains(QStringLiteral("reason unknown (code 200)")));
}

void TstFailsafeStatus::everyKnownRefusalHasText() {
  for (uint8_t c = NAVLINK_ARM_REFUSAL_SWITCH_NOT_DOWN;
       c <= NAVLINK_ARM_REFUSAL_GPS_NOT_READY; ++c) {
    const QString t = failsafe::armRefusalText(c);
    QVERIFY2(!t.isEmpty(), qPrintable(QString::number(c)));
    QVERIFY2(!t.contains(QStringLiteral("unknown")), qPrintable(t));
  }
  QCOMPARE(failsafe::armRefusalText(NAVLINK_ARM_REFUSAL_NONE), QString());
}

void TstFailsafeStatus::preflightRefusalsAreNamedAsTheFcNamesThem() {
  // vayu firmware arm_refusal_reason; shown on the status line while disarmed.
  const struct {
    uint8_t code;
    const char *text;
  } want[] = {
      {NAVLINK_ARM_REFUSAL_NOT_LEVEL, "not level"},
      {NAVLINK_ARM_REFUSAL_ACC_MAGNITUDE, "accelerometer reads off 1 g"},
      {NAVLINK_ARM_REFUSAL_NOT_STILL, "not still"},
      {NAVLINK_ARM_REFUSAL_NO_BARO, "no barometer reading"},
      {NAVLINK_ARM_REFUSAL_GYRO_OFFSET, "gyro offset not learned"},
      {NAVLINK_ARM_REFUSAL_PREFLIGHT_STARTING, "preflight checks starting"},
      {NAVLINK_ARM_REFUSAL_GPS_NOT_READY, "GPS not ready"},
  };
  for (const auto &w : want) {
    FailsafeStatusData s{};
    s.armRefusal = w.code;
    QCOMPARE(failsafe::armRefusalText(w.code), QString::fromLatin1(w.text));
    QCOMPARE(failsafe::statusLine(true, false, s),
             QStringLiteral("Not ready to arm: ") +
                 QString::fromLatin1(w.text));
    QVERIFY(!failsafe::isAlarm(s)); // a refusal alone is not an alarm
  }
  // A code far past the list is still a refusal, with no name.
  QVERIFY(
      failsafe::armRefusalText(200).contains(QStringLiteral("reason unknown")));
}

void TstFailsafeStatus::pilotTookOverAndUntrustedAreShown() {
  FailsafeStatusData s{};
  s.battLevel = NAVLINK_BATT_LEVEL_LAND;
  s.landCause = NAVLINK_LANDING_CAUSE_BATT;
  s.flags = NAVLINK_FAILSAFE_FLAGS_LANDING |
            NAVLINK_FAILSAFE_FLAGS_PILOT_TOOK_OVER |
            NAVLINK_FAILSAFE_FLAGS_BATT_UNTRUSTED;
  const QString line = failsafe::statusLine(true, true, s);
  QVERIFY(line.contains(QStringLiteral("Landing: low battery")));
  QVERIFY(line.contains(QStringLiteral("pilot took over")));
  QVERIFY(line.contains(QStringLiteral("battery reading not trusted")));
}

void TstFailsafeStatus::alarmFollowsLevelOrLanding() {
  FailsafeStatusData s{};
  QVERIFY(!failsafe::isAlarm(s));
  s.battLevel = NAVLINK_BATT_LEVEL_WARN;
  QVERIFY(failsafe::isAlarm(s));
  s = {};
  s.landCause = NAVLINK_LANDING_CAUSE_RC_LOSS;
  QVERIFY(failsafe::isAlarm(s));
}

void TstFailsafeStatus::fcOwnsTheBatteryAlertOnlyWithCells() {
  FailsafeStatusData s{};
  s.cells = 3;
  QVERIFY(failsafe::fcOwnsBatteryAlert(true, s));
  // Not fresh (never seen, or gone stale): the local alert stays.
  QVERIFY(!failsafe::fcOwnsBatteryAlert(false, s));
  // cells == 0: the board's battery logic is off, its level always reads OK,
  // so muting the local alert would silence the only battery warning.
  s.cells = 0;
  QVERIFY(!failsafe::fcOwnsBatteryAlert(true, s));
  QVERIFY(!failsafe::fcOwnsBatteryAlert(false, s));
}

void TstFailsafeStatus::announceOnLevelUpOrLandingStart() {
  const FailsafeStatusData none{};
  FailsafeStatusData warn{};
  warn.battLevel = NAVLINK_BATT_LEVEL_WARN;
  QVERIFY(failsafe::shouldAnnounce(none, warn));
  FailsafeStatusData crit{};
  crit.battLevel = NAVLINK_BATT_LEVEL_CRITICAL;
  QVERIFY(failsafe::shouldAnnounce(warn, crit));
  FailsafeStatusData landing{};
  landing.flags = NAVLINK_FAILSAFE_FLAGS_LANDING;
  landing.landCause = NAVLINK_LANDING_CAUSE_RC_LOSS;
  QVERIFY(failsafe::shouldAnnounce(none, landing));
}

void TstFailsafeStatus::announceWhenANewLandingCauseJoins() {
  // Already landing for RC loss; then the battery goes critical too. The
  // level rose as well here, so isolate the cause: same level, new cause bit.
  FailsafeStatusData before{};
  before.flags = NAVLINK_FAILSAFE_FLAGS_LANDING;
  before.landCause = NAVLINK_LANDING_CAUSE_RC_LOSS;
  FailsafeStatusData now = before;
  now.landCause |= NAVLINK_LANDING_CAUSE_ESTIMATOR;
  QCOMPARE(int(now.battLevel), int(before.battLevel));
  QVERIFY(failsafe::isLanding(before) && failsafe::isLanding(now));
  QVERIFY(failsafe::shouldAnnounce(before, now));
}

void TstFailsafeStatus::doNotAnnounceTheSameOrAnEasingState() {
  FailsafeStatusData s{};
  s.battLevel = NAVLINK_BATT_LEVEL_LAND;
  s.flags = NAVLINK_FAILSAFE_FLAGS_LANDING;
  s.landCause = NAVLINK_LANDING_CAUSE_BATT | NAVLINK_LANDING_CAUSE_RC_LOSS;
  // The same message again (it arrives about once a second).
  QVERIFY(!failsafe::shouldAnnounce(s, s));
  // A cause going away is not news.
  FailsafeStatusData less = s;
  less.landCause = NAVLINK_LANDING_CAUSE_BATT;
  QVERIFY(!failsafe::shouldAnnounce(s, less));
  // A level coming down is not news.
  FailsafeStatusData better = s;
  better.battLevel = NAVLINK_BATT_LEVEL_WARN;
  QVERIFY(!failsafe::shouldAnnounce(s, better));
  // An arm-refusal change alone is not announced.
  FailsafeStatusData ref{};
  FailsafeStatusData ref2{};
  ref2.armRefusal = NAVLINK_ARM_REFUSAL_NO_IMU_SAMPLES;
  QVERIFY(!failsafe::shouldAnnounce(ref, ref2));
}

// What MainWindow does at every FAILSAFE_STATUS message: a refusal that stays
// (the switch stays up) is announced once, a changed reason again, a cleared
// one never, and a new one after the clear is news again.
void TstFailsafeStatus::
    anArmRefusalIsAnnouncedOnceThenAgainOnlyWhenTheReasonChanges() {
  using namespace failsafe;
  const uint8_t seq[] = {
      NAVLINK_ARM_REFUSAL_NONE,
      NAVLINK_ARM_REFUSAL_SWITCH_NOT_DOWN, // starts: say it
      NAVLINK_ARM_REFUSAL_SWITCH_NOT_DOWN, // 1 Hz, same: silent
      NAVLINK_ARM_REFUSAL_SWITCH_NOT_DOWN,
      NAVLINK_ARM_REFUSAL_THROTTLE_NOT_MIN, // reason changed: say it
      NAVLINK_ARM_REFUSAL_THROTTLE_NOT_MIN,
      NAVLINK_ARM_REFUSAL_NONE, // cleared: silent
      NAVLINK_ARM_REFUSAL_NONE,
      NAVLINK_ARM_REFUSAL_THROTTLE_NOT_MIN, // new one after a clear: say it
  };
  const QString expect[] = {
      QString(),
      QStringLiteral("Not ready to arm: arm switch not down"),
      QString(),
      QString(),
      QStringLiteral("Not ready to arm: throttle not at minimum"),
      QString(),
      QString(),
      QString(),
      QStringLiteral("Not ready to arm: throttle not at minimum")};
  ArmRefusalAnnouncer a;
  for (size_t i = 0; i < sizeof seq; ++i) {
    FailsafeStatusData s;
    s.armRefusal = seq[i];
    QCOMPARE(a.next(/*armed=*/false, s), expect[i]);
  }
}

void TstFailsafeStatus::
    noRefusalIsInEffectWhileArmedAndResetMakesTheNextNews() {
  using namespace failsafe;
  FailsafeStatusData s;
  s.armRefusal = NAVLINK_ARM_REFUSAL_SWITCH_NOT_DOWN;
  ArmRefusalAnnouncer a;
  QVERIFY(a.next(true, s).isEmpty());   // armed: a refusal means nothing
  QVERIFY(!a.next(false, s).isEmpty()); // disarmed with it: news
  QVERIFY(a.next(false, s).isEmpty());  // same again: silent
  a.reset();                            // messages stopped, then came back
  QVERIFY(!a.next(false, s).isEmpty());
  QVERIFY(a.next(true, s).isEmpty());   // armed again clears it
  QVERIFY(!a.next(false, s).isEmpty()); // and disarming with it is news again
}

QTEST_MAIN(TstFailsafeStatus)
#include "tst_failsafe_status.moc"
