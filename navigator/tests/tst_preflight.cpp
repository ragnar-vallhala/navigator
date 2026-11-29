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
// Preflight rules: silence is Unknown never Pass, required vs optional checks,
// the FC's arm refusal is the last word, thresholds at their edges.
#include "Preflight.h"

#include <QtTest>

using namespace preflight;

namespace {
constexpr qint64 kNow = 100000;

// A healthy craft at rest on the bench, every feed fresh.
VehicleState healthy() {
  VehicleState v;
  v.lastImuMs = v.lastAttMs = v.lastBaroMs = v.lastRcMs = v.lastBatteryMs =
      v.lastFailsafeMs = kNow - 100;
  v.imu.acc[2] = 9.8f;
  v.baro.pressurePa = 101325.0f;
  for (int i = 0; i < 4; ++i)
    v.rc.channels[i] = 1500;
  v.battery.voltage = 16.0f;
  v.battery.flags =
      NAVLINK_BATTERY_FLAGS_PRESENT | NAVLINK_BATTERY_FLAGS_CONVERTED;
  v.failsafe.cells = 4;
  v.failsafe.battLevel = NAVLINK_BATT_LEVEL_OK;
  v.vehicleState = QStringLiteral("STANDBY");
  return v;
}

Status statusOf(const VehicleState &v, const char *id) {
  for (const Check &c : evaluate(v, kNow))
    if (c.id == QLatin1String(id))
      return c.status;
  return Status::Unknown;
}
} // namespace

class TstPreflight : public QObject {
  Q_OBJECT
private slots:
  void healthyCraftIsReady() {
    const QVector<Check> c = evaluate(healthy(), kNow);
    QCOMPARE(verdict(c), Verdict::Ready);
    for (const Check &k : c)
      if (k.required)
        QCOMPARE(k.status, Status::Pass);
  }

  void nothingReceivedIsUnknownNotReady() {
    const QVector<Check> c = evaluate(VehicleState{}, kNow);
    QCOMPARE(verdict(c), Verdict::NotReady);
    for (const Check &k : c)
      QVERIFY2(k.status != Status::Pass, qPrintable(k.id));
  }

  void staleFeedIsNotPass() {
    VehicleState v = healthy();
    v.lastImuMs = kNow - kFreshMs; // exactly at the limit: stale
    QCOMPARE(statusOf(v, "imu"), Status::Unknown);
    v.lastImuMs = kNow - kFreshMs + 1;
    QCOMPARE(statusOf(v, "imu"), Status::Pass);
    v.lastImuMs = kNow + 5; // clock went backwards
    QCOMPARE(statusOf(v, "imu"), Status::Unknown);
  }

  void accelEdges() {
    VehicleState v = healthy();
    v.imu.acc[2] = float(kGravity + kAccelWarnMs2 - 0.05);
    QCOMPARE(statusOf(v, "imu"), Status::Pass);
    v.imu.acc[2] = float(kGravity + kAccelWarnMs2 + 0.05);
    QCOMPARE(statusOf(v, "imu"), Status::Warn);
    v.imu.acc[2] = float(kGravity + kAccelFailMs2 + 0.05);
    QCOMPARE(statusOf(v, "imu"), Status::Fail);
    v.imu.acc[2] = std::nanf("");
    QCOMPARE(statusOf(v, "imu"), Status::Fail);
  }

  void levelEdges() {
    VehicleState v = healthy();
    v.attitude.roll = 4.9f;
    QCOMPARE(statusOf(v, "level"), Status::Pass);
    v.attitude.roll = -6.0f;
    QCOMPARE(statusOf(v, "level"), Status::Warn);
    v.attitude.roll = 0;
    v.attitude.pitch = 16.0f;
    QCOMPARE(statusOf(v, "level"), Status::Fail);
  }

  void movingCraftWarns() {
    VehicleState v = healthy();
    v.pitchStd = 2.0f;
    QCOMPARE(statusOf(v, "still"), Status::Warn);
    QCOMPARE(verdict(evaluate(v, kNow)), Verdict::Caution);
  }

  void baroWindow() {
    VehicleState v = healthy();
    v.baro.pressurePa = 0.0f;
    QCOMPARE(statusOf(v, "baro"), Status::Fail);
    v.baro.pressurePa = 99000.0f;
    QCOMPARE(statusOf(v, "baro"), Status::Pass);
  }

  void batteryFollowsTheFcWhenItJudges() {
    VehicleState v = healthy();
    v.failsafe.battLevel = NAVLINK_BATT_LEVEL_WARN;
    QCOMPARE(statusOf(v, "battery"), Status::Warn);
    v.failsafe.battLevel = NAVLINK_BATT_LEVEL_CRITICAL;
    QCOMPARE(statusOf(v, "battery"), Status::Fail);
    QCOMPARE(verdict(evaluate(v, kNow)), Verdict::NotReady);
  }

  void batteryLogicOffNeverPassesOnItsOwnLevel() {
    // cells == 0: the FC reports OK whatever the pack does, so OK means nothing.
    VehicleState v = healthy();
    v.failsafe.cells = 0;
    v.failsafe.battLevel = NAVLINK_BATT_LEVEL_OK;
    QCOMPARE(statusOf(v, "battery"), Status::Warn);
    v.battery.flags = NAVLINK_BATTERY_FLAGS_PRESENT; // not converted
    QCOMPARE(statusOf(v, "battery"), Status::Fail);
    v.lastBatteryMs = 0;
    QCOMPARE(statusOf(v, "battery"), Status::Unknown);
  }

  void rcLostFails() {
    VehicleState v = healthy();
    v.lastRcMs = 0;
    QCOMPARE(statusOf(v, "rc"), Status::Fail);
    v = healthy();
    v.rc.channels[2] = 0;
    QCOMPARE(statusOf(v, "rc"), Status::Warn);
  }

  void gpsIsOptionalButDistrustFails() {
    VehicleState v = healthy();
    QCOMPARE(statusOf(v, "gps"), Status::Info);
    QCOMPARE(verdict(evaluate(v, kNow)), Verdict::Ready);

    v.lastGpsMs = kNow - 500;
    v.gps.fixType = NAVLINK_GPS_FIX_TYPE_FIX_3D;
    v.gps.navFlags = 1;
    v.gps.sats = 9;
    QCOMPARE(statusOf(v, "gps"), Status::Pass);
    v.gps.sats = 4;
    QCOMPARE(statusOf(v, "gps"), Status::Warn);
    v.gps.sats = 9;
    v.failsafe.flags = NAVLINK_FAILSAFE_FLAGS_GPS_UNTRUSTED;
    QCOMPARE(statusOf(v, "gps"), Status::Fail);
    v.failsafe.flags = 0;
    v.gps.fixType = NAVLINK_GPS_FIX_TYPE_NO_FIX;
    QCOMPARE(statusOf(v, "gps"), Status::Fail);
    // optional: a failed GPS asks for a look but does not block the arm itself
    QCOMPARE(verdict(evaluate(v, kNow)), Verdict::Caution);
  }

  void gpsThatWentSilentIsLostNotAbsent() {
    VehicleState v = healthy();
    // seen earlier in the session, now stale: a warning, not "no GPS"
    v.lastGpsMs = kNow - 10000;
    v.gps.fixType = NAVLINK_GPS_FIX_TYPE_FIX_3D;
    v.gps.navFlags = 1;
    v.gps.sats = 9;
    const QVector<Check> c = evaluate(v, kNow);
    for (const Check &k : c)
      if (k.id == QLatin1String("gps")) {
        QCOMPARE(k.status, Status::Warn);
        QVERIFY2(k.detail.contains(QLatin1String("lost")),
                 qPrintable(k.detail));
        QVERIFY2(k.detail.contains(QLatin1String("10 s")),
                 qPrintable(k.detail));
        QVERIFY(!k.required);
      }
    QCOMPARE(verdict(c), Verdict::Caution); // worth a look, does not block
    // a clock that went backwards is also lost, never fresh
    v.lastGpsMs = kNow + 5000;
    QCOMPARE(statusOf(v, "gps"), Status::Warn);
    // never seen: still the quiet info row of a craft without GPS
    v.lastGpsMs = 0;
    QCOMPARE(statusOf(v, "gps"), Status::Info);
  }

  void fcRefusalIsTheLastWord() {
    VehicleState v = healthy();
    v.failsafe.armRefusal = NAVLINK_ARM_REFUSAL_THROTTLE_NOT_MIN;
    QCOMPARE(statusOf(v, "fcarm"), Status::Fail);
    QCOMPARE(verdict(evaluate(v, kNow)), Verdict::NotReady);
    v.failsafe.armRefusal = 200; // a code this build does not know
    QCOMPARE(statusOf(v, "fcarm"), Status::Fail);
    v.armed = true; // the refusal is meaningless once armed
    v.vehicleState = QStringLiteral("ARMED");
    QCOMPARE(statusOf(v, "fcarm"), Status::Info);
  }

  void noFailsafeMessageIsUnknown() {
    VehicleState v = healthy();
    v.lastFailsafeMs = 0;
    QCOMPARE(statusOf(v, "fcarm"), Status::Unknown);
    QCOMPARE(verdict(evaluate(v, kNow)), Verdict::NotReady);
  }

  void armedOrFailsafeStateIsNotReady() {
    VehicleState v = healthy();
    v.armed = true;
    v.vehicleState = QStringLiteral("IN_AIR");
    QCOMPARE(statusOf(v, "state"), Status::Warn);
    v = healthy();
    v.vehicleState = QStringLiteral("FAILSAFE");
    QCOMPARE(statusOf(v, "state"), Status::Fail);
    v.vehicleState.clear();
    QCOMPARE(statusOf(v, "state"), Status::Unknown);
  }

  void verdictTextsAreDistinct() {
    QVERIFY(verdictText(Verdict::Ready) != verdictText(Verdict::Caution));
    QVERIFY(verdictText(Verdict::Caution) != verdictText(Verdict::NotReady));
  }
};

QTEST_APPLESS_MAIN(TstPreflight)
#include "tst_preflight.moc"
