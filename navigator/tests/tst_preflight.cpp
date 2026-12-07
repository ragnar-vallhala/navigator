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
#include "PreflightSettings.h"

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
  void aLessSafeFailsafeSettingWarnsButNeverBlocks() {
    const int n = evaluate(healthy(), kNow).size();
    QCOMPARE(evaluate(healthy(), kNow, Limits{}, 0, QStringList{}).size(), n);
    const QVector<Check> c =
        evaluate(healthy(), kNow, Limits{}, 0,
                 {"RC link lost: Hold, then land instead of Return and land"});
    QCOMPARE(c.size(), n + 1);
    const Check &k = c.last();
    QCOMPARE(k.id, QStringLiteral("failsafe"));
    QCOMPARE(k.status, Status::Warn);
    QVERIFY(!k.required);
    QVERIFY(k.detail.contains("RC link lost"));
    QCOMPARE(verdict(c), Verdict::Caution); // not "Not ready"
    // A craft that is not ready stays not ready, and is not made ready by it.
    QCOMPARE(verdict(evaluate(VehicleState{}, kNow, Limits{}, 0, {"x"})),
             Verdict::NotReady);
  }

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
    v.imu.gyr[0] = 2.0f; // deg/s: being carried
    QCOMPARE(statusOf(v, "still"), Status::Warn);
    QCOMPARE(verdict(evaluate(v, kNow)), Verdict::Caution);
  }

  // The size of the gyro rate (all three axes together) against the limit, like
  // the vehicle's own check, not the attitude noise.
  void stillIsTheGyroRateMagnitude() {
    VehicleState v = healthy();
    v.imu.gyr[0] = 0.3f;
    v.imu.gyr[1] = 0.3f;
    v.imu.gyr[2] = 0.3f; // magnitude 0.52 deg/s, over 0.5
    QCOMPARE(statusOf(v, "still"), Status::Warn);
    v.imu.gyr[2] = 0.2f; // 0.47
    QCOMPARE(statusOf(v, "still"), Status::Pass);
    v.pitchStd = 5.0f; // attitude noise no longer matters
    QCOMPARE(statusOf(v, "still"), Status::Pass);
    v.lastImuMs = 0; // no gyro: not a pass
    QCOMPARE(statusOf(v, "still"), Status::Unknown);
  }

  void checksJudgeByTheLimitsTheyAreGiven() {
    VehicleState v = healthy();
    v.attitude.roll = 8.0f;
    v.imu.acc[2] = float(kGravity + 1.5);
    v.imu.gyr[0] = 1.0f;
    const auto st = [&](const Limits &l, const char *id) {
      for (const Check &c : evaluate(v, kNow, l))
        if (c.id == QLatin1String(id))
          return c.status;
      return Status::Unknown;
    };
    QCOMPARE(st(Limits{}, "level"), Status::Warn);
    QCOMPARE(st(Limits{}, "imu"), Status::Warn);
    QCOMPARE(st(Limits{}, "still"), Status::Warn);
    Limits loose;
    loose.levelWarnDeg = 10;
    loose.accWarnMs2 = 2.0;
    loose.stillDps = 1.5;
    QCOMPARE(st(loose, "level"), Status::Pass);
    QCOMPARE(st(loose, "imu"), Status::Pass);
    QCOMPARE(st(loose, "still"), Status::Pass);
    Limits tight;
    tight.levelFailDeg = 7;
    tight.accFailMs2 = 1.2;
    QCOMPARE(st(tight, "level"), Status::Fail);
    QCOMPARE(st(tight, "imu"), Status::Fail);
  }

  void gpsLimitsComeFromTheLimits() {
    VehicleState v = healthy();
    v.lastGpsMs = kNow - 500;
    v.gps.fixType = NAVLINK_GPS_FIX_TYPE_FIX_3D;
    v.gps.navFlags = 1;
    v.gps.sats = 7;
    v.gps.hAccMm = 6000; // 6 m
    const auto st = [&](const Limits &l) {
      for (const Check &c : evaluate(v, kNow, l))
        if (c.id == QLatin1String("gps"))
          return c.status;
      return Status::Unknown;
    };
    QCOMPARE(st(Limits{}), Status::Warn); // 6 m is over 5 m
    Limits l;
    l.gpsMaxHAccM = 8.0;
    QCOMPARE(st(l), Status::Pass);
    l.gpsMinSats = 8;
    QCOMPARE(st(l), Status::Warn);
  }

  // A check the vehicle has switched off is a quiet info row that cannot hold an
  // arm back. Only the switchable ones: a bit for a fixed check is not believed.
  void switchedOffChecksAreInfoAndNeverRequired() {
    VehicleState v = healthy();
    v.attitude.roll = 20.0f; // level would fail
    QCOMPARE(verdict(evaluate(v, kNow)), Verdict::NotReady);
    const QVector<Check> c =
        evaluate(v, kNow, Limits{}, NAVLINK_PREFLIGHT_CHECK_LEVEL);
    for (const Check &k : c)
      if (k.id == QLatin1String("level")) {
        QCOMPARE(k.status, Status::Info);
        QVERIFY(!k.required);
        QVERIFY(k.detail.contains(QLatin1String("switched off")));
      }
    QCOMPARE(verdict(c), Verdict::Ready);
  }

  void fixedChecksCannotBeSwitchedOffByTheReport() {
    VehicleState v = healthy();
    v.lastImuMs = 0; // imu unknown
    const uint16_t fixedBits =
        NAVLINK_PREFLIGHT_CHECK_LINK | NAVLINK_PREFLIGHT_CHECK_STATE |
        NAVLINK_PREFLIGHT_CHECK_IMU | NAVLINK_PREFLIGHT_CHECK_BATTERY |
        NAVLINK_PREFLIGHT_CHECK_FCARM;
    QCOMPARE(uint16_t(fixedBits), uint16_t(NAVLINK_PREFLIGHT_MASK_FIXED));
    const QVector<Check> c = evaluate(v, kNow, Limits{}, fixedBits);
    for (const Check &k : c)
      if (k.id == QLatin1String("imu"))
        QCOMPARE(k.status, Status::Unknown); // still judged
    QCOMPARE(verdict(c), Verdict::NotReady);
    QCOMPARE(disabledCount(fixedBits), 0);
  }

  void disabledCountCountsSwitchableBitsOnly() {
    QCOMPARE(disabledCount(0), 0);
    QCOMPARE(disabledCount(NAVLINK_PREFLIGHT_CHECK_GPS), 1);
    QCOMPARE(disabledCount(kSwitchable), 5);
    QCOMPARE(disabledCount(0xFFFF), 5); // unknown and fixed bits do not count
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

  // FAILSAFE_STATUS is sent at 1 Hz: a gap of 0.9 to 1.4 s between frames is
  // normal (jitter, the sim's pacing, a late frame) and must not turn the
  // FC-derived lines to "unknown".
  void failsafeStatusRidesOutAOneHertzFeed() {
    for (qint64 gap : {0, 100, 900, 1000, 1100, 1400, 2400, 3499}) {
      VehicleState v = healthy();
      v.lastFailsafeMs = kNow - gap;
      QVERIFY2(failsafeFresh(v, kNow), qPrintable(QString::number(gap)));
      QVERIFY(statusOf(v, "fcarm") != Status::Unknown);
      QCOMPARE(verdict(evaluate(v, kNow)), Verdict::Ready);
      QVERIFY(standingLine(failsafeFresh(v, kNow), true, 0).isEmpty());
      v.failsafe.chkOff = NAVLINK_PREFLIGHT_CHECK_GPS;
      QCOMPARE(standingLine(failsafeFresh(v, kNow), true, v.failsafe.chkOff),
               QStringLiteral("1 preflight check disabled"));
    }
  }

  // A feed that stops does go unknown, at 3.5 s, not before and not after.
  void failsafeStatusGoesUnknownWhenTheFeedStops() {
    VehicleState v = healthy();
    v.lastFailsafeMs = kNow - kFailsafeFreshMs + 1;
    QVERIFY(failsafeFresh(v, kNow));
    v.lastFailsafeMs = kNow - kFailsafeFreshMs;
    QVERIFY(!failsafeFresh(v, kNow));
    QCOMPARE(statusOf(v, "fcarm"), Status::Unknown);
    QCOMPARE(standingLine(failsafeFresh(v, kNow), true, 0),
             QStringLiteral("disabled checks: unknown"));
    v.lastFailsafeMs = 0; // never one
    QVERIFY(!failsafeFresh(v, kNow));
    v.lastFailsafeMs = kNow + 5; // a stamp from the future is not fresh
    QVERIFY(!failsafeFresh(v, kNow));
  }

  // The longer window must not keep a dead link reading as "checks fine":
  // once ATT and IMU stop (1 s), the FC's last status is no longer believed,
  // even though it is far inside 3.5 s.
  void deadLinkIsNotFreshInsideTheLongWindow() {
    VehicleState v = healthy();
    v.lastFailsafeMs = kNow - 200;
    v.lastAttMs = v.lastImuMs = kNow - kFreshMs; // link stopped 1 s ago
    QVERIFY(!failsafeFresh(v, kNow));
    QCOMPARE(statusOf(v, "fcarm"), Status::Unknown);
    QCOMPARE(verdict(evaluate(v, kNow)), Verdict::NotReady);
    // Either fast feed alone keeps the link live.
    v.lastImuMs = kNow - 100;
    QVERIFY(failsafeFresh(v, kNow));
    v.lastImuMs = kNow - kFreshMs;
    v.lastAttMs = kNow - 100;
    QVERIFY(failsafeFresh(v, kNow));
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

  void limitsComeFromReportedValuesAndKeepDefaultsForTheRest() {
    const QHash<QString, double> got = {
        {pid::kLevelWarn, 3.0}, {pid::kStillDps, 1.2}, {pid::kGpsSats, 9}};
    const ValueFn get = [&](const QString &id) -> std::optional<double> {
      return got.contains(id) ? std::optional<double>(got.value(id))
                              : std::nullopt;
    };
    const Limits l = limitsFrom(get);
    QCOMPARE(l.levelWarnDeg, 3.0);
    QCOMPARE(l.stillDps, 1.2);
    QCOMPARE(l.gpsMinSats, 9);
    QCOMPARE(l.levelFailDeg, kLevelFailDeg); // not reported: the default
    QCOMPARE(l.accFailMs2, kAccelFailMs2);
    QCOMPARE(
        limitsFrom([](const QString &) { return std::nullopt; }).accWarnMs2,
        kAccelWarnMs2);
  }

  void enabledMaskIsLimitedToTheSwitchableChecks() {
    const auto of = [](double v) {
      return enabledFrom([v](const QString &id) -> std::optional<double> {
        return id == pid::kChkEn ? std::optional<double>(v) : std::nullopt;
      });
    };
    QCOMPARE(of(1023), kSwitchable);
    QCOMPARE(of(1023 & ~NAVLINK_PREFLIGHT_CHECK_GPS),
             uint16_t(kSwitchable & ~NAVLINK_PREFLIGHT_CHECK_GPS));
    QCOMPARE(of(NAVLINK_PREFLIGHT_MASK_FIXED),
             uint16_t(0)); // all switchable off
    QCOMPARE(enabledFrom([](const QString &) { return std::nullopt; }),
             kSwitchable); // not reported: every check on
  }

  void theMaskWrittenAlwaysCarriesTheFixedBits() {
    QCOMPARE(maskFor(0), uint32_t(NAVLINK_PREFLIGHT_MASK_FIXED));
    QCOMPARE(maskFor(kSwitchable), uint32_t(0x3FF));
    QCOMPARE(maskFor(0xFFFF), uint32_t(0x3FF)); // nothing outside the 10 bits
    QCOMPARE(
        maskFor(NAVLINK_PREFLIGHT_CHECK_BARO),
        uint32_t(NAVLINK_PREFLIGHT_MASK_FIXED | NAVLINK_PREFLIGHT_CHECK_BARO));
    for (uint32_t on = 0; on <= 0x3FF; ++on)
      QCOMPARE(maskFor(uint16_t(on)) & NAVLINK_PREFLIGHT_MASK_FIXED,
               uint32_t(NAVLINK_PREFLIGHT_MASK_FIXED));
  }

  void warnAboveFailIsRefusedBeforeSending() {
    Limits l;
    QVERIFY(validate(l).isEmpty());
    l.levelWarnDeg = l.levelFailDeg; // equal is fine
    QVERIFY(validate(l).isEmpty());
    l.levelWarnDeg = l.levelFailDeg + 0.1;
    QVERIFY(validate(l).contains(QLatin1String("level")));
    l = Limits{};
    l.accWarnMs2 = l.accFailMs2 + 0.1;
    QVERIFY(validate(l).contains(QLatin1String("accelerometer")));
  }

  void everyValueTheVehicleHoldsIsWrittenInOneList() {
    Limits l;
    l.gpsMinSats = 8;
    const auto v = toValues(l, NAVLINK_PREFLIGHT_CHECK_GPS);
    QStringList ids;
    for (const auto &p : v)
      ids << p.first;
    QCOMPARE(ids, (QStringList{"PRE_CHK_EN", "PRE_LEVEL_WARN", "PRE_LEVEL_FAIL",
                               "PRE_ACC_WARN", "PRE_ACC_FAIL", "PRE_STILL_DPS",
                               "PRE_GPS_SATS", "PRE_GPS_HACC_M"}));
    QCOMPARE(v[0].second, double(NAVLINK_PREFLIGHT_MASK_FIXED |
                                 NAVLINK_PREFLIGHT_CHECK_GPS));
    QCOMPARE(v[6].second, 8.0);
  }

  // A feed that is not current must read as unknown, never as "none disabled".
  void aStaleFailsafeFeedSaysUnknownNotNone() {
    QVERIFY(standingLine(true, true, 0).isEmpty()); // current, none off
    QCOMPARE(standingLine(true, true, NAVLINK_PREFLIGHT_CHECK_GPS),
             QStringLiteral("1 preflight check disabled"));
    // stale (or never received) while telemetry flows: not known
    QCOMPARE(standingLine(false, true, 0),
             QStringLiteral("disabled checks: unknown"));
    // whatever a stale report held does not matter: still unknown, not a count
    QCOMPARE(standingLine(false, true, NAVLINK_PREFLIGHT_CHECK_GPS),
             QStringLiteral("disabled checks: unknown"));
    // no telemetry at all: no vehicle to say anything about
    QVERIFY(standingLine(false, false, 0).isEmpty());
  }

  void bannerSaysHowManyChecksAreOff() {
    QVERIFY(disabledBanner(0).isEmpty());
    QCOMPARE(disabledBanner(NAVLINK_PREFLIGHT_CHECK_RC),
             QStringLiteral("1 preflight check disabled"));
    QCOMPARE(disabledBanner(NAVLINK_PREFLIGHT_CHECK_RC |
                            NAVLINK_PREFLIGHT_CHECK_GPS),
             QStringLiteral("2 preflight checks disabled"));
    QVERIFY(disabledBanner(NAVLINK_PREFLIGHT_MASK_FIXED).isEmpty());
  }

  void verdictTextsAreDistinct() {
    QVERIFY(verdictText(Verdict::Ready) != verdictText(Verdict::Caution));
    QVERIFY(verdictText(Verdict::Caution) != verdictText(Verdict::NotReady));
  }
};

QTEST_APPLESS_MAIN(TstPreflight)
#include "tst_preflight.moc"
