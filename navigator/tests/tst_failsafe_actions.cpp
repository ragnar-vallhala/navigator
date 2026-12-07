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
// Configurable failsafe actions: the table matches the navlink catalog, the
// firmware's allowed mask decides what is offered, "less safe than the default"
// follows the firmware's order of caution, and anything this build does not
// know is named, never read as fine.

#include "FailsafeActions.h"
#include "FailsafeSettings.h"

#include <QtTest>

#include <QHash>

#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

using namespace failsafe;

namespace {
// The navlink catalog (navlink/params.json), read from the tree this test is
// built against.
QJsonObject catalogParam(const QString &id) {
  QFile f(QFileInfo(QStringLiteral(__FILE__)).absolutePath() +
          QStringLiteral("/../../navlink/params.json"));
  if (!f.open(QIODevice::ReadOnly))
    return {};
  const QJsonArray ps =
      QJsonDocument::fromJson(f.readAll()).object().value("params").toArray();
  for (const QJsonValue &v : ps)
    if (v.toObject().value("id").toString() == id)
      return v.toObject();
  return {};
}
} // namespace

class TstFailsafeActions : public QObject {
  Q_OBJECT
private slots:
  void everyEventParamExistsInTheCatalogWithTheSameDefault();
  void theAllowMasksAreReadOnlyAndCoverTheFiveActions();
  void everyKnownActionHasDistinctText();
  void unknownActionIsNamedNotBlank();
  void theOrderOfCautionIsLandFirstWarnLast();
  void lessSafeIsAgainstTheEventsOwnDefault();
  void anUnknownActionIsAlwaysCalledOut();
  void allowedFollowsTheMaskBitsOnly();
  void bitsPastTheKnownActionsAreIgnored();
  void anEmptyMaskOffersNothing();
  void bannerNamesOnlyLessSafeSettingsOfLiveEvents();
  void bannerSkipsSettingsNotReadYet();
  void nothingToCallOutAtTheDefaults();
  void landingSuffixOnlyWhileLandingAndWhenReported();
  void fixedEventsAreLockedWithAReason();
  void settingsAreReadFromTheValuesAndNothingIsAssumed();
  void standingLineCountsTheLessSafeSettings();
};

void TstFailsafeActions::everyEventParamExistsInTheCatalogWithTheSameDefault() {
  QCOMPARE(fsEvents().size(), 5);
  for (const FsEventInfo &e : fsEvents()) {
    const QJsonObject act = catalogParam(QString::fromLatin1(e.actParam));
    QVERIFY2(!act.isEmpty(), e.actParam);
    QCOMPARE(act.value("default").toInt(-1), int(e.defaultAction));
    QVERIFY2(act.value("flags").toArray().contains(
                 QStringLiteral("LOCKED_WHEN_ARMED")),
             e.actParam);
    QVERIFY2(!catalogParam(QString::fromLatin1(e.allowParam)).isEmpty(),
             e.allowParam);
  }
}

void TstFailsafeActions::theAllowMasksAreReadOnlyAndCoverTheFiveActions() {
  for (const FsEventInfo &e : fsEvents()) {
    const QJsonObject allow = catalogParam(QString::fromLatin1(e.allowParam));
    QVERIFY2(
        allow.value("flags").toArray().contains(QStringLiteral("READ_ONLY")),
        e.allowParam);
    QCOMPARE(allow.value("max").toInt(), 31);
    // The firmware's own default mask always allows the event's default action.
    QVERIFY2(
        fsIsAllowed(uint32_t(allow.value("default").toInt()), e.defaultAction),
        e.allowParam);
  }
}

void TstFailsafeActions::everyKnownActionHasDistinctText() {
  QStringList seen;
  for (uint8_t a = 0; a <= NAVLINK_FAILSAFE_ACTION_RTL_LAND; ++a) {
    const QString t = fsActionText(a);
    QVERIFY(!t.isEmpty());
    QVERIFY2(!t.startsWith(QStringLiteral("unknown")), qPrintable(t));
    QVERIFY2(!seen.contains(t), qPrintable(t));
    seen << t;
  }
}

void TstFailsafeActions::unknownActionIsNamedNotBlank() {
  QCOMPARE(fsActionText(5), QStringLiteral("unknown action 5"));
  QCOMPARE(fsActionText(200), QStringLiteral("unknown action 200"));
}

void TstFailsafeActions::theOrderOfCautionIsLandFirstWarnLast() {
  const uint8_t order[] = {
      NAVLINK_FAILSAFE_ACTION_LAND, NAVLINK_FAILSAFE_ACTION_RTL_LAND,
      NAVLINK_FAILSAFE_ACTION_RTL, NAVLINK_FAILSAFE_ACTION_HOLD,
      NAVLINK_FAILSAFE_ACTION_WARN};
  for (int i = 0; i + 1 < 5; ++i)
    QVERIFY2(fsCaution(order[i]) > fsCaution(order[i + 1]),
             qPrintable(QString::number(i)));
}

void TstFailsafeActions::lessSafeIsAgainstTheEventsOwnDefault() {
  const FsEventInfo &rc = fsEvents()[0];   // default RTL_LAND
  const FsEventInfo &batt = fsEvents()[2]; // default LAND
  const FsEventInfo &gps = fsEvents()[3];  // default WARN
  QVERIFY(!fsLessSafe(rc, NAVLINK_FAILSAFE_ACTION_RTL_LAND));
  QVERIFY(!fsLessSafe(rc, NAVLINK_FAILSAFE_ACTION_LAND)); // safer than default
  QVERIFY(fsLessSafe(rc, NAVLINK_FAILSAFE_ACTION_HOLD));
  QVERIFY(fsLessSafe(batt, NAVLINK_FAILSAFE_ACTION_RTL_LAND));
  QVERIFY(fsLessSafe(batt, NAVLINK_FAILSAFE_ACTION_WARN));
  // WARN is the default of GPS lost: nothing is less safe than it but an
  // unknown value, and LAND is more cautious.
  QVERIFY(!fsLessSafe(gps, NAVLINK_FAILSAFE_ACTION_WARN));
  QVERIFY(!fsLessSafe(gps, NAVLINK_FAILSAFE_ACTION_LAND));
}

void TstFailsafeActions::anUnknownActionIsAlwaysCalledOut() {
  for (const FsEventInfo &e : fsEvents())
    QVERIFY2(fsLessSafe(e, 9), e.label);
}

void TstFailsafeActions::allowedFollowsTheMaskBitsOnly() {
  // FS_ALLOW_RC's catalog default is 22: HOLD, LAND, RTL_LAND.
  const QList<uint8_t> a = fsAllowed(22);
  QCOMPARE(a, (QList<uint8_t>{NAVLINK_FAILSAFE_ACTION_HOLD,
                              NAVLINK_FAILSAFE_ACTION_LAND,
                              NAVLINK_FAILSAFE_ACTION_RTL_LAND}));
  QVERIFY(fsIsAllowed(22, NAVLINK_FAILSAFE_ACTION_LAND));
  QVERIFY(!fsIsAllowed(22, NAVLINK_FAILSAFE_ACTION_WARN));
  QVERIFY(!fsIsAllowed(22, NAVLINK_FAILSAFE_ACTION_RTL));
  QCOMPARE(fsAllowed(31).size(), 5);
}

void TstFailsafeActions::bitsPastTheKnownActionsAreIgnored() {
  // A newer firmware may define a sixth action: it cannot be offered by name.
  QCOMPARE(fsAllowed(0xFFu).size(), 5);
  QVERIFY(!fsIsAllowed(0xFFu, 5));
  QVERIFY(!fsIsAllowed(0xFFu, 200));
}

void TstFailsafeActions::anEmptyMaskOffersNothing() {
  QVERIFY(fsAllowed(0).isEmpty());
  QVERIFY(!fsIsAllowed(0, NAVLINK_FAILSAFE_ACTION_LAND));
}

void TstFailsafeActions::bannerNamesOnlyLessSafeSettingsOfLiveEvents() {
  // RC lost -> HOLD (less safe than RTL_LAND); GCS lost -> WARN (its default);
  // battery -> RTL_LAND (less safe than LAND); GPS -> LAND (safer than WARN);
  // fence -> WARN (its default).
  const QList<uint8_t> chosen = {
      NAVLINK_FAILSAFE_ACTION_HOLD, NAVLINK_FAILSAFE_ACTION_WARN,
      NAVLINK_FAILSAFE_ACTION_RTL_LAND, NAVLINK_FAILSAFE_ACTION_LAND,
      NAVLINK_FAILSAFE_ACTION_WARN};
  const QStringList b =
      fsLessSafeSettings(chosen, {true, true, true, true, true});
  QCOMPARE(b.size(), 2);
  QCOMPARE(b[0], QStringLiteral("RC link lost: Hold, then land instead of "
                                "Return and land"));
  QCOMPARE(b[1], QStringLiteral("Battery low: Return and land instead of "
                                "Land here"));
  // An inert event (no source yet) is never called out, whatever its stored
  // value says: the fence has no source, so an unknown value there is skipped.
  const QList<uint8_t> c = {
      NAVLINK_FAILSAFE_ACTION_RTL_LAND, NAVLINK_FAILSAFE_ACTION_WARN,
      NAVLINK_FAILSAFE_ACTION_LAND, NAVLINK_FAILSAFE_ACTION_WARN, 9};
  QCOMPARE(fsLessSafeSettings(c, {true, true, true, true, true}).size(), 0);
}

void TstFailsafeActions::bannerSkipsSettingsNotReadYet() {
  const QList<uint8_t> chosen = {NAVLINK_FAILSAFE_ACTION_WARN, 0, 0, 0, 0};
  QVERIFY(fsLessSafeSettings(chosen, {false, false, false, false, false})
              .isEmpty());
  // Shorter lists never read past their end.
  QVERIFY(fsLessSafeSettings({}, {}).isEmpty());
  QVERIFY(fsLessSafeSettings(chosen, {}).isEmpty());
}

void TstFailsafeActions::nothingToCallOutAtTheDefaults() {
  QList<uint8_t> d;
  QList<bool> k;
  for (const FsEventInfo &e : fsEvents()) {
    d << e.defaultAction;
    k << true;
  }
  QVERIFY(fsLessSafeSettings(d, k).isEmpty());
}

void TstFailsafeActions::landingSuffixOnlyWhileLandingAndWhenReported() {
  QCOMPARE(fsLandingSuffix(true, NAVLINK_FAILSAFE_ACTION_RTL_LAND),
           QStringLiteral(" as Return and land"));
  QCOMPARE(fsLandingSuffix(true, NAVLINK_FAILSAFE_ACTION_LAND),
           QStringLiteral(" as Land here"));
  // Not landing: no suffix, whatever the field says.
  QVERIFY(fsLandingSuffix(false, NAVLINK_FAILSAFE_ACTION_RTL_LAND).isEmpty());
  // 0 while landing is what an older flight controller reads: say nothing.
  QVERIFY(fsLandingSuffix(true, NAVLINK_FAILSAFE_ACTION_WARN).isEmpty());
  // An action this build does not know is still named.
  QCOMPARE(fsLandingSuffix(true, 9), QStringLiteral(" as unknown action 9"));
}

void TstFailsafeActions::fixedEventsAreLockedWithAReason() {
  QCOMPARE(fsFixedEvents().size(), 3);
  for (const FsFixedInfo &f : fsFixedEvents()) {
    QCOMPARE(int(f.action), int(NAVLINK_FAILSAFE_ACTION_LAND));
    QVERIFY2(QString::fromLatin1(f.reason).size() > 10, f.label);
  }
}

QTEST_MAIN(TstFailsafeActions)
void TstFailsafeActions::settingsAreReadFromTheValuesAndNothingIsAssumed() {
  using namespace failsafe;
  QHash<QString, double> v = {
      {"FS_ACT_RC", 1}, {"FS_ALLOW_RC", 22}, {"FS_HOLD_S", 30}};
  const auto of = [&](const QString &id) -> std::optional<double> {
    return v.contains(id) ? std::optional<double>(v.value(id)) : std::nullopt;
  };
  FsSettings s = fsReadSettings(of);
  QVERIFY(s.supported);
  QVERIFY(s.rows[0].known && s.rows[0].haveAllow);
  QCOMPARE(int(s.rows[0].action), int(NAVLINK_FAILSAFE_ACTION_HOLD));
  QVERIFY(s.rows[0].lessSafe);
  QVERIFY(!s.rows[0].notAllowed);
  QCOMPARE(s.rows[0].choices.size(), 3);
  QVERIFY(s.haveHold && s.holdS == 30);
  // Events not read are unknown: never the default, never less safe.
  QVERIFY(!s.rows[2].known);
  QVERIFY(!s.rows[2].lessSafe);
  QCOMPARE(fsBannerLines(s).size(), 1);
  // Nothing read at all: not supported.
  v.clear();
  QVERIFY(!fsReadSettings(of).supported);
  // A value that cannot be an action byte is treated as not read.
  for (double bad : {-1.0, 300.0, 1.5}) {
    v = {{"FS_ACT_RC", bad}, {"FS_ALLOW_RC", bad}};
    s = fsReadSettings(of);
    QVERIFY2(!s.rows[0].known && !s.rows[0].haveAllow && !s.supported,
             qPrintable(QString::number(bad)));
  }
  // An action the firmware does not allow is flagged.
  v = {{"FS_ACT_RC", 0}, {"FS_ALLOW_RC", 22}};
  QVERIFY(fsReadSettings(of).rows[0].notAllowed);
}

void TstFailsafeActions::standingLineCountsTheLessSafeSettings() {
  using namespace failsafe;
  QVERIFY(fsStandingLine({}).isEmpty());
  QCOMPARE(fsStandingLine({"a"}),
           QStringLiteral("1 failsafe setting less safe than the default"));
  QCOMPARE(fsStandingLine({"a", "b"}),
           QStringLiteral("2 failsafe settings less safe than the default"));
}

#include "tst_failsafe_actions.moc"
