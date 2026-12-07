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
#include <QtTest>

#include "FailsafePanel.h"
#include "FakeParamFc.h"
#include "ParamService.h"

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QLabel>

#include <functional>

extern "C" {
#include "navlink_msgs.h"
}

using failsafe::fsActionText;

namespace {

// A parameter source with no vehicle: the values are set by the test, writes
// are recorded and finished by the test, so every outcome can be driven.
class FakeSource : public FailsafeParamSource {
public:
  Availability av = Availability::Ready;
  bool isArmed = false;
  QString refuse; // non-empty: set() is refused here with this reason
  QHash<QString, double> v;
  QVector<QPair<QString, double>> sent;

  FakeSource() {
    // The catalog defaults, with the allowed masks of a build with RTL.
    v = {{"FS_ACT_RC", 4},    {"FS_ACT_GCS", 0},     {"FS_ACT_BATT", 2},
         {"FS_ACT_GPS", 0},   {"FS_ACT_FENCE", 0},   {"FS_HOLD_S", 20},
         {"FS_ALLOW_RC", 22}, {"FS_ALLOW_GCS", 31},  {"FS_ALLOW_BATT", 21},
         {"FS_ALLOW_GPS", 5}, {"FS_ALLOW_FENCE", 31}};
  }
  Availability availability() const override { return av; }
  std::optional<double> value(const QString &id) const override {
    if (av != Availability::Ready || !v.contains(id))
      return std::nullopt;
    return v.value(id);
  }
  bool armed() const override { return isArmed; }
  bool set(const QString &id, double value, QString *why) override {
    if (!refuse.isEmpty()) {
      if (why)
        *why = refuse;
      return false;
    }
    sent.append({id, value});
    return true;
  }
  // The vehicle answers the last write: applied (the value changes) or not.
  void finish(bool applied, const QString &text = QString()) {
    const auto w = sent.last();
    if (applied)
      v[w.first] = w.second;
    emit changed();
    emit writeFinished(w.first, applied, text);
  }
  void touch() { emit changed(); }
};

QStringList itemsOf(const QComboBox *c) {
  QStringList l;
  for (int i = 0; i < c->count(); ++i)
    l << c->itemText(i);
  return l;
}

} // namespace

class TstFailsafePanel : public QObject {
  Q_OBJECT
private:
  static QComboBox *combo(FailsafePanel &p, int i) { return p.m_combo[i]; }
  static void pick(FailsafePanel &p, int event, uint8_t action) {
    QComboBox *c = p.m_combo[event];
    const int at = c->findData(int(action));
    QVERIFY(at >= 0);
    c->setCurrentIndex(at);
    emit c->activated(at);
  }

private slots:
  void saysWhyThereIsNothingToSet();
  void showsTheVehiclesChoicesAndOnlyTheAllowedActions();
  void eventsWithNoSourceAreGreyedWithTheReason();
  void everythingIsLockedWhileArmed();
  void aLessSafeSettingShowsTheBannerAndANote();
  void aValueTheFirmwareDoesNotAllowIsShownAsItIs();
  void choosingSendsTheParameterAndKeepsThePickUntilTheAnswer();
  void aRefusedWriteSnapsBackWithTheReason();
  void aFailedWriteSnapsBackWithTheReason();
  void holdTimeIsSentOnlyWhenItChanged();
  void holdTimeOutsideTheRangeIsNotEditable();
  void fixedEventsAreShownLockedWithTheirReason();
  void theParameterServiceSourceReadsAndWrites();
  void aRowWithOneChoiceIsALabel();
  void aPickDoesNotOutliveADisconnect();
  void aLateFailureIsStillSaid();
};

void TstFailsafePanel::saysWhyThereIsNothingToSet() {
  FakeSource s;
  FailsafePanel p(&s);
  p.show();
  s.av = FailsafeParamSource::Availability::NoVehicle;
  s.touch();
  QVERIFY(p.m_status->isVisible());
  QVERIFY(p.m_status->text().contains("Connect a vehicle"));
  QVERIFY(!p.m_table->isVisible());
  s.av = FailsafeParamSource::Availability::Reading;
  s.touch();
  QVERIFY(p.m_status->text().contains("Reading"));
  // An older flight controller: the table is read but has no FS_* settings.
  s.av = FailsafeParamSource::Availability::Ready;
  s.v.clear();
  s.touch();
  QCOMPARE(
      p.m_status->text(),
      QStringLiteral("This flight controller has no configurable failsafes."));
  QVERIFY(!p.m_table->isVisible());
  QVERIFY(!p.m_banner->isVisible());
  // A table that is not this build's.
  s.av = FailsafeParamSource::Availability::Unsupported;
  s.touch();
  QVERIFY(p.m_status->text().contains("no configurable failsafes"));
  QVERIFY(p.bannerLines().isEmpty());
}

void TstFailsafePanel::showsTheVehiclesChoicesAndOnlyTheAllowedActions() {
  FakeSource s;
  FailsafePanel p(&s);
  p.show();
  QVERIFY(!p.m_status->isVisible());
  QVERIFY(p.m_table->isVisible());
  // RC: allowed HOLD, LAND, RTL_LAND (mask 22); the vehicle runs RTL_LAND.
  QCOMPARE(itemsOf(combo(p, 0)),
           (QStringList{"Hold, then land", "Land here", "Return and land"}));
  QCOMPARE(combo(p, 0)->currentText(), QStringLiteral("Return and land"));
  // Battery: WARN, LAND, RTL_LAND (21); the vehicle runs LAND.
  QCOMPARE(itemsOf(combo(p, 2)),
           (QStringList{"Warn only", "Land here", "Return and land"}));
  QCOMPARE(combo(p, 2)->currentText(), QStringLiteral("Land here"));
  // GPS: WARN, LAND (5).
  QCOMPARE(itemsOf(combo(p, 3)), (QStringList{"Warn only", "Land here"}));
  // A firmware that allows fewer actions (no return built in): fewer choices.
  s.v["FS_ALLOW_RC"] = 6; // HOLD, LAND
  s.v["FS_ACT_RC"] = 1;
  s.touch();
  QCOMPARE(itemsOf(combo(p, 0)), (QStringList{"Hold, then land", "Land here"}));
  QVERIFY(p.bannerLines().size() ==
          1); // RC: Land here is more cautious, HOLD less
}

void TstFailsafePanel::eventsWithNoSourceAreGreyedWithTheReason() {
  FakeSource s;
  FailsafePanel p(&s);
  p.show();
  QVERIFY(!combo(p, 1)->isEnabled()); // ground station link
  QVERIFY(
      p.m_note[1]->text().contains("does not supervise the ground station"));
  QVERIFY(!combo(p, 4)->isEnabled()); // geofence
  QVERIFY(p.m_note[4]->text().contains("no geofence source"));
  QVERIFY(combo(p, 0)->isEnabled());
  QVERIFY(combo(p, 2)->isEnabled());
  QVERIFY(combo(p, 3)->isEnabled());
}

void TstFailsafePanel::everythingIsLockedWhileArmed() {
  FakeSource s;
  FailsafePanel p(&s);
  p.show();
  s.isArmed = true;
  s.touch();
  for (int i : {0, 2, 3}) {
    QVERIFY2(!combo(p, i)->isEnabled(), qPrintable(QString::number(i)));
    QVERIFY(p.m_note[i]->text().contains("locked while armed"));
  }
  QVERIFY(!p.m_hold->isEnabled());
  QVERIFY(p.m_holdNote->text().contains("locked while armed"));
  s.isArmed = false;
  s.touch();
  QVERIFY(combo(p, 0)->isEnabled());
  QVERIFY(p.m_hold->isEnabled());
}

void TstFailsafePanel::aLessSafeSettingShowsTheBannerAndANote() {
  FakeSource s;
  FailsafePanel p(&s);
  p.show();
  QVERIFY(!p.m_banner->isVisible()); // the defaults say nothing
  QVERIFY(p.bannerLines().isEmpty());
  s.v["FS_ACT_RC"] = NAVLINK_FAILSAFE_ACTION_HOLD;   // instead of RTL_LAND
  s.v["FS_ACT_BATT"] = NAVLINK_FAILSAFE_ACTION_WARN; // instead of LAND
  s.touch();
  QVERIFY(p.m_banner->isVisible());
  QCOMPARE(
      p.bannerLines(),
      (QStringList{"RC link lost: Hold, then land instead of Return and land",
                   "Battery low: Warn only instead of Land here"}));
  QVERIFY(p.m_banner->text().contains(
      "Battery low: Warn only instead of Land here"));
  QVERIFY(p.m_note[0]->text().contains(
      "less safe than the default (Return and land)"));
  QVERIFY(p.m_note[3]->text().isEmpty()); // GPS is at its default
  // Back to the defaults: the banner goes.
  s.v["FS_ACT_RC"] = 4;
  s.v["FS_ACT_BATT"] = 2;
  s.touch();
  QVERIFY(!p.m_banner->isVisible());
  // Still shown while armed: it is a standing statement, not a control.
  s.v["FS_ACT_RC"] = NAVLINK_FAILSAFE_ACTION_HOLD;
  s.isArmed = true;
  s.touch();
  QVERIFY(p.m_banner->isVisible());
}

void TstFailsafePanel::aValueTheFirmwareDoesNotAllowIsShownAsItIs() {
  FakeSource s;
  s.v["FS_ACT_RC"] =
      0; // WARN: not in RC's allowed set (stored by another build)
  FailsafePanel p(&s);
  p.show();
  QCOMPARE(combo(p, 0)->currentText(), QStringLiteral("Warn only"));
  QVERIFY(p.m_note[0]->text().contains(
      "not an action the flight controller allows"));
  QVERIFY(p.m_note[0]->text().contains("less safe than the default"));
  QCOMPARE(p.bannerLines().size(), 1);
  // A number this build has no name for is named, not hidden.
  s.v["FS_ACT_RC"] = 9;
  s.touch();
  QCOMPARE(combo(p, 0)->currentText(), QStringLiteral("unknown action 9"));
  QVERIFY(p.m_note[0]->text().contains(
      "not an action the flight controller allows"));
}

void TstFailsafePanel::
    choosingSendsTheParameterAndKeepsThePickUntilTheAnswer() {
  FakeSource s;
  FailsafePanel p(&s);
  p.show();
  pick(p, 0, NAVLINK_FAILSAFE_ACTION_LAND);
  QCOMPARE(s.sent.size(), 1);
  QCOMPARE(s.sent[0].first, QStringLiteral("FS_ACT_RC"));
  QCOMPARE(s.sent[0].second, double(NAVLINK_FAILSAFE_ACTION_LAND));
  // Something else changes while the write is in flight: the pick stays.
  s.touch();
  QCOMPARE(combo(p, 0)->currentText(), QStringLiteral("Land here"));
  s.finish(true);
  QCOMPARE(combo(p, 0)->currentText(), QStringLiteral("Land here"));
  QVERIFY(!p.m_result->isVisible());
  QCOMPARE(s.v["FS_ACT_RC"], double(NAVLINK_FAILSAFE_ACTION_LAND));
  // A second pick goes out too (the first is no longer pending).
  pick(p, 0, NAVLINK_FAILSAFE_ACTION_HOLD);
  QCOMPARE(s.sent.size(), 2);
  QCOMPARE(s.sent[1].second, double(NAVLINK_FAILSAFE_ACTION_HOLD));
}

void TstFailsafePanel::aRefusedWriteSnapsBackWithTheReason() {
  FakeSource s;
  FailsafePanel p(&s);
  p.show();
  s.refuse = QStringLiteral("locked while armed");
  pick(p, 0, NAVLINK_FAILSAFE_ACTION_HOLD);
  QVERIFY(s.sent.isEmpty()); // nothing went out
  QCOMPARE(combo(p, 0)->currentText(), QStringLiteral("Return and land"));
  QVERIFY(p.m_result->isVisible());
  QVERIFY(p.m_result->text().contains(
      "RC link lost not changed: locked while armed"));
  // The next successful change clears the message.
  s.refuse.clear();
  pick(p, 0, NAVLINK_FAILSAFE_ACTION_LAND);
  QVERIFY(!p.m_result->isVisible());
}

void TstFailsafePanel::aFailedWriteSnapsBackWithTheReason() {
  FakeSource s;
  FailsafePanel p(&s);
  p.show();
  pick(p, 2, NAVLINK_FAILSAFE_ACTION_WARN);
  QCOMPARE(combo(p, 2)->currentText(), QStringLiteral("Warn only")); // pending
  s.finish(false, QStringLiteral("the vehicle refused it"));
  QCOMPARE(combo(p, 2)->currentText(),
           QStringLiteral("Land here")); // the vehicle's value
  QVERIFY(p.m_result->text().contains(
      "Battery low not changed: the vehicle refused it"));
  QVERIFY(p.bannerLines().isEmpty());
}

void TstFailsafePanel::holdTimeIsSentOnlyWhenItChanged() {
  FakeSource s;
  FailsafePanel p(&s);
  p.show();
  QCOMPARE(p.m_hold->value(), 20.0);
  QCOMPARE(int(p.m_hold->minimum()), 5);
  QCOMPARE(int(p.m_hold->maximum()), 120);
  emit p.m_hold->editingFinished(); // focus left, nothing edited
  QVERIFY(s.sent.isEmpty());
  p.m_hold->setValue(45);
  emit p.m_hold->editingFinished();
  QCOMPARE(s.sent.size(), 1);
  QCOMPARE(s.sent[0].first, QStringLiteral("FS_HOLD_S"));
  QCOMPARE(s.sent[0].second, 45.0);
  s.finish(false, QStringLiteral("refused"));
  QCOMPARE(p.m_hold->value(), 20.0); // back to what the vehicle holds
  QVERIFY(p.m_result->text().contains("Hold time not changed: refused"));
}

void TstFailsafePanel::holdTimeOutsideTheRangeIsNotEditable() {
  FakeSource s;
  s.v["FS_HOLD_S"] = 400;
  FailsafePanel p(&s);
  p.show();
  QVERIFY(!p.m_hold->isEnabled());
  QVERIFY(p.m_holdNote->text().contains("outside"));
  s.v.remove("FS_HOLD_S");
  s.touch();
  QVERIFY(!p.m_hold->isEnabled());
  QVERIFY(p.m_holdNote->text().contains("not read"));
}

void TstFailsafePanel::fixedEventsAreShownLockedWithTheirReason() {
  FakeSource s;
  FailsafePanel p(&s);
  p.show();
  QStringList texts;
  for (const QLabel *l : p.findChildren<QLabel *>())
    texts << l->text();
  const QString all = texts.join('\n');
  for (const auto &f : failsafe::fsFixedEvents()) {
    QVERIFY2(all.contains(QString::fromLatin1(f.label)), f.label);
    QVERIFY2(all.contains(QString::fromLatin1(f.reason)), f.reason);
  }
  // Locked: they are labels, not controls (the only drop-downs are the five).
  QCOMPARE(p.findChildren<QComboBox *>().size(), 5);
}

// The real parameter service on top of a fake flight controller that holds the
// failsafe parameters of the catalog this build ships.
void TstFailsafePanel::theParameterServiceSourceReadsAndWrites() {
  params::ParamService svc;
  QVERIFY(svc.loadCatalog());
  if (!svc.catalog().byId("FS_ACT_RC"))
    QSKIP("the catalog this build ships has no failsafe parameters");
  params::FakeParamFc fc;
  fc.load(&svc.catalog());
  fc.synced = true;
  qint64 clk = 1000;
  svc.setClock([&] { return clk; });
  // Answers are queued and delivered between steps, as the worker thread does.
  QVector<std::function<void()>> inbox;
  svc.setSendFrame([&](const QByteArray &f) { fc.receive(f); });
  fc.toClientValue = [&](const params::ParamCodec::ValueMsg &m) {
    inbox.append([&svc, m] { svc.onParamValue(m); });
  };
  fc.toClientAck = [&](quint32 c, quint8 r, quint8 res) {
    inbox.append([&svc, c, r, res] { svc.onCommandAck(c, r, res); });
  };
  auto run = [&](qint64 ms) {
    for (qint64 t = 0; t < ms; t += 50) {
      clk += 50;
      svc.tick();
      while (!inbox.isEmpty()) {
        const auto d = inbox;
        inbox.clear();
        for (const auto &f : d)
          f();
      }
    }
  };

  ParamServiceFailsafeSource src(&svc);
  FailsafePanel p(&src);
  p.show();
  QCOMPARE(src.availability(), FailsafeParamSource::Availability::NoVehicle);
  QVERIFY(p.m_status->text().contains("Connect a vehicle"));

  svc.onHeartbeat(2, 8); // the vehicle offers parameters
  run(100);
  svc.onSynced(true);
  run(2000);
  QCOMPARE(src.availability(), FailsafeParamSource::Availability::Ready);
  QCOMPARE(src.value("FS_ACT_RC").value_or(-1), 4.0); // the catalog default
  QVERIFY(!src.value("NO_SUCH_PARAM"));
  QCOMPARE(combo(p, 0)->currentText(), QStringLiteral("Return and land"));
  QVERIFY(p.bannerLines().isEmpty());

  // A pick goes out as a parameter write and the panel shows the vehicle's echo.
  pick(p, 0, NAVLINK_FAILSAFE_ACTION_HOLD);
  run(500);
  QCOMPARE(fc.live("FS_ACT_RC"), double(NAVLINK_FAILSAFE_ACTION_HOLD));
  QCOMPARE(combo(p, 0)->currentText(), QStringLiteral("Hold, then land"));
  QCOMPARE(p.bannerLines().size(), 1);
  QVERIFY(!p.m_result->isVisible());

  // Armed (nav state ARMED): the source says so and the panel locks; the real
  // client also refuses a write to a parameter that is locked while armed.
  svc.onHeartbeat(NAVLINK_NAV_STATE_ARMED, 8);
  run(100);
  QVERIFY(src.armed());
  QVERIFY(!combo(p, 0)->isEnabled());
  QVERIFY(p.m_note[0]->text().contains("locked while armed"));
  QString why;
  QVERIFY(!src.set("FS_ACT_RC", NAVLINK_FAILSAFE_ACTION_LAND, &why));
  QVERIFY(!why.isEmpty());
  svc.onHeartbeat(NAVLINK_NAV_STATE_STANDBY, 8);
  run(100);
  QVERIFY(!src.armed());
  QVERIFY(combo(p, 0)->isEnabled());
}

void TstFailsafePanel::aRowWithOneChoiceIsALabel() {
  FakeSource s;
  s.v["FS_ALLOW_GPS"] = 4; // LAND only
  s.v["FS_ACT_GPS"] = NAVLINK_FAILSAFE_ACTION_LAND;
  FailsafePanel p(&s);
  p.show();
  QVERIFY(!combo(p, 3)->isVisible());
  QVERIFY(p.m_only[3]->isVisible());
  QCOMPARE(p.m_only[3]->text(), QStringLiteral("Land here"));
  QVERIFY(combo(p, 0)->isVisible()); // rows with a choice keep the drop-down
  QVERIFY(!p.m_only[0]->isVisible());
  // A single allowed action that is not the stored one keeps the drop-down, so
  // the mismatch stays visible.
  s.v["FS_ACT_GPS"] = NAVLINK_FAILSAFE_ACTION_WARN;
  s.touch();
  QVERIFY(combo(p, 3)->isVisible());
  QVERIFY(!p.m_only[3]->isVisible());
}

void TstFailsafePanel::aPickDoesNotOutliveADisconnect() {
  FakeSource s;
  FailsafePanel p(&s);
  p.show();
  pick(p, 0, NAVLINK_FAILSAFE_ACTION_HOLD); // pending, no answer yet
  s.av = FailsafeParamSource::Availability::NoVehicle;
  s.touch();
  s.av = FailsafeParamSource::Availability::Ready; // back, the table re-read
  s.touch();
  // The vehicle's value shows, not the old pick.
  QCOMPARE(combo(p, 0)->currentText(), QStringLiteral("Return and land"));
  QVERIFY(p.m_pending.isEmpty());
}

void TstFailsafePanel::aLateFailureIsStillSaid() {
  FakeSource s;
  FailsafePanel p(&s);
  p.show();
  pick(p, 2, NAVLINK_FAILSAFE_ACTION_WARN);
  s.av = FailsafeParamSource::Availability::Reading;
  s.touch();
  s.av = FailsafeParamSource::Availability::Ready;
  s.touch();
  emit s.writeFinished(QStringLiteral("FS_ACT_BATT"), false,
                       QStringLiteral("the link went away"));
  QVERIFY(p.m_result->text().contains(
      "Battery low not changed: the link went away"));
  // A failed write of an unrelated parameter is not this panel's to report.
  p.m_result->clear();
  emit s.writeFinished(QStringLiteral("RATE_ROLL_P"), false,
                       QStringLiteral("no"));
  QVERIFY(p.m_result->text().isEmpty());
}

QTEST_MAIN(TstFailsafePanel)
#include "tst_failsafe_panel.moc"
