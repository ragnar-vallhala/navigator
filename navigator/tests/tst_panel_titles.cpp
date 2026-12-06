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
// A panel says its name once, on its dock tab: the panel itself does not
// repeat it in a group-box title or a header. And the attitude panel's two
// status pills are on screen only while they have something to say.

#include "ui/widgets/AttitudePanel.h"
#include "ui/widgets/ImuPanel.h"
#include "ui/widgets/LogPanel.h"
#include "ui/widgets/StatePill.h"

#include <QLabel>
#include <QtTest>

namespace {
// The IMU panel's header label, the one that held "IMU Telemetry".
QLabel *labelWithText(QWidget &w, const QString &text) {
  for (QLabel *l : w.findChildren<QLabel *>())
    if (l->text() == text)
      return l;
  return nullptr;
}
} // namespace

class TstPanelTitles : public QObject {
  Q_OBJECT
private slots:
  void theAttitudePanelHasNoTitleOfItsOwn() {
    AttitudePanel p(nullptr, true);
    QVERIFY(p.title().isEmpty());
  }
  void theLogHasNoTitleOfItsOwn() {
    LogPanel p;
    QVERIFY(p.title().isEmpty());
  }
  void theImuHeaderShowsNothingUntilThePartIsKnown() {
    ImuPanel p;
    p.show();
    QVERIFY(!labelWithText(p, QStringLiteral("IMU Telemetry")));
    QLabel *h = p.findChild<QLabel *>(QStringLiteral("imuHeader"));
    QVERIFY(h);
    QVERIFY(!h->isVisible());
    p.setSensor(QStringLiteral("BMX160"));
    QCOMPARE(h->text(), QStringLiteral("BMX160"));
    QVERIFY(h->isVisible());
    p.setSensor(QString());
    QVERIFY(!h->isVisible());
  }

  // --- the attitude panel's two pills ----------------------------------------
  void aPillWithNoTextOrTheDashIsHidden() {
    QWidget parent;
    parent.show();
    StatePill pill(QStringLiteral("—"), &parent);
    pill.setText(QStringLiteral("ARMED"));
    QVERIFY(pill.isVisible());
    pill.setText(QStringLiteral("—"));
    QVERIFY(!pill.isVisible());
    pill.setText(QStringLiteral("STANDBY"));
    QVERIFY(pill.isVisible());
    pill.setText(QString());
    QVERIFY(!pill.isVisible());
  }
  void theAttitudePanelStartsWithBothPillsHiddenAndLiveTextBringsThemBack() {
    AttitudePanel p(nullptr, true);
    p.resize(500, 400);
    p.show();
    QVERIFY(!p.statusLabel()->isVisible());
    QVERIFY(!p.flightModeLabel()->isVisible());
    p.statusLabel()->setText(QStringLiteral("STANDBY"));
    p.flightModeLabel()->setText(QStringLiteral("STABILISE  ·  RC"));
    QVERIFY(p.statusLabel()->isVisible());
    QVERIFY(p.flightModeLabel()->isVisible());
    QCOMPARE(p.statusLabel()->text(), QStringLiteral("STANDBY"));
    // the link drops: the dash again, and the strip goes
    p.statusLabel()->setText(QStringLiteral("—"));
    QVERIFY(!p.statusLabel()->isVisible());
  }
};

QTEST_MAIN(TstPanelTitles)
#include "tst_panel_titles.moc"
