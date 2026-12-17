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
// The barometer-loss countdown: reading the number out of the FC's status text,
// what the banner shows while it counts, when the messages stop, and landing.
#include "BaroLostAlert.h"
#include "BaroLostBanner.h"
#include "Theme.h"

#include <QVBoxLayout>
#include <QtTest>

using namespace alert;

class TstBaroLostAlert : public QObject {
  Q_OBJECT
private slots:
  void readsTheNumberFromTheFcText() {
    const QString t = "BAROMETER LOST: landing in %1 s unless the height-hold "
                      "switch is moved out of HOLD";
    QCOMPARE(parseSeconds(t.arg(10)).value_or(-1), 10);
    QCOMPARE(parseSeconds(t.arg(7)).value_or(-1), 7);
    QCOMPARE(parseSeconds(t.arg(0)).value_or(-1), 0);
  }
  void toleratesCaseSpacingAndAPrefix() {
    QCOMPARE(
        parseSeconds("[WARN] barometer  lost: LANDING IN 4 s").value_or(-1), 4);
  }
  void ignoresEveryOtherLine() {
    QVERIFY(!parseSeconds("").has_value());
    QVERIFY(!parseSeconds("BAROMETER OK").has_value());
    QVERIFY(!parseSeconds("battery low: landing in 5 s").has_value());
    QVERIFY(!parseSeconds("BAROMETER LOST: landing soon").has_value());
    QVERIFY(!parseSeconds("BAROMETER LOST: landing in many s").has_value());
  }

  void readsTheLandingLine() {
    QVERIFY(isLandingStarted("barometer lost in height hold: landing"));
    QVERIFY(isLandingStarted("[WARN] Barometer lost in height-hold: LANDING"));
    // The countdown line and unrelated lines are not it.
    QVERIFY(!isLandingStarted("BAROMETER LOST: landing in 5 s unless the "
                              "height-hold switch is moved out of HOLD"));
    QVERIFY(!isLandingStarted("barometer lost in height hold"));
    QVERIFY(!isLandingStarted("landing"));
    QVERIFY(!isLandingStarted(""));
    // And the landing line carries no countdown number.
    QVERIFY(
        !parseSeconds("barometer lost in height hold: landing").has_value());
  }
  void landingLineShowsLandingAtOnce() {
    BaroLostTracker t;
    t.update(6, 1000);
    t.landingStarted(2000); // certain: no waiting for the messages to stop
    QCOMPARE(int(t.view(2100).phase), int(BaroLostTracker::Phase::Landing));
    QCOMPARE(int(t.view(1000 + BaroLostTracker::kLandingMs + 1500).phase),
             int(BaroLostTracker::Phase::Idle));
  }
  void landingLineWithoutACountdownStillShows() {
    BaroLostTracker t;
    t.landingStarted(500);
    QCOMPARE(int(t.view(600).phase), int(BaroLostTracker::Phase::Landing));
  }

  void countingShowsTheLastNumber() {
    BaroLostTracker t;
    QCOMPARE(int(t.view(0).phase), int(BaroLostTracker::Phase::Idle));
    t.update(9, 1000);
    auto v = t.view(1500);
    QCOMPARE(int(v.phase), int(BaroLostTracker::Phase::Counting));
    QCOMPARE(v.secondsLeft, 9);
    t.update(8, 2000);
    QCOMPARE(t.view(2100).secondsLeft, 8);
  }
  void silenceWithTimeLeftMeansThePilotActed() {
    BaroLostTracker t;
    t.update(6, 1000);
    QCOMPARE(int(t.view(1000 + BaroLostTracker::kSilenceMs + 1).phase),
             int(BaroLostTracker::Phase::Idle));
    // And it stays gone.
    QCOMPARE(int(t.view(20000).phase), int(BaroLostTracker::Phase::Idle));
  }
  void silenceAfterTheLastSecondMeansLanding() {
    BaroLostTracker t;
    t.update(1, 1000);
    QCOMPARE(int(t.view(1000 + BaroLostTracker::kSilenceMs + 1).phase),
             int(BaroLostTracker::Phase::Landing));
    QCOMPARE(int(t.view(5000).phase), int(BaroLostTracker::Phase::Landing));
    QCOMPARE(int(t.view(4000 + BaroLostTracker::kLandingMs).phase),
             int(BaroLostTracker::Phase::Idle));
  }
  void aNewCountdownRestartsAfterLanding() {
    BaroLostTracker t;
    t.update(0, 1000);
    t.view(5000); // landing
    t.update(10, 9000);
    QCOMPARE(int(t.view(9100).phase), int(BaroLostTracker::Phase::Counting));
  }
  void aLostLinkClearsEverything() {
    BaroLostTracker t;
    t.update(5, 1000);
    t.reset();
    QCOMPARE(int(t.view(1100).phase), int(BaroLostTracker::Phase::Idle));
  }

  void theBannerFollowsTheText() {
    BaroLostBanner b;
    qint64 now = 0;
    b.setClock([&] { return now; });
    QSignalSpy spy(&b, &BaroLostBanner::activeChanged);
    QVERIFY(!b.bannerVisible());
    b.onStatusText("GPS fix lost"); // not ours
    QVERIFY(!b.bannerVisible());
    QCOMPARE(spy.count(), 0);

    now = 1000;
    b.onStatusText("BAROMETER LOST: landing in 10 s unless the height-hold "
                   "switch is moved out of HOLD");
    QVERIFY(b.bannerVisible());
    QCOMPARE(spy.count(), 1);
    QVERIFY(b.text().contains("landing in 10 s"));
    now = 2000;
    b.onStatusText("BAROMETER LOST: landing in 9 s unless the height-hold "
                   "switch is moved out of HOLD");
    QVERIFY(b.text().contains("landing in 9 s"));
    QCOMPARE(spy.count(), 1); // still the same alert

    // The pilot moves the switch: the messages stop with time left.
    now = 5000;
    b.tickAt(now);
    QVERIFY(!b.bannerVisible());
    QCOMPARE(spy.count(), 2);
    QCOMPARE(spy.last().at(0).toBool(), false);
  }
  void theBannerSaysLandingWhenTheCountdownRunsOut() {
    BaroLostBanner b;
    qint64 now = 0;
    b.setClock([&] { return now; });
    now = 1000;
    b.onStatusText("BAROMETER LOST: landing in 1 s unless x");
    now = 4000;
    b.tickAt(now);
    QVERIFY(b.bannerVisible());
    QVERIFY(b.text().contains("the aircraft is landing"));
  }
  void theBannerSaysLandingOnTheLandingLine() {
    BaroLostBanner b;
    qint64 now = 1000;
    b.setClock([&] { return now; });
    b.onStatusText("BAROMETER LOST: landing in 4 s unless x");
    QVERIFY(b.text().contains("landing in 4 s"));
    now = 1200; // well before the countdown could have run out
    b.onStatusText("barometer lost in height hold: landing");
    QVERIFY(b.bannerVisible());
    QVERIFY(b.text().contains("the aircraft is landing"));
    // It stays, even though no more countdown lines come.
    now = 4000;
    b.tickAt(now);
    QVERIFY(b.bannerVisible());
    QVERIFY(b.text().contains("the aircraft is landing"));
  }
  void aLostLinkHidesTheBanner() {
    BaroLostBanner b;
    qint64 now = 1000;
    b.setClock([&] { return now; });
    b.onStatusText("BAROMETER LOST: landing in 8 s unless x");
    QVERIFY(b.bannerVisible());
    b.onLinkDown();
    QVERIFY(!b.bannerVisible());
  }

  // Not a check: with BARO_SHOTS=<dir> set, saves the banner as PNGs.
  void saveScreenshots() {
    const QString dir = qEnvironmentVariable("BARO_SHOTS");
    if (dir.isEmpty())
      QSKIP("set BARO_SHOTS=<dir> to save screenshots");
    Theme::apply();
    QWidget host;
    host.setStyleSheet("background:#1b1d26;");
    host.resize(1280, 70);
    auto *lay = new QVBoxLayout(&host);
    auto *b = new BaroLostBanner(&host);
    lay->addWidget(b);
    host.show();
    qint64 now = 1000;
    b->setClock([&] { return now; });
    auto shot = [&](const QString &n) {
      QTest::qWait(100);
      host.grab().save(dir + "/baro-" + n + ".png");
    };
    b->onStatusText("BAROMETER LOST: landing in 10 s unless the height-hold "
                    "switch is moved out of HOLD");
    shot("10s");
    now = 8000;
    b->onStatusText("BAROMETER LOST: landing in 3 s unless the height-hold "
                    "switch is moved out of HOLD");
    shot("3s");
    now = 9000;
    b->onStatusText("BAROMETER LOST: landing in 1 s unless the height-hold "
                    "switch is moved out of HOLD");
    now = 12000; // the messages stopped after the last second: it is landing
    b->tickAt(now);
    shot("landing");
  }
};

QTEST_MAIN(TstBaroLostAlert)
#include "tst_baro_lost_alert.moc"
