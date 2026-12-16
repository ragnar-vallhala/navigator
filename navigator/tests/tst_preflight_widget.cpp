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
#include "MainStatusBar.h"
#include "PreflightWidget.h"

#include "FakeParamFc.h"
#include "NavlinkRouter.h"
#include "ParamService.h"
#include "PreflightSettings.h"

#include <QCheckBox>
#include <QFile>
#include <QFileInfo>
#include <QRegularExpression>
#include <QDoubleSpinBox>
#include <QPushButton>
#include <QScrollArea>
#include <QScrollBar>
#include <QSettings>
#include <QToolButton>
#include <QThread>

extern "C" {
#include "navlink_msgs.h"
}

using namespace params;

namespace {

// The worker-thread side of the app: a router fed with whole frames, whose
// decoded leaves leave as signals (queued into the GUI thread, as DroneProtocol
// does).
class Wire : public QObject {
  Q_OBJECT
public:
  Wire() {
    router.onHeartbeatCaps = [this](uint8_t s, uint32_t c) {
      emit heartbeat(s, c);
    };
    router.onParamValue = [this](const ParamCodec::ValueMsg &m) {
      emit value(m);
    };
    router.onCommandAck = [this](uint32_t c, uint8_t r, uint8_t res) {
      emit ack(c, r, res);
    };
  }
  NavlinkRouter router;
public slots:
  void feed(const QByteArray &f) { router.feed(f); }
signals:
  void heartbeat(quint8, quint32);
  void value(const params::ParamCodec::ValueMsg &);
  void ack(quint32, quint8, quint8);
};

QByteArray frameOf(size_t n, const uint8_t *buf) {
  return QByteArray(reinterpret_cast<const char *>(buf), int(n));
}

struct Rig {
  QThread th;
  Wire wire;
  ParamService svc;
  FakeParamFc fc;
  qint64 clk = 1000;
  quint8 seq = 0;
  QVector<Client::WriteEvent> ev;

  Rig() {
    if (!svc.loadCatalog()) // the catalog the app is built with
      qFatal("catalog");
    fc.load(&svc.catalog());
    fc.synced = true;
    svc.setClock([this] { return clk; });
    svc.setSendFrame([this](const QByteArray &f) { fc.receive(f); });
    fc.toClientValue = [this](const ParamCodec::ValueMsg &m) {
      navlink_param_value_t w{};
      std::memcpy(w.param_id, m.id.toLatin1().constData(),
                  size_t(qMin(16, int(m.id.size()))));
      w.index = m.index;
      w.count = m.count;
      w.generation = m.generation;
      w.type = m.type;
      std::memcpy(w.value, m.raw, 8);
      w.flags = m.flags;
      uint8_t buf[NAVLINK_MAX_FRAME];
      send(frameOf(navlink_param_value_encode(buf, &w, seq++, 1, 1), buf));
    };
    fc.toClientAck = [this](quint32 c, quint8 r, quint8 res) {
      navlink_command_ack_t a{};
      a.command = c;
      a.req_seq = r;
      a.result = res;
      uint8_t buf[NAVLINK_MAX_FRAME];
      send(frameOf(navlink_command_ack_encode(buf, &a, seq++, 1, 1), buf));
    };
    wire.moveToThread(&th);
    th.start();
    QObject::connect(&wire, &Wire::heartbeat, &svc, &ParamService::onHeartbeat);
    QObject::connect(&wire, &Wire::value, &svc, &ParamService::onParamValue);
    QObject::connect(&wire, &Wire::ack, &svc, &ParamService::onCommandAck);
    QObject::connect(&svc, &ParamService::writeFinished, &svc,
                     [this](const Client::WriteEvent &e) { ev << e; });
  }
  ~Rig() {
    th.quit();
    th.wait();
  }
  void send(const QByteArray &f) {
    QMetaObject::invokeMethod(&wire, "feed", Qt::QueuedConnection,
                              Q_ARG(QByteArray, f));
  }
  // The vehicle's heartbeat, through the router and the thread hop.
  void heartbeat(quint8 navState, quint32 caps) {
    navlink_heartbeat_t h{};
    h.nav_state = navState;
    h.capabilities = caps;
    uint8_t buf[NAVLINK_MAX_FRAME];
    send(frameOf(navlink_heartbeat_encode(buf, &h, seq++, 1, 1), buf));
  }
  // Time passes: the app's 50 ms timer ticks and the worker thread delivers.
  void run(qint64 ms) {
    for (qint64 t = 0; t < ms; t += 50) {
      clk += 50;
      svc.tick();
      QTest::qWait(6); // the frames cross the worker thread both ways
    }
  }
  void up(quint8 nav = 2, quint32 caps = 8) {
    heartbeat(nav, caps);
    run(100);
    svc.onSynced(true);
    run(300);
  }
};

// The preflight settings: the panel shows the vehicle's own limits and which
// switchable checks run, writes them back as one apply, and never asks for a
// fixed check to be switched off.
struct Panel {
  PreflightWidget w;
  Panel() { w.setConnected(true); }
};

constexpr uint16_t kAllOn = 0x3FF;

} // namespace

class TstPreflightWidget : public QObject {
  Q_OBJECT
private slots:
  void showsTheDefaultLimitsBeforeAVehicleReports();
  void controlsShowTheVehiclesValuesWhenReady();
  void aUsersEditIsNotOverwritten();
  void applyWritesEverythingAndKeepsTheFixedBitsSet();
  void warnAboveFailIsRefusedBeforeAnythingIsSent();
  void nothingIsWrittenBeforeTheTableIsRead();
  void applyNeedsALink();
  void controlsAreLockedWhileItRuns();
  void theStandingLineShowsAndHides();
  void applyIsLockedWhileArmed();
  void theStatusBarLineStandsApartFromThePanel();
  void theStatusBarNamesTheRealProtocolAndKeys();
  void aScrolledViewStaysPutWhileValuesUpdate();
  void aRowTicksItselfOnlyOnAPass();
  void manualItemsHoldTheVerdictUntilTicked();
  void manualTicksClearOnANewLinkAndAfterADisarm();
  void anEditedListIsKept();
  void everyRowOpensItsOwnSettings();
  void anOptionalCheckOrItemDoesNotHoldReadyBack();
  void initTestCase();
  void init();
};

void TstPreflightWidget::showsTheDefaultLimitsBeforeAVehicleReports() {
  PreflightWidget w; // no vehicle at all
  // held ready for the checks, but not shown as if a vehicle had said them
  QVERIFY(w.levelWarnBox()->isHidden());
  QVERIFY(w.checkBox(NAVLINK_PREFLIGHT_CHECK_LEVEL)->isHidden());
  QVERIFY(w.applyButton()->isHidden());
  QCOMPARE(w.levelWarnBox()->value(), preflight::kLevelWarnDeg);
  QCOMPARE(w.levelFailBox()->value(), preflight::kLevelFailDeg);
  for (uint16_t b :
       {NAVLINK_PREFLIGHT_CHECK_LEVEL, NAVLINK_PREFLIGHT_CHECK_STILL,
        NAVLINK_PREFLIGHT_CHECK_BARO, NAVLINK_PREFLIGHT_CHECK_RC,
        NAVLINK_PREFLIGHT_CHECK_GPS})
    QVERIFY(w.checkBox(b)->isChecked());
}

void TstPreflightWidget::controlsShowTheVehiclesValuesWhenReady() {
  Rig r;
  r.fc.setLive("PRE_LEVEL_WARN", 3.0);
  r.fc.setLive("PRE_CHK_EN", kAllOn & ~NAVLINK_PREFLIGHT_CHECK_GPS);
  Panel p;
  p.w.setParams(&r.svc);
  r.up();
  QCOMPARE(p.w.levelWarnBox()->value(), 3.0);
  QVERIFY(!p.w.levelWarnBox()->isHidden()); // the vehicle has reported
  p.w.setConnected(false);
  QVERIFY(p.w.levelWarnBox()->isHidden());
  p.w.setConnected(true);
  QCOMPARE(p.w.levelWarnBox()->minimum(), 1.0); // the catalog's range
  QCOMPARE(p.w.levelWarnBox()->maximum(), 20.0);
  QVERIFY(!p.w.checkBox(NAVLINK_PREFLIGHT_CHECK_GPS)->isChecked());
  for (uint16_t b :
       {NAVLINK_PREFLIGHT_CHECK_LEVEL, NAVLINK_PREFLIGHT_CHECK_STILL,
        NAVLINK_PREFLIGHT_CHECK_BARO, NAVLINK_PREFLIGHT_CHECK_RC})
    QVERIFY(p.w.checkBox(b)->isChecked());
}

void TstPreflightWidget::aUsersEditIsNotOverwritten() {
  Rig r;
  Panel p;
  p.w.setParams(&r.svc);
  r.up();
  p.w.levelWarnBox()->setValue(7.0); // the user
  r.fc.setLive("PRE_LEVEL_WARN", 2.0);
  r.svc.refresh();
  r.run(1500);
  QCOMPARE(p.w.levelWarnBox()->value(), 7.0);
}

void TstPreflightWidget::applyWritesEverythingAndKeepsTheFixedBitsSet() {
  Rig r;
  Panel p;
  p.w.setParams(&r.svc);
  r.up();
  p.w.levelWarnBox()->setValue(4.0);
  p.w.checkBox(NAVLINK_PREFLIGHT_CHECK_RC)->setChecked(false);
  r.fc.sets = 0;
  p.w.applyButton()->click();
  r.run(3000);
  QCOMPARE(r.fc.sets, 8); // the mask and the seven limits
  QCOMPARE(r.fc.commits, 1);
  QCOMPARE(r.fc.live("PRE_LEVEL_WARN"), 4.0);
  const uint32_t mask = uint32_t(r.fc.live("PRE_CHK_EN"));
  QCOMPARE(mask, uint32_t(kAllOn & ~NAVLINK_PREFLIGHT_CHECK_RC));
  QCOMPARE(mask & NAVLINK_PREFLIGHT_MASK_FIXED,
           uint32_t(NAVLINK_PREFLIGHT_MASK_FIXED));
  QVERIFY(p.w.applyButton()->isEnabled());
}

void TstPreflightWidget::warnAboveFailIsRefusedBeforeAnythingIsSent() {
  Rig r;
  Panel p;
  p.w.setParams(&r.svc);
  r.up();
  p.w.levelFailBox()->setValue(8.0);
  p.w.levelWarnBox()->setValue(12.0);
  r.fc.sets = 0;
  p.w.applyButton()->click();
  r.run(1500);
  QCOMPARE(r.fc.sets, 0);
  QCOMPARE(r.fc.commits, 0);
  QCOMPARE(r.fc.live("PRE_LEVEL_WARN"), 5.0); // the vehicle keeps its own
  QVERIFY(!p.w.settingsBusy());
}

void TstPreflightWidget::nothingIsWrittenBeforeTheTableIsRead() {
  Rig r;
  Panel p;
  p.w.setParams(&r.svc); // no heartbeat yet: not ready
  r.fc.sets = 0;
  p.w.applyButton()->click();
  r.run(500);
  QCOMPARE(r.fc.sets, 0);
}

void TstPreflightWidget::applyNeedsALink() {
  Rig r;
  PreflightWidget w;
  w.setParams(&r.svc);
  QVERIFY(!w.applyButton()->isEnabled());
  w.setConnected(true);
  QVERIFY(w.applyButton()->isEnabled());
  w.setConnected(false);
  QVERIFY(!w.applyButton()->isEnabled());
}

void TstPreflightWidget::controlsAreLockedWhileItRuns() {
  Rig r;
  Panel p;
  p.w.setParams(&r.svc);
  r.up();
  r.fc.holdAcks = true;
  p.w.levelWarnBox()->setValue(4.0);
  p.w.applyButton()->click();
  r.run(300);
  QVERIFY(p.w.settingsBusy());
  QVERIFY(!p.w.levelWarnBox()->isEnabled());
  QVERIFY(!p.w.checkBox(NAVLINK_PREFLIGHT_CHECK_GPS)->isEnabled());
  QVERIFY(!p.w.applyButton()->isEnabled());
  r.fc.holdAcks = false;
  r.fc.flush();
  r.run(3000);
  QVERIFY(!p.w.settingsBusy());
  QVERIFY(p.w.levelWarnBox()->isEnabled());
  QVERIFY(p.w.applyButton()->isEnabled());
}

void TstPreflightWidget::theStandingLineShowsAndHides() {
  PreflightWidget w;
  QVERIFY(!w.disabledBannerVisible());
  w.setDisabledLine(preflight::standingLine(
      true, true, NAVLINK_PREFLIGHT_CHECK_GPS | NAVLINK_PREFLIGHT_CHECK_RC));
  QVERIFY(w.disabledBannerVisible());
  QCOMPARE(w.disabledBannerText(),
           QStringLiteral("2 preflight checks disabled"));
  // a stale feed: unknown, shown, never "none"
  w.setDisabledLine(preflight::standingLine(false, true, 0));
  QVERIFY(w.disabledBannerVisible());
  QCOMPARE(w.disabledBannerText(), QStringLiteral("disabled checks: unknown"));
  w.setDisabledLine(
      preflight::standingLine(true, true, NAVLINK_PREFLIGHT_MASK_FIXED));
  QVERIFY(!w.disabledBannerVisible()); // a fixed bit is never believed
  w.setDisabledLine(QString());
  QVERIFY(!w.disabledBannerVisible());
}

void TstPreflightWidget::applyIsLockedWhileArmed() {
  Rig r;
  Panel p;
  p.w.setParams(&r.svc);
  r.up();
  QVERIFY(p.w.applyButton()->isEnabled());
  QVERIFY(p.w.applyToolTip().isEmpty());
  p.w.setArmed(true);
  QVERIFY(!p.w.applyButton()->isEnabled());
  QCOMPARE(p.w.applyToolTip(), QStringLiteral("Locked while armed"));
  p.w.levelWarnBox()->setValue(4.0);
  r.fc.sets = 0;
  p.w.applyClicked(); // even a direct call sends nothing while armed
  r.run(500);
  QCOMPARE(r.fc.sets, 0);
  p.w.setArmed(false);
  QVERIFY(p.w.applyButton()->isEnabled());
  QVERIFY(p.w.applyToolTip().isEmpty());
}

void TstPreflightWidget::aScrolledViewStaysPutWhileValuesUpdate() {
  const auto make = [](double accel) {
    QVector<preflight::Check> v;
    for (int i = 0; i < 10; ++i) {
      preflight::Check c;
      c.id = QStringLiteral("c%1").arg(i);
      c.name = QStringLiteral("Check %1").arg(i);
      c.status = preflight::Status::Pass;
      c.detail = QStringLiteral("value %1").arg(accel + i);
      v.push_back(c);
    }
    return v;
  };
  PreflightWidget w;
  w.setFixedSize(320, 220);
  w.show();
  w.setChecks(make(1.0));
  QVERIFY(QTest::qWaitForWindowExposed(&w));
  QScrollBar *bar = w.scrollArea()->verticalScrollBar();
  QTRY_VERIFY(bar->maximum() > 0); // the list is taller than the window
  bar->setValue(bar->maximum());
  const int at = bar->value();
  QVERIFY(at > 0);
  // The live values change at the render rate: the view must not move.
  for (int i = 0; i < 5; ++i) {
    w.setChecks(make(2.0 + i));
    QCOMPARE(bar->value(), at);
    QCOMPARE(w.rowCount(), 10);
  }
  // A different set of checks is a rebuild, and still shows every row.
  QVector<preflight::Check> fewer = make(1.0);
  fewer.removeLast();
  w.setChecks(fewer);
  QCOMPARE(w.rowCount(), 9);
}

void TstPreflightWidget::theStatusBarNamesTheRealProtocolAndKeys() {
  MainStatusBar bar;
  const QString info = bar.info();
  QCOMPARE(info, MainStatusBar::infoText().trimmed());
  // The NavLink library release, read here from navlink/nav.toml itself: not
  // the wire protocol byte (2) the codec calls NAVLINK_VERSION.
  QFile toml(QFileInfo(QStringLiteral(__FILE__)).absolutePath() +
             QStringLiteral("/../../navlink/nav.toml"));
  QVERIFY2(toml.open(QIODevice::ReadOnly | QIODevice::Text),
           qPrintable(toml.fileName()));
  const QRegularExpressionMatch m =
      QRegularExpression(
          QStringLiteral("^version\\s*=\\s*\"(\\d+\\.\\d+\\.\\d+)\""),
          QRegularExpression::MultilineOption)
          .match(QString::fromUtf8(toml.readAll()));
  QVERIFY(m.hasMatch());
  QVERIFY2(info.contains(QStringLiteral("NavLink v%1 ").arg(m.captured(1))),
           qPrintable(info));
  QVERIFY2(
      !info.contains(QStringLiteral("NavLink v%1 ").arg(int(NAVLINK_VERSION))),
      qPrintable(info));
  QVERIFY2(info.contains(QStringLiteral("Ctrl+1‑9")), qPrintable(info));
  QVERIFY2(!info.contains(QStringLiteral("Ctrl+1‑8")), qPrintable(info));
}

void TstPreflightWidget::theStatusBarLineStandsApartFromThePanel() {
  MainStatusBar bar;
  QVERIFY(!bar.checksLineVisible());
  bar.setChecksLine(QStringLiteral("2 preflight checks disabled"));
  QVERIFY(bar.checksLineVisible());
  QVERIFY(
      bar.checksLine().contains(QLatin1String("2 preflight checks disabled")));
  bar.setChecksLine(QStringLiteral("disabled checks: unknown"));
  QVERIFY(bar.checksLine().contains(QLatin1String("unknown")));
  bar.setChecksLine(QString());
  QVERIFY(!bar.checksLineVisible());
}

// The checklist is saved in the settings: keep the test's out of the user's.
void TstPreflightWidget::initTestCase() {
  QCoreApplication::setOrganizationName(QStringLiteral("navigator-test"));
  QCoreApplication::setApplicationName(QStringLiteral("tst_preflight_widget"));
}

void TstPreflightWidget::init() { QSettings().clear(); }

static QVector<preflight::Check> oneCheck(preflight::Status s) {
  preflight::Check c;
  c.id = QStringLiteral("imu");
  c.name = QStringLiteral("IMU");
  c.status = s;
  return {c};
}

void TstPreflightWidget::aRowTicksItselfOnlyOnAPass() {
  PreflightWidget w;
  using S = preflight::Status;
  for (S s : {S::Pass, S::Warn, S::Fail, S::Unknown, S::Info}) {
    w.setChecks(oneCheck(s));
    QCOMPARE(w.autoBox(QStringLiteral("imu"))->isChecked(), s == S::Pass);
  }
}

void TstPreflightWidget::manualItemsHoldTheVerdictUntilTicked() {
  PreflightWidget w;
  w.setManualItems({QStringLiteral("props"), QStringLiteral("straps")});
  w.setChecks(oneCheck(preflight::Status::Pass));
  QCOMPARE(w.bannerText(), QStringLiteral("Confirm 2 checklist items"));
  w.manualBox(0)->setChecked(true);
  QCOMPARE(w.bannerText(), QStringLiteral("Confirm 1 checklist item"));
  w.manualBox(1)->setChecked(true);
  QCOMPARE(w.bannerText(), QStringLiteral("Ready to arm"));
  // ticks never outrank a failed measurement
  w.setChecks(oneCheck(preflight::Status::Fail));
  QCOMPARE(w.bannerText(), QStringLiteral("Not ready"));
}

void TstPreflightWidget::manualTicksClearOnANewLinkAndAfterADisarm() {
  PreflightWidget w;
  w.setConnected(true);
  w.manualBox(0)->setChecked(true);
  w.setArmed(true);
  QVERIFY(w.manualBox(0)->isChecked()); // arming keeps them
  w.setArmed(false);
  QVERIFY(!w.manualBox(0)->isChecked());
  w.manualBox(0)->setChecked(true);
  w.setConnected(true); // the same link
  QVERIFY(w.manualBox(0)->isChecked());
  w.setConnected(false);
  w.setConnected(true);
  QVERIFY(!w.manualBox(0)->isChecked());
}

void TstPreflightWidget::anEditedListIsKept() {
  {
    PreflightWidget w;
    QCOMPARE(w.manualItems(), PreflightWidget::defaultManualItems());
    w.setManualItems({QStringLiteral(" props "), QString()});
  }
  PreflightWidget again;
  QCOMPARE(again.manualItems(), QStringList{QStringLiteral("props")});
  again.setManualItems({}); // none at all is a choice too
  PreflightWidget empty;
  QVERIFY(empty.manualItems().isEmpty());
}

void TstPreflightWidget::everyRowOpensItsOwnSettings() {
  PreflightWidget w;
  w.setChecks(oneCheck(preflight::Status::Pass));
  w.show();
  QVERIFY(!w.drawer(QStringLiteral("imu"))->isVisible());
  w.drawer(QStringLiteral("imu"))
      ->parentWidget()
      ->findChild<QToolButton *>()
      ->click();
  QVERIFY(w.drawer(QStringLiteral("imu"))->isVisible());
  // the link and the FC's answer cannot be waved through
  QVERIFY(!w.requiredBox(QStringLiteral("link")));
  QVERIFY(!w.requiredBox(QStringLiteral("fcarm")));
  QVERIFY(w.requiredBox(QStringLiteral("imu"))->isChecked());
  QVERIFY(!w.requiredBox(QStringLiteral("gps"))->isChecked());
}

void TstPreflightWidget::anOptionalCheckOrItemDoesNotHoldReadyBack() {
  {
    PreflightWidget w;
    w.setManualItems({QStringLiteral("props")});
    w.setChecks(oneCheck(preflight::Status::Fail));
    QCOMPARE(w.bannerText(), QStringLiteral("Not ready"));
    w.setCheckOptional(QStringLiteral("imu"), true);
    QCOMPARE(w.bannerText(), QStringLiteral("Confirm 1 checklist item"));
    w.setItemOptional(QStringLiteral("props"), true);
    // the failed optional check is still worth a look
    QCOMPARE(w.bannerText(), QStringLiteral("Check the warnings"));
  }
  PreflightWidget again; // the choice is kept
  QVERIFY(!again.requiredBox(QStringLiteral("imu"))->isChecked());
  QCOMPARE(again.manualPending(), 0);

  // a GPS asked for and never heard is unknown, not fine
  QVector<preflight::Check> gps = {preflight::checkGps(VehicleState{}, 5000)};
  preflight::applyOptional(gps, {});
  QCOMPARE(gps[0].status, preflight::Status::Unknown);
  QVERIFY(gps[0].required);
}

QTEST_MAIN(TstPreflightWidget)
#include "tst_preflight_widget.moc"
