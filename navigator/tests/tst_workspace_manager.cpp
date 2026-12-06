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
// WorkspaceManager on the real AdsBackend (offscreen): built-ins, save / load /
// delete / rename, persistence across a "restart", corrupt or older saved
// state falling back to the default, and the off-screen clamp.
#include "AdsBackend.h"
#include "ScreenClamp.h"
#include "WorkspaceManager.h"

#include <QLabel>
#include <QGuiApplication>
#include <QMainWindow>
#include <QPointer>
#include <QSettings>
#include <QSignalSpy>
#include <QSplitter>
#include <QTemporaryDir>
#include <QtTest>

using namespace ws;

namespace {
PanelRegistry panels() {
  PanelRegistry r;
  for (const char *id : {"a", "b", "c", "d", "e"}) {
    const QString s = QString::fromLatin1(id);
    r.add(s, s.toUpper(), [s] { return new QLabel(s); });
  }
  return r;
}

std::vector<WorkspaceManager::Builtin> builtins() {
  using N = LayoutNode;
  std::vector<WorkspaceManager::Builtin> b;
  b.push_back({"Fly", {N::split(Qt::Horizontal,
                                {N::tabs({"a", "b"}, "a"), N::tabs({"c"})})}});
  b.push_back({"Sim", {N::split(Qt::Vertical, {N::tabs({"d"}), N::tabs({"e"})})}});
  return b;
}

// One window + manager, as the app would build them at start.
struct Fixture {
  QMainWindow win;
  WorkspaceManager *wm;
  Fixture() {
    win.resize(900, 600);
    wm = new WorkspaceManager(&win, std::make_unique<AdsBackend>(&win), &win);
    wm->registerPanels(panels());
    wm->setBuiltins(builtins());
    wm->setScreenProvider([] { return QList<QRect>{QRect(0, 0, 1600, 900)}; });
    win.show();
  }
};
// The stored layout blob of a user view, read straight from the settings.
QByteArray storedState(const QString &name) {
  QSettings q;
  return q.value("workspaces/user/" + QString::fromLatin1(name.toUtf8().toHex()) +
                 "/state")
      .toByteArray();
}

QByteArray storedLast() {
  return QSettings().value("workspaces/last/state").toByteArray();
}

// A backend whose capture can be made empty (a failed capture).
class FlakyBackend : public AdsBackend {
public:
  using AdsBackend::AdsBackend;
  bool empty = false;
  QByteArray saveState() const override {
    return empty ? QByteArray() : AdsBackend::saveState();
  }
};
} // namespace

class TstWorkspaceManager : public QObject {
  Q_OBJECT
  QTemporaryDir m_dir;

private slots:
  void initTestCase() {
    QVERIFY(m_dir.isValid());
    QCoreApplication::setOrganizationName("NAVRobotecTest");
    QCoreApplication::setApplicationName("tst_workspace_manager");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope,
                       m_dir.path());
  }
  void init() { QSettings().clear(); }

  // A saved layout is restored onto the same dock manager and the same panel
  // widgets, with every panel in the state it was saved in. (The serialized
  // blob is not compared: its bytes differ between Qt versions.)
  void savedLayoutRestoresOnTheSameManager() {
    Fixture f;
    QVERIFY(f.wm->load("Fly"));
    QWidget *dm = f.win.centralWidget();
    QPointer<QWidget> a;
    for (QLabel *l : f.win.findChildren<QLabel *>())
      if (l->text() == "a")
        a = l;
    QVERIFY(a);
    QVERIFY(f.wm->saveCurrentAs("Mine"));
    const QStringList ids{"a", "b", "c", "d", "e"};
    QVector<PanelState> mine;
    for (const QString &id : ids)
      mine.append(f.wm->backend()->panelState(id));
    QVERIFY(f.wm->load("Sim"));
    QVERIFY(!f.wm->backend()->panelState("a").visible);
    QVERIFY(f.wm->load("Mine"));
    QCOMPARE(f.win.centralWidget(), dm);
    for (int i = 0; i < ids.size(); ++i) {
      const PanelState now = f.wm->backend()->panelState(ids[i]);
      QVERIFY2(now.visible == mine[i].visible, qPrintable(ids[i]));
      QVERIFY2(now.floating == mine[i].floating, qPrintable(ids[i]));
      QVERIFY2(now.tabGroup == mine[i].tabGroup, qPrintable(ids[i]));
    }
    QVERIFY(a);
    QVERIFY(f.wm->backend()->panelState("a").visible);
  }

  // A corrupt saved state is refused, leaves every panel closed on the same
  // manager and no window of its own behind, and the next load still works.
  void corruptRestoreLeavesNoFloatingLeftovers() {
    Fixture f;
    QVERIFY(f.wm->load("Fly"));
    QWidget *dm = f.win.centralWidget();
    const auto visibleTopLevels = [] {
      int n = 0;
      for (QWidget *w : QApplication::topLevelWidgets())
        if (w->isVisible())
          ++n;
      return n;
    };
    const int before = visibleTopLevels();
    QVERIFY(!f.wm->backend()->restoreState(QByteArray("not a layout")));
    QCOMPARE(f.win.centralWidget(), dm);
    for (const QString &id : {"a", "b", "c", "d", "e"})
      QVERIFY2(!f.wm->backend()->panelState(id).visible, qPrintable(id));
    QCOMPARE(visibleTopLevels(), before);
    QVERIFY(f.wm->load("Fly"));
    QVERIFY(f.wm->backend()->panelState("a").visible);
    QCOMPARE(visibleTopLevels(), before);
  }

  void builtinsAreDefaultsAndReadOnly() {
    Fixture f;
    QCOMPARE(f.wm->builtinNames(), (QStringList{"Fly", "Sim"}));
    QCOMPARE(f.wm->defaultName(), QString("Fly"));
    QVERIFY(f.wm->load("Fly"));
    QCOMPARE(f.wm->currentName(), QString("Fly"));
    auto *b = f.wm->backend();
    QVERIFY(b->panelState("a").visible);
    QCOMPARE(b->panelState("a").tabGroup, (QStringList{"a", "b"}));
    QVERIFY(b->panelState("c").visible);
    QVERIFY(!b->panelState("d").visible); // not in Fly: hidden
    QVERIFY(!b->panelState("a").floating);
    QVERIFY(f.wm->load("Sim"));
    QVERIFY(b->panelState("d").visible);
    QVERIFY(!b->panelState("a").visible);
    // built-ins cannot be overwritten, deleted or renamed
    QVERIFY(!f.wm->saveCurrentAs("Fly"));
    QVERIFY(!f.wm->saveCurrentAs("fly"));
    QVERIFY(!f.wm->remove("Fly"));
    QVERIFY(!f.wm->rename("Fly", "Mine"));
    QVERIFY(f.wm->userNames().isEmpty());
  }

  // The manager may outlive the window (it is not always a child of it). The
  // host then takes the dock manager and every dock with it; the backend must
  // notice and neither touch the dead host nor delete the manager twice.
  void hostDeletedBeforeManager() {
    auto *win = new QMainWindow;
    win->resize(900, 600);
    auto *wm = new WorkspaceManager(win, std::make_unique<AdsBackend>(win),
                                    nullptr);
    wm->registerPanels(panels());
    wm->setBuiltins(builtins());
    wm->setScreenProvider([] { return QList<QRect>{QRect(0, 0, 1600, 900)}; });
    win->show();
    QVERIFY(wm->load("Fly"));
    QPointer<QWidget> dockManager = win->centralWidget();
    QVERIFY(dockManager); // the layout really lives under the host
    delete win;           // the host goes first, taking the dock manager along
    QVERIFY(dockManager.isNull());
    delete wm; // must not crash: no dead-host call, no double delete
  }

  void saveLoadRestoresDockState() {
    Fixture f;
    auto *b = f.wm->backend();
    f.wm->load("Fly");
    b->floatPanel("c");
    b->setFloatGeometry("c", QRect(100, 120, 400, 300));
    b->tabPanel("e", "a");
    QVERIFY(b->panelState("c").floating);
    QCOMPARE(b->panelState("a").tabGroup, (QStringList{"a", "b", "e"}));
    QVERIFY(f.wm->saveCurrentAs("Mine"));
    QCOMPARE(f.wm->currentName(), QString("Mine"));
    QCOMPARE(f.wm->userNames(), QStringList{"Mine"});

    f.wm->load("Sim"); // something clearly different
    QVERIFY(!b->panelState("c").floating);

    QVERIFY(f.wm->load("Mine"));
    QCOMPARE(f.wm->currentName(), QString("Mine"));
    QVERIFY(b->panelState("c").floating);
    QCOMPARE(b->panelState("c").floatGeometry.size(), QSize(400, 300));
    QCOMPARE(b->panelState("a").tabGroup, (QStringList{"a", "b", "e"}));
    QVERIFY(!b->panelState("d").visible);
    QVERIFY(!b->panelState("a").floating);
  }

  // A layout saved while the window was maximized must not maximize the window
  // when it is loaded later (on a real desktop the window then jumped to the
  // screen size, bigger than the user had it).
  void loadingMaximizedLayoutKeepsWindowState() {
    Fixture f;
    f.win.setWindowState(Qt::WindowMaximized);
    QVERIFY(f.win.isMaximized());
    QVERIFY(f.wm->load("Fly"));
    QVERIFY(f.wm->saveCurrentAs("Big"));
    f.win.setWindowState(Qt::WindowNoState);
    QVERIFY(!f.win.isMaximized());
    QVERIFY(f.wm->load("Big"));
    QVERIFY(!f.win.isMaximized());
    QVERIFY(!f.win.isFullScreen());
    // and a window that is maximized stays so
    f.win.setWindowState(Qt::WindowMaximized);
    QVERIFY(f.wm->load("Big"));
    QVERIFY(f.win.isMaximized());
  }

  // Floating every dock area out of the window leaves the main container empty
  // (ADS has no drop target there): the areas are docked back, tabs and all.
  void emptiedMainContainerRedocks() {
    Fixture f;
    auto *b = f.wm->backend();
    f.wm->load("Fly");
    b->hidePanel("c");
    QTest::qWait(50);
    b->floatPanel("a");
    b->floatPanel("b");
    QVERIFY(b->panelState("a").floating);
    QVERIFY(b->panelState("b").floating);
    QTRY_VERIFY_WITH_TIMEOUT(!b->panelState("a").floating, 2000);
    QVERIFY(!b->panelState("b").floating);
    QVERIFY(b->panelState("a").visible);
    QVERIFY(b->panelState("b").visible);
    QVERIFY(!b->panelState("c").visible); // what the user had closed stays so
  }

  // ... but a window that still has an area keeps what is floating.
  void floatingWithAreaLeftIsKept() {
    Fixture f;
    auto *b = f.wm->backend();
    f.wm->load("Fly");
    b->floatPanel("c");
    QTest::qWait(700);
    QVERIFY(b->panelState("c").floating);
    QVERIFY(!b->panelState("a").floating);
  }

  void overwriteDeleteRename() {
    Fixture f;
    auto *b = f.wm->backend();
    f.wm->load("Fly");
    QVERIFY(f.wm->saveCurrentAs("One"));
    b->hidePanel("c");
    QVERIFY(f.wm->saveCurrentAs("One")); // overwrite
    QCOMPARE(f.wm->userNames(), QStringList{"One"});
    f.wm->load("Sim");
    QVERIFY(f.wm->load("One"));
    QVERIFY(!b->panelState("c").visible);

    QVERIFY(!f.wm->saveCurrentAs(""));
    QVERIFY(!f.wm->saveCurrentAs("  "));
    QVERIFY(!f.wm->saveCurrentAs(" padded"));

    f.wm->saveCurrentAs("Two");
    QVERIFY(!f.wm->rename("One", "Two")); // taken
    QVERIFY(!f.wm->rename("One", "Sim")); // built-in name
    QVERIFY(!f.wm->rename("Nope", "X"));
    QVERIFY(f.wm->rename("One", "Uno"));
    QCOMPARE(f.wm->userNames(), (QStringList{"Two", "Uno"}));
    QVERIFY(!f.wm->load("One"));
    QVERIFY(f.wm->load("Uno"));

    QVERIFY(f.wm->remove("Uno"));
    QVERIFY(!f.wm->remove("Uno"));
    QVERIFY(!f.wm->load("Uno"));
    QCOMPARE(f.wm->userNames(), QStringList{"Two"});
    QVERIFY(f.wm->currentName().isEmpty()); // the active one was deleted
    // names that look like paths or unicode survive
    QVERIFY(f.wm->saveCurrentAs("a/b\\c ✈"));
    QVERIFY(f.wm->userNames().contains("a/b\\c ✈"));
  }

  void resetAlwaysWorks() {
    Fixture f;
    auto *b = f.wm->backend();
    f.wm->load("Sim");
    b->floatPanel("d");
    b->hidePanel("e");
    f.wm->resetLayout(); // a built-in resets itself
    QCOMPARE(f.wm->currentName(), QString("Sim"));
    QVERIFY(!b->panelState("d").floating);
    QVERIFY(b->panelState("e").visible);
    f.wm->load("Sim");
    f.wm->saveCurrentAs("Mine");
    b->hidePanel("e");
    f.wm->resetLayout(); // a saved one resets to how it was saved
    QCOMPARE(f.wm->currentName(), QString("Mine"));
    QVERIFY(b->panelState("e").visible);
    // a window with nothing applied yet: reset still produces a layout
    Fixture g;
    g.wm->resetLayout();
    QVERIFY(g.wm->backend()->panelState("a").visible);
  }

  void lastLayoutSurvivesRestart() {
    {
      Fixture f;
      auto *b = f.wm->backend();
      f.wm->load("Fly");
      b->floatPanel("b");
      b->setFloatGeometry("b", QRect(60, 70, 333, 222));
      f.wm->persistLast();
    }
    Fixture g; // "restart"
    QVERIFY(g.wm->restoreLast());
    auto *b = g.wm->backend();
    QVERIFY(b->panelState("b").floating);
    QCOMPARE(b->panelState("b").floatGeometry.size(), QSize(333, 222));
    QVERIFY(b->panelState("a").visible);
    QCOMPARE(g.wm->currentName(), QString("Fly"));
  }

  void firstStartUsesDefault() {
    Fixture f;
    QSignalSpy failed(f.wm, &WorkspaceManager::loadFailed);
    QVERIFY(!f.wm->restoreLast()); // nothing saved
    QCOMPARE(failed.count(), 0);   // not an error
    QCOMPARE(f.wm->currentName(), QString("Fly"));
    QVERIFY(f.wm->backend()->panelState("a").visible);
  }

  // ---- corrupt / older / foreign saved state: default, no crash ----------
  void corruptOrOldSavedStateFallsBack_data() {
    QTest::addColumn<QByteArray>("state");
    QTest::addColumn<int>("format");
    QTest::addColumn<QString>("backend");
    const QString ok = "ads-v2";
    QTest::newRow("garbage") << QByteArray("not a layout at all") << 1 << ok;
    QTest::newRow("binary noise")
        << QByteArray("\x00\xff\x01\x02\x03\x04\x80\x7f", 8) << 1 << ok;
    QTest::newRow("truncated xml") << QByteArray("<?xml version=\"1.0\"?><ADS") << 1 << ok;
    QTest::newRow("empty") << QByteArray() << 1 << ok;
    QTest::newRow("older format") << QByteArray("whatever") << 0 << ok;
    QTest::newRow("newer format") << QByteArray("whatever") << 99 << ok;
    QTest::newRow("other backend") << QByteArray("whatever") << 1 << QString("qdock-v1");
  }
  void corruptOrOldSavedStateFallsBack() {
    QFETCH(QByteArray, state);
    QFETCH(int, format);
    QFETCH(QString, backend);
    Fixture f;
    f.wm->load("Fly");
    f.wm->saveCurrentAs("Good");
    const QString grp = "workspaces/user/" + QString::fromLatin1(QByteArray("Good").toHex());
    {
      QSettings q;
      q.setValue(grp + "/state", state);
      q.setValue(grp + "/format", format);
      q.setValue(grp + "/backend", backend);
      q.sync();
    }
    f.wm->load("Sim");
    QSignalSpy failed(f.wm, &WorkspaceManager::loadFailed);
    QVERIFY(!f.wm->load("Good")); // reports failure ...
    QCOMPARE(failed.count(), 1);
    QCOMPARE(f.wm->currentName(), QString("Fly")); // ... and shows the default
    QVERIFY(f.wm->backend()->panelState("a").visible);
    QVERIFY(f.wm->backend()->panelState("c").visible);

    // the same blob as the "last layout" at start
    {
      QSettings q;
      q.setValue("workspaces/last/state", state);
      q.setValue("workspaces/last/format", format);
      q.setValue("workspaces/last/backend", backend);
      q.setValue("workspaces/last/geometry", QByteArray("junk geometry"));
      q.sync();
    }
    Fixture g;
    QVERIFY(!g.wm->restoreLast());
    QCOMPARE(g.wm->currentName(), QString("Fly"));
    QVERIFY(g.wm->backend()->panelState("a").visible);
    QVERIFY(g.wm->backend()->panelState("c").visible);
    // and the app can carry on: a new layout can be saved and loaded
    g.wm->backend()->floatPanel("c");
    QVERIFY(g.wm->saveCurrentAs("After"));
    QVERIFY(g.wm->load("After"));
    QVERIFY(g.wm->backend()->panelState("c").floating);
  }

  // A perfectly valid layout saved as format 1 (what the mock wrote with its own
  // panel ids) must be refused: the format number was bumped for the real window.
  void validLayoutOfOlderFormatIsRefused() {
    Fixture f;
    f.wm->load("Fly");
    f.wm->saveCurrentAs("Good");
    const QString grp = "workspaces/user/" + QString::fromLatin1(QByteArray("Good").toHex());
    QSettings q;
    QCOMPARE(q.value(grp + "/format").toInt(), WorkspaceManager::kFormat);
    QVERIFY(WorkspaceManager::kFormat > 1);
    q.setValue(grp + "/format", 1);
    q.sync();
    f.wm->load("Sim");
    QSignalSpy failed(f.wm, &WorkspaceManager::loadFailed);
    QVERIFY(!f.wm->load("Good"));
    QCOMPARE(failed.count(), 1);
  }

  void oldWindowStateKeysAreIgnored() {
    // Navigator today stores ui/windowState (QMainWindow::saveState); a manager
    // starting on such a profile must just use the default.
    QSettings q;
    q.setValue("ui/windowState", QByteArray("\x00\x00\x00\xff\x00\x00", 6));
    q.setValue("ui/geometry", QByteArray("junk"));
    q.sync();
    Fixture f;
    QVERIFY(!f.wm->restoreLast());
    QVERIFY(f.wm->backend()->panelState("a").visible);
  }

  // ---- off-screen windows -------------------------------------------------
  void clampRect() {
    const QList<QRect> one{QRect(0, 0, 1600, 900)};
    const QRect ok(100, 100, 400, 300);
    QCOMPARE(clampRectToScreens(ok, one), ok);
    // far right/below, far left, above the top (title bar unreachable)
    for (const QRect &bad : {QRect(5000, 5000, 400, 300), QRect(-3000, 50, 400, 300),
                             QRect(200, -500, 400, 300), QRect(1590, 880, 400, 300)}) {
      const QRect c = clampRectToScreens(bad, one);
      QVERIFY2(one[0].contains(c), qPrintable(QStringLiteral("%1,%2").arg(c.x()).arg(c.y())));
      QCOMPARE(c.size(), bad.size());
    }
    // larger than the screen: shrunk to fit
    QVERIFY(one[0].contains(clampRectToScreens(QRect(-50, -50, 4000, 3000), one)));
    // second monitor unplugged: a rect on it lands on the remaining one
    const QList<QRect> two{QRect(0, 0, 1600, 900), QRect(1600, 0, 1920, 1080)};
    const QRect onSecond(2000, 100, 500, 400);
    QCOMPARE(clampRectToScreens(onSecond, two), onSecond);
    QVERIFY(one[0].contains(clampRectToScreens(onSecond, one)));
    // no screen info at all: leave it alone
    QCOMPARE(clampRectToScreens(onSecond, {}), onSecond);
  }

  void offscreenFloatingWindowIsPulledBack() {
    Fixture f;
    auto *b = f.wm->backend();
    f.wm->load("Fly");
    b->floatPanel("c");
    b->setFloatGeometry("c", QRect(9000, 7000, 400, 300));
    QVERIFY(f.wm->clampToScreens() >= 1);
    const QRect g = b->panelState("c").floatGeometry;
    QVERIFY2(QRect(0, 0, 1600, 900).contains(g),
             qPrintable(QStringLiteral("%1,%2 %3x%4").arg(g.x()).arg(g.y()).arg(g.width()).arg(g.height())));
    QCOMPARE(g.size(), QSize(400, 300));
  }

  void offscreenWindowRestoredFromSavedLayoutIsPulledBack() {
    Fixture f;
    auto *b = f.wm->backend();
    f.wm->load("Fly");
    b->floatPanel("c");
    b->setFloatGeometry("c", QRect(2500, 100, 400, 300)); // on a 2nd monitor
    f.wm->saveCurrentAs("TwoMon");
    // restart on a machine with one smaller screen
    Fixture g;
    g.wm->setScreenProvider([] { return QList<QRect>{QRect(0, 0, 1280, 720)}; });
    QVERIFY(g.wm->load("TwoMon"));
    const QRect r = g.wm->backend()->panelState("c").floatGeometry;
    QVERIFY2(QRect(0, 0, 1280, 720).contains(r),
             qPrintable(QStringLiteral("%1,%2").arg(r.x()).arg(r.y())));
  }

  // A layout switch changes the window's size but never its position (it must
  // not hop between monitors). Needs real window positions: xcb only.
  void loadKeepsWindowPositionAndTakesSavedSize() {
    if (QGuiApplication::platformName() != "xcb")
      QSKIP("window positions need the xcb platform");
    const QList<QRect> wide{QRect(0, 0, 3840, 1000)};
    Fixture f;
    f.wm->setScreenProvider([wide] { return wide; });
    f.win.setGeometry(100, 100, 700, 500); // position A, size S
    QTest::qWait(100);
    f.wm->load("Fly");
    QVERIFY(f.wm->saveCurrentAs("Sized"));
    const QSize saved = f.win.size();
    f.win.move(2100, 150); // position B, "second monitor"
    f.win.resize(1000, 650);
    QTest::qWait(150);
    const QPoint before = f.win.pos();
    QVERIFY2(before.x() > 1500, qPrintable(QString::number(before.x())));
    QVERIFY(f.wm->load("Sized"));
    QTest::qWait(150);
    QVERIFY(!f.win.isMaximized());
    QVERIFY(!f.win.isFullScreen());
    QCOMPARE(f.win.pos(), before);
    QCOMPARE(f.win.size(), saved);
  }

  // A maximized (or full-screen) window is left alone by a layout switch, even
  // when the saved layout was saved in the normal state: it must not
  // un-maximize and hop to another monitor. xcb only (real positions).
  void loadKeepsMaximizedWindowAndScreen() {
    if (QGuiApplication::platformName() != "xcb")
      QSKIP("window positions need the xcb platform");
    const QList<QRect> wide{QRect(0, 0, 3840, 1000)};
    Fixture f;
    f.wm->setScreenProvider([wide] { return wide; });
    f.win.setGeometry(100, 100, 700, 500);
    QTest::qWait(100);
    f.wm->load("Fly");
    QVERIFY(f.wm->saveCurrentAs("Small")); // saved non-maximized, left side
    f.win.move(2100, 150); // "second monitor"
    QTest::qWait(100);
    f.win.setWindowState(Qt::WindowMaximized);
    QTest::qWait(150);
    if (!f.win.isMaximized())
      QSKIP("platform did not maximize the window");
    const QPoint before = f.win.pos(); // a real WM may have moved it
    QVERIFY(f.wm->load("Small"));
    QTest::qWait(150);
    QVERIFY(f.win.isMaximized());
    QVERIFY(!f.win.isFullScreen());
    QCOMPARE(f.win.pos(), before);
  }

  void loadKeepsFullScreenWindowAndScreen() {
    if (QGuiApplication::platformName() != "xcb")
      QSKIP("window positions need the xcb platform");
    const QList<QRect> wide{QRect(0, 0, 3840, 1000)};
    Fixture f;
    f.wm->setScreenProvider([wide] { return wide; });
    f.win.setGeometry(100, 100, 700, 500);
    QTest::qWait(100);
    f.wm->load("Fly");
    QVERIFY(f.wm->saveCurrentAs("Small"));
    f.win.move(2100, 150);
    QTest::qWait(100);
    f.win.setWindowState(Qt::WindowFullScreen);
    QTest::qWait(150);
    if (!f.win.isFullScreen())
      QSKIP("platform did not full-screen the window");
    const QPoint before = f.win.pos();
    QVERIFY(f.wm->load("Small"));
    QTest::qWait(150);
    QVERIFY(f.win.isFullScreen());
    QVERIFY(!f.win.isMaximized());
    QCOMPARE(f.win.pos(), before);
  }

  // ---- the last layout is kept (debounced) and restored at start ----------

  // (a) an edit made through the real backend is stored with no save call, and
  // a new manager on the same settings ("restart") restores it as edited.
  void editedLayoutIsDebouncedAndRestored() {
    {
      Fixture f;
      auto *b = f.wm->backend();
      f.wm->setLastDelay(50);
      f.wm->load("Fly");
      QSignalSpy saved(f.wm, &WorkspaceManager::lastSaved);
      b->floatPanel("c");
      b->setFloatGeometry("c", QRect(100, 120, 400, 300));
      b->hidePanel("b");
      QTRY_VERIFY_WITH_TIMEOUT(saved.count() >= 1, 3000);
      QTest::qWait(200); // settled: the slot holds the final layout
      QCOMPARE(storedLast(), b->saveState());
      // no persistLast() / close here: only the debounce wrote it
    }
    Fixture g;
    QVERIFY(g.wm->restoreLast());
    auto *b = g.wm->backend();
    QCOMPARE(g.wm->currentName(), QString("Fly")); // the menu tick
    QVERIFY(b->panelState("c").floating);
    QCOMPARE(b->panelState("c").floatGeometry.size(), QSize(400, 300));
    QVERIFY(!b->panelState("b").visible);
    QVERIFY(b->panelState("a").visible);
  }

  // A splitter dragged with the mouse is a layout change too (ADS has no signal
  // for it).
  void lastLayoutSeesSplitterDrag() {
    Fixture f;
    auto *b = f.wm->backend();
    f.wm->setLastDelay(50);
    f.wm->load("Fly");
    QTest::qWait(150);
    QSplitter *sp = nullptr; // one with two visible sides
    for (QSplitter *c : f.win.findChildren<QSplitter *>())
      if (c->count() > 1 && !c->sizes().contains(0))
        sp = c;
    QVERIFY(sp);
    const QByteArray beforeDrag = storedLast();
    QWidget *h = sp->handle(1);
    const QPoint c = h->rect().center();
    const QPoint d = sp->orientation() == Qt::Horizontal ? QPoint(-60, 0)
                                                         : QPoint(0, -60);
    QTest::mousePress(h, Qt::LeftButton, {}, c);
    QTest::mouseMove(h, c + d / 2);
    QTest::mouseMove(h, c + d);
    QTest::mouseRelease(h, Qt::LeftButton, {}, c + d);
    QTRY_VERIFY_WITH_TIMEOUT(storedLast() != beforeDrag, 3000);
    QCOMPARE(storedLast(), b->saveState());
  }

  // The active user view is what the menu ticks after a restart, and the edit
  // is in the last slot while the saved view itself is untouched: only Reset
  // brings the saved form back.
  void editedUserViewIsRestoredButNotOverwritten() {
    QByteArray mine;
    {
      Fixture f;
      f.wm->setLastDelay(50);
      f.wm->load("Fly");
      QVERIFY(f.wm->saveCurrentAs("Mine"));
      mine = storedState("Mine");
      f.wm->backend()->hidePanel("c");
      QSignalSpy saved(f.wm, &WorkspaceManager::lastSaved);
      QTRY_VERIFY_WITH_TIMEOUT(saved.count() >= 1, 3000);
    }
    QCOMPARE(storedState("Mine"), mine);
    Fixture g;
    QVERIFY(g.wm->restoreLast());
    QCOMPARE(g.wm->currentName(), QString("Mine"));
    QVERIFY(!g.wm->backend()->panelState("c").visible); // as edited
    QCOMPARE(storedState("Mine"), mine);
    QVERIFY(g.wm->load("Mine")); // the arrangement is remembered for it
    QVERIFY(!g.wm->backend()->panelState("c").visible);
    g.wm->resetLayout(); // the saved definition is still the original
    QVERIFY(g.wm->backend()->panelState("c").visible);
    QCOMPARE(storedState("Mine"), mine);
  }

  // (b) switching right after an edit still records it.
  void switchFlushesPendingEdit() {
    {
      Fixture f;
      f.wm->setLastDelay(60000); // the debounce can not fire in this test
      f.wm->load("Fly");
      QSignalSpy saved(f.wm, &WorkspaceManager::lastSaved);
      f.wm->backend()->hidePanel("c");
      QCOMPARE(saved.count(), 0);
      QVERIFY(f.wm->load("Sim")); // flush happens here
      QCOMPARE(saved.count(), 1);
    }
    Fixture g; // restarted before the new layout was ever recorded
    QVERIFY(g.wm->restoreLast());
    QCOMPARE(g.wm->currentName(), QString("Fly"));
    QVERIFY(!g.wm->backend()->panelState("c").visible);
  }

  // (c) applying or loading never loops: at most one record per load, then
  // quiet; a restore records nothing.
  void loadingDoesNotLoopWrite() {
    Fixture f;
    f.wm->setLastDelay(50);
    f.wm->load("Fly");
    f.wm->backend()->floatPanel("c");
    QVERIFY(f.wm->saveCurrentAs("Mine"));
    QSignalSpy saved(f.wm, &WorkspaceManager::lastSaved);
    for (int i = 0; i < 3; ++i) {
      f.wm->load("Mine");
      f.wm->load("Fly");
      f.wm->resetLayout();
    }
    QTest::qWait(400);
    const int n = saved.count();
    QVERIFY(n <= 9); // at most one record per switch (9 of them), no more
    QTest::qWait(500);
    QCOMPARE(saved.count(), n); // quiet
    f.wm->persistLast();
    QSignalSpy again(f.wm, &WorkspaceManager::lastSaved);
    QVERIFY(f.wm->restoreLast());
    QTest::qWait(400);
    QCOMPARE(again.count(), 0);
  }

  // (d) edits never change a built-in or a saved workspace.
  void editsLeaveDefinitionsAlone() {
    Fixture f;
    auto *b = f.wm->backend();
    f.wm->setLastDelay(50);
    f.wm->load("Fly");
    QVERIFY(f.wm->saveCurrentAs("Mine"));
    const QByteArray mine = storedState("Mine");
    f.wm->load("Fly");
    b->hidePanel("c");
    b->floatPanel("a");
    QTest::qWait(300);
    f.wm->load("Mine");
    b->hidePanel("a");
    QTest::qWait(300);
    f.wm->load("Sim");
    QCOMPARE(f.wm->userNames(), QStringList{"Mine"});
    QCOMPARE(storedState("Mine"), mine);
    // Fly comes back as it was arranged; the definition behind it is intact:
    // Reset gives the built-in form again.
    QVERIFY(f.wm->load("Fly"));
    QVERIFY(!b->panelState("c").visible);
    QVERIFY(b->panelState("a").floating);
    f.wm->resetLayout();
    QVERIFY(b->panelState("c").visible);
    QVERIFY(!b->panelState("a").floating);
    QCOMPARE(storedState("Mine"), mine);
  }

  // A built-in keeps the arrangement it was given when you switch away and
  // back; the other built-in is not touched by it.
  void aBuiltinKeepsItsArrangementWhenYouComeBack() {
    Fixture f;
    auto *b = f.wm->backend();
    f.wm->setLastDelay(60000);
    QVERIFY(f.wm->load("Fly"));
    b->hidePanel("c");
    b->floatPanel("a");
    QVERIFY(f.wm->load("Sim"));
    QVERIFY(b->panelState("d").visible); // Sim is its own form
    QVERIFY(b->panelState("e").visible);
    QVERIFY(!b->panelState("a").visible);
    QVERIFY(f.wm->load("Fly"));
    QCOMPARE(f.wm->currentName(), QString("Fly"));
    QVERIFY(!b->panelState("c").visible); // as arranged
    QVERIFY(b->panelState("a").floating);
    QVERIFY(!b->panelState("d").visible);
    // Back and forth again, nothing lost, nothing added.
    QVERIFY(f.wm->load("Sim"));
    QVERIFY(f.wm->load("Fly"));
    QVERIFY(!b->panelState("c").visible);
    QVERIFY(b->panelState("a").floating);
  }

  // Reset is the one way back to the built-in form, and it stays there.
  void resetForgetsTheArrangement() {
    Fixture f;
    auto *b = f.wm->backend();
    f.wm->setLastDelay(60000);
    QVERIFY(f.wm->load("Fly"));
    b->hidePanel("c");
    QVERIFY(f.wm->load("Sim"));
    QVERIFY(f.wm->load("Fly"));
    QVERIFY(!b->panelState("c").visible);
    f.wm->resetLayout();
    QVERIFY(b->panelState("c").visible);
    QVERIFY(f.wm->load("Sim"));
    QVERIFY(f.wm->load("Fly"));
    QVERIFY(b->panelState("c").visible); // not the old arrangement again
  }

  // The arrangement is remembered across a restart.
  void aBuiltinArrangementSurvivesARestart() {
    {
      Fixture f;
      f.wm->setLastDelay(60000);
      QVERIFY(f.wm->load("Fly"));
      f.wm->backend()->hidePanel("c");
      QVERIFY(f.wm->load("Sim"));
    }
    Fixture g; // a new run: no restoreLast, the switch alone brings it back
    QVERIFY(g.wm->load("Fly"));
    QVERIFY(!g.wm->backend()->panelState("c").visible);
    QVERIFY(g.wm->backend()->panelState("a").visible);
  }

  // An arrangement made from a definition a newer app has changed is not used.
  void anArrangementOfAChangedBuiltinIsIgnored() {
    {
      Fixture f;
      f.wm->setLastDelay(60000);
      QVERIFY(f.wm->load("Fly"));
      f.wm->backend()->hidePanel("c");
      QVERIFY(f.wm->load("Sim"));
    }
    using N = LayoutNode;
    QMainWindow win;
    win.resize(900, 600);
    auto *wm =
        new WorkspaceManager(&win, std::make_unique<AdsBackend>(&win), &win);
    wm->registerPanels(panels());
    wm->setBuiltins(
        {{"Fly",
          {N::split(Qt::Horizontal, {N::tabs({"a"}), N::tabs({"c", "e"})})}},
         {"Sim", {N::split(Qt::Vertical, {N::tabs({"d"}), N::tabs({"e"})})}}});
    wm->setScreenProvider([] { return QList<QRect>{QRect(0, 0, 1600, 900)}; });
    win.show();
    QVERIFY(wm->load("Fly"));
    QVERIFY(wm->backend()
                ->panelState("c")
                .visible); // the new form, not the old edit
    QVERIFY(wm->backend()->panelState("e").visible);
  }

  // Reset from a saved workspace brings back how it was saved and does not
  // delete the arrangement a built-in remembers.
  void resetFromASavedWorkspaceKeepsABuiltinsArrangement() {
    Fixture f;
    auto *b = f.wm->backend();
    f.wm->setLastDelay(60000);
    QVERIFY(f.wm->load("Fly"));
    QVERIFY(f.wm->saveCurrentAs("Mine"));
    QVERIFY(f.wm->load("Fly"));
    b->hidePanel("c"); // Fly, arranged
    QVERIFY(f.wm->load("Mine"));
    b->hidePanel("a");
    f.wm->resetLayout(); // from a saved workspace: as it was saved
    QCOMPARE(f.wm->currentName(), QString("Mine"));
    QVERIFY(b->panelState("a").visible);
    QVERIFY(f.wm->load("Sim"));
    QVERIFY(f.wm->load("Fly"));
    QVERIFY(!b->panelState("c").visible); // Fly's arrangement is still there
  }

  // A saved workspace keeps the arrangement it was given when you switch away
  // and back; what was saved is not rewritten.
  void aSavedWorkspaceKeepsItsArrangementWhenYouComeBack() {
    Fixture f;
    auto *b = f.wm->backend();
    f.wm->setLastDelay(60000);
    QVERIFY(f.wm->load("Fly"));
    QVERIFY(f.wm->saveCurrentAs("Mine"));
    const QByteArray saved = storedState("Mine");
    b->hidePanel("c");
    b->floatPanel("a");
    QVERIFY(f.wm->load("Sim"));
    QVERIFY(f.wm->load("Mine"));
    QVERIFY(!b->panelState("c").visible);
    QVERIFY(b->panelState("a").floating);
    QCOMPARE(storedState("Mine"), saved);
    QCOMPARE(f.wm->currentName(), QString("Mine"));
  }

  // Reset returns a saved workspace to how it was saved, and stays there.
  void resetReturnsASavedWorkspaceToHowItWasSaved() {
    Fixture f;
    auto *b = f.wm->backend();
    f.wm->setLastDelay(60000);
    QVERIFY(f.wm->load("Fly"));
    QVERIFY(f.wm->saveCurrentAs("Mine"));
    const QByteArray saved = storedState("Mine");
    b->hidePanel("c");
    QVERIFY(f.wm->load("Sim"));
    QVERIFY(f.wm->load("Mine"));
    QVERIFY(!b->panelState("c").visible);
    f.wm->resetLayout();
    QCOMPARE(f.wm->currentName(), QString("Mine"));
    QVERIFY(b->panelState("c").visible);
    QVERIFY(f.wm->load("Sim"));
    QVERIFY(f.wm->load("Mine"));
    QVERIFY(b->panelState("c").visible); // the remembered copy is gone
    QCOMPARE(storedState("Mine"), saved);
  }

  void aSavedArrangementSurvivesARestart() {
    {
      Fixture f;
      f.wm->setLastDelay(60000);
      QVERIFY(f.wm->load("Fly"));
      QVERIFY(f.wm->saveCurrentAs("Mine"));
      f.wm->backend()->hidePanel("c");
      QVERIFY(f.wm->load("Sim"));
    }
    Fixture g;
    QVERIFY(g.wm->load("Mine"));
    QVERIFY(!g.wm->backend()->panelState("c").visible);
  }

  // Saving again under the same name makes what is on screen the definition:
  // an older arrangement of it is not used.
  void savingAgainReplacesTheRememberedArrangement() {
    Fixture f;
    auto *b = f.wm->backend();
    f.wm->setLastDelay(60000);
    QVERIFY(f.wm->load("Fly"));
    QVERIFY(f.wm->saveCurrentAs("Mine"));
    b->hidePanel("c");
    QVERIFY(f.wm->load("Sim"));
    QVERIFY(f.wm->load("Mine")); // c hidden, remembered
    b->showPanel("c");
    b->hidePanel("a");
    QVERIFY(f.wm->saveCurrentAs("Mine")); // now a hidden, c shown, is the saved
    QVERIFY(f.wm->load("Sim"));
    QVERIFY(f.wm->load("Mine"));
    QVERIFY(b->panelState("c").visible);
    QVERIFY(!b->panelState("a").visible);
  }

  void renamingASavedWorkspaceKeepsItsArrangement() {
    Fixture f;
    auto *b = f.wm->backend();
    f.wm->setLastDelay(60000);
    QVERIFY(f.wm->load("Fly"));
    QVERIFY(f.wm->saveCurrentAs("Mine"));
    b->hidePanel("c");
    QVERIFY(f.wm->load("Sim"));
    QVERIFY(f.wm->rename("Mine", "Theirs"));
    QVERIFY(f.wm->load("Theirs"));
    QVERIFY(!b->panelState("c").visible);
    f.wm->resetLayout();
    QVERIFY(b->panelState("c").visible);
  }

  void deletingASavedWorkspaceDropsItsArrangement() {
    Fixture f;
    auto *b = f.wm->backend();
    f.wm->setLastDelay(60000);
    QVERIFY(f.wm->load("Fly"));
    QVERIFY(f.wm->saveCurrentAs("Mine"));
    b->hidePanel("c");
    QVERIFY(f.wm->load("Sim"));
    QVERIFY(f.wm->remove("Mine"));
    // Nothing of it is kept.
    QSettings q;
    q.beginGroup("workspaces/edit");
    for (const QString &g : q.childGroups())
      QVERIFY2(q.value(g + "/name").toString() != "Mine",
               "a remembered arrangement of a deleted workspace is kept");
    q.endGroup();
    // A workspace saved later under the same name does not inherit it.
    QVERIFY(f.wm->load("Fly"));
    QVERIFY(f.wm->saveCurrentAs("Mine"));
    QVERIFY(f.wm->load("Sim"));
    QVERIFY(f.wm->load("Mine"));
    QVERIFY(b->panelState("c").visible);
  }

  // (e) a last layout that cannot be used falls back to the default.
  void unusableLastFallsBackToDefault() {
    {
      Fixture f; // a layout naming a panel the next run does not have
      f.wm->backend()->addPanel("zz", "ZZ", new QLabel("zz"));
      f.wm->load("Sim");
      f.wm->backend()->showPanel("zz");
      f.wm->persistLast();
    }
    {
      Fixture g;
      QSignalSpy failed(g.wm, &WorkspaceManager::loadFailed);
      QVERIFY(!g.wm->restoreLast());
      QCOMPARE(failed.count(), 1);
      QCOMPARE(g.wm->currentName(), QString("Fly"));
      QVERIFY(g.wm->backend()->panelState("a").visible);
    }
    QSettings q; // corrupt bytes
    q.setValue("workspaces/last/state", QByteArray("garbage"));
    q.sync();
    Fixture h;
    QVERIFY(!h.wm->restoreLast());
    QCOMPARE(h.wm->currentName(), QString("Fly"));
  }

  // (f) a failed (empty) capture is never stored.
  void emptyCaptureIsNeverSaved() {
    QMainWindow win;
    win.resize(900, 600);
    auto be = std::make_unique<FlakyBackend>(&win);
    FlakyBackend *fb = be.get();
    auto *wm = new WorkspaceManager(&win, std::move(be), &win);
    wm->registerPanels(panels());
    wm->setBuiltins(builtins());
    wm->setScreenProvider([] { return QList<QRect>{QRect(0, 0, 1600, 900)}; });
    wm->setLastDelay(50);
    win.show();
    wm->load("Fly");
    wm->persistLast();
    const QByteArray last = storedLast();
    QVERIFY(!last.isEmpty());
    QSignalSpy saved(wm, &WorkspaceManager::lastSaved);
    fb->empty = true;
    fb->hidePanel("c");
    QTest::qWait(300);
    wm->flushLast();
    wm->load("Sim");
    wm->persistLast();
    QCOMPARE(saved.count(), 0);
    QCOMPARE(storedLast(), last);
  }
};

QTEST_MAIN(TstWorkspaceManager)
#include "tst_workspace_manager.moc"
