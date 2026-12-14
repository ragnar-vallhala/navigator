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
#include "Logger.h"
#include "DockShell.h"
#include "MainWindow.h"
#include "ScreenGrab.h"
#include "WorkspaceManager.h"
#include "Theme.h"
#include "WheelGuard.h"
#ifdef NAVIGATOR_HAS_SITL
#include "../vsim/SimPaths.h"
#include "../vsim/SimWorker.h"
#endif
#include <QApplication>
#include <QTextStream>
#include <QSettings>
#include <QStandardPaths>
#include <QTemporaryDir>
#include <QSurfaceFormat>

// The release version, set once in project(Navigator VERSION ...).
#ifndef NAVIGATOR_VERSION
#define NAVIGATOR_VERSION "dev"
#endif

int main(int argc, char *argv[]) {
  // Request OpenGL 4.6 Core (with a graceful drop to whatever the driver gives).
  // 4.3+ unlocks compute shaders + indirect draw, which the optional GPU grass
  // uses (NAVIGATOR_SIM_GRASS, off by default); the rest of the renderer is
  // 3.3-core code that runs unchanged on a 4.x core context.
  QSurfaceFormat fmt;
#ifdef Q_OS_MACOS
  // macOS stops at OpenGL 4.1 core and has no compute shaders or indirect draw;
  // the renderer's 3.3-core code runs unchanged on it.
  fmt.setVersion(4, 1);
#else
  fmt.setVersion(4, 6);
#endif
  fmt.setProfile(QSurfaceFormat::CoreProfile);
  fmt.setSamples(4); // MSAA
  QSurfaceFormat::setDefaultFormat(fmt);

  QApplication app(argc, argv);
  app.setApplicationName("Vayu GCS");
  app.setApplicationVersion(QStringLiteral(NAVIGATOR_VERSION));
  app.setOrganizationName("Vayu");
  // --grab never touches the real profile: settings go to a throwaway ini
  // file and the app's data, cache and log folders to the test-mode ones
  // (QSettings on macOS would otherwise write the user's own preferences,
  // whatever HOME says). The run also starts as a first launch, so the picture
  // does not depend on what a previous run left behind.
  const screengrab::Options grab = screengrab::parse(app.arguments());
  if (!grab.error.isEmpty()) {
    QTextStream(stderr) << "Navigator: " << grab.error << "\n";
    return 2;
  }
  QTemporaryDir grabProfile;
  if (grab.requested()) {
    QStandardPaths::setTestModeEnabled(true);
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope,
                       grabProfile.path());
  }
  // A true first launch: no settings of any kind yet. Read here, before any
  // window exists and writes one; the Simulator page opens on a preset then.
  app.setProperty("vayu.freshInstall", QSettings().allKeys().isEmpty());

  // Use Qt's own file dialogs, never the platform/portal native ones: the native
  // GTK/xdg-desktop-portal chooser hangs the event loop on this setup (every
  // Open/Save/Export froze the app). Qt's widget dialog runs in our own loop and
  // works. Applies to every QFileDialog/QColorDialog/QFontDialog app-wide.
  QApplication::setAttribute(Qt::AA_DontUseNativeDialogs);

  // Stop the mouse wheel from silently editing spin boxes / combos while the
  // user is just scrolling a panel. Values change via the up/down buttons or
  // typing instead. (Filter is owned by `app` and lives for the whole run.)
  app.installEventFilter(new ui::WheelGuard(&app));

  // Apply the single source-of-truth dark theme + palette. Every
  // per-widget styling decision should reference Theme.h or the qss
  // bundled in resources/styles/dark.qss; avoid inline setStyleSheet.
  Theme::apply();

  // Bring the persistent file logger up before any widget is
  // constructed so the LogPanel's initial messages get teed to disk.
  // Defaults are sensible (AppDataLocation/logs, 5 MB rotation,
  // 10 files retained); override via Logger::init({...}) if needed.
  Logger::init();

#ifdef NAVIGATOR_HAS_SITL
  // World blobs and export temp files (vsim_world*.bin, vsim_world*.bin.N.tmp)
  // a crashed or killed run left behind. Only files untouched for 10 minutes
  // (an export is seconds old) and not mapped by a live engine are removed.
  vsim::sweepStaleWorldTmp(vsim::worldTmpDir(), 600);
#endif

  int rc = 0;
  {
    MainWindow w;
    w.show();
    // Failure until the grab has been written: closing the window first, or a
    // timer that never fires, must not read as success.
    int grabRc = 3;
    bool runLoop = true;
    if (grab.requested()) {
      if (!grab.workspace.isEmpty()) {
        auto *shell = w.findChild<DockShell *>();
        ws::WorkspaceManager *wm = shell ? shell->workspaces() : nullptr;
        if (!wm || !wm->load(grab.workspace)) {
          QTextStream(stderr)
              << "Navigator: no workspace '" << grab.workspace
              << "' (have: " << (wm ? wm->builtinNames().join(", ") : QString())
              << ")\n";
          grabRc = 2;
          runLoop = false;
        }
      }
      if (runLoop)
        screengrab::schedule(&w, grab, &grabRc);
    }
    if (runLoop)
      rc = app.exec();
    if (grab.requested()) {
      // The normal close stops the window's worker threads; a refused
      // workspace name never ran the loop, and destroying the window with a
      // thread still running aborts.
      w.close();
      rc = grabRc;
    }
  } // the window (and any simulator worker it owns) is gone here
#ifdef NAVIGATOR_HAS_SITL
  // Then the engine's own threads, before the process tears the module down.
  vsim::SimWorker::shutdownEngine();
#endif
  Logger::shutdown();
  return rc;
}
