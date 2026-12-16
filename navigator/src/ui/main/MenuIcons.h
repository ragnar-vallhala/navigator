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
#pragma once

#include "DockPanelIds.h"
#include "core/CommandRegistry.h"
#include "core/ui/Icons.h"

#include <QAction>
#include <QIcon>
#include <QString>

// Which library icon each menu entry carries: commands by command id,
// workspaces by name, panels and panel groups by dock id.
namespace menuicons {

// Checked entries (the current workspace, an open panel) take the accent.
inline QIcon entry(ui::Icon id) {
  return ui::icon(id, {Theme::kTextMuted, Theme::kTextDim, {}, Theme::kAccent});
}

inline QIcon workspace(const QString &name) {
  static const struct {
    const char *name;
    ui::Icon icon;
  } kBuiltins[] = {{"Fly", ui::Icon::Fly},
                   {"Tune", ui::Icon::Tune},
                   {"Debug link", ui::Icon::Debug},
                   {"Sim", ui::Icon::Sim},
                   {"RC channels", ui::Icon::Rc},
                   {"Motors", ui::Icon::Motors},
                   {"Control loop", ui::Icon::Control},
                   {"Packets", ui::Icon::Packets},
                   {"Kernel perf", ui::Icon::Perf}};
  for (const auto &b : kBuiltins)
    if (name == QLatin1String(b.name))
      return entry(b.icon);
  return entry(ui::Icon::Layout); // a layout the user saved
}

inline QIcon panel(const QString &id) {
  static const struct {
    const char *id;
    ui::Icon icon;
  } kPanels[] = {{dockpanel::kView3d, ui::Icon::Attitude},
                 {dockpanel::kImu, ui::Icon::Imu},
                 {dockpanel::kLogs, ui::Icon::Logs},
                 {dockpanel::kRc, ui::Icon::Rc},
                 {dockpanel::kPackets, ui::Icon::Packets},
                 {dockpanel::kCalibration, ui::Icon::Calib},
                 {dockpanel::kMotors, ui::Icon::Motors},
                 {dockpanel::kMap, ui::Icon::Map},
                 {dockpanel::kPreflight, ui::Icon::Preflight},
                 {dockpanel::kFailsafes, ui::Icon::Failsafe},
                 {dockpanel::kControlLoop, ui::Icon::Control},
                 {dockpanel::kGyroNotch, ui::Icon::GyroNotch},
                 {dockpanel::kParams, ui::Icon::Parameters},
                 {dockpanel::kPerf, ui::Icon::Perf},
                 {dockpanel::kSim, ui::Icon::Sim},
                 {dockpanel::kSettings, ui::Icon::Settings}};
  for (const auto &p : kPanels)
    if (id == QLatin1String(p.id))
      return entry(p.icon);
  return {};
}

inline QIcon panelGroup(const QString &id) {
  if (id == QLatin1String("flight"))
    return entry(ui::Icon::Fly);
  if (id == QLatin1String("sensors"))
    return entry(ui::Icon::Sensors);
  if (id == QLatin1String("tuning"))
    return entry(ui::Icon::Tune);
  if (id == QLatin1String("debug"))
    return entry(ui::Icon::Debug);
  if (id == QLatin1String("simulation"))
    return entry(ui::Icon::Sim);
  return entry(ui::Icon::Dashboard);
}

// Call once every command is registered. "view.settings" has no icon on
// purpose: it sits in the menu bar, where an icon would replace the word.
inline void applyToCommands(const CommandRegistry &commands) {
  static const struct {
    const char *id;
    ui::Icon icon;
  } kCommands[] = {{"link.toggle", ui::Icon::Connect},
                   {"replay.open", ui::Icon::FolderOpen},
                   {"replay.openLast", ui::Icon::OpenLast},
                   {"log.export", ui::Icon::Export},
                   {"log.clear", ui::Icon::Clear},
                   {"app.exit", ui::Icon::Exit},
                   {"flight.arm", ui::Icon::Arm},
                   {"flight.disarm", ui::Icon::Disarm},
                   {"nav.calibration", ui::Icon::Calib},
                   {"nav.gyronotch", ui::Icon::GyroNotch},
                   {"tools.resetFirmwareSettings", ui::Icon::Reset},
                   {"window.fullscreen", ui::Icon::Fullscreen},
                   {"window.resetLayout", ui::Icon::Layout},
                   {"help.docs", ui::Icon::Help},
                   {"help.shortcuts", ui::Icon::Keyboard},
                   {"help.about", ui::Icon::Info},
                   {"command.palette", ui::Icon::CommandPalette},
                   {"view.recent", ui::Icon::RecentViews}};
  for (const auto &c : kCommands)
    if (QAction *a = commands.action(QLatin1String(c.id)))
      a->setIcon(entry(c.icon));
}

} // namespace menuicons
