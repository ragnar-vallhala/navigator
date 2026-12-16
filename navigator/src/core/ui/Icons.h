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

#include "core/Theme.h"

#include <QByteArray>
#include <QColor>
#include <QIcon>
#include <QPainterPath>
#include <QPixmap>
#include <QString>
#include <QVector>

// Navigator's icon library. One SVG per icon in navigator/resources/icons/
// (see the README there), tinted from the theme and drawn as vectors at
// whatever size and device pixel ratio is asked for. No QtSvg: Icons.cpp reads
// the small SVG subset the files use.
//
// To add an icon: drop <name>.svg in that folder and add one line below.
// (Control and Calib are shorter than their file names: MainWindow's menu code
// already used them.)

#define NAVIGATOR_ICON_LIST(X)                                                 \
  X(Dashboard, "dashboard")                                                    \
  X(Fly, "fly")                                                                \
  X(Tune, "tune")                                                              \
  X(Debug, "debug")                                                            \
  X(Sim, "sim")                                                                \
  X(Rc, "rc")                                                                  \
  X(Motors, "motors")                                                          \
  X(Control, "control-loop")                                                   \
  X(Packets, "packets")                                                        \
  X(Perf, "perf")                                                              \
  X(Attitude, "attitude")                                                      \
  X(Imu, "imu")                                                                \
  X(Logs, "logs")                                                              \
  X(Calib, "calibration")                                                      \
  X(Map, "map")                                                                \
  X(Preflight, "preflight")                                                    \
  X(Failsafe, "failsafe")                                                      \
  X(GyroNotch, "gyro-notch")                                                   \
  X(Parameters, "parameters")                                                  \
  X(Settings, "settings")                                                      \
  X(Vehicle, "vehicle")                                                        \
  X(World, "world")                                                            \
  X(Autotune, "autotune")                                                      \
  X(Sensors, "sensors")                                                        \
  X(Streams, "streams")                                                        \
  X(Link, "link")                                                              \
  X(Display, "display")                                                        \
  X(Plots, "plots")                                                            \
  X(Logging, "logging")                                                        \
  X(Alerts, "alerts")                                                          \
  X(Advanced, "advanced")                                                      \
  X(Arm, "arm")                                                                \
  X(Disarm, "disarm")                                                          \
  X(Connect, "connect")                                                        \
  X(Disconnect, "disconnect")                                                  \
  X(Serial, "serial")                                                          \
  X(Wifi, "wifi")                                                              \
  X(Refresh, "refresh")                                                        \
  X(Live, "live")                                                              \
  X(FolderOpen, "folder-open")                                                 \
  X(Recent, "recent")                                                          \
  X(OpenLast, "open-last")                                                     \
  X(Export, "export")                                                          \
  X(Import, "import")                                                          \
  X(Upload, "upload")                                                          \
  X(Download, "download")                                                      \
  X(Save, "save")                                                              \
  X(Trash, "trash")                                                            \
  X(Clear, "clear")                                                            \
  X(Copy, "copy")                                                              \
  X(Rename, "rename")                                                          \
  X(Attach, "attach")                                                          \
  X(Exit, "exit")                                                              \
  X(Reset, "reset")                                                            \
  X(Fullscreen, "fullscreen")                                                  \
  X(FullscreenExit, "fullscreen-exit")                                         \
  X(Layout, "layout")                                                          \
  X(Help, "help")                                                              \
  X(Keyboard, "keyboard")                                                      \
  X(Info, "info")                                                              \
  X(CommandPalette, "command-palette")                                         \
  X(RecentViews, "recent-views")                                               \
  X(Play, "play")                                                              \
  X(Pause, "pause")                                                            \
  X(Stop, "stop")                                                              \
  X(StepBack, "step-back")                                                     \
  X(StepForward, "step-forward")                                               \
  X(SkipStart, "skip-start")                                                   \
  X(SkipEnd, "skip-end")                                                       \
  X(Loop, "loop")                                                              \
  X(Check, "check")                                                            \
  X(Close, "close")                                                            \
  X(Plus, "plus")                                                              \
  X(Minus, "minus")                                                            \
  X(Warning, "warning")                                                        \
  X(Search, "search")                                                          \
  X(Undo, "undo")                                                              \
  X(Dice, "dice")                                                              \
  X(ChevronDown, "chevron-down")                                               \
  X(Marker, "marker")                                                          \
  X(Layers, "layers")                                                          \
  X(Hillshade, "hillshade")                                                    \
  X(Locate, "locate")                                                          \
  X(Cloud, "cloud")

namespace ui {

enum class Icon {
#define NAVIGATOR_ICON_ENUM(id, name) id,
  NAVIGATOR_ICON_LIST(NAVIGATOR_ICON_ENUM)
#undef NAVIGATOR_ICON_ENUM
};

// Colours per widget state. `selected` covers QIcon::Selected and
// QIcon::Active (the hovered or current item), `on` a checked entry or button;
// unset means `normal`.
struct IconTint {
  QColor normal = Theme::kTextMuted;
  QColor disabled = Theme::kTextDim;
  QColor selected;
  QColor on;
};

// One drawn element of an icon, in the 24x24 grid. Every shape is stroked;
// `filled` ones are filled with the same colour too.
struct IconShape {
  QPainterPath path;
  bool filled = false;
};

QVector<Icon> allIcons();
// File name without ".svg", e.g. "folder-open".
QString iconName(Icon id);

// For a QAction, a button or a model's decoration role.
QIcon icon(Icon id, const IconTint &tint = {});
// For a QLabel: `px` logical pixels at the given device pixel ratio.
QPixmap iconPixmap(Icon id, const QColor &colour, int px, qreal dpr = 1.0);

// The shapes of one SVG file. Empty, with `error` set, when the data uses
// anything outside the supported subset.
QVector<IconShape> parseIconSvg(const QByteArray &svg, QString *error);

} // namespace ui
