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
#include <QImage>
#include <QString>
#include <QStringList>

class QWidget;

namespace screengrab {

// `--grab <file.png> [--grab-after <seconds>] [--grab-workspace <name>]`: the
// app renders its own window to a PNG after a delay and quits, optionally
// after switching to a built-in workspace (Flight, Sim, ...). It draws only what the app itself paints,
// so it needs no screen-recording permission on any platform, and gives CI a
// rendering check that works the same on Linux, Windows and macOS.
struct Options {
  QString file;         // empty: not asked for
  double afterSec = 3.; // time to let the first frames render
  QString workspace;    // built-in workspace to show first; empty: the default
  QString error;        // set when the arguments are malformed
  bool requested() const { return !file.isEmpty(); }
};

// `args` is QCoreApplication::arguments() (program name first). Unknown
// arguments are left alone.
Options parse(const QStringList &args);

// The window as drawn: QWidget::grab(), with every visible QOpenGLWidget and
// every embedded QOpenGLWindow (the 3D sim view, hosted by a window container)
// then painted from its own framebuffer on top, because grab() shows a GL view
// black on some platforms and never reaches an embedded native window.
QImage render(QWidget *window);

// After `opt.afterSec`, render `window`, save the PNG and quit the event loop.
// The exit code (read from `*rc` once the loop returns) is 0 for a saved file,
// 3 when the image is empty or cannot be written.
void schedule(QWidget *window, const Options &opt, int *rc);

} // namespace screengrab
