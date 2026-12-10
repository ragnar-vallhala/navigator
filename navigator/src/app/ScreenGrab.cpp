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
#include "ScreenGrab.h"

#include <cmath>
#include <QApplication>
#include <QDebug>
#include <QGuiApplication>
#include <QOpenGLWidget>
#include <QOpenGLWindow>
#include <QPainter>
#include <QRegion>
#include <QTimer>
#include <QWidget>
#include <QWindow>

namespace screengrab {

Options parse(const QStringList &args) {
  Options o;
  for (int i = 1; i < args.size(); ++i) {
    const QString &a = args[i];
    if (a == QLatin1String("--grab") || a == QLatin1String("--grab-after") ||
        a == QLatin1String("--grab-workspace")) {
      if (i + 1 >= args.size()) {
        o.error = QStringLiteral("%1 needs a value").arg(a);
        return o;
      }
      const QString &v = args[++i];
      if (a == QLatin1String("--grab")) {
        o.file = v;
      } else if (a == QLatin1String("--grab-workspace")) {
        o.workspace = v;
      } else {
        bool ok = false;
        const double s = v.toDouble(&ok);
        if (!ok || s < 0. || s > 600.) {
          o.error =
              QStringLiteral("--grab-after wants 0..600 seconds, got '%1'")
                  .arg(v);
          return o;
        }
        o.afterSec = s;
      }
    }
  }
  return o;
}

namespace {
// A framebuffer grab carries the window's device pixel ratio; the painter here
// works in device pixels, so size it to `px` and drop the ratio (left in, the
// view is drawn 1/dpr too small on a Retina display).
QImage inPixels(const QImage &fb, const QSize &px) {
  QImage out = fb.scaled(px, Qt::IgnoreAspectRatio, Qt::SmoothTransformation);
  out.setDevicePixelRatio(1.);
  return out;
}

// `w`'s visible part (not scrolled out of, nor covered by a widget above it) in
// `window`'s device pixels: what a GL view may paint over the grab.
QRegion visibleInWindow(const QWidget *w, const QWidget *window, qreal dpr) {
  const QPoint at = w->mapTo(window, QPoint(0, 0));
  QRegion out;
  for (const QRect &r : w->visibleRegion())
    out +=
        QRect(QPoint(int((at.x() + r.x()) * dpr), int((at.y() + r.y()) * dpr)),
              QSize(int(std::lround(r.width() * dpr)),
                    int(std::lround(r.height() * dpr))));
  return out;
}

// The widget that hosts `win` (QWidget::createWindowContainer): the one of the
// container class whose rectangle in `window` is the native window's.
const QWidget *containerOf(const QWindow *win, const QWidget *window,
                           const QPoint &winAt) {
  const auto kids = window->findChildren<QWidget *>();
  for (const QWidget *k : kids) {
    if (qstrcmp(k->metaObject()->className(), "QWindowContainer") != 0)
      continue;
    if (k->mapTo(window, QPoint(0, 0)) == winAt && k->size() == win->size())
      return k;
  }
  return nullptr;
}
} // namespace

QImage render(QWidget *window) {
  QImage img = window->grab().toImage().convertToFormat(QImage::Format_ARGB32);
  QPainter p(&img);
  const qreal dpr = window->devicePixelRatioF();
  p.scale(1. / dpr, 1. / dpr);
  const auto gl = window->findChildren<QOpenGLWidget *>();
  for (QOpenGLWidget *w : gl) {
    if (!w->isVisibleTo(window) || w->width() <= 0 || w->height() <= 0)
      continue;
    const QImage fb = w->grabFramebuffer();
    if (fb.isNull())
      continue;
    // Keep the view to what is actually visible of it.
    const QPoint at = w->mapTo(window, QPoint(0, 0));
    p.save();
    p.setClipRegion(visibleInWindow(w, window, dpr));
    p.drawImage(QPointF(at.x() * dpr, at.y() * dpr),
                inPixels(fb, w->size() * dpr));
    p.restore();
  }
  // A QOpenGLWindow embedded with QWidget::createWindowContainer (the 3D sim
  // view) is a native window of its own: neither grab() nor the widget pass
  // above reaches it, so it is blank in the picture. Paint each visible one
  // from its own framebuffer, at its place in the window.
  if (QWindow *top = window->windowHandle()) {
    const QPoint topAt = top->mapToGlobal(QPoint(0, 0));
    const auto wins = QGuiApplication::allWindows();
    for (QWindow *qw : wins) {
      auto *glw = qobject_cast<QOpenGLWindow *>(qw);
      if (!glw || glw == top || !glw->isVisible() || glw->width() <= 0 ||
          glw->height() <= 0)
        continue;
      const QImage fb = glw->grabFramebuffer();
      if (fb.isNull())
        continue;
      const QPoint at = glw->mapToGlobal(QPoint(0, 0)) - topAt;
      p.save();
      if (const QWidget *box = containerOf(glw, window, at))
        p.setClipRegion(visibleInWindow(box, window, dpr));
      else
        p.setClipRect(
            QRectF(0, 0, window->width() * dpr, window->height() * dpr));
      p.drawImage(QPointF(at.x() * dpr, at.y() * dpr),
                  inPixels(fb, glw->size() * dpr));
      p.restore();
    }
  }
  p.end();
  img.setDevicePixelRatio(dpr);
  return img;
}

void schedule(QWidget *window, const Options &opt, int *rc) {
  QTimer::singleShot(int(opt.afterSec * 1000.), window, [window, opt, rc] {
    const QImage img = render(window);
    const bool ok = !img.isNull() && img.save(opt.file, "PNG");
    qInfo().noquote() << (ok ? "grab: wrote" : "grab: FAILED to write")
                      << opt.file << img.width() << "x" << img.height();
    if (rc)
      *rc = ok ? 0 : 3;
    QApplication::quit();
  });
}

} // namespace screengrab
