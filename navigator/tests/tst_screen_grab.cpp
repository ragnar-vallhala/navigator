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

#include <QApplication>
#include <QColor>
#include <QFile>
#include <QGuiApplication>
#include <QImage>
#include <QOpenGLFunctions>
#include <QOpenGLWidget>
#include <QOpenGLWindow>
#include <QTemporaryDir>
#include <QTest>
#include <QVBoxLayout>
#include <QWidget>

using namespace screengrab;

namespace {
// A GL view that clears to one colour: what the grab must carry across.
class FlatGl : public QOpenGLWidget, protected QOpenGLFunctions {
public:
  using QOpenGLWidget::QOpenGLWidget;

protected:
  void initializeGL() override { initializeOpenGLFunctions(); }
  void paintGL() override {
    glClearColor(1.f, 0.f, 1.f, 1.f);
    glClear(GL_COLOR_BUFFER_BIT);
  }
};

// The same, as a QOpenGLWindow: the sim's 3D view is one, embedded in a widget
// layout through a window container.
class FlatGlWindow : public QOpenGLWindow, protected QOpenGLFunctions {
protected:
  void initializeGL() override { initializeOpenGLFunctions(); }
  void paintGL() override {
    glClearColor(0.f, 1.f, 1.f, 1.f);
    glClear(GL_COLOR_BUFFER_BIT);
  }
};
} // namespace

class TstScreenGrab : public QObject {
  Q_OBJECT
private slots:
  void noArgumentsMeansNoGrab() {
    const Options o = parse({"Navigator"});
    QVERIFY(!o.requested());
    QVERIFY(o.error.isEmpty());
  }
  void fileAndDelayAreRead() {
    const Options o =
        parse({"Navigator", "--grab", "a.png", "--grab-after", "1.5"});
    QVERIFY(o.requested());
    QCOMPARE(o.file, QStringLiteral("a.png"));
    QCOMPARE(o.afterSec, 1.5);
    QVERIFY(o.error.isEmpty());
  }
  void aWorkspaceCanBeNamed() {
    const Options o =
        parse({"Navigator", "--grab", "a.png", "--grab-workspace", "Sim"});
    QVERIFY(o.error.isEmpty());
    QCOMPARE(o.workspace, QStringLiteral("Sim"));
    QVERIFY(parse({"Navigator", "--grab", "a.png"}).workspace.isEmpty());
    QVERIFY(!parse({"Navigator", "--grab", "a.png", "--grab-workspace"})
                 .error.isEmpty());
  }
  void theDelayDefaultsToThreeSeconds() {
    QCOMPARE(parse({"Navigator", "--grab", "a.png"}).afterSec, 3.);
  }
  void otherArgumentsAreLeftAlone() {
    const Options o =
        parse({"Navigator", "-platform", "offscreen", "--grab", "a.png"});
    QVERIFY(o.error.isEmpty());
    QCOMPARE(o.file, QStringLiteral("a.png"));
  }
  void aMissingValueIsAnError() {
    QVERIFY(!parse({"Navigator", "--grab"}).error.isEmpty());
    QVERIFY(!parse({"Navigator", "--grab", "a.png", "--grab-after"})
                 .error.isEmpty());
  }
  void aBadDelayIsAnError() {
    QVERIFY(!parse({"Navigator", "--grab", "a.png", "--grab-after", "soon"})
                 .error.isEmpty());
    QVERIFY(!parse({"Navigator", "--grab", "a.png", "--grab-after", "-1"})
                 .error.isEmpty());
    QVERIFY(!parse({"Navigator", "--grab", "a.png", "--grab-after", "9999"})
                 .error.isEmpty());
  }
  void renderShowsWhatTheWindowPaints() {
    QWidget w;
    w.setStyleSheet("QWidget#top { background: #ff0000; }");
    w.setObjectName("top");
    w.resize(120, 80);
    w.show();
    const QImage img = render(&w);
    QVERIFY(!img.isNull());
    QCOMPARE(img.size() / img.devicePixelRatio(), QSizeF(120, 80).toSize());
    QCOMPARE(img.pixelColor(10, 10), QColor(255, 0, 0));
  }
  // The reason the GL views are painted from their own framebuffers: a view
  // must not come out black. Needs a real GL context, so it is skipped on the
  // offscreen platform and runs on a developer machine and under xcb.
  void renderCarriesAnOpenGLView() {
    // ctest runs on the offscreen platform, which has no GL: creating the view
    // there crashes rather than failing, so do not get that far.
    if (QGuiApplication::platformName() == QLatin1String("offscreen"))
      QSKIP("the offscreen platform has no OpenGL");
    QWidget w;
    w.resize(160, 120);
    auto *gl = new FlatGl(&w);
    gl->setGeometry(20, 20, 100, 60);
    w.show();
    QTest::qWait(400);
    if (!gl->context() || !gl->context()->isValid())
      QSKIP("no OpenGL context on this platform");
    const QImage img = render(&w);
    const qreal dpr = img.devicePixelRatio();
    QCOMPARE(img.pixelColor(int(60 * dpr), int(50 * dpr)), QColor(255, 0, 255));
    // The far corner of the view too: a view drawn too small stops short.
    QCOMPARE(img.pixelColor(int(115 * dpr), int(75 * dpr)),
             QColor(255, 0, 255));
    // Outside the view the window shows through.
    QVERIFY(img.pixelColor(int(5 * dpr), int(5 * dpr)) != QColor(255, 0, 255));
  }
  void renderCarriesAnEmbeddedOpenGLWindow() {
    if (QGuiApplication::platformName() == QLatin1String("offscreen"))
      QSKIP("the offscreen platform has no OpenGL");
    QWidget w;
    w.resize(160, 120);
    auto *glw = new FlatGlWindow;
    QWidget *box = QWidget::createWindowContainer(glw, &w);
    box->setGeometry(20, 20, 100, 60);
    w.show();
    QTest::qWait(600);
    if (!glw->context() || !glw->context()->isValid())
      QSKIP("no OpenGL context on this platform");
    const QImage img = render(&w);
    const qreal dpr = img.devicePixelRatio();
    QCOMPARE(img.pixelColor(int(60 * dpr), int(50 * dpr)), QColor(0, 255, 255));
    QCOMPARE(img.pixelColor(int(115 * dpr), int(75 * dpr)),
             QColor(0, 255, 255));
    QVERIFY(img.pixelColor(int(5 * dpr), int(5 * dpr)) != QColor(0, 255, 255));
  }
  void scheduleWritesThePngAndQuits() {
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    QWidget w;
    w.setStyleSheet("QWidget#top { background: #00ff00; }");
    w.setObjectName("top");
    w.resize(64, 48);
    w.show();
    Options o;
    o.file = dir.filePath("out.png");
    o.afterSec = 0.05;
    int rc = 3;
    schedule(&w, o, &rc);
    QTRY_VERIFY_WITH_TIMEOUT(QFile::exists(o.file), 5000);
    QCOMPARE(rc, 0);
    QImage img(o.file);
    QVERIFY(!img.isNull());
    QCOMPARE(img.pixelColor(5, 5), QColor(0, 255, 0));
  }
  void anUnwritablePathIsReported() {
    QWidget w;
    w.resize(32, 32);
    w.show();
    Options o;
    o.file = "/nonexistent-dir-for-test/out.png";
    o.afterSec = 0.05;
    int rc = 0;
    schedule(&w, o, &rc);
    QTRY_COMPARE_WITH_TIMEOUT(rc, 3, 5000);
  }
};

// Run at a device pixel ratio of 2, like a Retina display: that is where a
// picture drawn at the wrong scale shows (it is exact at 1).
int main(int argc, char **argv) {
  qputenv("QT_SCALE_FACTOR", "2");
  QApplication app(argc, argv);
  TstScreenGrab tc;
  return QTest::qExec(&tc, argc, argv);
}
#include "tst_screen_grab.moc"
