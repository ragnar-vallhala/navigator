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
#include <QImage>
#include <QTemporaryDir>
#include <QTest>
#include <QVBoxLayout>
#include <QWidget>

using namespace screengrab;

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

QTEST_MAIN(TstScreenGrab)
#include "tst_screen_grab.moc"
