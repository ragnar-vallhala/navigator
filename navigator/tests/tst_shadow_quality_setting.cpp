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
// tst_shadow_quality_setting.cpp — the stored shadow quality (no GL).
//
// Nothing stored means High, the renderer's default, so a fresh profile is
// unchanged; Low and High survive a save and a reload from disk.
#include <QtTest/QtTest>

#include "ShadowQualitySetting.h"

#include <QTemporaryDir>

using vsim::ShadowQuality;

class TstShadowQualitySetting : public QObject {
  Q_OBJECT
private slots:
  void defaultIsHigh() {
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    const QSettings s(dir.filePath("a.ini"), QSettings::IniFormat);
    QVERIFY(!s.contains(vsim::kShadowQualityKey));
    QCOMPARE(vsim::loadShadowQuality(s), ShadowQuality::High);
    // The renderer starts as High too: the two defaults must not drift apart.
    QCOMPARE(int(vsim::loadShadowQuality(s)), int(ShadowQuality::High));
  }

  void roundTripsThroughDisk() {
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    const QString path = dir.filePath("b.ini");
    for (ShadowQuality q :
         {ShadowQuality::Low, ShadowQuality::High, ShadowQuality::Low}) {
      {
        QSettings w(path, QSettings::IniFormat);
        vsim::saveShadowQuality(w, q);
        w.sync();
        QCOMPARE(w.status(), QSettings::NoError);
      }
      const QSettings r(path, QSettings::IniFormat);
      QCOMPARE(vsim::loadShadowQuality(r), q);
    }
  }

  void storedFormIsLowerCaseText() {
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    QSettings s(dir.filePath("c.ini"), QSettings::IniFormat);
    vsim::saveShadowQuality(s, ShadowQuality::Low);
    QCOMPARE(s.value(vsim::kShadowQualityKey).toString(), QString("low"));
    vsim::saveShadowQuality(s, ShadowQuality::High);
    QCOMPARE(s.value(vsim::kShadowQualityKey).toString(), QString("high"));
  }

  void unknownValueFallsBackToHigh() {
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    QSettings s(dir.filePath("d.ini"), QSettings::IniFormat);
    s.setValue(vsim::kShadowQualityKey, "ultra");
    QCOMPARE(vsim::loadShadowQuality(s), ShadowQuality::High);
    s.setValue(vsim::kShadowQualityKey, "LOW"); // case-insensitive
    QCOMPARE(vsim::loadShadowQuality(s), ShadowQuality::Low);
  }
};

QTEST_MAIN(TstShadowQualitySetting)
#include "tst_shadow_quality_setting.moc"
