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
// Body drag from the prop radius (Aero.h): the locked table, the axis ratios and
// the whoop duct step, so a change to the formula shows up here and not in a
// flight.

#include "Aero.h"

#include <QtTest>

class TstAero : public QObject {
  Q_OBJECT
private slots:
  void tableMatchesPresets();
  void axisRatios();
  void whoopDuctIsAStepNotARamp();
  void unsetRadiusUsesTheReference();
};

void TstAero::tableMatchesPresets() {
  struct Row { float r, x; };
  // 5in, 3in, 7in, 10in, 65 mm whoop (radius = half the prop diameter).
  const Row rows[] = {{0.0622f, 0.0120f}, {0.0381f, 0.0045f}, {0.0889f, 0.0245f},
                      {0.1270f, 0.0500f}, {0.0157f, 0.0019f}};
  for (const Row &row : rows) {
    const auto c = vsim::bodyCdA(row.r);
    QVERIFY2(std::abs(c[0] - row.x) <= 0.05f * row.x,
             qPrintable(QString("r %1: CdA_x %2, table %3")
                            .arg(double(row.r)).arg(double(c[0])).arg(double(row.x))));
  }
}

void TstAero::axisRatios() {
  const auto c = vsim::bodyCdA(0.0622f);
  QCOMPARE(c[1] / c[0], 1.3f);
  QCOMPARE(c[2] / c[0], 2.0f);
}

void TstAero::whoopDuctIsAStepNotARamp() {
  // Just under the whoop limit has the duct factor; just over does not.
  const float under = vsim::bodyCdA(0.0249f)[0];
  const float over = vsim::bodyCdA(0.0251f)[0];
  QVERIFY(under > 2.0f * over);
}

void TstAero::unsetRadiusUsesTheReference() {
  QCOMPARE(vsim::bodyCdA(0.0f)[0], vsim::bodyCdA(0.0622f)[0]);
  QCOMPARE(vsim::bodyCdA(-1.0f)[0], vsim::bodyCdA(0.0622f)[0]);
}

QTEST_MAIN(TstAero)
#include "tst_aero.moc"
