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
// A long credit shown in at most two lines, the rest cut with an ellipsis.

#include "ui/widgets/ElideLines.h"

#include <QFont>
#include <QFontMetrics>
#include <QtTest>

class TstElideLines : public QObject {
  Q_OBJECT
private slots:
  void shortTextIsUnchanged() {
    const QFont f;
    QCOMPARE(elideToLines(f, "© OpenStreetMap contributors", 400, 2),
             QString("© OpenStreetMap contributors"));
    QCOMPARE(elideToLines(f, QString(), 400, 2), QString());
  }
  void aTextOfTwoLinesIsKept() {
    const QFont f;
    const QFontMetrics fm(f);
    const QString t = "one two three four five six seven eight nine ten";
    // A width that wraps it onto exactly two lines.
    const int w = fm.horizontalAdvance(t) * 6 / 10;
    const QString out = elideToLines(f, t, w, 2);
    QCOMPARE(out.count('\n'), 1);
    QVERIFY(!out.contains(QChar(0x2026))); // nothing was cut
    QCOMPARE(out.simplified().replace(' ', ""), QString(t).replace(' ', ""));
  }
  void aLongTextEndsInAnEllipsisAndFitsTwoLines() {
    const QFont f;
    const QFontMetrics fm(f);
    const QString t =
        "Powered by Esri | Sources: Esri, TomTom, Garmin, FAO, NOAA, USGS, "
        "© OpenStreetMap contributors, and the GIS User Community";
    const int w = 300;
    const QString out = elideToLines(f, t, w, 2);
    const QStringList lines = out.split('\n');
    QCOMPARE(lines.size(), 2);
    QVERIFY(out.endsWith(QChar(0x2026)));
    for (const QString &l : lines)
      QVERIFY2(fm.horizontalAdvance(l) <= w, qPrintable(l));
    // What is shown is the beginning of the credit.
    QVERIFY(out.startsWith("Powered by Esri"));
  }
  void oneLineMaxElidesTheSingleLine() {
    const QFont f;
    const QFontMetrics fm(f);
    const QString t = "a rather long credit text that will not fit in one line";
    const QString out = elideToLines(f, t, 120, 1);
    QVERIFY(!out.contains('\n'));
    QVERIFY(out.endsWith(QChar(0x2026)));
    QVERIFY(fm.horizontalAdvance(out) <= 120);
  }
  void badArgumentsReturnTheText() {
    const QFont f;
    QCOMPARE(elideToLines(f, "abc", 0, 2), QString("abc"));
    QCOMPARE(elideToLines(f, "abc", 100, 0), QString("abc"));
  }
};

QTEST_MAIN(TstElideLines)
#include "tst_elide_lines.moc"
