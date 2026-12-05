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
// A credit line cut to fit still shows the provider's name.

#include "ui/widgets/ElideLines.h"

#include <QFont>
#include <QFontMetrics>
#include <QtTest>

namespace {
const QString kEox =
    "Sentinel-2 cloudless - https://s2maps.eu by EOX IT Services GmbH "
    "(Contains modified Copernicus Sentinel data 2016 & 2017)";
const QString kEsri =
    "Powered by Esri | Sources: Esri, TomTom, Garmin, FAO, NOAA, USGS, "
    "© OpenStreetMap contributors, and the GIS User Community";
const QString kDem =
    "Hillshade: Copernicus DEM GLO-30 (c) DLR e.V. 2010-2014 and (c) Airbus "
    "Defence and Space GmbH 2014-2018 provided under COPERNICUS by the "
    "European Union and ESA; all rights reserved";
const QString kDots(QChar(0x2026));
} // namespace

class TstElideLines : public QObject {
  Q_OBJECT
private slots:
  void aLineThatFitsIsUnchanged() {
    const QFont f;
    const QString osm = "© OpenStreetMap contributors";
    QCOMPARE(elideKeeping(f, osm, 400, creditProviderName(osm)), osm);
    QCOMPARE(elideKeeping(f, QString(), 400, QString()), QString());
  }
  void theProviderIsFoundInTheCredits() {
    QCOMPARE(creditProviderName(kEox), QString("EOX IT Services GmbH"));
    QCOMPARE(creditProviderName(kEsri), QString("Esri"));
    QCOMPARE(creditProviderName("Source: Esri, Vantor, Earthstar"),
             QString("Esri"));
    QCOMPARE(creditProviderName("© OpenStreetMap contributors"),
             QString("OpenStreetMap"));
    QCOMPARE(creditProviderName("© OpenTopoMap (CC-BY-SA)"),
             QString("OpenTopoMap"));
    QCOMPARE(creditProviderName(kDem), QString("Copernicus DEM"));
    QCOMPARE(creditProviderName("something else"), QString());
  }
  void aCutLineStillNamesItsProvider() {
    const QFont f;
    const QFontMetrics fm(f);
    // Widths from the whole line down to about a third of it.
    for (const QString &line : {kEox, kEsri, kDem}) {
      const QString keep = creditProviderName(line);
      for (int w = fm.horizontalAdvance(line) - 1; w > 150; w -= 37) {
        const QString out = elideKeeping(f, line, w, keep);
        QVERIFY2(out.contains(keep), qPrintable(out));
        QVERIFY2(fm.horizontalAdvance(out) <= w, qPrintable(out));
        QVERIFY2(!out.contains('\n'), qPrintable(out));
      }
    }
  }
  void theEoxNameSurvivesWhereAPlainCutLosesIt() {
    const QFont f;
    const QFontMetrics fm(f);
    // A width where a plain cut ends just before "EOX IT Services".
    const int w = fm.horizontalAdvance(kEox.left(kEox.indexOf("EOX"))) - 10;
    QVERIFY(!fm.elidedText(kEox, Qt::ElideRight, w).contains("EOX IT"));
    const QString out = elideKeeping(f, kEox, w, "EOX IT Services GmbH");
    QVERIFY2(out.contains("EOX IT Services GmbH"), qPrintable(out));
    QVERIFY(out.startsWith("Sentinel-2"));
    QVERIFY(out.endsWith(kDots)); // more follows the name
  }
  void aNameAtTheEndNeedsNoTrailingEllipsis() {
    const QFont f;
    const QString t = "A long long credit line that goes on and on, by Esri";
    const QFontMetrics fm(f);
    const QString out =
        elideKeeping(f, t, fm.horizontalAdvance(t) * 6 / 10, "Esri");
    QVERIFY2(out.endsWith("Esri"), qPrintable(out));
    QVERIFY(out.contains(kDots));
  }
  void aNameThatDoesNotFitWholeIsCutLast() {
    const QFont f;
    const QString out = elideKeeping(f, kEox, 40, "EOX IT Services GmbH");
    QVERIFY(QFontMetrics(f).horizontalAdvance(out) <= 40);
  }
  void withoutANameItIsAPlainCut() {
    const QFont f;
    const QFontMetrics fm(f);
    const QString out = elideKeeping(
        f, "some credit with no known name here at all", 120, QString());
    QCOMPARE(out, fm.elidedText("some credit with no known name here at all",
                                Qt::ElideRight, 120));
  }
  void badWidthReturnsTheText() {
    const QFont f;
    QCOMPARE(elideKeeping(f, "abc", 0, "abc"), QString("abc"));
  }
};

QTEST_MAIN(TstElideLines)
#include "tst_elide_lines.moc"
