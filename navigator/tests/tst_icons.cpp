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
// The icon library: every enum entry loads and draws, every file has an entry,
// and the loader tints, scales and refuses what it cannot draw.
#include "core/ui/Icons.h"

#include <QDir>
#include <QFile>
#include <QImage>
#include <QTest>

namespace {

QImage render(ui::Icon id, int px, const QColor &colour = Qt::white) {
  return ui::iconPixmap(id, colour, px)
      .toImage()
      .convertToFormat(QImage::Format_ARGB32);
}

int inked(const QImage &img) {
  int n = 0;
  for (int y = 0; y < img.height(); ++y)
    for (int x = 0; x < img.width(); ++x)
      n += qAlpha(img.pixel(x, y)) > 128 ? 1 : 0;
  return n;
}

// The colour of the most opaque pixel.
QColor ink(const QImage &img) {
  QRgb best = 0;
  for (int y = 0; y < img.height(); ++y)
    for (int x = 0; x < img.width(); ++x)
      if (qAlpha(img.pixel(x, y)) > qAlpha(best))
        best = img.pixel(x, y);
  return QColor(best);
}

const char *const kHead =
    "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"24\" height=\"24\" "
    "viewBox=\"0 0 24 24\" fill=\"none\" stroke=\"currentColor\" "
    "stroke-width=\"2\" stroke-linecap=\"round\" stroke-linejoin=\"round\">";

QVector<ui::IconShape> parse(const QByteArray &body) {
  QString error;
  return ui::parseIconSvg(QByteArray(kHead) + body + "</svg>", &error);
}

} // namespace

class TestIcons : public QObject {
  Q_OBJECT
private slots:
  void everyEntryLoads_data() {
    QTest::addColumn<int>("id");
    for (const ui::Icon id : ui::allIcons())
      QTest::newRow(qPrintable(ui::iconName(id))) << int(id);
  }

  void everyEntryLoads() {
    QFETCH(int, id);
    const ui::Icon which = ui::Icon(id);
    QFile file(QStringLiteral(":/icons/%1.svg").arg(ui::iconName(which)));
    QVERIFY(file.open(QIODevice::ReadOnly));
    QString error;
    const QVector<ui::IconShape> shapes =
        ui::parseIconSvg(file.readAll(), &error);
    QVERIFY2(!shapes.isEmpty(), qPrintable(error));
    // Inside the grid with room for half the stroke. Edge by edge:
    // QRectF::contains is false for a straight line's zero-sized box.
    for (const ui::IconShape &shape : shapes) {
      const QRectF box = shape.path.boundingRect();
      QVERIFY(box.left() >= 1 && box.top() >= 1);
      QVERIFY(box.right() <= 23 && box.bottom() <= 23);
    }
    QVERIFY(inked(render(which, 16)) > 4);
    QVERIFY(inked(render(which, 96)) > 200);
  }

  void filesAndEnumMatch() {
    QStringList names;
    for (const ui::Icon id : ui::allIcons())
      names << ui::iconName(id) + QStringLiteral(".svg");
    names.sort();
    QStringList files = QDir(QStringLiteral(":/icons")).entryList(QDir::Files);
    files.sort();
    QCOMPARE(files, names);
  }

  void noTwoLookTheSame() {
    QHash<QByteArray, QString> seen;
    for (const ui::Icon id : ui::allIcons()) {
      const QImage img = render(id, 48);
      const QByteArray bits(reinterpret_cast<const char *>(img.constBits()),
                            img.sizeInBytes());
      QVERIFY2(!seen.contains(bits),
               qPrintable(ui::iconName(id) + " = " + seen.value(bits)));
      seen.insert(bits, ui::iconName(id));
    }
  }

  void iconTintsByState() {
    const QIcon icon =
        ui::icon(ui::Icon::Plus, {Qt::red, Qt::blue, Qt::green, Qt::yellow});
    QVERIFY(!icon.isNull());
    auto colour = [&icon](QIcon::Mode mode) {
      return ink(icon.pixmap(QSize(48, 48), 1.0, mode).toImage());
    };
    QCOMPARE(colour(QIcon::Normal), QColor(Qt::red));
    QCOMPARE(colour(QIcon::Disabled), QColor(Qt::blue));
    QCOMPARE(colour(QIcon::Selected), QColor(Qt::green));
    QCOMPARE(colour(QIcon::Active), QColor(Qt::green));
    QCOMPARE(ink(icon.pixmap(QSize(48, 48), 1.0, QIcon::Normal, QIcon::On)
                     .toImage()),
             QColor(Qt::yellow));
  }

  void themeTintIsTheDefault() {
    const QIcon icon = ui::icon(ui::Icon::Plus);
    QCOMPARE(ink(icon.pixmap(QSize(48, 48), 1.0).toImage()), Theme::kTextMuted);
    QCOMPARE(ink(icon.pixmap(QSize(48, 48), 1.0, QIcon::Disabled).toImage()),
             Theme::kTextDim);
    QCOMPARE(ink(icon.pixmap(QSize(48, 48), 1.0, QIcon::Active).toImage()),
             Theme::kTextMuted);
  }

  void drawnAtDevicePixels() {
    const QPixmap twice = ui::icon(ui::Icon::Arm).pixmap(QSize(16, 16), 2.0);
    QCOMPARE(twice.size(), QSize(32, 32));
    QCOMPARE(twice.devicePixelRatio(), 2.0);
    const QPixmap label = ui::iconPixmap(ui::Icon::Imu, Qt::white, 16, 1.5);
    QCOMPARE(label.size(), QSize(24, 24));
    QCOMPARE(label.devicePixelRatio(), 1.5);
  }

  // Each command form ends where SVG says it does.
  void pathCommands() {
    const auto shapes =
        parse("<path d=\"m2 2 4 0 h2 v2 H4 V8 q1 1 2 0 c1 1 2 1 3 0 "
              "a2 2 0 0 1 4 0 L20 20 z\"/>");
    QCOMPARE(shapes.size(), 1);
    QCOMPARE(shapes[0].path.boundingRect().topLeft(), QPointF(2, 2));
    QCOMPARE(shapes[0].path.boundingRect().bottomRight(), QPointF(20, 20));
  }

  // The sweep flag picks the side of the chord the arc bulges to.
  void arcSweep() {
    const QRectF up =
        parse("<path d=\"M4 12 A8 8 0 0 1 20 12\"/>")[0].path.boundingRect();
    const QRectF down =
        parse("<path d=\"M4 12 A8 8 0 0 0 20 12\"/>")[0].path.boundingRect();
    QVERIFY(qAbs(up.top() - 4) < 0.05 && qAbs(up.bottom() - 12) < 0.05);
    QVERIFY(qAbs(down.top() - 12) < 0.05 && qAbs(down.bottom() - 20) < 0.05);
  }

  void refusesWhatItCannotDraw_data() {
    QTest::addColumn<QByteArray>("body");
    QTest::newRow("group") << QByteArray("<g/>");
    QTest::newRow("nested")
        << QByteArray("<path d=\"M1 1 L2 2\"><path d=\"M1 1 L2 2\"/></path>");
    QTest::newRow("transform") << QByteArray(
        "<line x1=\"1\" y1=\"1\" x2=\"2\" y2=\"2\" transform=\"r\"/>");
    QTest::newRow("colour")
        << QByteArray("<circle cx=\"12\" cy=\"12\" r=\"3\" fill=\"red\"/>");
    QTest::newRow("missing") << QByteArray("<circle cx=\"12\" cy=\"12\"/>");
    QTest::newRow("short path") << QByteArray("<path d=\"M1 1 L2\"/>");
    QTest::newRow("smooth curve") << QByteArray("<path d=\"M1 1 S2 2 3 3\"/>");
    QTest::newRow("rotated arc")
        << QByteArray("<path d=\"M1 1 A2 2 30 0 1 3 3\"/>");
    QTest::newRow("no move") << QByteArray("<path d=\"L1 1\"/>");
    QTest::newRow("odd points") << QByteArray("<polyline points=\"1,1 2\"/>");
    QTest::newRow("empty") << QByteArray();
  }

  void refusesWhatItCannotDraw() {
    QFETCH(QByteArray, body);
    QVERIFY(parse(body).isEmpty());
  }
};

QTEST_MAIN(TestIcons)
#include "tst_icons.moc"
