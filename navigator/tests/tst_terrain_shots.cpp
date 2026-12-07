
// Terrain screenshots and frame times, for judging a change to the ground
// look. For every world preset it builds the preset's terrain field, streams
// the chunks around the origin into the renderer the way the app does, and
// takes one frame from 3 m, 20 m and 60 m above the ground. Each frame goes to $TERRAIN_SHOTS_OUT as
// <preset>_<height>m.png and the mean time per frame to times.csv there.
//
// Set TERRAIN_SHOTS_QUALITY=low to render the untextured Low terrain instead
// of High. Skips without TERRAIN_SHOTS_OUT. It checks that no GL error was
// raised and nothing about the look.

#include "ChunkStreamer.h"
#include "SimHudWidget.h"
#include "SimRendererWidget.h"
#include "procgen/TerrainField.h"
#include "procgen/WorldPresets.h"

#include <QDir>
#include <QElapsedTimer>
#include <QFile>
#include <QGuiApplication>
#include <QVBoxLayout>
#include <QtTest>

#include <memory>

using vsim::procgen::PresetData;

class TstTerrainShots : public QObject {
  Q_OBJECT
private slots:
  void everyPresetFromTwoHeights() {
    const QString out = qEnvironmentVariable("TERRAIN_SHOTS_OUT");
    if (out.isEmpty())
      QSKIP("TERRAIN_SHOTS_OUT is not set");
    if (QGuiApplication::platformName() == QLatin1String("offscreen"))
      QSKIP("needs a real GL platform (xcb on an Xvfb)");
    QVERIFY(QDir().mkpath(out));
    const bool low =
        qEnvironmentVariable("TERRAIN_SHOTS_QUALITY") == QLatin1String("low");

    QFile csv(out + "/times.csv");
    QVERIFY(csv.open(QIODevice::WriteOnly | QIODevice::Text));
    csv.write("preset,height_m,ms_per_frame\n");

    QWidget host;
    auto *lay = new QVBoxLayout(&host);
    lay->setContentsMargins(0, 0, 0, 0);
    auto *r = new vsim::SimRendererWidget;
    r->setGlErrorCheck(true);
    r->setVegetationEnabled(false);
    r->setTerrainQuality(low ? vsim::terrain::Quality::Low
                             : vsim::terrain::Quality::High);
    QWidget *box = QWidget::createWindowContainer(r, &host);
    box->setFixedSize(960, 540);
    lay->addWidget(box);
    host.show();
    QVERIFY(QTest::qWaitForWindowExposed(r));

    for (const char *id : {"meadow", "hills", "alpine", "flat", "desert",
                           "forest", "racing", "yard"}) {
      PresetData d;
      if (!vsim::procgen::buildWorldPreset(id, 1u, d))
        continue;
      auto field = std::make_shared<const vsim::procgen::TerrainField>(d.field);
      r->clearWorldChunks();
      r->setTerrainField(field);
      const float cm = vsim::procgen::kStreamChunkM;
      for (int cx = -2; cx <= 1; ++cx)
        for (int cy = -2; cy <= 1; ++cy) {
          const vsim::procgen::ProcMesh m = vsim::procgen::meshFieldChunk(
              *field, cx, cy, cm, vsim::procgen::kStreamChunkRes);
          const vsim::ChunkMeshData c =
              vsim::toChunkMeshData(vsim::ChunkStreamer::keyOf(cx, cy), m);
          r->setWorldChunk(c.key, c.positions, c.normals, c.colors,
                           c.splitColors, c.edge, c.edgeColors);
        }
      const float ground = field->height(0.0f, 0.0f);
      for (const int h : {3, 20, 60}) {
        // From 3 m the view is the low flight: shallow, so ground at 5..30 m
        // fills the lower half; from 20 and 60 m it looks down the slope.
        r->setCameraPoseForTest({0.0f, 0.0f, -(ground + float(h))}, 0.0f,
                                h < 10 ? 0.2f : 0.5f);
        for (int i = 0; i < 3; ++i) // chunks upload, textures settle
          r->grabFrame(10000);
        QElapsedTimer t;
        t.start();
        QImage img;
        constexpr int kFrames = 6; // grabFrame waits for two swaps each
        for (int i = 0; i < kFrames; ++i)
          img = r->grabFrame(10000);
        const double ms = double(t.nsecsElapsed()) / 1e6 / (2.0 * kFrames);
        QVERIFY2(!img.isNull(), id);
        QVERIFY(img.save(QString("%1/%2_%3m.png").arg(out, id).arg(h)));
        csv.write(
            QString("%1,%2,%3\n").arg(id).arg(h).arg(ms, 0, 'f', 2).toUtf8());
        qInfo("%s %d m: %.2f ms/frame", id, h, ms);
      }
      QCOMPARE(r->glErrorCount(), 0);
    }
  }
};

QTEST_MAIN(TstTerrainShots)
#include "tst_terrain_shots.moc"
