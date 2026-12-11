
// Terrain screenshots and frame times, for judging a change to the ground
// look. For every world preset it builds the preset's terrain field, streams
// the chunks around the origin into the renderer the way the app does, and
// takes one frame from 3 m, 20 m and 60 m above the ground. Each frame goes to $TERRAIN_SHOTS_OUT as
// <preset>_<height>m.png and the mean time per frame to times.csv there.
//
// Set TERRAIN_SHOTS_QUALITY=low to render the untextured Low terrain instead
// of High, TERRAIN_SHOTS_SIZE=1920x1080 for the frame size (default 960x540),
// TERRAIN_SHOTS_FRAMES=N for the frames timed per shot (default 12). The time
// counts swaps only, with no image read-back; on a real GPU also set
// __GL_SYNC_TO_VBLANK=0 (NVIDIA) or vblank_mode=0 (Mesa) or it reads 16.7 ms. Skips without TERRAIN_SHOTS_OUT. It checks that no GL error was
// raised and nothing about the look.

#include "ChunkStreamer.h"
#include "SimHudWidget.h"
#include "GlTestFormat.h"
#include "SimRendererWidget.h"
#include "procgen/TerrainField.h"
#include "procgen/WorldPresets.h"

#include <QApplication>
#include <QDir>
#include <QSurfaceFormat>
#include <QElapsedTimer>
#include <QFile>
#include <QGuiApplication>
#include <QOpenGLWindow>
#include <QVBoxLayout>
#include <QtTest>

#include <memory>

using vsim::procgen::PresetData;

class TstTerrainShots : public QObject {
  Q_OBJECT
private slots:
  void everyPresetFromTwoHeights() {
    const QString out = qEnvironmentVariable("TERRAIN_SHOTS_OUT");
    // A candidate texture set to compare (TerrainTextures::setOverrideDir).
    const QString texDir = qEnvironmentVariable("TERRAIN_SHOTS_TEXDIR");
    if (!texDir.isEmpty())
      vsim::terrain::TerrainTextures::setOverrideDir(texDir);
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

    int fw = 960, fh = 540;
    const QStringList sz =
        qEnvironmentVariable("TERRAIN_SHOTS_SIZE").split('x');
    if (sz.size() == 2 && sz[0].toInt() > 0 && sz[1].toInt() > 0) {
      fw = sz[0].toInt();
      fh = sz[1].toInt();
    }
    const int timed =
        qMax(1, qEnvironmentVariable("TERRAIN_SHOTS_FRAMES", "12").toInt());

    QWidget host;
    auto *lay = new QVBoxLayout(&host);
    lay->setContentsMargins(0, 0, 0, 0);
    auto *r = new vsim::SimRendererWidget;
    r->setGlErrorCheck(true);
    r->setVegetationEnabled(false);
    r->setTerrainQuality(low ? vsim::terrain::Quality::Low
                             : vsim::terrain::Quality::High);
    QWidget *box = QWidget::createWindowContainer(r, &host);
    box->setFixedSize(fw, fh);
    lay->addWidget(box);
    host.show();
    QVERIFY(QTest::qWaitForWindowExposed(r));

    for (const char *id : {"meadow", "hills", "alpine", "flat", "desert",
                           "forest", "racing", "yard"}) {
      const QString only = qEnvironmentVariable("TERRAIN_SHOTS_ONLY");
      if (!only.isEmpty() && only != QLatin1String(id))
        continue;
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
        // Time `timed` swaps back to back; no read-back inside the timed part.
        QEventLoop loop;
        int swaps = 0;
        QElapsedTimer t;
        const QMetaObject::Connection c =
            connect(r, &QOpenGLWindow::frameSwapped, &loop, [&] {
              if (++swaps == 1)
                t.start(); // the first swap starts the clock
              if (swaps > timed)
                loop.quit();
              else
                r->update();
            });
        r->update();
        QTimer::singleShot(120000, &loop, &QEventLoop::quit);
        loop.exec();
        disconnect(c);
        QVERIFY2(swaps > timed, "the frames did not come");
        const double ms = double(t.nsecsElapsed()) / 1e6 / double(timed);
        const QImage img = r->grabFrame(10000);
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

// Own main: the swap interval must be 0 before the first window exists, or a
// real GPU reads one refresh (16.7 ms) however light the frame is.
int main(int argc, char **argv) {
#ifdef Q_OS_MACOS
  testenv::setAppSurfaceFormat(); // macOS hands out a legacy context otherwise
#endif
  QSurfaceFormat f = QSurfaceFormat::defaultFormat();
  f.setSwapInterval(0);
  QSurfaceFormat::setDefaultFormat(f);
  QApplication app(argc, argv);
  TstTerrainShots tc;
  return QTest::qExec(&tc, argc, argv);
}
#include "tst_terrain_shots.moc"
