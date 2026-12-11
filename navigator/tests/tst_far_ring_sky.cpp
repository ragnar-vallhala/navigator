// tst_far_ring_sky.cpp - the far terrain ring never paints over the sky.
//
// The ring's cells double in size with distance from the loaded chunk window. An
// eye far outside the window (the window is still catching up) sits among cells of
// hundreds of metres, and in a hollow such as a pond the coarse triangles pass above
// it: the "sky" turned fogged green hillside. The ring is only drawn near the window.
//
// Needs a real GL platform: QT_QPA_PLATFORM=xcb on an Xvfb, LIBGL_ALWAYS_SOFTWARE=1.
#include "GlTestFormat.h"
#include "SimRendererWidget.h"
#include "WaterRenderer.h"
#include "procgen/TerrainField.h"

#include <QGuiApplication>
#include <QSurfaceFormat>
#include <QVBoxLayout>
#include <QtTest>

#include <cmath>
#include <memory>

using vsim::SimRendererWidget;

namespace {

struct Soup {
  std::vector<QVector3D> pos, nrm, col;
};
Soup fieldPatch(const vsim::procgen::TerrainField &f, float cx, float cy,
                float half, int n) {
  auto h = [&](float x, float y) { return -f.height(x, y); };
  Soup s;
  const float st = 2.0f * half / float(n);
  auto vert = [&](float x, float y) {
    const float e = 0.5f;
    const QVector3D dx(2 * e, 0, h(x + e, y) - h(x - e, y));
    const QVector3D dy(0, 2 * e, h(x, y + e) - h(x, y - e));
    QVector3D nn = QVector3D::crossProduct(dy, dx).normalized();
    if (nn.z() > 0)
      nn = -nn;
    s.pos.push_back({x, y, h(x, y)});
    s.nrm.push_back(nn);
    s.col.push_back({0.22f, 0.42f, 0.16f});
  };
  for (int i = 0; i < n; ++i)
    for (int j = 0; j < n; ++j) {
      const float x0 = cx - half + float(i) * st,
                  y0 = cy - half + float(j) * st;
      const float x1 = x0 + st, y1 = y0 + st;
      for (auto [x, y] : {std::pair{x0, y0},
                          {x1, y0},
                          {x1, y1},
                          {x0, y0},
                          {x1, y1},
                          {x0, y1}})
        vert(x, y);
    }
  return s;
}

// Mean colour of the top `rows` rows of the frame.
QVector3D topBandMean(const QImage &im, int rows) {
  double r = 0, g = 0, b = 0;
  int n = 0;
  for (int y = 0; y < rows; ++y)
    for (int x = 0; x < im.width(); ++x, ++n) {
      const QRgb p = im.pixel(x, y);
      r += qRed(p);
      g += qGreen(p);
      b += qBlue(p);
    }
  return {float(r / n), float(g / n), float(b / n)};
}

void dump(const QImage &im, const char *name) {
  const QByteArray dir = qgetenv("NAV_DUMP_DIR");
  if (!dir.isEmpty())
    im.save(QString::fromLocal8Bit(dir) + "/" + name + ".png");
}

} // namespace

class TstFarRingSky : public QObject {
  Q_OBJECT
  struct Frames {
    QImage noRing, withRing;
    int ringVerts = 0;
    int glErrors = 0;
  };

  // The pond scene of the water test with the ring landed. `windowAtEye` puts the
  // chunk window's key on the camera's cell (the app's case); otherwise the one
  // chunk's key names a cell about 1.6 km away, so the eye is far outside it.
  static Frames render(bool windowAtEye, const char *tag) {
    Frames out;
    vsim::procgen::FieldParams fp;
    fp.seed = 7u;
    fp.palette = vsim::procgen::kPalHills;
    fp.heightM = 70.0f;
    fp.flatRadiusM = 12.0f;
    auto field = std::make_shared<const vsim::procgen::TerrainField>(fp);
    const auto bodies = field->water().bodiesIn(field->heightSource(), -1500,
                                                -1500, 1500, 1500);
    if (bodies.empty())
      return out;
    const vsim::procgen::WaterBody b = bodies.front();
    const float ex = b.cx - b.radiusM * 0.8f, ey = b.cy;

    QWidget host;
    auto *lay = new QVBoxLayout(&host);
    lay->setContentsMargins(0, 0, 0, 0);
    auto *r = new SimRendererWidget;
    r->setGlErrorCheck(true);
    QWidget *box = QWidget::createWindowContainer(r, &host);
    box->setFixedSize(640, 480);
    lay->addWidget(box);
    host.show();
    if (!QTest::qWaitForWindowExposed(r))
      return out;

    r->setTerrainField(field);
    r->setCameraPoseForTest({ex, ey, -(b.level + 1.2f)}, 0.0f, 0.04f);
    r->setWaterQuality(vsim::terrain::Quality::High);
    qint64 key = 0x200000001LL;
    if (windowAtEye) {
      const quint64 cx = quint64(qint64(std::floor(ex / 192.0f))),
                    cy = quint64(qint64(std::floor(ey / 192.0f)));
      key = qint64((cx << 32) | quint32(cy));
    }
    {
      const Soup g = fieldPatch(*field, b.cx, b.cy, 80.0f, 80);
      r->setWorldChunk(key, g.pos, g.nrm, g.col);
    }
    // The ring builds on a worker and lands a frame or more later.
    for (int i = 0; i < 400 && r->farRingVertexCountForTest() == 0; ++i) {
      r->grabFrame();
      QTest::qWait(25);
    }
    out.ringVerts = r->farRingVertexCountForTest();
    r->freezeAnimationForTest(
        true); // the sky clock stops, so the two frames compare
    r->setFarRingDrawnForTest(false);
    out.noRing = r->grabFrame();
    r->setFarRingDrawnForTest(true);
    out.withRing = r->grabFrame();
    out.glErrors = r->glErrorCount();
    dump(out.noRing, qPrintable(QString("%1_noring").arg(tag)));
    dump(out.withRing, qPrintable(QString("%1_ring").arg(tag)));
    return out;
  }

  // The frame is the window's 480 rows at the screen's scale: a Retina Mac
  // grabs twice that. Row numbers below are for the 480-row window.
  static int rows(const QImage &im, int windowRows) {
    return windowRows * im.height() / 480;
  }

  static qint64 bandDiff(const QImage &x, const QImage &y, int y0, int y1) {
    qint64 sum = 0;
    for (int py = y0; py < y1; ++py)
      for (int px = 0; px < x.width(); ++px)
        sum += qAbs(qGray(x.pixel(px, py)) - qGray(y.pixel(px, py)));
    return sum;
  }

private slots:
  void initTestCase() {
    if (QGuiApplication::platformName() == "offscreen")
      QSKIP("the GL view needs a real platform: set QT_QPA_PLATFORM=xcb on an "
            "Xvfb");
    testenv::setAppSurfaceFormat(); // what the app asks for in main()
  }

  // Eye far outside the window: the ring is not drawn, the sky is the sky.
  void farOutsideTheWindowTheRingLeavesTheSkyAlone() {
    const Frames f = render(false, "far");
    QVERIFY2(f.ringVerts > 0, "the far ring never landed");
    QCOMPARE(f.glErrors, 0);
    const QVector3D a = topBandMean(f.noRing, rows(f.noRing, 60)),
                    c = topBandMean(f.withRing, rows(f.withRing, 60));
    const QString info =
        QString("sky without ring (%1 %2 %3), with ring (%4 %5 %6)")
            .arg(a.x())
            .arg(a.y())
            .arg(a.z())
            .arg(c.x())
            .arg(c.y())
            .arg(c.z());
    QVERIFY2(c.y() < std::max(c.x(), c.z()) + 8.0f,
             qPrintable("the sky is green; " + info));
    QVERIFY2(std::abs(a.x() - c.x()) < 12 && std::abs(a.y() - c.y()) < 12 &&
                 std::abs(a.z() - c.z()) < 12,
             qPrintable("the ring changed the sky; " + info));
  }

  // Window on the eye (the app's case): the ring still shows the hills beyond the
  // chunks, and the top of the frame stays sky.
  void inTheWindowTheRingShowsTheHillsNotAGreenSky() {
    const Frames f = render(true, "near");
    QVERIFY2(f.ringVerts > 0, "the far ring never landed");
    QCOMPARE(f.glErrors, 0);
    const QVector3D a = topBandMean(f.noRing, rows(f.noRing, 60)),
                    c = topBandMean(f.withRing, rows(f.withRing, 60));
    const QString info =
        QString("sky without ring (%1 %2 %3), with ring (%4 %5 %6)")
            .arg(a.x())
            .arg(a.y())
            .arg(a.z())
            .arg(c.x())
            .arg(c.y())
            .arg(c.z());
    QVERIFY2(c.y() < std::max(c.x(), c.z()) + 8.0f,
             qPrintable("the sky is green; " + info));
    // The hills past the 160 m chunk patch are the ring's: the horizon rows differ.
    const qint64 horizon = bandDiff(f.noRing, f.withRing, rows(f.noRing, 150),
                                    rows(f.noRing, 240));
    QVERIFY2(
        horizon > 2000,
        qPrintable(QString("the ring is not drawn; diff=%1").arg(horizon)));
  }
};

QTEST_MAIN(TstFarRingSky)
#include "tst_far_ring_sky.moc"
