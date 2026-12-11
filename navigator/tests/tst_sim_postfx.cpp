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
// tst_sim_postfx.cpp - the renderer's post-processing stage (PostFx.h): tone
// map, bloom and dithering of the float scene target.
//
// Needs a real GL platform (QT_QPA_PLATFORM=xcb on an Xvfb, LIBGL_ALWAYS_SOFTWARE=1);
// skips on "offscreen". Checks, with the stage on against off:
//  * a view with no sun in it is the same image, within the dither noise;
//  * the sun at a low elevation is not a clipped white plateau, falls off
//    smoothly, and bloom spreads light around it;
//  * the dither breaks up the banding of the sky gradient;
//  * the RGBA8 fallback (no float render target) draws the same image, no GL error.
#include "PostFx.h"
#include "SimRendererWidget.h"

#include <QGuiApplication>
#include <QSurfaceFormat>
#include <QtTest>

#include <algorithm>
#include <cmath>
#include <set>

using vsim::SimRendererWidget;

namespace {

constexpr int kW = 480, kH = 270;
constexpr float kDeg = 0.01745329252f;

// A rolling NED height field (z up is negative) as a triangle soup.
void loadTerrain(SimRendererWidget *r) {
  std::vector<QVector3D> pos, nrm, col;
  auto h = [](float x, float y) { return -2.0f * std::sin(x * 0.02f) * std::cos(y * 0.025f); };
  const int n = 40;
  const float half = 400.0f, st = 2.0f * half / float(n);
  auto vert = [&](float x, float y) {
    const float e = 0.5f;
    const QVector3D dx(2 * e, 0, h(x + e, y) - h(x - e, y));
    const QVector3D dy(0, 2 * e, h(x, y + e) - h(x, y - e));
    QVector3D nn = QVector3D::crossProduct(dy, dx).normalized();
    if (nn.z() > 0)
      nn = -nn;
    pos.push_back({x, y, h(x, y)});
    nrm.push_back(nn);
    col.push_back({0.25f, 0.42f, 0.18f});
  };
  for (int i = 0; i < n; ++i)
    for (int j = 0; j < n; ++j) {
      const float x0 = -half + float(i) * st, y0 = -half + float(j) * st, x1 = x0 + st, y1 = y0 + st;
      for (auto [x, y] : {std::pair{x0, y0}, {x1, y0}, {x1, y1}, {x0, y0}, {x1, y1}, {x0, y1}})
        vert(x, y);
    }
  r->setWorldMesh(pos, nrm, col);
}

struct View {
  float sunEl, sunAz;  // degrees
  float heading, down; // camera, radians (down > 0 looks below the horizon)
};

// The window is kW x kH points; the frame is that many pixels times the screen's
// scale (a Retina Mac grabs twice as many). Everything below measures the grabbed
// frame, and pixel distances are given for scale 1.
struct Shot {
  QImage img;
  int w() const { return img.width(); }
  int h() const { return img.height(); }
  double scale() const { return double(img.width()) / double(kW); }
  float lum(int x, int y) const {
    const QRgb p = img.pixel(x, y);
    return 0.299f * float(qRed(p)) + 0.587f * float(qGreen(p)) + 0.114f * float(qBlue(p));
  }
};

class Rig {
public:
  Rig() {
    r.resize(kW, kH);
    r.setGlErrorCheck(true);
    r.freezeAnimationForTest(true);
    vsim::Atmosphere a = vsim::Atmosphere::defaults();
    a.cloudCover = 0.0f; // a clean gradient: the clouds' own noise would hide the banding
    r.setAtmosphere(a);
    loadTerrain(&r);
    r.show();
    ok = QTest::qWaitForWindowExposed(&r);
  }
  Shot shoot(const View &v, bool postfx, bool dither = true, float bloom = -1.0f) {
    r.setSun(v.sunEl, v.sunAz);
    r.setCameraPoseForTest(QVector3D(0, 0, -20.0f), v.heading, v.down);
    r.setPostFxEnabled(postfx);
    if (r.postFx()) {
      r.postFx()->dither = dither;
      if (bloom >= 0.0f)
        r.postFx()->bloomStrength = bloom;
    }
    Shot s;
    s.img = r.grabFrame(8000).convertToFormat(QImage::Format_RGB32);
    return s;
  }
  SimRendererWidget r;
  bool ok = false;
};

struct Diff {
  int max = 0;
  double mean = 0;
};
Diff diff(const QImage &a, const QImage &b) {
  Diff d;
  double sum = 0;
  for (int y = 0; y < a.height(); ++y)
    for (int x = 0; x < a.width(); ++x) {
      const QRgb p = a.pixel(x, y), q = b.pixel(x, y);
      const int m = std::max({std::abs(qRed(p) - qRed(q)), std::abs(qGreen(p) - qGreen(q)),
                              std::abs(qBlue(p) - qBlue(q))});
      d.max = std::max(d.max, m);
      sum += m;
    }
  d.mean = sum / double(a.width() * a.height());
  return d;
}

// Brightest pixel's centroid: the sun disc.
QPointF sunCentre(const Shot &s) {
  double sx = 0, sy = 0, n = 0;
  for (int y = 0; y < s.h(); ++y)
    for (int x = 0; x < s.w(); ++x) {
      const QRgb p = s.img.pixel(x, y);
      if (qRed(p) >= 250 && qGreen(p) >= 250 && qBlue(p) >= 250) {
        sx += x;
        sy += y;
        n += 1;
      }
    }
  return n > 0 ? QPointF(sx / n, sy / n) : QPointF(-1, -1);
}
int whiteCount(const Shot &s) {
  int n = 0;
  for (int y = 0; y < s.h(); ++y)
    for (int x = 0; x < s.w(); ++x) {
      const QRgb p = s.img.pixel(x, y);
      n += (qRed(p) >= 250 && qGreen(p) >= 250 && qBlue(p) >= 250) ? 1 : 0;
    }
  return n;
}
// Mean luminance in the annulus r0..r1 pixels around c.
double ringLum(const Shot &s, QPointF c, double r0, double r1) {
  double sum = 0, n = 0;
  r0 *= s.scale();
  r1 *= s.scale();
  for (int y = 0; y < s.h(); ++y)
    for (int x = 0; x < s.w(); ++x) {
      const double d = std::hypot(x - c.x(), y - c.y());
      if (d >= r0 && d < r1) {
        sum += double(s.lum(x, y));
        n += 1;
      }
    }
  return n > 0 ? sum / n : 0;
}
// Largest luminance step between neighbouring radial samples (row of pixels
// leftwards from the centre, averaged over 5 rows), outwards from r0.
double maxRadialStep(const Shot &s, QPointF c, int r0, int r1) {
  double prev = -1, worst = 0;
  const int sc = int(std::lround(s.scale()));
  for (int r = r0 * sc; r <= r1 * sc; ++r) {
    const int x = int(c.x()) - r;
    if (x < 0)
      break;
    double v = 0;
    for (int dy = -2; dy <= 2; ++dy)
      v += double(s.lum(x, std::clamp(int(c.y()) + dy, 0, s.h() - 1)));
    v /= 5.0;
    if (prev >= 0)
      worst = std::max(worst, std::fabs(prev - v) *
                                  s.scale()); // per point, not per pixel
    prev = v;
  }
  return worst;
}

// Banding of a smooth vertical gradient: the column's rows averaged over a
// horizontal slab (so the noise of a dither averages out) and the longest run
// of rows whose averages are equal. A banded gradient is flat for many rows and
// jumps; a dithered one ramps.
struct Bands {
  int distinct = 0;     // distinct green values in the centre column
  int longestRun = 0;   // longest run of equal slab averages (to 1/8 level)
  double maxStep = 0.0; // largest jump of the slab average between neighbouring rows
};
Bands bands(const Shot &s, int y0, int y1) {
  Bands b;
  std::set<int> col;
  int run = 1;
  double prev = -1, prevExact = 0;
  const int half = 8 * int(std::lround(s.scale()));
  for (int y = y0; y < y1; ++y) {
    col.insert(qGreen(s.img.pixel(s.w() / 2, y)));
    double sum = 0;
    for (int x = s.w() / 2 - half; x < s.w() / 2 + half; ++x)
      sum += qGreen(s.img.pixel(x, y));
    const double exact = sum / double(2 * half);
    if (prev >= 0)
      b.maxStep = std::max(b.maxStep, std::fabs(exact - prevExact));
    prevExact = exact;
    const double avg = std::round(exact * 8.0) / 8.0;
    if (std::fabs(avg - prev) < 1e-9)
      b.longestRun = std::max(b.longestRun, ++run);
    else
      run = 1;
    prev = avg;
  }
  b.longestRun = std::max(b.longestRun, run);
  b.distinct = int(col.size());
  return b;
}

} // namespace

class TstSimPostFx : public QObject {
  Q_OBJECT
private slots:
  void initTestCase() {
    if (QGuiApplication::platformName() == "offscreen")
      QSKIP("needs a real platform: set QT_QPA_PLATFORM=xcb, DISPLAY to an Xvfb and "
            "LIBGL_ALWAYS_SOFTWARE=1");
    QSurfaceFormat fmt;
    fmt.setVersion(3, 3);
    fmt.setProfile(QSurfaceFormat::CoreProfile);
    fmt.setDepthBufferSize(24);
    QSurfaceFormat::setDefaultFormat(fmt);
  }

  // No sun in view: post-fx on and off are the same picture. With the dither
  // off the only differences are half-float rounding (<= 1 level) and the
  // shoulder on pure-white pixels (<= 3); with it on, the +-1 level noise.
  void sunlessViewIsUnchanged() {
    Rig rig;
    QVERIFY(rig.ok);
    const View v{46.1f, 37.4f, (37.4f + 180.0f) * kDeg, 0.12f};
    const Shot off = rig.shoot(v, false);
    const Shot onClean = rig.shoot(v, true, false);
    const Shot onDither = rig.shoot(v, true, true);
    QVERIFY(rig.r.postFx() && rig.r.postFx()->floatTarget());
    const Diff dc = diff(off.img, onClean.img), dd = diff(off.img, onDither.img);
    qInfo("sunless: dither off  max %d mean %.3f | dither on  max %d mean %.3f", dc.max, dc.mean,
          dd.max, dd.mean);
    QVERIFY2(dc.max <= 3 && dc.mean < 0.2, "tone map is not the identity below the knee");
    QVERIFY2(dd.max <= 5 && dd.mean < 1.0, "dither is more than about 1 level");
    QVERIFY(dd.mean > dc.mean); // and it is there
    QCOMPARE(rig.r.glErrorCount(), 0);
  }

  // A low sun: the clipped-white blob of the display-referred frame becomes a
  // small bright disc with a smooth falloff, and bloom lights up its surround.
  void lowSunFallsOffSmoothlyAndBlooms() {
    Rig rig;
    QVERIFY(rig.ok);
    const View v{12.0f, 37.4f, 37.4f * kDeg, -0.07f};
    const Shot off = rig.shoot(v, false);
    const Shot on = rig.shoot(v, true);
    const Shot noBloom = rig.shoot(v, true, true, 0.0f);
    const int wOff = whiteCount(off), wOn = whiteCount(on);
    qInfo("sun 12 deg: clipped-white pixels off %d, on %d", wOff, wOn);
    QVERIFY2(wOff > 200, "no sun disc in view of the reference frame");
    QVERIFY2(wOn * 3 < wOff * 2, "the post-fx sun is as clipped as the display-referred one");

    const QPointF c = sunCentre(on);
    QVERIFY(c.x() > 0);
    // Radial profile outside the disc: no cliff. (The display-referred frame
    // plateaus then drops; the rolled-off one ramps.)
    const double stepOn = maxRadialStep(on, c, 6, 70);
    qInfo("max radial luminance step: %.1f", stepOn);
    QVERIFY2(stepOn < 40.0, "sun falloff has a cliff");

    // Bloom adds light in a ring around the disc that the un-bloomed frame lacks.
    const double ringOn = ringLum(on, c, 14, 40), ringNo = ringLum(noBloom, c, 14, 40);
    qInfo("ring luminance: bloom %.1f, no bloom %.1f", ringOn, ringNo);
    QVERIFY2(ringOn > ringNo + 2.0, "bloom does not spread light around the sun");
    QCOMPARE(rig.r.glErrorCount(), 0);
  }

  // The dither turns the sky gradient's 1-level bands into a ramp.
  void ditherReducesBanding() {
    Rig rig;
    QVERIFY(rig.ok);
    const View v{46.1f, 37.4f, (37.4f + 180.0f) * kDeg, -0.9f}; // sky only, looking up
    const Shot clean = rig.shoot(v, true, false);
    const Shot dith = rig.shoot(v, true, true);
    const Bands bc = bands(clean, 5, clean.h() - 5),
                bd = bands(dith, 5, dith.h() - 5);
    qInfo("sky column (dither off -> on): distinct values %d -> %d, longest flat run %d -> %d rows, "
          "largest row-to-row step of the slab mean %.2f -> %.2f levels",
          bc.distinct, bd.distinct, bc.longestRun, bd.longestRun, bc.maxStep, bd.maxStep);
    QVERIFY2(bc.maxStep >= 0.7, "reference gradient is not banded enough to test");
    QVERIFY2(bd.maxStep * 1.6 <= bc.maxStep, "dither does not break up the bands");
    QVERIFY2(bd.longestRun < bc.longestRun, "dither leaves the flat runs as long");
    QCOMPARE(rig.r.glErrorCount(), 0);
  }

  // No float render target: an RGBA8 scene, no bloom, still the same picture.
  void rgba8FallbackRendersTheSameImage() {
    qputenv("NAV_POSTFX_RGBA8", "1");
    Rig rig;
    qunsetenv("NAV_POSTFX_RGBA8");
    QVERIFY(rig.ok);
    const View v{46.1f, 37.4f, (37.4f + 180.0f) * kDeg, 0.12f};
    const Shot off = rig.shoot(v, false);
    const Shot on = rig.shoot(v, true);
    QVERIFY(rig.r.postFx());
    QVERIFY(!rig.r.postFx()->floatTarget());
    QVERIFY(!rig.r.postFx()->bloomActive());
    const Diff d = diff(off.img, on.img);
    qInfo("RGBA8 fallback: max %d mean %.3f", d.max, d.mean);
    QVERIFY(d.max <= 3 && d.mean < 0.1);
    QCOMPARE(rig.r.glErrorCount(), 0);
  }

  // The window resizes: the targets follow it and the frame is still drawn.
  void resizeRecreatesTargets() {
    Rig rig;
    QVERIFY(rig.ok);
    const View v{46.1f, 37.4f, (37.4f + 180.0f) * kDeg, 0.12f};
    rig.shoot(v, true);
    const double dpr =
        rig.r.devicePixelRatio(); // the targets are in device pixels
    auto px = [dpr](int w, int h) { return QSize(int(w * dpr), int(h * dpr)); };
    QCOMPARE(rig.r.postFx()->size(), px(kW, kH));
    rig.r.resize(kW / 2, kH / 2);
    QTest::qWait(200);
    const Shot s = rig.shoot(v, true);
    QCOMPARE(rig.r.postFx()->size(), px(kW / 2, kH / 2));
    QCOMPARE(s.img.size(), px(kW / 2, kH / 2));
    QCOMPARE(rig.r.glErrorCount(), 0);
  }
};

QTEST_MAIN(TstSimPostFx)
#include "tst_sim_postfx.moc"
