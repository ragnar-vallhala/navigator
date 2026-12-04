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
// tst_shadow_edge.cpp - the far cascade's shadow edge on a smooth slope.
//
// A ridge casts a straight shadow edge across the ground. In the shadow map
// that edge is a staircase of whole texels; a filter that is too narrow shows
// the staircase as a saw-tooth along the edge. The test fills the far
// cascade of a hand-built atlas with such a staircase (a straight caster
// boundary in light space, rasterised to texel centres), draws the ground
// through the real csmVisibility() and measures how far the amount of shadow
// along the edge wanders from one position along it to the next (in texels).
// Edges at two sun heights and three angles to the texel grid; the worst case
// must stay below kMaxWander. The edge must stay an edge: dark behind it, lit
// in front.
//
// Needs a real GL platform (QT_QPA_PLATFORM=xcb on an Xvfb,
// LIBGL_ALWAYS_SOFTWARE=1); skips on "offscreen".
#include "ShadowCascades.h"

#include <QGuiApplication>
#include <QImage>
#include <QMatrix4x4>
#include <QOffscreenSurface>
#include <QOpenGLContext>
#include <QOpenGLExtraFunctions>
#include <QOpenGLFramebufferObject>
#include <QOpenGLShaderProgram>
#include <QSurfaceFormat>
#include <QtTest>

#include <algorithm>
#include <cmath>
#include <vector>

using namespace vsim;

namespace {

constexpr int kPx = 288;        // the frame is kPx x kPx pixels
constexpr float kViewM = 36.0f; // ... covering kViewM x kViewM m of ground
constexpr int kTile = kShadowSizeHigh; // texels per cascade side
constexpr float kDeg = 0.01745329252f;
// Worst allowed wander of the edge's shadow amount, in texels (RMS of the
// residual to a straight line over the positions along the edge). Measured
// (llvmpipe): the old 2x2 filter 0.41-0.51 for the edge at 8 deg to the texel
// rows (0.17 at a sun of 8 deg) and below 0.08 for the others, the 4x4 grid
// 0.13 at most at 12 deg and 0.17 at 8 deg. The bound sits between the two.
constexpr double kMaxWander = 0.25;

struct Edge {
  double wander = 0.0; // RMS of the shadow amount along the edge [texels]
  double dark = 0.0;   // mean visibility well behind the edge
  double lit = 0.0;    // mean visibility well in front of it
};

// Ground z = 0 (NED, up is -z) lit from sun elevation `el`, azimuth 20 deg.
// The far cascade's map holds a straight caster boundary at `edgeDeg` to the
// texel rows; the camera looks straight down from 400 m, so the ground falls
// in the far cascade.
bool renderEdge(QOpenGLContext &ctx, float el, float edgeDeg, Edge *out) {
  QOpenGLExtraFunctions gl(&ctx);
  const QVector3D sun(std::cos(el * kDeg) * std::cos(20.0f * kDeg),
                      std::cos(el * kDeg) * std::sin(20.0f * kDeg),
                      -std::sin(el * kDeg));
  QMatrix4x4 c2w; // camera 400 m up (NED -z) looking down (+z)
  c2w.translate(0, 0, -400.0f);
  c2w.rotate(180.0f, 1, 0, 0); // view -Z -> world +Z
  const ShadowCascadeSet set =
      fitShadowCascades(sun, c2w, 60.0f, 1.0f, kMaxCascades, kTile);
  const int ci = 2;
  const QMatrix4x4 inv = set.vp[ci].inverted();
  const int atlasW = set.atlasW(), atlasH = set.atlasH();

  // The shadow map: light depth of the ground, except behind the boundary
  // line (through the tile centre, at edgeDeg to the rows), where a caster
  // 80 m nearer the light stands.
  std::vector<float> depth(size_t(atlasW) * size_t(atlasH), 1.0f);
  auto groundDepth = [&](float cx, float cy) { // ndc -> depth at ground z = 0
    const QVector4D a = inv * QVector4D(cx, cy, -1.0f, 1.0f);
    const QVector4D b = inv * QVector4D(cx, cy, 1.0f, 1.0f);
    const float t = (0.0f - a.z() / a.w()) /
                    (b.z() / b.w() - a.z() / a.w()); // 0..1 along the ray
    return t;                                        // = (ndc z + 1) / 2
  };
  const float range = set.info[ci].y();
  const QVector2D dir(std::cos(edgeDeg * kDeg), std::sin(edgeDeg * kDeg));
  // Texel (from the tile centre) under the ground point (0, 0, 0): the
  // boundary line runs through it; only the texels around it are filled.
  const QVector4D o = set.vp[ci] * QVector4D(0, 0, 0, 1);
  const int ou = int(std::lround(o.x() * 0.5f * float(kTile)));
  const int ov = int(std::lround(o.y() * 0.5f * float(kTile)));
  const int span = 100;
  for (int j = -span; j <= span; ++j)
    for (int i = -span; i <= span; ++i) {
      const int tu = ou + i, tv = ov + j; // texel from the tile centre
      const float ndcX = (float(tu) + 0.5f) * 2.0f / float(kTile);
      const float ndcY = (float(tv) + 0.5f) * 2.0f / float(kTile);
      float d = groundDepth(ndcX, ndcY);
      // behind the boundary: left of the line through (ou, ov)
      if ((float(i) + 0.5f) * dir.y() - (float(j) + 0.5f) * dir.x() > 0.0f)
        d -= 80.0f / range;
      const int rowI = kTile / 2 + tv;
      const int colI = ci * kTile + kTile / 2 + tu;
      const size_t row = static_cast<size_t>(rowI);
      const size_t col = static_cast<size_t>(colI);
      depth[row * size_t(atlasW) + col] = d;
    }

  GLuint tex = 0;
  gl.glGenTextures(1, &tex);
  gl.glActiveTexture(GL_TEXTURE1);
  gl.glBindTexture(GL_TEXTURE_2D, tex);
  gl.glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT32F, atlasW, atlasH, 0,
                  GL_DEPTH_COMPONENT, GL_FLOAT, depth.data());
  gl.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  gl.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  gl.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
  gl.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
  gl.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE,
                     GL_COMPARE_REF_TO_TEXTURE);
  gl.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);

  QOpenGLShaderProgram prog;
  const QByteArray vs =
      "#version 330 core\n"
      "uniform float u_view;\n"
      "out vec3 v_world;\n"
      "void main() {\n"
      "  vec2 q = vec2(float(gl_VertexID & 1), float(gl_VertexID >> 1));\n"
      "  v_world = vec3((q - 0.5) * u_view, 0.0);\n"
      "  gl_Position = vec4(q * 2.0 - 1.0, 0.0, 1.0);\n"
      "}\n";
  const QByteArray fs = QByteArray("#version 330 core\n"
                                   "in vec3 v_world;\n"
                                   "out vec4 o_color;\n"
                                   "uniform vec3 u_campos;\n"
                                   "uniform vec3 u_sun;\n") +
                        cascadeShadowSource() +
                        "void main() {\n"
                        "  float s = csmVisibility(v_world, vec3(0, 0, -1),\n"
                        "                          normalize(u_sun), true);\n"
                        "  o_color = vec4(s, s, s, 1.0);\n"
                        "}\n";
  if (!prog.addShaderFromSourceCode(QOpenGLShader::Vertex, vs) ||
      !prog.addShaderFromSourceCode(QOpenGLShader::Fragment, fs) ||
      !prog.link()) {
    qWarning("shader: %s", qPrintable(prog.log()));
    gl.glDeleteTextures(1, &tex);
    return false;
  }
  prog.bind();
  CascadeUniforms cu;
  cu.resolve(&prog);
  cu.upload(&prog, set, true);
  prog.setUniformValue("u_view", kViewM);
  prog.setUniformValue("u_campos", c2w.map(QVector3D(0, 0, 0)));
  prog.setUniformValue("u_sun", sun);

  QOpenGLFramebufferObject fbo(kPx, kPx);
  fbo.bind();
  // creating the FBO bound its colour texture on the active unit
  gl.glActiveTexture(GL_TEXTURE1);
  gl.glBindTexture(GL_TEXTURE_2D, tex);
  gl.glViewport(0, 0, kPx, kPx);
  gl.glDisable(GL_DEPTH_TEST);
  GLuint vao = 0;
  gl.glGenVertexArrays(1, &vao);
  gl.glBindVertexArray(vao);
  gl.glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
  const QImage img = fbo.toImage().convertToFormat(QImage::Format_RGB32);
  fbo.release();
  if (qEnvironmentVariableIsSet("SHADOW_EDGE_DUMP"))
    img.save(QString("%1/edge_%2_%3.png")
                 .arg(qEnvironmentVariable("SHADOW_EDGE_DUMP"))
                 .arg(int(el))
                 .arg(int(edgeDeg)));
  gl.glDeleteVertexArrays(1, &vao);
  gl.glDeleteTextures(1, &tex);

  // The edge line in pixels: its tile-space direction `dir` through the tile
  // centre, mapped to the ground and on to the screen (x, y of the ground).
  auto groundOf = [&](float u, float v) { // texels from (ou, ov)
    const float ndcX = (float(ou) + u) * 2.0f / float(kTile);
    const float ndcY = (float(ov) + v) * 2.0f / float(kTile);
    const float t = groundDepth(ndcX, ndcY);
    const QVector4D w = inv * QVector4D(ndcX, ndcY, t * 2.0f - 1.0f, 1.0f);
    return QVector2D(w.x() / w.w(), w.y() / w.w());
  };
  const float pxPerM = float(kPx) / kViewM;
  auto toPx = [&](const QVector2D &g) {
    return QVector2D((g.x() / kViewM + 0.5f) * float(kPx),
                     (g.y() / kViewM + 0.5f) * float(kPx));
  };
  const QVector2D p0 = toPx(groundOf(0, 0));
  const QVector2D p1 = toPx(groundOf(dir.x(), dir.y()));
  const QVector2D along = (p1 - p0).normalized();
  const QVector2D nrm(-along.y(), along.x());
  const float texelPx = set.info[ci].x() * pxPerM; // a texel in pixels

  // Shadow amount per position along the edge: the integral of (1 - V) over
  // the perpendicular window +-10 texels, in texels, sampled in bins of one
  // texel along the edge, away from the frame's border.
  const float win = 10.0f * texelPx, half = 0.40f * float(kPx);
  const int bins = int(2.0f * half / texelPx);
  std::vector<double> acc(size_t(bins), 0.0), cnt(size_t(bins), 0.0);
  double darkSum = 0, darkN = 0, litSum = 0, litN = 0;
  for (int y = 0; y < kPx; ++y)
    for (int x = 0; x < kPx; ++x) {
      // image rows run top-down, the ground's y bottom-up
      const QVector2D qq(float(x) + 0.5f - p0.x(),
                         float(kPx) - (float(y) + 0.5f) - p0.y());
      const float t = QVector2D::dotProduct(qq, along);
      const float d = QVector2D::dotProduct(qq, nrm);
      const float vis = float(qRed(img.pixel(x, y))) / 255.0f;
      if (std::fabs(t) < half && std::fabs(d) < win) {
        const int b = std::clamp(int((t + half) / texelPx), 0, bins - 1);
        acc[size_t(b)] += double(1.0f - vis) * double(2.0f * win);
        cnt[size_t(b)] += 1.0;
      }
      if (std::fabs(t) < half) {
        // sign of d tells the caster side: behind the line is d > 0 or < 0
        if (d > 14.0f * texelPx) {
          darkSum += double(vis);
          darkN += 1;
        }
        if (d < -14.0f * texelPx) {
          litSum += double(vis);
          litN += 1;
        }
      }
    }
  // Detrended: a straight line through the staircase is the ideal edge.
  std::vector<double> c, tt;
  for (int b = 0; b < bins; ++b)
    if (cnt[size_t(b)] > 20.0) {
      c.push_back(acc[size_t(b)] / cnt[size_t(b)] / double(texelPx));
      tt.push_back(double(b));
    }
  const double n = double(std::max<size_t>(c.size(), 1));
  double mt = 0, mc = 0;
  for (size_t i = 0; i < c.size(); ++i) {
    mt += tt[i];
    mc += c[i];
  }
  mt /= n;
  mc /= n;
  double stt = 0, stc = 0;
  for (size_t i = 0; i < c.size(); ++i) {
    stt += (tt[i] - mt) * (tt[i] - mt);
    stc += (tt[i] - mt) * (c[i] - mc);
  }
  const double slope = stt > 0 ? stc / stt : 0.0;
  double var = 0;
  for (size_t i = 0; i < c.size(); ++i) {
    const double r = c[i] - mc - slope * (tt[i] - mt);
    var += r * r;
  }
  out->wander = std::sqrt(var / n);
  out->dark = darkN > 0 ? darkSum / darkN : -1.0;
  out->lit = litN > 0 ? litSum / litN : -1.0;
  return true;
}

} // namespace

class TstShadowEdge : public QObject {
  Q_OBJECT
private slots:
  void farCascadeEdgeDoesNotStairStep() {
    if (QGuiApplication::platformName() == "offscreen")
      QSKIP("needs a real GL platform: QT_QPA_PLATFORM=xcb on an Xvfb with "
            "LIBGL_ALWAYS_SOFTWARE=1");
    QSurfaceFormat fmt;
    fmt.setVersion(3, 3);
    fmt.setProfile(QSurfaceFormat::CoreProfile);
    QOpenGLContext ctx;
    ctx.setFormat(fmt);
    if (!ctx.create())
      QSKIP("no GL 3.3 context");
    QOffscreenSurface surf;
    surf.setFormat(ctx.format());
    surf.create();
    QVERIFY(ctx.makeCurrent(&surf));

    double worst = 0.0;
    for (float el : {8.0f, 12.0f})
      for (float ang : {8.0f, 27.0f, 63.0f}) {
        Edge e;
        QVERIFY2(renderEdge(ctx, el, ang, &e), "shader did not build");
        qInfo("sun %2.0f deg, edge %2.0f deg to the rows: wander %.4f texel, "
              "behind %.2f, in front %.2f",
              double(el), double(ang), e.wander, e.dark, e.lit);
        worst = std::max(worst, e.wander);
        // still an edge, not a smear: dark behind it, lit in front
        QVERIFY2(std::min(e.dark, e.lit) >= 0.0, "no pixels measured");
        QVERIFY2(e.dark < 0.1 && e.lit > 0.9,
                 "the far shadow edge is smeared or missing");
      }
    qInfo("worst wander %.4f texel (bound %.2f)", worst, kMaxWander);
    QVERIFY2(worst < kMaxWander,
             "the far cascade's shadow edge is saw-toothed");
    ctx.doneCurrent();
  }
};

QTEST_MAIN(TstShadowEdge)
#include "tst_shadow_edge.moc"
