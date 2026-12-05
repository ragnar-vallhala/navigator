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
// tst_shadow_facets - a faceted sun-facing slope must not shade itself.
//
// The terrain mesh is coarse (2 m cells) and on a steep slope its triangles
// are not the smooth surface: some turn away from the sun although the slope
// as a whole faces it. Drawn into the shadow map as it is, the mesh shades
// those facets by the ones in front of them, and the lit ground is painted
// with blocks of false shadow (the surface is shaded with the smooth normal,
// so the eye reads them as acne). The receiver-plane term used to be taken
// from the screen derivatives of the position, which are garbage across a
// triangle edge, and lit a zig-zag of slivers inside real shadow.
//
// The test builds that situation with the real pieces: a triangulated ground
// (a plateau, then a steep ramp facing the sun with a pseudo-random relief
// added to its nodes, so a share of its triangles faces away from the sun)
// and a wall on the plateau, drawn into a depth atlas with the matrices of
// fitShadowCascades(), then seen from above through csmVisibility() with the
// smooth normal of the ramp, once per cascade (the camera height picks it).
// By definition the whole ramp and the plateau in front of the wall are lit;
// the plateau behind the wall is in its shadow.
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

constexpr int kPx = 360;        // the frame is kPx x kPx pixels
constexpr float kViewM = 36.0f; // ... covering kViewM x kViewM m of ground
constexpr int kTile = kShadowSizeHigh;
constexpr float kDeg = 0.01745329252f;
constexpr float kSunElDeg = 30.0f;  // the sun is behind +x, 30 deg up
constexpr float kRampSlope = 1.73f; // rise per metre, 65 deg
constexpr float kCellM = 2.0f;      // the terrain mesh's cell
constexpr float kReliefM = 2.0f;    // node height noise on the ramp
constexpr float kWallX = -2.0f;     // the wall on the plateau
constexpr int kPatch = 3;           // half width of the patch rampMin looks at
constexpr float kMinLit = 0.9f;     // lowest visibility allowed where lit
constexpr float kMaxDark = 0.3f;    // highest allowed behind the wall

float hash01(int i, int j) {
  unsigned h = unsigned(i) * 73856093u ^ unsigned(j) * 19349663u;
  h ^= h >> 13;
  h *= 0x5bd1e995u;
  h ^= h >> 15;
  return float(h & 0xffffu) / 65535.0f;
}

// Height of the ground above z = 0 (the plateau) at a node.
float nodeHeight(int i, int j, float x) {
  if (x <= 0.0f)
    return 0.0f;
  float h = -kRampSlope * x;
  if (x >= 2.0f && x <= 12.0f)
    h += kReliefM *
         ((i & 1 ? 1.0f : -1.0f) + 0.5f * (2.0f * hash01(i, j) - 1.0f));
  return h;
}

struct Geometry {
  std::vector<float> ground; // triangles, xyz in NED (z = -height)
  std::vector<float> wall;
  int facing = 0, away = 0; // ramp triangles toward / away from the sun
};

Geometry buildGeometry(const QVector3D &sun, float wallHeight, float wallX,
                       float wallBottom) {
  Geometry g;
  const int n = int(kViewM / kCellM) + 1;
  const float x0 = -0.5f * kViewM;
  auto node = [&](int i, int j) {
    const float x = x0 + float(i) * kCellM, y = x0 + float(j) * kCellM;
    return QVector3D(x, y, -nodeHeight(i, j, x));
  };
  auto tri = [&](QVector3D a, QVector3D b, QVector3D c) {
    for (const QVector3D &p : {a, b, c}) {
      g.ground.push_back(p.x());
      g.ground.push_back(p.y());
      g.ground.push_back(p.z());
    }
    const QVector3D f = QVector3D::crossProduct(b - a, c - a);
    const float x = (a.x() + b.x() + c.x()) / 3.0f;
    if (x > 2.0f && x < 12.0f) {
      QVector3D nrm = f.normalized();
      if (nrm.z() > 0.0f)
        nrm = -nrm; // up
      (QVector3D::dotProduct(nrm, sun) > 0.0f ? g.facing : g.away)++;
    }
  };
  for (int j = 0; j + 1 < n; ++j)
    for (int i = 0; i + 1 < n; ++i) {
      const QVector3D a = node(i, j), b = node(i + 1, j),
                      c = node(i + 1, j + 1), d = node(i, j + 1);
      if ((i + j) & 1) {
        tri(a, b, c);
        tri(a, c, d);
      } else {
        tri(a, b, d);
        tri(b, c, d);
      }
    }
  // The wall: a vertical quad standing on the plateau, across the sun.
  const float w = 10.0f;
  const QVector3D q[4] = {{wallX, -w, -wallBottom},
                          {wallX, w, -wallBottom},
                          {wallX, w, -wallHeight},
                          {wallX, -w, -wallHeight}};
  for (int k : {0, 1, 2, 0, 2, 3}) {
    g.wall.push_back(q[k].x());
    g.wall.push_back(q[k].y());
    g.wall.push_back(q[k].z());
  }
  return g;
}

struct Result {
  double rampMin = 1.0;   // lowest 7x7-patch visibility over the lit ramp
  double rampFalse = 0.0; // share of its pixels below kMinLit
  double plateauMin = 1.0;
  double shadowMax = 0.0; // highest visibility behind the wall
  int facing = 0, away = 0;
  // visibility averaged over |y| < 6 m, one value per pixel row (row r is
  // ground x = (r + 0.5) / kPx * kViewM - kViewM / 2)
  std::vector<double> profile;
};

bool render(QOpenGLContext &ctx, float camHeight, float wallHeight, float skipM,
            int *cascade, Result *out, float wallX = kWallX,
            float wallBottom = 0.0f) {
  QOpenGLExtraFunctions gl(&ctx);
  const QVector3D sun(std::cos(kSunElDeg * kDeg), 0.0f,
                      -std::sin(kSunElDeg * kDeg));
  QMatrix4x4 c2w; // camera above the plateau looking down (+z in NED)
  c2w.translate(0, 0, -camHeight);
  c2w.rotate(180.0f, 1, 0, 0);
  const ShadowCascadeSet set =
      fitShadowCascades(sun, c2w, 60.0f, 1.0f, kMaxCascades, kTile);
  const float pushM = terrainShadowPushM(std::sin(kSunElDeg * kDeg));
  const Geometry geo = buildGeometry(sun, wallHeight, wallX, wallBottom);
  out->facing = geo.facing;
  out->away = geo.away;

  // The depth atlas: both meshes through each cascade's matrix.
  GLuint tex = 0;
  gl.glGenTextures(1, &tex);
  gl.glActiveTexture(GL_TEXTURE1);
  gl.glBindTexture(GL_TEXTURE_2D, tex);
  gl.glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT32F, set.atlasW(),
                  set.atlasH(), 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
  gl.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  gl.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  gl.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
  gl.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
  gl.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE,
                     GL_COMPARE_REF_TO_TEXTURE);
  gl.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
  GLuint depthFbo = 0;
  gl.glGenFramebuffers(1, &depthFbo);
  gl.glBindFramebuffer(GL_FRAMEBUFFER, depthFbo);
  gl.glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D,
                            tex, 0);
  const GLenum none = GL_NONE;
  gl.glDrawBuffers(1, &none);
  gl.glReadBuffer(GL_NONE);
  if (gl.glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
    qWarning("depth FBO incomplete");
    return false;
  }

  GLuint vbo[2] = {0, 0};
  gl.glGenBuffers(2, vbo);
  const std::vector<float> *meshes[2] = {&geo.ground, &geo.wall};
  GLuint vaos[2] = {0, 0};
  gl.glGenVertexArrays(2, vaos);
  for (int m = 0; m < 2; ++m) {
    gl.glBindVertexArray(vaos[m]);
    gl.glBindBuffer(GL_ARRAY_BUFFER, vbo[m]);
    gl.glBufferData(GL_ARRAY_BUFFER,
                    GLsizeiptr(meshes[m]->size() * sizeof(float)),
                    meshes[m]->data(), GL_STATIC_DRAW);
    gl.glEnableVertexAttribArray(0);
    gl.glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 0, nullptr);
  }

  QOpenGLShaderProgram depthProg;
  if (!depthProg.addShaderFromSourceCode(
          QOpenGLShader::Vertex, "#version 330 core\n"
                                 "layout(location = 0) in vec3 a_pos;\n"
                                 "uniform mat4 u_vp;\n"
                                 "uniform float u_push;\n"
                                 "void main() {\n"
                                 "  gl_Position = u_vp * vec4(a_pos, 1.0);\n"
                                 "  gl_Position.z -= u_push * gl_Position.w;\n"
                                 "}\n") ||
      !depthProg.addShaderFromSourceCode(
          QOpenGLShader::Fragment, "#version 330 core\nvoid main() {}\n") ||
      !depthProg.link()) {
    qWarning("depth shader: %s", qPrintable(depthProg.log()));
    return false;
  }
  depthProg.bind();
  gl.glEnable(GL_DEPTH_TEST);
  gl.glDepthMask(GL_TRUE);
  gl.glDisable(GL_CULL_FACE);
  gl.glEnable(GL_SCISSOR_TEST);
  gl.glClearDepthf(1.0f);
  for (int ci = 0; ci < set.count; ++ci) {
    gl.glViewport(ci * kTile, 0, kTile, kTile);
    gl.glScissor(ci * kTile, 0, kTile, kTile);
    gl.glClear(GL_DEPTH_BUFFER_BIT);
    depthProg.setUniformValue("u_vp", set.vp[ci]);
    for (int m = 0; m < 2; ++m) {
      // as the renderer does: the terrain only, away from the sun
      depthProg.setUniformValue(
          "u_push", m == 0 ? -2.0f * pushM / set.info[ci].y() : 0.0f);
      gl.glBindVertexArray(vaos[m]);
      gl.glDrawArrays(GL_TRIANGLES, 0, GLsizei(meshes[m]->size() / 3));
    }
  }
  gl.glDisable(GL_SCISSOR_TEST);
  depthProg.release();

  // The lit pass: the ground from above, its colour is the visibility.
  QOpenGLShaderProgram prog;
  const QByteArray vs =
      "#version 330 core\n"
      "layout(location = 0) in vec3 a_pos;\n"
      "uniform float u_view;\n"
      "out vec3 v_world;\n"
      "void main() {\n"
      "  v_world = a_pos;\n"
      "  gl_Position = vec4(a_pos.y * 2.0 / u_view, -a_pos.x * 2.0 / u_view,\n"
      "                     0.0, 1.0);\n"
      "}\n";
  // The smooth normal of the ground (what the shaded surface uses): the
  // ramp's plane for x > 0, straight up elsewhere.
  const QByteArray fs = QByteArray("#version 330 core\n"
                                   "in vec3 v_world;\n"
                                   "out vec4 o_color;\n"
                                   "uniform vec3 u_campos;\n"
                                   "uniform vec3 u_sun;\n"
                                   "uniform vec3 u_ramp;\n") +
                        cascadeShadowSource() +
                        "void main() {\n"
                        "  vec3 n = v_world.x > 0.0 ? normalize(u_ramp)\n"
                        "                           : vec3(0.0, 0.0, -1.0);\n"
                        "  float s = csmVisibility(v_world, n,\n"
                        "                          normalize(u_sun), true);\n"
                        "  o_color = vec4(s, s, s, 1.0);\n"
                        "}\n";
  if (!prog.addShaderFromSourceCode(QOpenGLShader::Vertex, vs) ||
      !prog.addShaderFromSourceCode(QOpenGLShader::Fragment, fs) ||
      !prog.link()) {
    qWarning("shader: %s", qPrintable(prog.log()));
    return false;
  }
  prog.bind();
  CascadeUniforms cu;
  cu.resolve(&prog);
  cu.upload(&prog, set, true);
  prog.setUniformValue("u_view", kViewM);
  prog.setUniformValue("u_campos", c2w.map(QVector3D(0, 0, 0)));
  prog.setUniformValue("u_sun", sun);
  // surface normal in NED: the ground falls toward +x (the sun) and faces it
  prog.setUniformValue("u_ramp", QVector3D(kRampSlope, 0.0f, -1.0f));

  QOpenGLFramebufferObject fbo(kPx, kPx);
  fbo.bind();
  gl.glActiveTexture(GL_TEXTURE1); // creating the FBO bound its colour texture
  gl.glBindTexture(GL_TEXTURE_2D, tex);
  gl.glViewport(0, 0, kPx, kPx);
  gl.glDisable(GL_DEPTH_TEST);
  gl.glClearColor(1.0f, 0.0f, 1.0f, 1.0f);
  gl.glClear(GL_COLOR_BUFFER_BIT);
  gl.glBindVertexArray(vaos[0]);
  gl.glDrawArrays(GL_TRIANGLES, 0, GLsizei(geo.ground.size() / 3));
  const QImage img = fbo.toImage().convertToFormat(QImage::Format_RGB32);
  fbo.release();
  if (qEnvironmentVariableIsSet("SHADOW_FACETS_DUMP"))
    img.save(QString("%1/facets_cam%2.png")
                 .arg(qEnvironmentVariable("SHADOW_FACETS_DUMP"))
                 .arg(int(camHeight)));
  gl.glBindVertexArray(0);
  gl.glDeleteVertexArrays(2, vaos);
  gl.glDeleteBuffers(2, vbo);
  gl.glDeleteFramebuffers(1, &depthFbo);
  gl.glDeleteTextures(1, &tex);

  // Which cascade the ramp used: by the camera depth of its middle.
  const float depthMid = camHeight + kRampSlope * 6.0f;
  *cascade = depthMid > set.splits.y() ? 2 : depthMid > set.splits.x() ? 1 : 0;

  // Regions, in world x (screen x = world y, screen y = -world x downward).
  auto worldOf = [&](int px, int py) {
    return QVector2D((float(py) + 0.5f) / float(kPx) * kViewM - 0.5f * kViewM,
                     (float(px) + 0.5f) / float(kPx) * kViewM - 0.5f * kViewM);
  };
  double rampN = 0, rampBad = 0;
  const float shadowEnd = kWallX - wallHeight / std::tan(kSunElDeg * kDeg);
  for (int py = 0; py < kPx; ++py)
    for (int px = 0; px < kPx; ++px) {
      const QVector2D w = worldOf(px, py); // (x, y)
      const double v = double(qRed(img.pixel(px, py))) / 255.0;
      // The screen derivatives that give the facet normal are wrong along a
      // triangle edge, so a pixel or two there may fall dark; a false-shadow
      // block is many pixels across. rampMin is the lowest value of the
      // brightest pixel within kPatch px: a dark patch wider than that.
      double best = 0.0;
      for (int dy = -kPatch; dy <= kPatch; ++dy)
        for (int dx = -kPatch; dx <= kPatch; ++dx)
          best = std::max(
              best, double(qRed(img.pixel(std::clamp(px + dx, 0, kPx - 1),
                                          std::clamp(py + dy, 0, kPx - 1)))) /
                        255.0);
      if (std::fabs(w.y()) > 9.0f)
        continue;
      if (w.x() > 3.5f && w.x() < 10.5f) { // inside the relief, off its edges
        out->rampMin = std::min(out->rampMin, best);
        rampN += 1;
        rampBad += v < double(kMinLit) ? 1 : 0;
      } else if (w.x() > kWallX + 1.0f && w.x() < -0.8f) {
        out->plateauMin = std::min(out->plateauMin, v);
      } else if (w.x() < kWallX - skipM &&
                 w.x() > std::max(shadowEnd, -16.0f) + 1.5f) {
        out->shadowMax = std::max(out->shadowMax, v);
      }
    }
  out->profile.assign(size_t(kPx), 0.0);
  for (int py = 0; py < kPx; ++py) {
    double sum = 0, cnt = 0;
    for (int px = 0; px < kPx; ++px)
      if (std::fabs(worldOf(px, py).y()) < 6.0f) {
        sum += double(qRed(img.pixel(px, py))) / 255.0;
        cnt += 1;
      }
    out->profile[size_t(py)] = cnt > 0 ? sum / cnt : 0.0;
  }
  out->rampFalse = rampN > 0 ? rampBad / rampN : 1.0;
  return true;
}

} // namespace

class TstShadowFacets : public QObject {
  Q_OBJECT
private slots:
  void facetedSlopeIsLitAndTheWallStillShades() {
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

    // camera height above the plateau, wall height: near, middle, far cascade
    // and how far behind the wall's foot the shadow is measured from: the
    // map's bias keeps its first few texels lit, more in the coarse cascades
    struct Case {
      float cam, wall, skip;
    };
    QString bad;
    for (const Case c : {Case{10.0f, 3.0f, 4.0f}, Case{120.0f, 12.0f, 4.0f},
                         Case{400.0f, 40.0f, 10.0f}}) {
      Result r;
      int cascade = -1;
      QVERIFY2(render(ctx, c.cam, c.wall, c.skip, &cascade, &r),
               "render failed");
      qInfo("cascade %d: ramp min %.3f (%.2f %% below %.1f), plateau min %.3f, "
            "behind the wall max %.3f; %d/%d ramp triangles turn from the sun",
            cascade, r.rampMin, 100.0 * r.rampFalse, double(kMinLit),
            r.plateauMin, r.shadowMax, r.away, r.away + r.facing);
      // the test is only meaningful if the mesh really has such facets
      QVERIFY2(r.away * 8 > r.away + r.facing,
               "the ramp has too few facets turned from the sun");
      if (r.rampMin <= double(kMinLit))
        bad += QString("cascade %1: false shadow on the lit, faceted slope\n")
                   .arg(cascade);
      if (r.plateauMin <= double(kMinLit))
        bad += QString("cascade %1: false shadow on the plateau in front of "
                       "the wall\n")
                   .arg(cascade);
      if (r.shadowMax >= double(kMaxDark))
        bad += QString("cascade %1: the wall's real shadow was lightened\n")
                   .arg(cascade);
    }
    QVERIFY2(bad.isEmpty(), qPrintable(bad));
    ctx.doneCurrent();
  }

  // A caster standing on the faceted slope shades the ground from its
  // contact line on. The relief bias that keeps the slope from shading
  // itself must not detach the shadow: a metric depth bias lets the lit gap
  // grow with the depth between the caster and the ground behind it.
  void casterShadowStartsAtItsContactLine() {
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

    constexpr float kContactX = 7.0f; // the wall's foot, on the ramp
    constexpr float kWallTall = 12.0f;
    constexpr float kBrightAhead = 0.9f; // sun side of the contact line
    constexpr float kDarkFromM =
        1.5f; // shadow started by here (measured 0.5-1.1 m)
    constexpr float kDarkToM = 3.0f; // ... and last at least to here
    const float groundH = -kRampSlope * kContactX;
    // camera heights that put the ramp in cascade 0, 1 and 2; the far one is
    // measured and printed but its 0.9 m texels cannot meet a 1 m contact
    struct Case {
      float cam;
      bool asserted;
    };
    QString bad;
    for (const Case c :
         {Case{10.0f, true}, Case{120.0f, true}, Case{400.0f, false}}) {
      Result r;
      int cascade = -1;
      QVERIFY2(render(ctx, c.cam, groundH + kWallTall, 0.0f, &cascade, &r,
                      kContactX, groundH - 8.0f),
               "render failed");
      auto at = [&](float x) { // profile at ground x
        const int row = int((x + 0.5f * kViewM) / kViewM * float(kPx));
        return r.profile[size_t(std::clamp(row, 0, kPx - 1))];
      };
      double ahead = 1.0, behind = 0.0;
      for (int i = 5; i < 30; ++i)
        ahead = std::min(ahead, at(kContactX + 0.1f * float(i)));
      for (int i = int(kDarkFromM * 10.0f); i <= int(kDarkToM * 10.0f); ++i)
        behind = std::max(behind, at(kContactX - 0.1f * float(i)));
      // first row behind the contact line that is dark
      float darkAt = -1.0f;
      for (int i = 0; i < 80; ++i)
        if (at(kContactX - 0.1f * float(i)) < 0.3) {
          darkAt = 0.1f * float(i);
          break;
        }
      qInfo(
          "cascade %d: caster on the ramp: lit ahead min %.3f, dark %.1f-%.1f "
          "m behind max %.3f, shadow starts %.1f m behind the contact line",
          cascade, ahead, double(kDarkFromM), double(kDarkToM), behind,
          double(darkAt));
      if (!c.asserted)
        continue;
      if (ahead <= double(kBrightAhead))
        bad += QString("cascade %1: ground ahead of the caster is shaded\n")
                   .arg(cascade);
      if (behind >= double(kMaxDark))
        bad += QString("cascade %1: the shadow is detached from the caster: "
                       "lit %2 between %3 and %4 m behind its foot, it starts "
                       "%5 m behind\n")
                   .arg(cascade)
                   .arg(behind)
                   .arg(double(kDarkFromM))
                   .arg(double(kDarkToM))
                   .arg(double(darkAt));
    }
    QVERIFY2(bad.isEmpty(), qPrintable(bad));
    ctx.doneCurrent();
  }
};

QTEST_MAIN(TstShadowFacets)
#include "tst_shadow_facets.moc"
