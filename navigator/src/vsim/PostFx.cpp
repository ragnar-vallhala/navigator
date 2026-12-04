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
// PostFx.cpp - see PostFx.h for the design.
#include "PostFx.h"

#include <QByteArray>
#include <QOpenGLContext>
#include <QOpenGLShaderProgram>
#include <QSurfaceFormat>

#include <algorithm>

namespace vsim {

namespace {

#ifndef GL_RGBA16F
#define GL_RGBA16F 0x881A
#endif
#ifndef GL_DEPTH24_STENCIL8
#define GL_DEPTH24_STENCIL8 0x88F0
#endif
#ifndef GL_DEPTH_STENCIL_ATTACHMENT
#define GL_DEPTH_STENCIL_ATTACHMENT 0x821A
#endif

const char *kVertex = R"GLSL(
out vec2 v_uv;
void main() {
  const vec2 verts[3] = vec2[3](vec2(-1.0, -1.0), vec2(3.0, -1.0), vec2(-1.0, 3.0));
  vec2 p = verts[gl_VertexID];
  v_uv = p * 0.5 + 0.5;
  gl_Position = vec4(p, 0.0, 1.0);
}
)GLSL";

// Bright pass + first downsample. Only the part of a pixel above 1.0 goes on,
// scaled along the pixel's own colour (excess = c * (m - 1) / m, m = max
// channel) so a warm highlight keeps its hue instead of leaving only its red.
// Four bilinear taps at +-1 source texel cover a 4x4 footprint; the per-tap cap
// stops a single absurdly bright pixel from flickering the whole glow.
const char *kPreFrag = R"GLSL(
in vec2 v_uv;
out vec4 o_color;
uniform sampler2D u_src;
uniform vec2 u_texel;   // 1 / source size
vec3 excess(vec3 c) {
  float m = max(max(c.r, c.g), c.b);
  float e = clamp(m - 1.0, 0.0, 64.0);
  return m > 1.0 ? c * (e / m) : vec3(0.0);
}
void main() {
  vec3 s = excess(texture(u_src, v_uv + u_texel * vec2(-1.0, -1.0)).rgb)
         + excess(texture(u_src, v_uv + u_texel * vec2( 1.0, -1.0)).rgb)
         + excess(texture(u_src, v_uv + u_texel * vec2(-1.0,  1.0)).rgb)
         + excess(texture(u_src, v_uv + u_texel * vec2( 1.0,  1.0)).rgb);
  o_color = vec4(s * 0.25, 1.0);
}
)GLSL";

const char *kDownFrag = R"GLSL(
in vec2 v_uv;
out vec4 o_color;
uniform sampler2D u_src;
uniform vec2 u_texel;   // 1 / source size
void main() {
  vec3 s = texture(u_src, v_uv + u_texel * vec2(-1.0, -1.0)).rgb
         + texture(u_src, v_uv + u_texel * vec2( 1.0, -1.0)).rgb
         + texture(u_src, v_uv + u_texel * vec2(-1.0,  1.0)).rgb
         + texture(u_src, v_uv + u_texel * vec2( 1.0,  1.0)).rgb;
  o_color = vec4(s * 0.25, 1.0);
}
)GLSL";

// 3x3 tent (1 2 1 / 2 4 2 / 1 2 1) of the smaller level, added onto the bigger.
const char *kUpFrag = R"GLSL(
in vec2 v_uv;
out vec4 o_color;
uniform sampler2D u_src;
uniform vec2 u_texel;   // 1 / source (smaller level) size
void main() {
  vec3 s = texture(u_src, v_uv).rgb * 4.0;
  s += texture(u_src, v_uv + u_texel * vec2(-1.0,  0.0)).rgb * 2.0;
  s += texture(u_src, v_uv + u_texel * vec2( 1.0,  0.0)).rgb * 2.0;
  s += texture(u_src, v_uv + u_texel * vec2( 0.0, -1.0)).rgb * 2.0;
  s += texture(u_src, v_uv + u_texel * vec2( 0.0,  1.0)).rgb * 2.0;
  s += texture(u_src, v_uv + u_texel * vec2(-1.0, -1.0)).rgb;
  s += texture(u_src, v_uv + u_texel * vec2( 1.0, -1.0)).rgb;
  s += texture(u_src, v_uv + u_texel * vec2(-1.0,  1.0)).rgb;
  s += texture(u_src, v_uv + u_texel * vec2( 1.0,  1.0)).rgb;
  o_color = vec4(s * (1.0 / 16.0), 1.0);
}
)GLSL";

const char *kResolveFrag = R"GLSL(
in vec2 v_uv;
out vec4 o_color;
uniform sampler2D u_scene;
uniform sampler2D u_bloom;
uniform float u_exposure;
uniform float u_bloomStrength;  // 0: no bloom (the texture is not read)
uniform float u_ditherAmp;      // 0: off, else 1 / 255
uniform float u_tone;           // 0: no tone curve (8-bit target: already display-referred)
const float kKnee = 0.98;

// Identity up to the knee; above it the max channel rolls off towards 1 with
// slope 1 at the knee, and very bright colours go to white.
vec3 tonemap(vec3 c) {
  float m = max(max(c.r, c.g), c.b);
  if (m <= kKnee)
    return c;
  float h = 1.0 - kKnee;
  float x = (m - kKnee) / h;
  float mo = kKnee + h * x / (1.0 + x);
  vec3 o = c * (mo / m);
  return mix(o, vec3(mo), smoothstep(kKnee, kKnee + 2.0, m));
}

uint pcg(uint v) {
  uint s = v * 747796405u + 2891336453u;
  uint w = ((s >> ((s >> 28u) + 4u)) ^ s) * 277803737u;
  return (w >> 22u) ^ w;
}
// Triangular-PDF noise in (-1, 1): the sum of two independent uniforms. Fixed
// per pixel (not animated): identical frames stay identical, which the tests and
// screenshot comparisons rely on, and a still image has no flicker.
float tpdf(ivec2 p) {
  uint h1 = pcg(uint(p.x) + pcg(uint(p.y)));
  uint h2 = pcg(h1 ^ 0x9e3779b9u);
  return float(h1 >> 8) * (1.0 / 16777216.0) + float(h2 >> 8) * (1.0 / 16777216.0) - 1.0;
}

void main() {
  vec3 c = texture(u_scene, v_uv).rgb * u_exposure;
  if (u_tone > 0.5)
    c = tonemap(c);
  if (u_bloomStrength > 0.0)
    c += texture(u_bloom, v_uv).rgb * u_bloomStrength;
  c += tpdf(ivec2(gl_FragCoord.xy)) * u_ditherAmp;
  o_color = vec4(c, 1.0);
}
)GLSL";

QByteArray header(bool gles) {
  return gles ? QByteArray("#version 300 es\nprecision highp float;\nprecision highp int;\n")
              : QByteArray("#version 330 core\n");
}

QOpenGLShaderProgram *build(const char *name, bool gles, const char *frag) {
  auto *p = new QOpenGLShaderProgram;
  const QByteArray h = header(gles);
  if (!p->addShaderFromSourceCode(QOpenGLShader::Vertex, h + kVertex) ||
      !p->addShaderFromSourceCode(QOpenGLShader::Fragment, h + frag) || !p->link()) {
    qWarning("[PostFx] %s shader failed: %s", name, qPrintable(p->log()));
    delete p;
    return nullptr;
  }
  return p;
}

} // namespace

PostFx::PostFx() = default;
PostFx::~PostFx() { // GL objects must be released by release() with a context current
  delete progPre_;
  delete progDown_;
  delete progUp_;
  delete progResolve_;
}

bool PostFx::enabledByEnv() { return qgetenv("NAV_POSTFX") != "0"; }

bool PostFx::init(QOpenGLContext *ctx) {
  release();
  if (!ctx || !ctx->isValid())
    return false;
  initializeOpenGLFunctions();
  gles_ = ctx->isOpenGLES();
  forceFallback_ = qgetenv("NAV_POSTFX_RGBA8") == "1";
  if (qgetenv("NAV_DITHER") == "0")
    dither = false;
  if (qgetenv("NAV_BLOOM") == "0")
    bloomStrength = 0.0f;
  if (qEnvironmentVariableIsSet("NAV_EXPOSURE"))
    exposure = qEnvironmentVariable("NAV_EXPOSURE").toFloat();
  progPre_ = build("prefilter", gles_, kPreFrag);
  progDown_ = build("downsample", gles_, kDownFrag);
  progUp_ = build("upsample", gles_, kUpFrag);
  progResolve_ = build("resolve", gles_, kResolveFrag);
  if (!progPre_ || !progDown_ || !progUp_ || !progResolve_) {
    release();
    return false;
  }
  glGenVertexArrays(1, &vao_);
  ready_ = true;
  return true;
}

void PostFx::freeTargets() {
  for (int i = 0; i < kMaxBloomLevels; ++i) {
    if (mipFbo_[i])
      glDeleteFramebuffers(1, &mipFbo_[i]);
    if (mipTex_[i])
      glDeleteTextures(1, &mipTex_[i]);
    mipFbo_[i] = mipTex_[i] = 0;
  }
  if (fbo_)
    glDeleteFramebuffers(1, &fbo_);
  if (msFbo_)
    glDeleteFramebuffers(1, &msFbo_);
  if (colour_)
    glDeleteTextures(1, &colour_);
  if (msColour_)
    glDeleteRenderbuffers(1, &msColour_);
  if (depth_)
    glDeleteRenderbuffers(1, &depth_);
  fbo_ = msFbo_ = colour_ = msColour_ = depth_ = 0;
  samples_ = 0;
  levels_ = 0;
  size_ = QSize();
}

void PostFx::release() {
  if (vao_ || fbo_ || msFbo_ || colour_ || msColour_ || depth_ || mipTex_[0]) {
    freeTargets();
    if (vao_)
      glDeleteVertexArrays(1, &vao_);
  }
  vao_ = 0;
  failedSize_ = QSize();
  loggedKind_ = -1;
  delete progPre_;
  delete progDown_;
  delete progUp_;
  delete progResolve_;
  progPre_ = progDown_ = progUp_ = progResolve_ = nullptr;
  ready_ = false;
}

int PostFx::liveObjects() const {
  int n = vao_ ? 1 : 0;
  n += (progPre_ ? 1 : 0) + (progDown_ ? 1 : 0) + (progUp_ ? 1 : 0) + (progResolve_ ? 1 : 0);
  n += (fbo_ ? 1 : 0) + (msFbo_ ? 1 : 0) + (colour_ ? 1 : 0) + (msColour_ ? 1 : 0) +
       (depth_ ? 1 : 0);
  for (int i = 0; i < kMaxBloomLevels; ++i)
    n += (mipFbo_[i] ? 1 : 0) + (mipTex_[i] ? 1 : 0);
  return n;
}

namespace {
void setupTexture(QOpenGLExtraFunctions *f, unsigned tex, int w, int h, bool hdr) {
  f->glBindTexture(GL_TEXTURE_2D, tex);
  if (hdr)
    f->glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, w, h, 0, GL_RGBA, GL_HALF_FLOAT, nullptr);
  else
    f->glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
  f->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  f->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  f->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
  f->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
}
} // namespace

// Colour (float when the context renders to it) + depth/stencil, then the bloom
// pyramid. A float target that turns out incomplete falls back to RGBA8.
bool PostFx::buildTargets(int w, int h) {
  freeTargets();
  const QSurfaceFormat fmt = QOpenGLContext::currentContext()->format();
  bool canFloat = !forceFallback_;
  if (canFloat && gles_) {
    const QOpenGLContext *c = QOpenGLContext::currentContext();
    canFloat = fmt.majorVersion() > 3 || (fmt.majorVersion() == 3 && fmt.minorVersion() >= 2) ||
               c->hasExtension("GL_EXT_color_buffer_float");
  }
  GLint prevTex = 0, prevRb = 0;
  glGetIntegerv(GL_TEXTURE_BINDING_2D, &prevTex);
  glGetIntegerv(GL_RENDERBUFFER_BINDING, &prevRb);
  while (glGetError() != GL_NO_ERROR) {
  } // not ours
  // Sample count of the window (its own AA); the scene target matches it.
  GLint maxSamples = 0;
  glGetIntegerv(GL_MAX_SAMPLES, &maxSamples);
  // NAV_POSTFX_MSAA=0 keeps the scene target single-sampled (pixel-statistics tests).
  const bool noMsaa = qEnvironmentVariable("NAV_POSTFX_MSAA") == QLatin1String("0");
  const int wantSamples = noMsaa ? 0 : std::min(std::max(fmt.samples(), 0), int(maxSamples));
  // Tries: float + MSAA, float, 8-bit + MSAA, 8-bit. First complete one wins.
  for (int attempt = 0; attempt < 4; ++attempt) {
    float_ = canFloat && attempt < 2;
    const int ms = (attempt % 2 == 0 && wantSamples > 1) ? wantSamples : 0;
    if (attempt % 2 == 1 && wantSamples <= 1)
      continue; // would repeat the previous try
    glGenTextures(1, &colour_);
    setupTexture(this, colour_, w, h, float_);
    glGenFramebuffers(1, &fbo_);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, colour_, 0);
    glGenRenderbuffers(1, &depth_);
    glBindRenderbuffer(GL_RENDERBUFFER, depth_);
    bool ok = true;
    if (ms > 0) {
      glRenderbufferStorageMultisample(GL_RENDERBUFFER, ms, GL_DEPTH24_STENCIL8, w, h);
      glGenRenderbuffers(1, &msColour_);
      glBindRenderbuffer(GL_RENDERBUFFER, msColour_);
      glRenderbufferStorageMultisample(GL_RENDERBUFFER, ms, float_ ? GL_RGBA16F : GL_RGBA8, w, h);
      glGenFramebuffers(1, &msFbo_);
      glBindFramebuffer(GL_FRAMEBUFFER, msFbo_);
      glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, msColour_);
      glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER,
                                depth_);
      ok = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
      glBindFramebuffer(GL_FRAMEBUFFER, fbo_);
      ok = ok && glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
    } else {
      glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, w, h);
      glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER,
                                depth_);
      ok = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
    }
    if (ok && glGetError() == GL_NO_ERROR) {
      samples_ = ms;
      break;
    }
    while (glGetError() != GL_NO_ERROR) {
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    freeTargets();
  }
  glBindTexture(GL_TEXTURE_2D, GLuint(prevTex));
  glBindRenderbuffer(GL_RENDERBUFFER, GLuint(prevRb));
  if (!fbo_)
    return false;
  size_ = QSize(w, h);

  levels_ = 0;
  if (float_) {
    QSize s(w, h);
    for (int i = 0; i < kMaxBloomLevels; ++i) {
      s = QSize(std::max(1, (s.width() + 1) / 2), std::max(1, (s.height() + 1) / 2));
      if (i > 0 && std::min(s.width(), s.height()) < 2)
        break;
      glGenTextures(1, &mipTex_[i]);
      setupTexture(this, mipTex_[i], s.width(), s.height(), true);
      glGenFramebuffers(1, &mipFbo_[i]);
      glBindFramebuffer(GL_FRAMEBUFFER, mipFbo_[i]);
      glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, mipTex_[i], 0);
      if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        glDeleteFramebuffers(1, &mipFbo_[i]);
        glDeleteTextures(1, &mipTex_[i]);
        mipFbo_[i] = mipTex_[i] = 0;
        break;
      }
      mipSize_[i] = s;
      levels_ = i + 1;
    }
    glBindTexture(GL_TEXTURE_2D, GLuint(prevTex));
  }
  // Said once per kind of allocation, not per size: a resize drag rebuilds every frame.
  const int kind = (float_ ? 1000 : 0) + samples_ * 10 + levels_;
  if (kind != loggedKind_) {
    loggedKind_ = kind;
    qInfo("[PostFx] %dx%d %s target, %dx MSAA, %d bloom level(s)", w, h,
          float_ ? "RGBA16F" : "RGBA8", samples_, levels_);
  }
  return true;
}

unsigned PostFx::beginScene(int w, int h) {
  if (!ready_ || w <= 0 || h <= 0)
    return 0;
  if (!fbo_ || size_ != QSize(w, h)) {
    if (failedSize_ == QSize(w, h))
      return 0; // this size did not allocate: do not retry (and re-warn) every frame
    if (!buildTargets(w, h)) {
      freeTargets();
      failedSize_ = QSize(w, h);
      qWarning("[PostFx] no scene target at %dx%d: drawing without post-fx at this size", w, h);
      return 0;
    }
    failedSize_ = QSize();
  }
  glBindFramebuffer(GL_FRAMEBUFFER, sceneFbo());
  glViewport(0, 0, w, h);
  return sceneFbo();
}

void PostFx::drawTriangle() { glDrawArrays(GL_TRIANGLES, 0, 3); }

void PostFx::resolve(unsigned dstFbo, int w, int h) {
  if (!ready_ || !fbo_)
    return;
  if (msFbo_) { // resolve the MSAA scene into the single-sample texture
    glDisable(GL_SCISSOR_TEST);
    glBindFramebuffer(GL_READ_FRAMEBUFFER, msFbo_);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, fbo_);
    glBlitFramebuffer(0, 0, size_.width(), size_.height(), 0, 0, size_.width(), size_.height(),
                      GL_COLOR_BUFFER_BIT, GL_NEAREST);
  }
  glBindVertexArray(vao_);
  glDisable(GL_DEPTH_TEST);
  glDisable(GL_CULL_FACE);
  glDisable(GL_SCISSOR_TEST);
  glDisable(GL_STENCIL_TEST);
  glDisable(GL_BLEND);
  glDepthMask(GL_FALSE);
  glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
  glActiveTexture(GL_TEXTURE0);

  const bool bloom = bloomActive() && bloomStrength > 0.0f;
  if (bloom) {
    // Bright pass into level 0 (half size), then the downsample chain.
    glBindFramebuffer(GL_FRAMEBUFFER, mipFbo_[0]);
    glViewport(0, 0, mipSize_[0].width(), mipSize_[0].height());
    progPre_->bind();
    glBindTexture(GL_TEXTURE_2D, colour_);
    progPre_->setUniformValue("u_src", 0);
    progPre_->setUniformValue("u_texel", 1.0f / float(size_.width()), 1.0f / float(size_.height()));
    drawTriangle();
    progDown_->bind();
    progDown_->setUniformValue("u_src", 0);
    for (int i = 1; i < levels_; ++i) {
      glBindFramebuffer(GL_FRAMEBUFFER, mipFbo_[i]);
      glViewport(0, 0, mipSize_[i].width(), mipSize_[i].height());
      glBindTexture(GL_TEXTURE_2D, mipTex_[i - 1]);
      progDown_->setUniformValue("u_texel", 1.0f / float(mipSize_[i - 1].width()),
                                 1.0f / float(mipSize_[i - 1].height()));
      drawTriangle();
    }
    // Upsample chain: each level adds the tent-filtered smaller one.
    progUp_->bind();
    progUp_->setUniformValue("u_src", 0);
    glEnable(GL_BLEND);
    glBlendFunc(GL_ONE, GL_ONE);
    for (int i = levels_ - 2; i >= 0; --i) {
      glBindFramebuffer(GL_FRAMEBUFFER, mipFbo_[i]);
      glViewport(0, 0, mipSize_[i].width(), mipSize_[i].height());
      glBindTexture(GL_TEXTURE_2D, mipTex_[i + 1]);
      progUp_->setUniformValue("u_texel", 1.0f / float(mipSize_[i + 1].width()),
                               1.0f / float(mipSize_[i + 1].height()));
      drawTriangle();
    }
    glDisable(GL_BLEND);
  }

  glBindFramebuffer(GL_FRAMEBUFFER, dstFbo);
  glViewport(0, 0, w, h);
  progResolve_->bind();
  glActiveTexture(GL_TEXTURE1);
  glBindTexture(GL_TEXTURE_2D, bloom ? mipTex_[0] : colour_); // unread when no bloom
  glActiveTexture(GL_TEXTURE0);
  glBindTexture(GL_TEXTURE_2D, colour_);
  progResolve_->setUniformValue("u_scene", 0);
  progResolve_->setUniformValue("u_bloom", 1);
  progResolve_->setUniformValue("u_exposure", exposure);
  progResolve_->setUniformValue("u_bloomStrength", bloom ? bloomStrength : 0.0f);
  // An 8-bit scene is already quantised: noise on it would only add grain.
  // An 8-bit target gets no tone curve either: it is the image without post-fx.
  progResolve_->setUniformValue("u_tone", float_ ? 1.0f : 0.0f);
  progResolve_->setUniformValue("u_ditherAmp", (dither && float_) ? 1.0f / 255.0f : 0.0f);
  drawTriangle();
  progResolve_->release();

  glActiveTexture(GL_TEXTURE1);
  glBindTexture(GL_TEXTURE_2D, 0);
  glActiveTexture(GL_TEXTURE0);
  glBindTexture(GL_TEXTURE_2D, 0);
  glBindVertexArray(0);
  glDepthMask(GL_TRUE);
}

} // namespace vsim
