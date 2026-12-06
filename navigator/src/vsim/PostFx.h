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
// PostFx.h - the renderer's post-processing stage.
//
// The 3D scene is drawn into an offscreen float colour target (RGBA16F, with
// the scene's own depth/stencil) and resolved onto the widget framebuffer with
// exposure, a tone curve, bloom and dithering. HUD and native overlays are drawn
// by the caller afterwards, on the real framebuffer.
//
// Terrain, vegetation and water are still display-referred (their output is a
// finished 0..1 colour), so the curve is the IDENTITY up to a knee (kKnee) and
// only values above it (sun disc, halo, specular-like highlights) roll off:
//     m   = max(r, g, b)
//     m'  = m                                       m <= kKnee
//         = kKnee + h * x / (1 + x),  x = (m-kKnee)/h,  h = 1 - kKnee   above
//     rgb scaled by m'/m (hue kept), then mixed to white as m grows past the
//     knee so a very bright orange sun ends white instead of saturated orange.
// The slope is 1 at the knee (no kink) and m' -> 1 for m -> infinity.
// Bloom takes only the part above 1.0 (colour-preserving), so display-referred
// content (<= 1) never blooms. Dither is triangular-PDF noise of +-1 LSB added
// before the 8-bit quantisation, which hides banding of smooth gradients.
//
// Without float render targets (GLES without EXT_color_buffer_float) the target
// is RGBA8: no bloom, no dither (the input is already quantised) and no tone
// curve (u_tone = 0), the same image as without post-fx. NAV_POSTFX=0 turns the
// whole stage off.
//
// Memory: with post-fx on, the scene lives in the target (RGBA16F, 8 bytes per
// pixel, times the sample count when the window is MSAA, plus its own MSAA
// depth/stencil) and the widget framebuffer is only written by the final pass and
// the HUD. The window's own MSAA buffers are therefore extra: at 4x and 1080p
// about 4 x 4 B colour + 4 x 4 B depth/stencil = ~66 MB more VRAM. They are kept
// (the safe choice) because the surface format is fixed before the context
// exists and the HUD / native overlays still draw anti-aliased onto it; dropping
// them means requesting samples = 0 in main.cpp when NAV_POSTFX=0 is not set.
#pragma once

#include <QOpenGLExtraFunctions>
#include <QSize>

class QOpenGLContext;
class QOpenGLShaderProgram;

namespace vsim {

class PostFx : protected QOpenGLExtraFunctions {
public:
  static constexpr float kKnee = 0.98f; // identity below, roll-off above (keep in sync with the shader)
  static constexpr int kMaxBloomLevels = 5;

  PostFx();
  ~PostFx();
  PostFx(const PostFx &) = delete;
  PostFx &operator=(const PostFx &) = delete;

  // NAV_POSTFX: unset or anything but "0" is on.
  static bool enabledByEnv();

  // Builds the programs on the current context. False: leave post-fx off.
  bool init(QOpenGLContext *ctx);
  // Frees every GL object (context current). init() may be called again.
  void release();
  bool ready() const { return ready_; }

  // Sizes the targets to w x h device pixels (recreated when it changed) and
  // binds the scene framebuffer with a w x h viewport. Returns its id, 0 on
  // failure (draw straight to the window then).
  unsigned beginScene(int w, int h);
  unsigned sceneFbo() const { return msFbo_ ? msFbo_ : fbo_; }
  int samples() const { return samples_; }

  // Bloom + tone map + dither of the scene onto `dstFbo` (the widget's own
  // framebuffer: QOpenGLContext::defaultFramebufferObject()). Leaves dstFbo
  // bound with a w x h viewport and blending/depth off; the caller resets the
  // rest of its state.
  void resolve(unsigned dstFbo, int w, int h);

  bool floatTarget() const { return float_; }
  bool bloomActive() const { return float_ && levels_ > 0; }
  int bloomLevels() const { return levels_; }
  QSize size() const { return size_; }
  int liveObjects() const;

  // Tunables (defaults give the shipped look). NAV_DITHER=0 and NAV_BLOOM=0
  // switch those two off, NAV_EXPOSURE sets the exposure, NAV_POSTFX_RGBA8=1
  // forces the 8-bit fallback (tests).
  float exposure = 1.0f;
  float bloomStrength = 0.10f;
  bool dither = true;

private:
  bool buildTargets(int w, int h);
  void freeTargets();
  void drawTriangle();

  bool ready_ = false;
  bool gles_ = false;
  bool float_ = false;
  bool forceFallback_ = false;
  unsigned vao_ = 0;
  // Single-sample colour texture (what the bloom and resolve read) and its FBO
  // fbo_. With an MSAA window the scene is drawn into msFbo_ (multisampled colour
  // + depth/stencil renderbuffers, same sample count as the window) and blitted
  // into fbo_ first, so edges keep the window's anti-aliasing. Without MSAA
  // fbo_ itself carries the depth/stencil and msFbo_ is 0.
  unsigned fbo_ = 0, colour_ = 0, depth_ = 0;
  unsigned msFbo_ = 0, msColour_ = 0;
  int samples_ = 0;
  QSize size_;
  int levels_ = 0;
  QSize failedSize_;   // a size whose allocation failed (not retried until the size changes)
  int loggedKind_ = -1; // last logged (format, samples, levels), so a resize does not re-log
  unsigned mipTex_[kMaxBloomLevels] = {};
  unsigned mipFbo_[kMaxBloomLevels] = {};
  QSize mipSize_[kMaxBloomLevels];
  QOpenGLShaderProgram *progPre_ = nullptr, *progDown_ = nullptr, *progUp_ = nullptr,
                       *progResolve_ = nullptr;
};

} // namespace vsim
