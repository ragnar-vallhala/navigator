#pragma once

#include <QString>

// Near-ground detail of the terrain material: the three ground photos sampled
// again at a much finer scale, inside about 30 m of the eye, so the ground
// under and just ahead of the camera has grain where the base layers (one photo
// repeat per 3.2 m) go flat. The GLSL is spliced into the material in
// TerrainMaterial.cpp (the //@TERRAIN_DETAIL@ marker); the constants below are
// the whole tuning surface.
namespace vsim::terrain {

inline constexpr float kDetailScaleM = 0.65f;   // one photo repeat [m]
inline constexpr float kDetailFadeNearM = 8.0f; // full strength inside this [m]
inline constexpr float kDetailFadeFarM = 30.0f; // gone beyond this [m]
inline constexpr float kDetailAlbedo =
    0.55f; // how much of the photo's brightness detail is applied
inline constexpr float kDetailNormal = 0.9f; // normal-map strength

// Strength of the detail layer at `distM` from the eye, 0..1 (the shader's
// smoothstep, mirrored for tests).
inline float detailFade(float distM) {
  float t = (distM - kDetailFadeNearM) / (kDetailFadeFarM - kDetailFadeNearM);
  t = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
  return 1.0f - t * t * (3.0f - 2.0f * t);
}

inline QString terrainDetailGLSL() {
  auto f = [](float v) {
    return QString::number(static_cast<double>(v), 'f', 4);
  };
  const QString src = QStringLiteral(R"GLSL(
// Near-ground detail (TerrainDetail.h): the ground photos at a fine scale,
// rotated off the base layers' grid, fading out with distance. The weights
// are the splat's, so they sum to 1 and a rock slope gets the rock grain.
void tmDetail(vec2 p, vec2 dx, vec2 dy, float dist, float rockW, float dirtW,
              inout vec3 alb, inout vec2 nm) {
  float k = 1.0 - smoothstep(%1, %2, dist);
  if (k <= 0.001) return;
  const mat2 R = mat2(0.8, 0.6, -0.6, 0.8);
  vec2 q = (R * p) / %3, qx = (R * dx) / %3, qy = (R * dy) / %3;
  float wr = rockW, wd = dirtW * (1.0 - rockW), wg = 1.0 - wr - wd;
  float lum = 0.0; vec2 nn = vec2(0.0);
  if (wg > 0.001) {
    lum += wg * tmLuma(textureGrad(u_t0, q, qx, qy).rgb) / max(tmLuma(textureLod(u_t0, vec2(0.5), 10.0).rgb), 0.02);
    nn += wg * (textureGrad(u_n0, q, qx, qy).xy - 0.5);
  }
  if (wr > 0.001) {
    lum += wr * tmLuma(textureGrad(u_t1, q, qx, qy).rgb) / max(tmLuma(textureLod(u_t1, vec2(0.5), 10.0).rgb), 0.02);
    nn += wr * (textureGrad(u_n1, q, qx, qy).xy - 0.5);
  }
  if (wd > 0.001) {
    lum += wd * tmLuma(textureGrad(u_t2, q, qx, qy).rgb) / max(tmLuma(textureLod(u_t2, vec2(0.5), 10.0).rgb), 0.02);
    nn += wd * (textureGrad(u_n2, q, qx, qy).xy - 0.5);
  }
  alb *= mix(1.0, clamp(lum, 0.45, 1.8), %4 * k);
  nm += nn * 2.0 * %5 * k;
}
)GLSL");
  return src.arg(f(kDetailFadeNearM), f(kDetailFadeFarM), f(kDetailScaleM),
                 f(kDetailAlbedo), f(kDetailNormal));
}

} // namespace vsim::terrain
