#pragma once

#include <QString>

#include <algorithm>
#include <cmath>

// PBR-lite of the terrain material: a sun specular highlight with a roughness
// per ground layer, and a cavity darkening from the normal map. Added on top
// of the photo albedo and normal the material already makes; the diffuse light,
// the shadow lookup (which keeps the smooth mesh normal) and the fog are the
// lit program's and are not touched here.
//
// The specular is not lit inside terrainMaterial(), which only returns albedo
// and normal: it leaves its strength in the global g_tmSpec and the lit
// program's main() adds sunCol * sunTerm * g_tmSpec, with sunTerm the shadowed
// wrap term it already has. So a highlight is as shadowed as the diffuse sun.
namespace vsim::terrain {

inline constexpr float kRoughGrass =
    0.90f; // microfacet roughness, 0 mirror .. 1 matte
inline constexpr float kRoughRock = 0.80f;
inline constexpr float kRoughDirt = 0.75f;
inline constexpr float kRoughSnow = 0.35f; // snow glints
inline constexpr float kSpecF0 =
    0.04f; // dielectric reflectance at normal incidence
inline constexpr float kSpecMax =
    0.45f; // cap on the added sun term (no blown-out glare)
inline constexpr float kCavity =
    0.16f; // how far the normal map's slope darkens the albedo

// Normalised Blinn-Phong with Schlick Fresnel, the shader's rule mirrored for
// tests: nl = N.L, nh = N.H, vh = V.H (all as dot products), `rough` as above.
// Returns the factor added to the sun term, 0 at and below the horizon.
inline float terrainSpecular(float nl, float nh, float vh, float rough) {
  if (nl <= 0.0f)
    return 0.0f;
  const float r = std::clamp(rough, 0.05f, 1.0f);
  const float s = std::clamp(2.0f / (r * r) - 2.0f, 1.0f, 512.0f);
  const float d = (s + 2.0f) / 6.2831853f * std::pow(std::max(nh, 0.0f), s);
  const float f =
      kSpecF0 +
      (1.0f - kSpecF0) * std::pow(1.0f - std::clamp(vh, 0.0f, 1.0f), 5.0f);
  return std::min(d * f * nl * 0.25f, kSpecMax);
}

inline QString terrainPbrGLSL() {
  auto f = [](float v) {
    return QString::number(static_cast<double>(v), 'f', 4);
  };
  const QString src = QStringLiteral(R"GLSL(
// PBR-lite (TerrainPbr.h). g_tmSpec is read by main() after the material.
float g_tmSpec = 0.0;
void tmPbr(vec3 n, float rockW, float dirtW, float snowW, vec2 nm, inout vec3 alb) {
  // Cavity: where the normal map leans hard the albedo darkens a little. Only
  // darkens, so far ground (whose normal map has mipped flat) is unchanged.
  alb *= 1.0 - %1 * clamp(length(nm) * 2.0, 0.0, 1.0);
  float wd = dirtW * (1.0 - rockW), wg = 1.0 - rockW - wd;
  float rough = wg * %2 + rockW * %3 + wd * %4;
  rough = mix(rough, %5, snowW);
  vec3 sun = normalize(u_sundir);
  vec3 v = normalize(u_campos - v_world);
  vec3 h = normalize(sun + v);
  float nl = dot(n, sun);
  if (nl <= 0.0) return;
  float r = clamp(rough, 0.05, 1.0);
  float s = clamp(2.0 / (r * r) - 2.0, 1.0, 512.0);
  float d = (s + 2.0) / 6.2831853 * pow(max(dot(n, h), 0.0), s);
  float fr = %6 + (1.0 - %6) * pow(1.0 - clamp(dot(v, h), 0.0, 1.0), 5.0);
  g_tmSpec = min(d * fr * nl * 0.25, %7);
}
)GLSL");
  return src.arg(f(kCavity), f(kRoughGrass), f(kRoughRock), f(kRoughDirt),
                 f(kRoughSnow), f(kSpecF0), f(kSpecMax));
}

} // namespace vsim::terrain
