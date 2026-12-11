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
#include "TerrainField.h"

#include <algorithm>
#include <cmath>

namespace vsim::procgen {
namespace {

inline float clamp01(float v) {
  return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
}

inline float smoothstep(float e0, float e1, float x) {
  const float t = clamp01((x - e0) / (e1 - e0));
  return t * t * (3.0f - 2.0f * t);
}

inline PgVec3 mix(const PgVec3 &a, const PgVec3 &b, float t) {
  return PgVec3{a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t,
                a.z + (b.z - a.z) * t};
}

WaterParams waterParams(const FieldParams &p) {
  WaterParams w;
  w.seed = p.seed;
  const GroundCover::PondStyle ps = GroundCover::pondStyle(p.palette);
  w.coverage = p.shape == 1 ? 0.0f : ps.amount; // dunes: no ponds
  w.maxDepthM = p.waterDepthM;
  // The spawn pad blends out to 2.5x its radius; keep a margin beyond it.
  w.spawnClearM = std::max(60.0f, 2.5f * p.flatRadiusM + 25.0f);
  w.maxLevelM = ps.fadeH * 0.75f * p.heightM;
  return w;
}

} // namespace

TerrainField::TerrainField(const FieldParams &p)
    : p_(p), hills_(p.seed), mtn_(p.seed ^ 0x9e3779b9u),
      macro_(p.seed ^ 0x68bc21ebu), warp_(p.seed ^ 0xb5297a4du), relief_(p.seed ^ 0x7f4a7c15u),
      cover_(p.seed, p.palette), water_(waterParams(p)),
      baseFreq_(p.featureM > 0.0f ? 1.0f / p.featureM : 1.0f / 150.0f),
      macroFreq_(p.macroM > 0.0f ? 1.0f / p.macroM : 1.0f / 1400.0f) {
  duneDir_ = static_cast<float>(p.seed % 628u) * 0.01f;
  padHeight_ = rawHeight(0.0f, 0.0f);
}

// Add relief without lifting the surface above the field's own peak elevation
// (heightM stays the true ceiling of the world).
float TerrainField::withRelief(float h, float relief) const {
  return std::min(h + relief, std::max(h, p_.heightM));
}

float TerrainField::height(float wx, float wy) const {
  const float h = baseHeight(wx, wy);
  return water_.enabled() ? water_.carve(*this, wx, wy, h) : h;
}

float TerrainField::baseHeight(float wx, float wy) const {
  const float h = rawHeight(wx, wy);
  const float R = p_.flatRadiusM;
  if (R <= 0.0f)
    return withRelief(h, reliefHeight(wx, wy));
  const float r = std::sqrt(wx * wx + wy * wy);
  const float t = smoothstep(R, 2.5f * R, r); // 0 on the pad, 1 outside
  return withRelief(padHeight_ + (h - padHeight_) * t, t * reliefHeight(wx, wy));
}

float TerrainField::reliefHeight(float wx, float wy) const {
  if (p_.reliefM <= 0.0f || p_.shape == 1)
    return 0.0f;
  // Two slow octaves (about 30 m and 15 m) so hummocks vary in size and the
  // slope stays under reliefM * 0.15 even at the largest setting.
  const float n = relief_.fbm(wx / 30.0f, wy / 30.0f, 2, 2.0f, 0.5f);
  return p_.reliefM * clamp01(0.5f + 0.6f * n);
}

float TerrainField::duneHeight(float wx, float wy) const {
  const float nx = wx * baseFreq_;
  const float ny = wy * baseFreq_;
  // Crest lines meander (domain warp) and dunes vary in size (amp).
  const float u = (wx * std::cos(duneDir_) + wy * std::sin(duneDir_)) *
                      baseFreq_ +
                  0.45f * warp_.fbm(nx * 0.7f, ny * 0.7f, 3, 2.0f, 0.5f);
  const float amp =
      0.55f + 0.45f * (hills_.fbm(nx * 0.35f, ny * 0.35f, 2, 2.0f, 0.5f) * 0.5f +
                       0.5f);
  const float prof = std::pow(0.5f + 0.5f * std::sin(6.2831853f * u), 1.5f);
  const float ripple = 0.5f + 0.5f * hills_.fbm(nx * 6.0f, ny * 6.0f, 2, 2.0f, 0.5f);
  return clamp01(0.88f * amp * prof + 0.05f * ripple) * p_.heightM;
}

float TerrainField::rawHeight(float wx, float wy) const {
  if (p_.shape == 1)
    return duneHeight(wx, wy);
  // Macro field: where mountains live (high) vs. open meadow basins (low). Slow,
  // so ranges and valleys span hundreds of metres and never repeat near you.
  const float mx = wx * macroFreq_;
  const float my = wy * macroFreq_;
  const float macro = clamp01(macro_.fbm(mx, my, 3, 2.0f, 0.5f) * 0.5f + 0.5f +
                              p_.mountainBias); // [0,1]
  const float mountainAmount = smoothstep(0.40f, 0.68f, macro);

  // Detail bands. Domain-warp so nothing looks grid-aligned.
  const float nx = wx * baseFreq_;
  const float ny = wy * baseFreq_;
  // Strong domain warp so ridgelines meander instead of marching in a regular
  // row (the warp is the main thing that makes the mountains look natural).
  const float wxw = nx + 0.9f * warp_.fbm(nx * 0.5f, ny * 0.5f, 3, 2.0f, 0.5f);
  const float wyw =
      ny + 0.9f * warp_.fbm(nx * 0.5f + 5.2f, ny * 0.5f + 1.3f, 3, 2.0f, 0.5f);

  const float roll = hills_.fbm(wxw, wyw, p_.octaves, p_.lacunarity, p_.gain);
  const float rollUnit = roll * 0.5f + 0.5f; // [0,1] gentle
  // Broad mountain ridges from only a few ridged octaves (more octaves added
  // thin high-frequency spikes). The fbm `roll` above supplies the fine surface
  // texture on the slopes, so the result is wide mountains, not cones.
  const int ridgeOctaves = std::min(p_.octaves, 4);
  const float ridge = mtn_.ridged(wxw, wyw, ridgeOctaves, p_.lacunarity, 0.55f, p_.ridgeSoft);
  const float mtnUnit = std::pow(clamp01(ridge), 0.7f); // round the crests

  // Meadow regions: gentle undulation only. Mountain regions: rounded ridges
  // plus some hill mass so slopes aren't bare. mountainAmount blends between.
  const float elev =
      0.10f * rollUnit +
      mountainAmount * (p_.mountainMix * mtnUnit + 0.35f * rollUnit);
  return clamp01(elev) * p_.heightM;
}

PgVec3 TerrainField::normal(float wx, float wy, float eps) const {
  if (eps <= 0.0f)
    eps = 1.0f;
  const float hl = height(wx - eps, wy);
  const float hr = height(wx + eps, wy);
  const float hd = height(wx, wy - eps);
  const float hu = height(wx, wy + eps);
  // Surface z = -h(x,y); outward (up) normal ∝ (-dh/dx, -dh/dy, -1).
  const float dhdx = (hr - hl) / (2.0f * eps);
  const float dhdy = (hu - hd) / (2.0f * eps);
  float nx = -dhdx, ny = -dhdy, nz = -1.0f;
  const float len = std::sqrt(nx * nx + ny * ny + nz * nz);
  if (len > 0.0f) {
    nx /= len;
    ny /= len;
    nz /= len;
  }
  return PgVec3{nx, ny, nz};
}

PgVec3 TerrainField::color(float h, float flatness) const {
  const float t = clamp01(p_.heightM > 0.0f ? h / p_.heightM : 0.0f);
  const float steep = clamp01(1.0f - flatness); // 0 flat .. 1 vertical
  // Muted, overcast palette to match the moody grass: darker desaturated greens,
  // earthy soil, cool grey rock, and cool (not blown-out) snow.
  // Grassy ground matches the CANOPY-FLOOR colour at the base of the GPU blades
  // (GpuGrass root ~vec3(0.05,0.14,0.09)) so the ground showing between blades
  // reads as the same shaded floor, not a lighter gap.
  PgVec3 green{0.06f, 0.15f, 0.09f};
  PgVec3 brown{0.29f, 0.23f, 0.15f};
  PgVec3 rock{0.33f, 0.33f, 0.32f};
  PgVec3 snow{0.80f, 0.83f, 0.88f};
  // Palettes 6+ (alpine/hills/flat/racing) share the pasture base; their
  // difference is in the cover layer.
  switch (p_.palette >= 6 ? 3 : p_.palette) {
  case 1: // desert sand: shaded troughs -> sunlit crests
    green = {0.66f, 0.51f, 0.31f};
    brown = {0.84f, 0.72f, 0.48f};
    rock = {0.56f, 0.40f, 0.27f};
    snow = {0.88f, 0.78f, 0.55f};
    break;
  case 2: // forest floor: moss + loam
    green = {0.12f, 0.20f, 0.08f};
    brown = {0.24f, 0.18f, 0.11f};
    rock = {0.30f, 0.28f, 0.25f};
    break;
  case 3: // pasture: brighter grass, for terrain drawn without blade grass
    green = {0.25f, 0.42f, 0.15f};
    brown = {0.46f, 0.41f, 0.22f};
    rock = {0.44f, 0.41f, 0.37f};
    break;
  case 4: // concrete / gravel yard
    green = {0.42f, 0.42f, 0.40f};
    brown = {0.36f, 0.35f, 0.33f};
    rock = {0.30f, 0.30f, 0.30f};
    break;
  default:
    break;
  }

  // Altitude band: green valley -> brown mid -> bare rock high. The green holds
  // up to near the grass line so thinning grass blends into green ground (not a
  // bare-soil edge), then browns over a narrow band above it.
  PgVec3 c = mix(green, brown,
                 smoothstep(p_.colBrownT - 0.12f, p_.colBrownT + 0.10f, t));
  c = mix(c, rock, smoothstep(p_.colRockT - 0.34f, p_.colRockT, t));

  // Slope exposes brown/rock regardless of altitude (steeper = rockier).
  const float steepMix =
      smoothstep(p_.colSlopeT - 0.17f, p_.colSlopeT + 0.17f, steep);
  c = mix(c, mix(brown, rock, t), steepMix);

  // Snow caps the high tops, and not on near-vertical faces (won't hold).
  const float snowAmt =
      smoothstep(p_.colSnowT, p_.colSnowT + 0.2f, t) * (1.0f - 0.7f * steepMix);
  c = mix(c, snow, snowAmt);
  return c;
}

GroundCover::Sample TerrainField::colorAt(float wx, float wy, float h,
                                          float flatness) const {
  const float t = clamp01(p_.heightM > 0.0f ? h / p_.heightM : 0.0f);
  return withWater(cover_.sample(wx, wy, color(h, flatness), t, flatness), wx, wy, h);
}

GroundCover::Sample TerrainField::colorAtSplit(float wx, float wy, float h,
                                               float flatness) const {
  const float t = clamp01(p_.heightM > 0.0f ? h / p_.heightM : 0.0f);
  GroundCover::Sample s = cover_.sampleSplit(wx, wy, color(h, flatness), t, flatness);
  // The ponds and wet banks treat the track-free colour like the baked one.
  GroundCover::Sample sp = s;
  sp.color = s.split;
  sp = withWater(sp, wx, wy, h);
  s = withWater(s, wx, wy, h);
  s.split = sp.color;
  // edgePc becomes the full ground colour on a track (after ponds), edgeK spent.
  s.edgePc = mix(s.split, s.edgePc, s.edgeK);
  return s;
}

GroundCover::Sample TerrainField::withWater(GroundCover::Sample s, float wx, float wy,
                                            float h) const {
  if (!water_.enabled())
    return s;
  // Pond bed and wet shore. Under the water mesh this is the lake bed; with the
  // water switched off it is the pond itself, as the old colour ponds were.
  const float in = water_.inside(*this, wx, wy);
  const float ring = water_.shoreRing(*this, wx, wy);
  if (in > 0.0f || ring > 0.0f) {
    const GroundCover::PondStyle ps = GroundCover::pondStyle(p_.palette);
    s.color = mix(s.color, ps.shore, ring * 0.85f);
    s.color = mix(s.color, ps.water, in);
    s.grass *= 1.0f - std::max(in, ring * 0.8f);
  }
  // Wet bank: ground within ~1-2 m above the level is darker, as damp earth is,
  // so the shore reads as soaked ground and not a painted band. Not inside the
  // shore: there the colour is the pond's own (the whole pond when water is Low).
  const float wet = water_.wetBank(*this, wx, wy, h) * (1.0f - water_.inside(*this, wx, wy));
  if (wet > 0.0f) {
    constexpr float kWetDarken = 0.34f;
    const float k = 1.0f - kWetDarken * wet;
    s.color = {s.color.x * k, s.color.y * k, s.color.z * k};
  }
  return s;
}

namespace {

constexpr int kErodeIters = 6;

// Slope-capped height grid: gn x gn nodes, node (i, j) at world
// (x0 + step*(iLo+i), y0 + step*(jLo+j)). The cap pulls any node down to at most
// maxSlope*step above its lowest axis neighbour and maxSlope*sqrt(2)*step above
// its lowest diagonal one (grayscale erosion, buffered so it
// is order-independent). Nodes within kErodeIters of the grid border are not
// reliable, so callers keep an apron >= kErodeIters around what they use. Shared
// by the mesher and the analytic surfaceHeight() so both see one surface.
std::vector<float> cappedGrid(const TerrainField &f, float x0, float y0,
                              float step, int iLo, int jLo, int gn) {
  std::vector<float> H(static_cast<std::size_t>(gn) * gn);
  for (int j = 0; j < gn; ++j)
    for (int i = 0; i < gn; ++i)
      H[static_cast<std::size_t>(j) * gn + i] =
          f.height(x0 + step * static_cast<float>(iLo + i),
                   y0 + step * static_cast<float>(jLo + j));

  const float maxSlope = f.params().maxSlope;
  if (maxSlope > 0.0f && maxSlope < 8.0f)
    erodeSlopeCap(H, gn, maxSlope * step, kErodeIters);
  return H;
}

int erodeApron(const TerrainField &f) {
  const float ms = f.params().maxSlope;
  return (ms > 0.0f && ms < 8.0f) ? 8 : 0; // must exceed kErodeIters
}

} // namespace

void erodeSlopeCap(std::vector<float> &H, int gn, float maxStep, int iters) {
  constexpr float kSqrt2 = 1.41421356f;
  std::vector<float> B = H;
  for (int k = 0; k < iters; ++k) {
    for (int j = 1; j < gn - 1; ++j)
      for (int i = 1; i < gn - 1; ++i) {
        const std::size_t c = static_cast<std::size_t>(j) * gn + i;
        const float lo = std::min(std::min(H[c - 1], H[c + 1]),
                                  std::min(H[c - gn], H[c + gn]));
        // Diagonal neighbours are sqrt(2) further away, so they allow sqrt(2)
        // the step: the cap is the same slope in every direction. With the four
        // axis neighbours alone a steep diagonal crest was cut into stair teeth.
        const float diag = std::min(std::min(H[c - gn - 1], H[c - gn + 1]),
                                    std::min(H[c + gn - 1], H[c + gn + 1]));
        B[c] = std::min(H[c], std::min(lo + maxStep, diag + kSqrt2 * maxStep));
      }
    H = B;
  }
}

float surfaceHeight(const TerrainField &f, float wx, float wy, float chunkM,
                    int res) {
  if (res < 1 || chunkM <= 0.0f)
    return f.height(wx, wy);
  const float step = chunkM / static_cast<float>(res);
  const int cx = static_cast<int>(std::floor(wx / chunkM));
  const int cy = static_cast<int>(std::floor(wy / chunkM));
  const float x0 = static_cast<float>(cx) * chunkM;
  const float y0 = static_cast<float>(cy) * chunkM;
  const float u = (wx - x0) / step, v = (wy - y0) / step;
  const int ci = std::min(res - 1, std::max(0, static_cast<int>(std::floor(u))));
  const int cj = std::min(res - 1, std::max(0, static_cast<int>(std::floor(v))));
  const float fx = u - static_cast<float>(ci), fy = v - static_cast<float>(cj);

  // Window = the cell's 2x2 nodes plus the erosion apron, on the chunk's lattice.
  const int apron = erodeApron(f);
  const int gn = 2 + 2 * apron;
  const std::vector<float> H =
      cappedGrid(f, x0, y0, step, ci - apron, cj - apron, gn);
  auto h = [&](int di, int dj) {
    return H[static_cast<std::size_t>(dj + apron) * gn + (di + apron)];
  };
  const float h00 = h(0, 0), h10 = h(1, 0), h01 = h(0, 1), h11 = h(1, 1);
  // Same two-triangle split as meshFieldChunk: (00,10,11) for fx >= fy else
  // (00,11,01).
  if (fx >= fy)
    return h00 + (h10 - h00) * fx + (h11 - h10) * fy;
  return h00 + (h11 - h01) * fx + (h01 - h00) * fy;
}

ProcMesh meshFieldChunk(const TerrainField &f, int cx, int cy, float chunkM,
                        int res) {
  ProcMesh m;
  if (res < 1 || chunkM <= 0.0f)
    return m;

  const float step = chunkM / static_cast<float>(res);
  const float x0 = static_cast<float>(cx) * chunkM;
  const float y0 = static_cast<float>(cy) * chunkM;
  const int verts = res + 1;

  // Extended grid (chunk + apron) so the slope cap is applied identically at
  // chunk borders and adjacent chunks stay seamless.
  const int apron = erodeApron(f);
  const int gn = verts + 2 * apron;
  std::vector<float> H = cappedGrid(f, x0, y0, step, -apron, -apron, gn);

  // Limited-grid accessor for chunk node (i,j); the apron covers i,j in [-1..verts].
  auto gh = [&](int i, int j) -> float {
    int gi = i + apron, gj = j + apron;
    gi = gi < 0 ? 0 : (gi >= gn ? gn - 1 : gi);
    gj = gj < 0 ? 0 : (gj >= gn ? gn - 1 : gj);
    return H[static_cast<std::size_t>(gj) * gn + gi];
  };
  const float inv2s = 1.0f / (2.0f * step);

  // Node position / normal (from the limited grid) / color, then triangle soup.
  std::vector<PgVec3> pos(static_cast<std::size_t>(verts) * verts);
  std::vector<PgVec3> nrm(static_cast<std::size_t>(verts) * verts);
  std::vector<PgVec3> col(static_cast<std::size_t>(verts) * verts);
  std::vector<PgVec3> split(col.size()), edge(col.size()), edgeCol(col.size());
  for (int j = 0; j < verts; ++j) {
    for (int i = 0; i < verts; ++i) {
      const float h = gh(i, j);
      // Surface z = -h (NED, up is -z); the upward normal is the cross product of
      // the tangents (1,0,-dh/dx) x (0,1,-dh/dy) negated = (-dh/dx, -dh/dy, -1).
      const float dhdx = (gh(i + 1, j) - gh(i - 1, j)) * inv2s;
      const float dhdy = (gh(i, j + 1) - gh(i, j - 1)) * inv2s;
      float nx = -dhdx, ny = -dhdy, nz = -1.0f;
      const float len = std::sqrt(nx * nx + ny * ny + nz * nz);
      if (len > 0.0f) {
        nx /= len;
        ny /= len;
        nz /= len;
      }
      const std::size_t k = static_cast<std::size_t>(j) * verts + i;
      pos[k] = PgVec3{x0 + step * static_cast<float>(i),
                      y0 + step * static_cast<float>(j), -h};
      nrm[k] = PgVec3{nx, ny, nz};
      const float flatness = nz < 0.0f ? -nz : 0.0f;
      const GroundCover::Sample sm = f.colorAtSplit(pos[k].x, pos[k].y, h, flatness);
      col[k] = sm.color; // baked, as colorAt() gives it (Low)
      split[k] = sm.split;
      edge[k] = PgVec3{sm.edgeS, sm.edgeA, 0.0f};
      edgeCol[k] = sm.edgePc;
    }
  }

  m.positions.reserve(static_cast<std::size_t>(res) * res * 6);
  m.normals.reserve(static_cast<std::size_t>(res) * res * 6);
  m.colors.reserve(static_cast<std::size_t>(res) * res * 6);
  m.splitColors.reserve(static_cast<std::size_t>(res) * res * 6);
  m.edge.reserve(static_cast<std::size_t>(res) * res * 6);
  m.edgeColors.reserve(static_cast<std::size_t>(res) * res * 6);
  auto push = [&](std::size_t k) {
    m.positions.push_back(pos[k]);
    m.normals.push_back(nrm[k]);
    m.colors.push_back(col[k]);
    m.splitColors.push_back(split[k]);
    m.edge.push_back(edge[k]);
    m.edgeColors.push_back(edgeCol[k]);
  };
  for (int j = 0; j < res; ++j) {
    for (int i = 0; i < res; ++i) {
      const std::size_t k00 = static_cast<std::size_t>(j) * verts + i;
      const std::size_t k10 = k00 + 1;
      const std::size_t k01 = k00 + verts;
      const std::size_t k11 = k01 + 1;
      push(k00);
      push(k10);
      push(k11);
      push(k00);
      push(k11);
      push(k01);
    }
  }
  return m;
}

SurfacePatch::SurfacePatch(const TerrainField &f, int cx, int cy, float chunkM,
                           int res, int margin)
    : x0_(static_cast<float>(cx) * chunkM), y0_(static_cast<float>(cy) * chunkM),
      step_(chunkM / static_cast<float>(res < 1 ? 1 : res)), res_(res < 1 ? 1 : res),
      margin_(margin < 1 ? 1 : margin) {
  const int apron = erodeApron(f);
  off_ = margin_ + apron;
  gn_ = res_ + 1 + 2 * off_;
  h_ = cappedGrid(f, x0_, y0_, step_, -off_, -off_, gn_);
}

SurfaceWindow::SurfaceWindow(const TerrainField &f, float cx, float cy,
                             float radius, float chunkM, int res)
    : f_(&f), chunkM_(chunkM), res_(res) {
  if (res < 1 || chunkM <= 0.0f)
    return; // at() answers from the raw field, as surfaceHeight() does
  step_ = chunkM / static_cast<float>(res);
  x0_ = std::floor(cx / chunkM) * chunkM;
  y0_ = std::floor(cy / chunkM) * chunkM;
  apron_ = erodeApron(f);
  // Cells touched by the disc, plus one cell of margin on every side.
  const int iMin = static_cast<int>(std::floor((cx - radius - x0_) / step_)) - 1;
  const int iMax = static_cast<int>(std::floor((cx + radius - x0_) / step_)) + 2;
  const int jMin = static_cast<int>(std::floor((cy - radius - y0_) / step_)) - 1;
  const int jMax = static_cast<int>(std::floor((cy + radius - y0_) / step_)) + 2;
  iLo_ = iMin - apron_;
  jLo_ = jMin - apron_;
  gn_ = std::max(iMax - iMin, jMax - jMin) + 1 + 2 * apron_;
  h_ = cappedGrid(f, x0_, y0_, step_, iLo_, jLo_, gn_);
}

float SurfaceWindow::at(float wx, float wy) const {
  if (h_.empty())
    return surfaceHeight(*f_, wx, wy, chunkM_, res_);
  const float u = (wx - x0_) / step_, v = (wy - y0_) / step_;
  const int i = static_cast<int>(std::floor(u)), j = static_cast<int>(std::floor(v));
  const float fx = u - static_cast<float>(i), fy = v - static_cast<float>(j);
  // The cell's four nodes must lie inside the grid's reliable interior.
  const int lo = apron_, hi = gn_ - 1 - apron_;
  const int ii = i - iLo_, jj = j - jLo_;
  if (ii < lo || ii + 1 > hi || jj < lo || jj + 1 > hi)
    return surfaceHeight(*f_, wx, wy, chunkM_, res_);
  auto h = [&](int di, int dj) {
    return h_[static_cast<std::size_t>(jj + dj) * gn_ + static_cast<std::size_t>(ii + di)];
  };
  const float h00 = h(0, 0), h10 = h(1, 0), h01 = h(0, 1), h11 = h(1, 1);
  // Same two-triangle split as surfaceHeight() and meshFieldChunk.
  if (fx >= fy)
    return h00 + (h10 - h00) * fx + (h11 - h10) * fy;
  return h00 + (h11 - h01) * fx + (h01 - h00) * fy;
}

float SurfacePatch::node(int i, int j) const {
  i = std::min(std::max(i, -margin_), res_ + margin_);
  j = std::min(std::max(j, -margin_), res_ + margin_);
  return h_[static_cast<std::size_t>(j + off_) * gn_ + static_cast<std::size_t>(i + off_)];
}

float SurfacePatch::at(float wx, float wy) const {
  const float u = (wx - x0_) / step_, v = (wy - y0_) / step_;
  const int i = static_cast<int>(std::floor(u)), j = static_cast<int>(std::floor(v));
  const float fx = u - static_cast<float>(i), fy = v - static_cast<float>(j);
  const float h00 = node(i, j), h10 = node(i + 1, j), h01 = node(i, j + 1),
              h11 = node(i + 1, j + 1);
  // Same two-triangle split as meshFieldChunk.
  if (fx >= fy)
    return h00 + (h10 - h00) * fx + (h11 - h10) * fy;
  return h00 + (h11 - h01) * fx + (h01 - h00) * fy;
}

float SurfacePatch::lowestUnder(float wx, float wy, float radius) const {
  return lowestUnderTilted(wx, wy, radius, 0.0f, 0.0f);
}

float SurfacePatch::lowestUnderTilted(float wx, float wy, float radius, float gx,
                                      float gy) const {
  // Surface minus plane at offset (dx, dy); the plane is 0 at the centre.
  auto rel = [&](float dx, float dy) {
    return at(wx + dx, wy + dy) - (gx * dx + gy * dy);
  };
  float lo = rel(0.0f, 0.0f);
  const int i0 = static_cast<int>(std::floor((wx - radius - x0_) / step_));
  const int i1 = static_cast<int>(std::ceil((wx + radius - x0_) / step_));
  const int j0 = static_cast<int>(std::floor((wy - radius - y0_) / step_));
  const int j1 = static_cast<int>(std::ceil((wy + radius - y0_) / step_));
  for (int j = j0; j <= j1; ++j)
    for (int i = i0; i <= i1; ++i) {
      const float dx = x0_ + step_ * static_cast<float>(i) - wx;
      const float dy = y0_ + step_ * static_cast<float>(j) - wy;
      if (dx * dx + dy * dy <= radius * radius)
        lo = std::min(lo, node(i, j) - (gx * dx + gy * dy));
    }
  constexpr int kRing = 24;
  for (int k = 0; k < kRing; ++k) {
    const float a = 6.2831853f * static_cast<float>(k) / static_cast<float>(kRing);
    lo = std::min(lo, rel(radius * std::cos(a), radius * std::sin(a)));
  }
  return lo;
}

void SurfacePatch::gradientAcross(float wx, float wy, float radius, float *gx,
                                  float *gy) const {
  const float inv = 1.0f / (2.0f * radius);
  *gx = (at(wx + radius, wy) - at(wx - radius, wy)) * inv;
  *gy = (at(wx, wy + radius) - at(wx, wy - radius)) * inv;
}

} // namespace vsim::procgen
