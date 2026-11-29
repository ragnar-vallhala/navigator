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
#pragma once

// Web Mercator (EPSG:3857) as used by slippy-map tile servers: 256 px tiles,
// zoom z has 2^z tiles per side. Pure maths, no GUI, so it is unit tested.
//
// World pixel coordinates at zoom z run 0..256*2^z in both axes, x east from the
// antimeridian, y south from the top (lat +85.0511). Latitude is clamped to the
// projection's limit; longitude wraps.

#include <algorithm>
#include <cmath>

namespace webmerc {

constexpr int kTileSize = 256;
constexpr int kMinZoom = 1;
constexpr int kMaxZoom = 19;
constexpr double kMaxLatDeg = 85.0511287798;

constexpr double kPi = 3.14159265358979323846;

inline double worldSize(int zoom) {
  return static_cast<double>(kTileSize) * std::ldexp(1.0, zoom);
}

inline double clampLat(double latDeg) {
  return std::clamp(latDeg, -kMaxLatDeg, kMaxLatDeg);
}

// Longitude wrapped into [-180, 180).
inline double wrapLon(double lonDeg) {
  double l = std::fmod(lonDeg + 180.0, 360.0);
  if (l < 0)
    l += 360.0;
  return l - 180.0;
}

struct PointD {
  double x = 0.0;
  double y = 0.0;
};

inline PointD lonLatToWorld(double lonDeg, double latDeg, int zoom) {
  const double s = worldSize(zoom);
  const double lat = clampLat(latDeg) * kPi / 180.0;
  const double x = (wrapLon(lonDeg) + 180.0) / 360.0 * s;
  const double y =
      (1.0 - std::log(std::tan(lat) + 1.0 / std::cos(lat)) / kPi) / 2.0 * s;
  return {x, y};
}

struct LonLat {
  double lonDeg = 0.0;
  double latDeg = 0.0;
};

// World pixels back to degrees. x may lie outside 0..size (a panned view); it
// wraps. y is clamped to the projection.
inline LonLat worldToLonLat(double x, double y, int zoom) {
  const double s = worldSize(zoom);
  const double yy = std::clamp(y, 0.0, s);
  const double n = kPi - 2.0 * kPi * yy / s;
  const double lat = 180.0 / kPi * std::atan(std::sinh(n));
  return {wrapLon(x / s * 360.0 - 180.0), lat};
}

// Ground metres covered by one screen pixel at this latitude and zoom.
inline double metersPerPixel(double latDeg, int zoom) {
  constexpr double kEarthCircumferenceM = 40075016.686;
  return kEarthCircumferenceM * std::cos(clampLat(latDeg) * kPi / 180.0) /
         worldSize(zoom);
}

// Great-circle-free small-distance helper: metres east and north of a reference
// point, good to a fraction of a percent over the few km a flight covers.
inline PointD offsetMeters(double refLatDeg, double refLonDeg, double latDeg,
                           double lonDeg) {
  constexpr double kMPerDegLat = 111320.0;
  const double dLon = wrapLon(lonDeg - refLonDeg);
  return {dLon * kMPerDegLat * std::cos(refLatDeg * kPi / 180.0),
          (latDeg - refLatDeg) * kMPerDegLat};
}

// A tile index: x wraps around the world, y does not (a row off the map has no
// tile).
inline int tileCount(int zoom) { return 1 << zoom; }

inline int wrapTileX(int x, int zoom) {
  const int n = tileCount(zoom);
  return ((x % n) + n) % n;
}

inline bool tileYValid(int y, int zoom) {
  return y >= 0 && y < tileCount(zoom);
}

} // namespace webmerc
