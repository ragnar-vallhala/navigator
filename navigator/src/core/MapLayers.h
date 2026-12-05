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

// The map panel's tile layers. Pure data and string rules, no GUI or network, so
// they are unit tested. The layers are opaque and mutually exclusive.

#include <array>
#include <string>
#include <string_view>

namespace maplayers {

struct Layer {
  const char *id;          // stable key stored in settings
  const char *name;        // shown to the pilot
  const char *url;         // {z}/{x}/{y} template
  const char *attribution; // always drawn while the layer is on screen
  int maxZoom;             // the provider's deepest zoom
  // true: `url` is a PMTiles archive (read with Range requests), not a
  // {z}/{x}/{y} template.
  bool archive = false;
  // Where the credit links to (https), when it is clicked; "" = plain text.
  const char *attributionUrl = "";
  // An archive layer may keep its deepest zooms in a second archive (the
  // street map's z13 alone is 3 GB): from `deepFromZoom` up, tiles are read
  // from `deepUrl`; shallower ones stay in `url`. "" / 0 = a single archive.
  const char *deepUrl = "";
  int deepFromZoom = 0;
  // Pixels of edge padding on each side of every tile (the tile's real
  // content is the middle): a hillshade tile is 512 px plus 3 px each side so
  // its shading has no seam at the tile joints. 0 = none.
  int edgePx = 0;
};

// The archive (or template) that holds tile zoom `z` of this layer.
inline const char *sourceUrlFor(const Layer &l, int z) {
  return (l.deepFromZoom > 0 && z >= l.deepFromZoom && l.deepUrl[0] != '\0')
             ? l.deepUrl
             : l.url;
}

// Where the map opens until a vehicle position is known: the IIT Jammu campus
// (Jagti, NH-44, Nagrota). The institute's coordinates, 32 deg 48' 13" N
// 74 deg 53' 45" E, are those of its Wikipedia article (infobox), not
// surveyed here: they are the institute, not a point of the campus. Zoom 15
// shows about 5 km across, the campus and the roads around it.
constexpr double kStartLat = 32.8037;
constexpr double kStartLon = 74.8959;
constexpr int kStartZoom = 15;

// The map may be zoomed this many levels past a layer's deepest tiles: the
// deepest tile is then scaled up, so a flight can still be followed closely.
constexpr int kOverZoom = 3;

inline const std::array<Layer, 5> &baseLayers() {
  static const std::array<Layer, 5> k = {{
      {"street", "Street", "https://tile.openstreetmap.org/{z}/{x}/{y}.png",
       "© OpenStreetMap contributors", 19, false,
       "https://www.openstreetmap.org/copyright"},
      {"terrain", "Terrain", "https://tile.opentopomap.org/{z}/{x}/{y}.png",
       "Map data © OpenStreetMap contributors, SRTM | Map style "
       "© OpenTopoMap (CC-BY-SA)",
       17},
      {"satellite", "Satellite",
       "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/"
       "MapServer/tile/{z}/{y}/{x}",
       "Imagery © Esri, Maxar, Earthstar Geographics, and the GIS User "
       "Community",
       19},
      // PMTiles archives of the OpenStreetMap street map, read with Range
      // requests from the project's map server: India only, PNG, z0-12 in one
      // file and z13 alone in a second. The tiles read are kept on disk, so a
      // map flown once shows again without a network.
      {"street-india", "Street (India)",
       "https://maps.navrobotec.in/osm/street-png-z12-20261129.pmtiles",
       "© OpenStreetMap contributors", 13, true,
       "https://www.openstreetmap.org/copyright",
       "https://maps.navrobotec.in/osm/street-png-z13-20261129.pmtiles", 13},
      // Sentinel-2 cloudless (EOX), India only, z0-12 (about 38 m a pixel) as
      // JPEG in a PMTiles archive on the project's map server. The map may be
      // zoomed three levels past it. CC BY 4.0: the credit and its link are
      // the licence's attribution and stay as the provider asks.
      {"satellite-india", "Satellite (India)",
       "https://maps.navrobotec.in/satellite/s2cloudless2016-z12-20261201."
       "pmtiles",
       "Sentinel-2 cloudless - https://s2maps.eu by EOX IT Services GmbH "
       "(Contains modified Copernicus Sentinel data 2016 & 2017)",
       12, true, "https://s2maps.eu"},
  }};
  return k;
}

// Layers drawn over the base map, mutually independent (each on or off). They
// share the tile cache and the archive sources with the base layers under
// indices after the last base layer (see layerAt()).
inline const std::array<Layer, 1> &overlayLayers() {
  static const std::array<Layer, 1> k = {{
      // Hillshade of the Copernicus DEM GLO-30, 8-bit grayscale WebP, z0-12,
      // light from the north-west (azimuth 315, altitude 45), on the project's
      // map server. The credit is the DEM licence's own wording (it is also the
      // archive's `attribution` metadata) and is shown while the layer is on.
      {"hillshade", "Hillshade",
       "https://maps.navrobotec.in/terrain/hillshade-20261130.pmtiles",
       "Copernicus DEM GLO-30 (c) DLR e.V. 2010-2014 and (c) Airbus Defence "
       "and Space GmbH 2014-2018 provided under COPERNICUS by the European "
       "Union and ESA; all rights reserved",
       12, true, "", "", 0, 3},
  }};
  return k;
}

// The layer with this index: the base layers first, then the overlays. Tile
// keys, sources and the request queue address layers by this index.
inline const Layer &layerAt(int index) {
  const auto &b = baseLayers();
  const size_t i = index < 0 ? 0 : size_t(index);
  return i < b.size() ? b[i] : overlayLayers()[i - b.size()];
}

// The layer index of overlay `i` (into overlayLayers()).
inline int overlayLayerIndex(size_t i) {
  return int(baseLayers().size() + i);
}

inline bool isOverlay(int layerIndex) {
  return layerIndex >= int(baseLayers().size());
}

// Where a tile's content is inside its decoded pixels: `edge` px of padding
// on every side (clamped so a small or odd image still yields a square).
struct Inner {
  int offset = 0;
  int size = 0;
};
inline Inner innerOf(int pixelWidth, int edgePx) {
  const int e = edgePx > 0 && pixelWidth > 2 * edgePx ? edgePx : 0;
  return {e, pixelWidth - 2 * e};
}

// Index of the base layer with this id; 0 (street) when unknown.
inline int baseIndexOf(std::string_view id) {
  const auto &b = baseLayers();
  for (size_t i = 0; i < b.size(); ++i)
    if (id == b[i].id)
      return static_cast<int>(i);
  return 0;
}

// A usable tile template: http(s) and all three placeholders present.
inline bool templateValid(std::string_view t) {
  const bool scheme = t.rfind("https://", 0) == 0 || t.rfind("http://", 0) == 0;
  return scheme && t.find("{z}") != std::string_view::npos &&
         t.find("{x}") != std::string_view::npos &&
         t.find("{y}") != std::string_view::npos;
}

// A usable archive URL: http(s), a host, and no tile placeholders.
inline bool archiveUrlValid(std::string_view u) {
  const bool https = u.rfind("https://", 0) == 0;
  const bool http = u.rfind("http://", 0) == 0;
  const size_t hostAt = https ? 8 : (http ? 7 : 0);
  return (https || http) && u.size() > hostAt && u[hostAt] != '/' &&
         u.find('{') == std::string_view::npos;
}

// The template with the tile's numbers put in; every placeholder, wherever it
// sits (some providers order them z/y/x, some use them in a query string).
inline std::string expand(std::string t, int z, int x, int y) {
  const auto rep = [&t](const char *key, int v) {
    const std::string k = key, s = std::to_string(v);
    for (size_t p = t.find(k); p != std::string::npos;
         p = t.find(k, p + s.size()))
      t.replace(p, k.size(), s);
  };
  rep("{z}", z);
  rep("{x}", x);
  rep("{y}", y);
  return t;
}

} // namespace maplayers
