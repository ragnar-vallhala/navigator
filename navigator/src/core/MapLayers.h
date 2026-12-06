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
#include <cmath>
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
  // Esri layers: the template used when the user has an Esri API key (it has a
  // {key} placeholder, see EsriKey.h); `url` is then the keyless fallback.
  const char *keyedUrl = "";
  // A hybrid layer reads its own archive inside India up to `coverMaxZoom` and
  // another base layer (named by id) everywhere else and deeper: `outsideId`
  // when there is an Esri key, `outsideNoKeyId` when there is none. 0 = not a
  // hybrid. A hybrid's `maxZoom` is the outside layer's depth.
  int coverMaxZoom = 0;
  const char *outsideId = "";
  const char *outsideNoKeyId = "";
  // false: a helper layer only a hybrid draws from, not offered in the menu.
  bool inMenu = true;
};

// The archive (or template) that holds tile zoom `z` of this layer.
inline const char *sourceUrlFor(const Layer &l, int z) {
  return (l.deepFromZoom > 0 && z >= l.deepFromZoom && l.deepUrl[0] != '\0')
             ? l.deepUrl
             : l.url;
}

// Where the map opens until a vehicle position is known: the IIT Jammu campus
// (Jagti, NH-44, Nagrota). The point is the centre of the campus as
// OpenStreetMap maps it (way 1415473522, "Indian Institute of Technology
// Jammu", amenity=university; the centre OSM's own search gives for it), so
// the first view is the campus and the roads around it. Its outline spans
// 32.7960 to 32.8072 N and 74.8818 to 74.8989 E (kCampusBox in the tests).
// Zoom 15 shows about 5 km across.
constexpr double kStartLat = 32.8022;
constexpr double kStartLon = 74.8914;
constexpr int kStartZoom = 15;

// The map may be zoomed this many levels past a layer's deepest tiles: the
// deepest tile is then scaled up, so a flight can still be followed closely.
constexpr int kOverZoom = 3;

inline const std::array<Layer, 6> &baseLayers() {
  static const std::array<Layer, 6> k = {{
      // Street: our own PMTiles archives of the OpenStreetMap street map inside
      // India (PNG, read with Range requests from the project's map server, z0-12
      // in one file and z13 alone in a second; the tiles read are kept on disk,
      // so a map flown once shows again without a network), and Esri's street
      // map everywhere else and deeper than z13 (OpenStreetMap itself when
      // there is no Esri key).
      {"street-india", "Street",
       "https://maps.navrobotec.in/osm/street-png-z12-20261129.pmtiles",
       "© OpenStreetMap contributors", 19, true,
       "https://www.openstreetmap.org/copyright",
       "https://maps.navrobotec.in/osm/street-png-z13-20261129.pmtiles", 13, 0,
       "", 13, "esri-street", "street"},
      // Satellite: Sentinel-2 cloudless (EOX), India only, z0-12 (about 38 m a
      // pixel) as JPEG in a PMTiles archive on the project's map server, and
      // Esri World Imagery everywhere else and deeper. CC BY 4.0: the credit and
      // its link are the licence's attribution and stay as the provider asks.
      {"satellite-india", "Satellite",
       "https://maps.navrobotec.in/satellite/s2cloudless2016-z12-20261201."
       "pmtiles",
       "Sentinel-2 cloudless - https://s2maps.eu by EOX IT Services GmbH "
       "(Contains modified Copernicus Sentinel data 2016 & 2017)",
       19, true, "https://s2maps.eu", "", 0, 0, "", 12, "satellite",
       "satellite"},
      {"street", "OpenStreetMap",
       "https://tile.openstreetmap.org/{z}/{x}/{y}.png",
       "© OpenStreetMap contributors", 19, false,
       "https://www.openstreetmap.org/copyright"},
      {"terrain", "Terrain", "https://tile.opentopomap.org/{z}/{x}/{y}.png",
       "Map data © OpenStreetMap contributors, SRTM | Map style "
       "© OpenTopoMap (CC-BY-SA)",
       17},
      // Esri World Imagery. The credit is the service's own copyright text.
      {"satellite", "Satellite (Esri only)",
       "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/"
       "MapServer/tile/{z}/{y}/{x}",
       "Source: Esri, Vantor, Earthstar Geographics, and the GIS User "
       "Community",
       19, false, "", "", 0, 0,
       "https://ibasemaps-api.arcgis.com/arcgis/rest/services/World_Imagery/"
       "MapServer/tile/{z}/{y}/{x}?token={key}",
       0, "", "", false},
      // Esri's street map from the static basemap tiles service, drawn by the
      // Street layer outside India when there is a key (it needs one; the
      // World_Street_Map service does not answer on the keyed host). Its tiles
      // are 512 px on the usual z/x/y grid, drawn into the 256 px slot. `url`
      // is the keyless World_Street_Map, unused (no key: OpenStreetMap is
      // drawn). Not in the menu. The credit is "Powered by Esri" and the service's
      // own copyrightText (its info, f=json).
      {"esri-street", "Street (Esri)",
       "https://server.arcgisonline.com/ArcGIS/rest/services/World_Street_Map/"
       "MapServer/tile/{z}/{y}/{x}",
       "Powered by Esri | Sources: Esri, TomTom, Garmin, FAO, NOAA, USGS, "
       "© OpenStreetMap contributors, and the GIS User Community",
       19, false, "", "", 0, 0,
       "https://static-map-tiles-api.arcgis.com/arcgis/rest/services/"
       "static-basemap-tiles-service/v1/arcgis/streets/static/tile/{z}/{y}/{x}"
       "?token={key}",
       0, "", "", false},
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

// Index of the base layer with this id; 0 (the first, Street) when unknown.
inline int baseIndexOf(std::string_view id) {
  const auto &b = baseLayers();
  for (size_t i = 0; i < b.size(); ++i)
    if (id == b[i].id)
      return static_cast<int>(i);
  return 0;
}

// Index of the base layer with this id, -1 when there is none.
inline int findBase(std::string_view id) {
  const auto &b = baseLayers();
  for (size_t i = 0; i < b.size(); ++i)
    if (id == b[i].id)
      return static_cast<int>(i);
  return -1;
}

// A rough box around India, in degrees. Only a first filter: a tile in the box
// but outside the country is not in the archive, which says so, and the tile is
// then drawn from the outside layer. Once the archive is open its header says
// what it really covers, and that box is used instead.
struct GeoBox {
  double west, east, south, north;
};
constexpr GeoBox kIndiaBox{68.0, 97.6, 6.0, 37.2};

// True when tile z/x/y overlaps the box.
inline bool tileOverlaps(int z, int x, int y, const GeoBox &box) {
  if (z < 0 || z > 30)
    return false;
  const double n = double(1LL << z);
  const double pi = 3.14159265358979323846;
  const auto lat = [&](double ty) {
    return std::atan(std::sinh(pi * (1.0 - 2.0 * ty / n))) * 180.0 / pi;
  };
  const double west = double(x) / n * 360.0 - 180.0;
  const double east = double(x + 1) / n * 360.0 - 180.0;
  const double north = lat(double(y)), south = lat(double(y + 1));
  return east >= box.west && west <= box.east && north >= box.south &&
         south <= box.north;
}

// True when tile z/x/y overlaps the box around India.
inline bool tileMayBeInIndia(int z, int x, int y) {
  return tileOverlaps(z, x, y, kIndiaBox);
}

// The base layer whose tile is drawn for tile z/x/y of `layer`: the layer
// itself, unless it is a hybrid and the tile is outside its archive's reach
// (deeper than coverMaxZoom, outside India, or `archiveMissing`: the archive
// said it has no such tile), when it is the outside layer.
// `archiveBox`: what the open archive says it covers (null: not known yet, the
// box around India stands in).
inline int sourceLayerFor(int layer, int z, int x, int y, bool haveKey,
                          bool archiveMissing,
                          const GeoBox *archiveBox = nullptr) {
  const Layer &l = baseLayers()[size_t(layer)];
  if (l.coverMaxZoom <= 0)
    return layer;
  if (z <= l.coverMaxZoom && !archiveMissing &&
      tileOverlaps(z, x, y, archiveBox ? *archiveBox : kIndiaBox))
    return layer;
  const int out = findBase(haveKey ? l.outsideId : l.outsideNoKeyId);
  return out >= 0 ? out : layer;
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
