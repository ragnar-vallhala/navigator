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

// PMTiles v3 (https://github.com/protomaps/PMTiles/blob/main/spec/v3/spec.md):
// a whole tile pyramid in one file, read with HTTP Range requests, so a plain
// static file server can serve a map. This is the pure part -- header, tile id,
// directories and the lookup -- with no network and no GUI, so it is unit
// tested. PmTilesSource drives it over the network.
//
// Everything here treats the bytes as untrusted: a short or damaged archive
// gives an empty result, never a crash or an unbounded allocation.

#include <QByteArray>
#include <QVector>

#include <cstdint>
#include <optional>

namespace pmtiles {

constexpr int kHeaderBytes = 127;
// The spec's advice: the first 16 KiB holds the header, the root directory and
// usually the metadata, so one request opens the archive.
constexpr int kInitialFetch = 16384;
constexpr int kMaxZoom = 31;
// A directory may hold this many entries (real ones hold a few thousand). A
// count above it is refused before anything is allocated for it.
constexpr uint64_t kMaxDirEntries = uint64_t(1) << 18;
// A directory or a tile that inflates past this is refused (a compression bomb
// from a hostile server must not exhaust memory).
constexpr qint64 kMaxInflated = 64LL * 1024 * 1024;

enum class Compression : uint8_t {
  Unknown = 0,
  None = 1,
  Gzip = 2,
  Brotli = 3,
  Zstd = 4
};
enum class TileType : uint8_t {
  Unknown = 0,
  Mvt = 1,
  Png = 2,
  Jpeg = 3,
  Webp = 4,
  Avif = 5
};

struct Header {
  uint64_t rootOffset = 0, rootLength = 0;
  uint64_t metadataOffset = 0, metadataLength = 0;
  uint64_t leafOffset = 0, leafLength = 0;
  uint64_t dataOffset = 0, dataLength = 0;
  uint64_t addressedTiles = 0, tileEntries = 0, tileContents = 0;
  bool clustered = false;
  Compression internalCompression = Compression::Unknown;
  Compression tileCompression = Compression::Unknown;
  TileType tileType = TileType::Unknown;
  int minZoom = 0, maxZoom = 0;
  // The area the archive covers, degrees. hasBounds is false when the header
  // holds none (all zero, or out of range): then nothing is known.
  bool hasBounds = false;
  double minLon = 0, minLat = 0, maxLon = 0, maxLat = 0;
};

// The 127-byte header; empty unless the magic and version 3 match and every
// section lies in a sane range (offset + length cannot wrap).
std::optional<Header> parseHeader(const QByteArray &bytes);

// The tile's position along the archive's Hilbert curve, zoom levels stacked
// (z0 is 0, z1 is 1..4, ...). UINT64_MAX for a tile that does not exist
// (z above 31, or x or y outside the zoom's grid).
uint64_t tileId(int z, uint32_t x, uint32_t y);

struct Entry {
  uint64_t tileId = 0;
  uint64_t offset = 0; // into the tile data (or the leaf directories)
  uint32_t length = 0;
  uint32_t runLength = 0; // 0: this entry points at a leaf directory
};
using Directory = QVector<Entry>;

// A decompressed directory. Empty when it is cut short, has more entries than
// bytes could hold or than kMaxDirEntries, or its tile ids are not strictly increasing.
std::optional<Directory> parseDirectory(const QByteArray &plain);

// The bytes in the archive's internal/tile compression. None passes through,
// Gzip is inflated (bounded by kMaxInflated); anything else is unsupported.
std::optional<QByteArray> decompress(const QByteArray &data, Compression c);

enum class Hit { Missing, Tile, Leaf };
struct Lookup {
  Hit hit = Hit::Missing;
  uint64_t offset =
      0; // into tile data for Tile, into the leaf section for Leaf
  uint32_t length = 0;
};

// Where tile id `id` is according to this one directory: its tile, a leaf
// directory to read next, or not in the archive.
Lookup find(const Directory &dir, uint64_t id);

} // namespace pmtiles
