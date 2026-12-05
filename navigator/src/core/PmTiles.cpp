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
#include "PmTiles.h"

#include <zlib.h>

#include <algorithm>
#include <cstring>
#include <limits>

namespace pmtiles {

namespace {

uint64_t le64(const uchar *p) {
  uint64_t v = 0;
  for (int i = 7; i >= 0; --i)
    v = (v << 8) | p[i];
  return v;
}

// A signed 32-bit little endian number (the header's coordinates, degrees e7).
double le32e7(const uchar *p) {
  const uint32_t u = uint32_t(p[0]) | uint32_t(p[1]) << 8 |
                     uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
  return double(int32_t(u)) / 1e7;
}

// A section [offset, offset+length) that does not wrap around 2^64.
bool sane(uint64_t offset, uint64_t length) {
  return length <= std::numeric_limits<uint64_t>::max() - offset;
}

Compression asCompression(uint8_t v) {
  return v <= 4 ? Compression(v) : Compression::Unknown;
}
TileType asTileType(uint8_t v) {
  return v <= 5 ? TileType(v) : TileType::Unknown;
}

// LEB128 unsigned, up to 64 bits. false if the bytes end first or it is too long.
bool varint(const uchar *&p, const uchar *end, uint64_t &out) {
  uint64_t v = 0;
  for (int shift = 0; shift < 64; shift += 7) {
    if (p >= end)
      return false;
    const uint8_t b = *p++;
    v |= uint64_t(b & 0x7F) << shift;
    if (!(b & 0x80)) {
      out = v;
      return true;
    }
  }
  return false;
}

} // namespace

std::optional<Header> parseHeader(const QByteArray &bytes) {
  if (bytes.size() < kHeaderBytes ||
      std::memcmp(bytes.constData(), "PMTiles", 7) != 0 || uchar(bytes[7]) != 3)
    return std::nullopt;
  const auto *b = reinterpret_cast<const uchar *>(bytes.constData());
  Header h;
  h.rootOffset = le64(b + 8);
  h.rootLength = le64(b + 16);
  h.metadataOffset = le64(b + 24);
  h.metadataLength = le64(b + 32);
  h.leafOffset = le64(b + 40);
  h.leafLength = le64(b + 48);
  h.dataOffset = le64(b + 56);
  h.dataLength = le64(b + 64);
  h.addressedTiles = le64(b + 72);
  h.tileEntries = le64(b + 80);
  h.tileContents = le64(b + 88);
  h.clustered = b[96] == 1;
  h.internalCompression = asCompression(b[97]);
  h.tileCompression = asCompression(b[98]);
  h.tileType = asTileType(b[99]);
  h.minZoom = b[100];
  h.maxZoom = b[101];
  h.minLon = le32e7(b + 102);
  h.minLat = le32e7(b + 106);
  h.maxLon = le32e7(b + 110);
  h.maxLat = le32e7(b + 114);
  h.hasBounds = h.minLon >= -180 && h.maxLon <= 180 && h.minLat >= -90 &&
                h.maxLat <= 90 && h.minLon < h.maxLon && h.minLat < h.maxLat;
  if (!sane(h.rootOffset, h.rootLength) ||
      !sane(h.metadataOffset, h.metadataLength) ||
      !sane(h.leafOffset, h.leafLength) || !sane(h.dataOffset, h.dataLength) ||
      h.minZoom > h.maxZoom || h.maxZoom > kMaxZoom)
    return std::nullopt;
  return h;
}

uint64_t tileId(int z, uint32_t x, uint32_t y) {
  constexpr uint64_t kNone = std::numeric_limits<uint64_t>::max();
  if (z < 0 || z > kMaxZoom)
    return kNone;
  const uint64_t n = uint64_t(1) << z;
  if (x >= n || y >= n)
    return kNone;
  uint64_t acc = 0; // tiles on all the zoom levels above this one
  for (int t = 0; t < z; ++t)
    acc += (uint64_t(1) << t) * (uint64_t(1) << t);
  uint64_t d = 0, tx = x, ty = y;
  for (uint64_t s = n / 2; s > 0; s /= 2) {
    const uint64_t rx = (tx & s) ? 1 : 0, ry = (ty & s) ? 1 : 0;
    d += s * s * ((3 * rx) ^ ry);
    if (ry == 0) { // rotate the quadrant
      if (rx == 1) {
        tx = s - 1 - tx;
        ty = s - 1 - ty;
      }
      std::swap(tx, ty);
    }
  }
  return acc + d;
}

std::optional<Directory> parseDirectory(const QByteArray &plain) {
  const auto *p = reinterpret_cast<const uchar *>(plain.constData());
  const uchar *end = p + plain.size();
  uint64_t count = 0;
  if (!varint(p, end, count))
    return std::nullopt;
  // Each entry takes at least four bytes (one per column), so a count above
  // what is left is a lie -- refuse it before allocating for it.
  if (count > uint64_t(end - p) / 4 || count > kMaxDirEntries)
    return std::nullopt;
  Directory d;
  d.resize(int(count));
  uint64_t last = 0;
  for (int i = 0; i < d.size(); ++i) { // tile ids, delta coded
    uint64_t v;
    if (!varint(p, end, v) || v > std::numeric_limits<uint64_t>::max() - last)
      return std::nullopt;
    // Strictly increasing: the lookup is a binary search, and an id repeated
    // would make "the entry for this tile" mean two things. Only the first
    // entry may have delta 0 (it is the id itself, and tile 0 exists).
    if (i > 0 && v == 0)
      return std::nullopt;
    last += v;
    d[i].tileId = last;
  }
  for (auto &e : d) { // run lengths
    uint64_t v;
    if (!varint(p, end, v) || v > std::numeric_limits<uint32_t>::max())
      return std::nullopt;
    e.runLength = uint32_t(v);
  }
  for (auto &e : d) { // lengths
    uint64_t v;
    if (!varint(p, end, v) || v > std::numeric_limits<uint32_t>::max())
      return std::nullopt;
    e.length = uint32_t(v);
  }
  for (int i = 0; i < d.size();
       ++i) { // offsets: 0 means "right after the last"
    uint64_t v;
    if (!varint(p, end, v))
      return std::nullopt;
    if (v == 0) {
      if (i == 0)
        return std::nullopt; // nothing to follow
      if (d[i - 1].offset >
          std::numeric_limits<uint64_t>::max() - d[i - 1].length)
        return std::nullopt; // would wrap
      d[i].offset = d[i - 1].offset + d[i - 1].length;
    } else {
      d[i].offset = v - 1;
    }
  }
  return d;
}

std::optional<QByteArray> decompress(const QByteArray &data, Compression c) {
  if (c == Compression::None)
    return data;
  if (c != Compression::Gzip)
    return std::nullopt; // brotli and zstd are not supported
  z_stream zs{};
  if (inflateInit2(&zs, 15 + 16) != Z_OK) // 15 bits of window, gzip wrapper
    return std::nullopt;
  QByteArray out;
  zs.next_in = reinterpret_cast<Bytef *>(const_cast<char *>(data.constData()));
  zs.avail_in = uInt(data.size());
  char buf[16384];
  int rc = Z_OK;
  while (rc == Z_OK) {
    zs.next_out = reinterpret_cast<Bytef *>(buf);
    zs.avail_out = sizeof buf;
    rc = inflate(&zs, Z_NO_FLUSH);
    if (rc != Z_OK && rc != Z_STREAM_END)
      break;
    out.append(buf, int(sizeof buf - zs.avail_out));
    if (out.size() > kMaxInflated) {
      inflateEnd(&zs);
      return std::nullopt;
    }
    if (rc == Z_OK && zs.avail_in == 0 && zs.avail_out != 0)
      break; // input exhausted without an end marker: truncated
  }
  inflateEnd(&zs);
  if (rc != Z_STREAM_END)
    return std::nullopt;
  return out;
}

Lookup find(const Directory &dir, uint64_t id) {
  // The last entry whose id is not above the one asked for.
  int lo = 0, hi = int(dir.size()) - 1, hit = -1;
  while (lo <= hi) {
    const int mid = lo + (hi - lo) / 2;
    if (dir[mid].tileId <= id) {
      hit = mid;
      lo = mid + 1;
    } else {
      hi = mid - 1;
    }
  }
  if (hit < 0)
    return {};
  const Entry &e = dir[hit];
  if (e.runLength == 0)
    return {Hit::Leaf, e.offset, e.length};
  if (id - e.tileId <
      e.runLength) // a run: the same bytes serve every tile in it
    return {Hit::Tile, e.offset, e.length};
  return {};
}

} // namespace pmtiles
