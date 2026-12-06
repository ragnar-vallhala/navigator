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
// The pure PMTiles v3 reader: header, tile ids, directories, lookup. The
// archives here are built in the test, byte by byte, the way the spec lays them
// out, so a wrong reading of the format fails here and not on a map.

#include <QtTest>
#include <limits>

#include "PmTiles.h"

#include <zlib.h>

#include <cstring>
#include <map>
#include <set>

using namespace pmtiles;

namespace {

void putVarint(QByteArray &b, uint64_t v) {
  while (v >= 0x80) {
    b.append(char((v & 0x7F) | 0x80));
    v >>= 7;
  }
  b.append(char(v));
}

// A directory in the spec's column layout: ids as deltas, then run lengths,
// lengths, and offsets (0 where the entry follows the last, else offset + 1).
QByteArray encodeDirectory(const Directory &d) {
  QByteArray b;
  putVarint(b, uint64_t(d.size()));
  uint64_t last = 0;
  for (const auto &e : d) {
    putVarint(b, e.tileId - last);
    last = e.tileId;
  }
  for (const auto &e : d)
    putVarint(b, e.runLength);
  for (const auto &e : d)
    putVarint(b, e.length);
  for (int i = 0; i < d.size(); ++i) {
    const bool follows =
        i > 0 && d[i].offset == d[i - 1].offset + d[i - 1].length;
    putVarint(b, follows ? 0 : d[i].offset + 1);
  }
  return b;
}

QByteArray gzip(const QByteArray &in) {
  z_stream zs{};
  deflateInit2(&zs, Z_DEFAULT_COMPRESSION, Z_DEFLATED, 15 + 16, 8,
               Z_DEFAULT_STRATEGY);
  QByteArray out(int(deflateBound(&zs, uLong(in.size()))) + 64, 0);
  zs.next_in = reinterpret_cast<Bytef *>(const_cast<char *>(in.constData()));
  zs.avail_in = uInt(in.size());
  zs.next_out = reinterpret_cast<Bytef *>(out.data());
  zs.avail_out = uInt(out.size());
  deflate(&zs, Z_FINISH);
  out.resize(int(zs.total_out));
  deflateEnd(&zs);
  return out;
}

void put64(QByteArray &b, int at, uint64_t v) {
  for (int i = 0; i < 8; ++i)
    b[at + i] = char((v >> (8 * i)) & 0xFF);
}

QByteArray headerBytes() {
  QByteArray b(kHeaderBytes, 0);
  std::memcpy(b.data(), "PMTiles", 7);
  b[7] = 3;
  put64(b, 8, 127); // root directory
  put64(b, 16, 100);
  put64(b, 24, 227); // metadata
  put64(b, 32, 50);
  put64(b, 40, 277); // leaf directories
  put64(b, 48, 400);
  put64(b, 56, 677); // tile data
  put64(b, 64, 9000);
  b[96] = 1; // clustered
  b[97] = 2; // directories gzip
  b[98] = 1; // tiles stored plain
  b[99] = 2; // png
  b[100] = 0;
  b[101] = 13;
  return b;
}

} // namespace

class TstPmTiles : public QObject {
  Q_OBJECT
private slots:
  void tileIdsOfTheFirstZoomLevels() {
    QCOMPARE(tileId(0, 0, 0), uint64_t(0));
    // z1 follows z0, around the Hilbert curve: (0,0) (0,1) (1,1) (1,0)
    QCOMPARE(tileId(1, 0, 0), uint64_t(1));
    QCOMPARE(tileId(1, 0, 1), uint64_t(2));
    QCOMPARE(tileId(1, 1, 1), uint64_t(3));
    QCOMPARE(tileId(1, 1, 0), uint64_t(4));
    QCOMPARE(tileId(2, 0, 0), uint64_t(5)); // z2 starts after the 1 + 4 above
  }

  // The property that makes it a Hilbert curve, and so catches a wrong id
  // without trusting any remembered number: consecutive ids are neighbours.
  void consecutiveIdsAreNeighbours() {
    for (int z : {1, 2, 3, 5}) {
      const uint32_t n = 1u << z;
      std::map<uint64_t, std::pair<int, int>> byId;
      for (uint32_t x = 0; x < n; ++x)
        for (uint32_t y = 0; y < n; ++y)
          byId[tileId(z, x, y)] = {int(x), int(y)};
      QCOMPARE(byId.size(), size_t(n) * n); // every tile has its own id
      uint64_t prev = 0;
      bool first = true;
      for (const auto &kv : byId) {
        if (!first) {
          QCOMPARE(kv.first, prev + 1); // ids are dense on a level
          const auto &a = byId[prev];
          const auto &b = kv.second;
          QCOMPARE(std::abs(a.first - b.first) + std::abs(a.second - b.second),
                   1);
        }
        prev = kv.first;
        first = false;
      }
    }
  }

  void aLevelStartsWhereTheOneAboveEnds() {
    uint64_t before = 0;
    for (int z = 0; z < 8; ++z) {
      QCOMPARE(tileId(z, 0, 0) >= before, true);
      uint64_t lo = ~uint64_t(0), hi = 0;
      for (uint32_t x = 0; x < (1u << z); ++x)
        for (uint32_t y = 0; y < (1u << z); ++y) {
          lo = std::min(lo, tileId(z, x, y));
          hi = std::max(hi, tileId(z, x, y));
        }
      QCOMPARE(lo, before);
      before = hi + 1;
    }
  }

  void tilesThatDoNotExistHaveNoId() {
    const uint64_t none = ~uint64_t(0);
    QCOMPARE(tileId(-1, 0, 0), none);
    QCOMPARE(tileId(32, 0, 0), none);
    QCOMPARE(tileId(1, 2, 0), none);
    QCOMPARE(tileId(1, 0, 2), none);
    QCOMPARE(tileId(0, 1, 0), none);
    QVERIFY(tileId(31, (1u << 31) - 1, (1u << 31) - 1) != none);
  }

  void theHeaderIsRead() {
    const auto h = parseHeader(headerBytes());
    if (!h) {
      QFAIL("no result");
      return;
    }
    QCOMPARE(h->rootOffset, uint64_t(127));
    QCOMPARE(h->rootLength, uint64_t(100));
    QCOMPARE(h->leafOffset, uint64_t(277));
    QCOMPARE(h->dataOffset, uint64_t(677));
    QCOMPARE(h->dataLength, uint64_t(9000));
    QVERIFY(h->clustered);
    QCOMPARE(int(h->internalCompression), int(Compression::Gzip));
    QCOMPARE(int(h->tileCompression), int(Compression::None));
    QCOMPARE(int(h->tileType), int(TileType::Png));
    QCOMPARE(h->maxZoom, 13);
  }

  void theHeaderBoundsAreRead() {
    auto b = headerBytes();
    const auto put32 = [&b](int at, int32_t v) {
      for (int i = 0; i < 4; ++i)
        b[at + i] = char((uint32_t(v) >> (8 * i)) & 0xFF);
    };
    // The header read from `b`, which must be valid.
    const auto read = [&b]() {
      const auto h = parseHeader(b);
      return h ? *h : Header{};
    };
    QVERIFY(parseHeader(b).has_value());
    // No bounds in the header: nothing is claimed.
    QVERIFY(!read().hasBounds);
    put32(102, 683000000); // 68.3 E
    put32(106, 68000000);  // 6.8 N
    put32(110, 974000000); // 97.4 E
    put32(114, 354000000); // 35.4 N
    Header h = read();
    QVERIFY(h.hasBounds);
    QCOMPARE(h.minLon, 68.3);
    QCOMPARE(h.minLat, 6.8);
    QCOMPARE(h.maxLon, 97.4);
    QCOMPARE(h.maxLat, 35.4);
    // West of Greenwich and south of the equator are negative numbers.
    put32(102, -1000000000); // -100 E
    put32(106, -250000000);  // -25 N
    h = read();
    QVERIFY(h.hasBounds);
    QCOMPARE(h.minLon, -100.0);
    QCOMPARE(h.minLat, -25.0);
    // Out of range or upside down: not believed (the header still reads).
    put32(114, 950000000); // 95 N
    QVERIFY(parseHeader(b).has_value());
    QVERIFY(!read().hasBounds);
    put32(114, 354000000);
    put32(110, -1100000000); // east of west is false
    QVERIFY(!read().hasBounds);
  }

  void aBadHeaderIsRefused() {
    QVERIFY(!parseHeader(QByteArray()));
    QVERIFY(!parseHeader(headerBytes().left(126))); // short
    auto b = headerBytes();
    b[0] = 'X';
    QVERIFY(!parseHeader(b)); // magic
    b = headerBytes();
    b[7] = 2;
    QVERIFY(!parseHeader(b)); // an older version is not this format
    b = headerBytes();
    put64(b, 56, ~uint64_t(0) - 5); // data offset + length wraps around
    QVERIFY(!parseHeader(b));
    b = headerBytes();
    b[100] = 9;
    b[101] = 3;
    QVERIFY(!parseHeader(b)); // min zoom above max zoom
    b = headerBytes();
    b[101] = 40;
    QVERIFY(!parseHeader(b)); // zoom beyond what a tile id can hold
  }

  void aDirectoryRoundTrips() {
    Directory d;
    d.push_back({tileId(0, 0, 0), 0, 500, 1});
    d.push_back(
        {tileId(1, 0, 0), 500, 300, 2}); // a run of two tiles, same bytes
    d.push_back({tileId(1, 1, 1), 800, 120, 1});
    d.push_back(
        {tileId(2, 0, 0), 5000, 90, 1}); // a gap: offset stored explicitly
    d.push_back({tileId(3, 0, 0), 77, 400, 0}); // a leaf directory pointer
    const auto back = parseDirectory(encodeDirectory(d));
    if (!back) {
      QFAIL("no result");
      return;
    }
    QCOMPARE(back->size(), d.size());
    for (int i = 0; i < d.size(); ++i) {
      QCOMPARE((*back)[i].tileId, d[i].tileId);
      QCOMPARE((*back)[i].offset, d[i].offset);
      QCOMPARE((*back)[i].length, d[i].length);
      QCOMPARE((*back)[i].runLength, d[i].runLength);
    }
  }

  void aDamagedDirectoryIsRefused() {
    Directory d;
    d.push_back({1, 0, 10, 1});
    d.push_back({2, 10, 10, 1});
    const QByteArray good = encodeDirectory(d);
    QVERIFY(parseDirectory(good));
    QVERIFY(!parseDirectory(good.left(good.size() - 1))); // cut short
    QVERIFY(!parseDirectory(QByteArray()));               // nothing
    QByteArray lie;
    putVarint(lie, 1000000); // a million entries in no bytes
    QVERIFY(!parseDirectory(lie));
    QByteArray bad;
    putVarint(bad, 1);
    putVarint(bad, 5);  // id
    putVarint(bad, 1);  // run
    putVarint(bad, 10); // length
    putVarint(bad, 0);  // offset "follows the last" with no last
    QVERIFY(!parseDirectory(bad));
    QByteArray endless(20, char(0xFF)); // a varint that never ends
    QVERIFY(!parseDirectory(endless));
  }

  void aCountAboveTheCapIsRefusedBeforeAllocating() {
    // Enough bytes follow that the bytes/4 check alone would accept it.
    QByteArray b;
    putVarint(b, kMaxDirEntries + 1);
    b.append(QByteArray(int(kMaxDirEntries + 1) * 4 + 16, '\x01'));
    QVERIFY(!parseDirectory(b));
    QByteArray ok;
    putVarint(ok, 3);
    for (int i = 0; i < 3; ++i)
      putVarint(ok, 1); // ids
    for (int i = 0; i < 3; ++i)
      putVarint(ok, 1); // runs
    for (int i = 0; i < 3; ++i)
      putVarint(ok, 10); // lengths
    putVarint(ok, 1);
    putVarint(ok, 0);
    putVarint(ok, 0);
    QVERIFY(parseDirectory(ok));
  }

  void tileIdsMustIncreaseStrictly() {
    // A repeated id (delta 0 after the first entry) is refused.
    Directory dup;
    dup.push_back({4, 0, 10, 1});
    dup.push_back({4, 10, 10, 1});
    QVERIFY(!parseDirectory(encodeDirectory(dup)));
    // Tile 0 is a real tile: delta 0 on the first entry is fine.
    Directory zero;
    zero.push_back({0, 0, 10, 1});
    zero.push_back({1, 10, 10, 1});
    QVERIFY(parseDirectory(encodeDirectory(zero)));
  }

  void anOffsetThatFollowsCannotWrap() {
    // "follows the last" for the second entry would overflow 64 bits.
    QByteArray b;
    putVarint(b, 2);
    putVarint(b, 1); // ids 1, 2
    putVarint(b, 1);
    putVarint(b, 1); // runs
    putVarint(b, 100);
    putVarint(b, 100);                                          // lengths
    putVarint(b, std::numeric_limits<uint64_t>::max() - 5 + 1); // offset 0 + 1
    putVarint(b, 0);                                            // follows
    QVERIFY(!parseDirectory(b));
  }

  void lookupFindsTilesRunsAndLeaves() {
    Directory d;
    d.push_back({10, 0, 100, 3}); // ids 10, 11, 12 share one blob
    d.push_back({20, 100, 50, 1});
    d.push_back({40, 900, 70, 0}); // 40 and above live in a leaf directory
    auto t = find(d, 10);
    QCOMPARE(int(t.hit), int(Hit::Tile));
    QCOMPARE(t.offset, uint64_t(0));
    QCOMPARE(t.length, uint32_t(100));
    QCOMPARE(int(find(d, 12).hit), int(Hit::Tile)); // inside the run
    QCOMPARE(find(d, 12).offset, uint64_t(0));
    QCOMPARE(int(find(d, 13).hit), int(Hit::Missing)); // just past the run
    QCOMPARE(int(find(d, 5).hit), int(Hit::Missing));  // before the first
    QCOMPARE(int(find(d, 20).hit), int(Hit::Tile));
    QCOMPARE(int(find(d, 21).hit), int(Hit::Missing));
    const auto l = find(d, 41);
    QCOMPARE(int(l.hit), int(Hit::Leaf));
    QCOMPARE(l.offset, uint64_t(900));
    QCOMPARE(l.length, uint32_t(70));
    QCOMPARE(int(find(Directory(), 1).hit), int(Hit::Missing));
  }

  void gzipDirectoriesAreInflated() {
    const QByteArray plain =
        "some directory bytes, repeated: abcabcabcabcabcabc";
    const auto out = decompress(gzip(plain), Compression::Gzip);
    if (!out) {
      QFAIL("no result");
      return;
    }
    QCOMPARE(*out, plain);
    const auto same = decompress(plain, Compression::None);
    if (!same) {
      QFAIL("no result");
      return;
    }
    QCOMPARE(*same, plain);
    QVERIFY(!decompress(plain, Compression::Brotli)); // unsupported, said so
    QVERIFY(!decompress(plain, Compression::Zstd));
    QVERIFY(!decompress(plain, Compression::Unknown));
  }

  void brokenGzipIsRefused() {
    const QByteArray z = gzip(QByteArray(5000, 'x'));
    QVERIFY(!decompress(z.left(z.size() / 2), Compression::Gzip)); // truncated
    QVERIFY(!decompress(QByteArray("not gzip at all"), Compression::Gzip));
    QVERIFY(!decompress(QByteArray(), Compression::Gzip));
  }

  void aCompressionBombIsRefused() {
    // 80 MB of zeros is a few KB gzipped; inflating it must stop at the cap.
    const QByteArray bomb = gzip(QByteArray(qsizetype(80) * 1024 * 1024, '\0'));
    QVERIFY(bomb.size() < qsizetype(200) * 1024);
    QVERIFY(!decompress(bomb, Compression::Gzip));
  }
};

QTEST_APPLESS_MAIN(TstPmTiles)
#include "tst_pmtiles.moc"
