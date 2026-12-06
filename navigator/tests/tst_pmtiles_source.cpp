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

#include <QtTest>
#include <limits>

#include "PmTilesSource.h"

#include <QSignalSpy>
#include <QTimer>

#include <cstring>

using namespace pmtiles;

namespace {

void putVarint(QByteArray &b, uint64_t v) {
  while (v >= 0x80) {
    b.append(char((v & 0x7F) | 0x80));
    v >>= 7;
  }
  b.append(char(v));
}

// Same column layout as the spec (and tst_pmtiles); offsets always explicit.
QByteArray encodeDir(const Directory &d) {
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
  for (const auto &e : d)
    putVarint(b, e.offset + 1);
  return b;
}

void put64(QByteArray &b, int at, uint64_t v) {
  for (int i = 0; i < 8; ++i)
    b[at + i] = char((v >> (8 * i)) & 0xFF);
}

// An archive in memory. Layout: header, root, leaves, tile data.
struct Archive {
  QByteArray bytes;
  int type = 2; // png
};

Archive build(const Directory &root, const Directory &leaf,
              const QByteArray &data, int type = 2, int maxZoom = 13) {
  const QByteArray r = encodeDir(root), l = encodeDir(leaf);
  QByteArray h(kHeaderBytes, 0);
  std::memcpy(h.data(), "PMTiles", 7);
  h[7] = 3;
  put64(h, 8, kHeaderBytes);
  put64(h, 16, uint64_t(r.size()));
  put64(h, 24, uint64_t(kHeaderBytes + r.size())); // empty metadata
  put64(h, 32, 0);
  put64(h, 40, uint64_t(kHeaderBytes + r.size()));
  put64(h, 48, uint64_t(l.size()));
  put64(h, 56, uint64_t(kHeaderBytes + r.size() + l.size()));
  put64(h, 64, uint64_t(data.size()));
  h[97] = 1; // directories plain
  h[98] = 1; // tiles plain
  h[99] = char(type);
  h[100] = 0;
  h[101] = char(maxZoom);
  Archive a;
  a.bytes = h + r + l + data;
  a.type = type;
  return a;
}

// Serves ranges of a byte array, one event-loop turn late, counting reads.
class MemReader : public RangeReader {
public:
  MemReader(QByteArray bytes, int *reads, bool failAll = false,
            int *resets = nullptr, bool changeOnce = false)
      : m_bytes(std::move(bytes)), m_reads(reads), m_fail(failAll),
        m_resets(resets), m_changeOnce(changeOnce) {}
  // A refused read after the head carries this Retry-After wait (ms).
  qint64 retryAfterMs = 0;
  bool failAfterHead = false; // the head is served, every later read refused
  void reset() override {
    if (m_resets)
      ++*m_resets;
  }
  void readHead(RangeDone done) override {
    answer(0, quint64(std::min<qsizetype>(m_bytes.size(), kInitialFetch)),
           std::move(done));
  }
  void read(quint64 off, quint64 len, RangeDone done) override {
    if (m_changeOnce) { // the first range after the head: the file changed
      m_changeOnce = false;
      ++*m_reads;
      RangeResult r;
      r.error = QStringLiteral("changed");
      r.changed = true;
      QTimer::singleShot(0, this, [done = std::move(done), r] { done(r); });
      return;
    }
    answer(off, len, std::move(done));
  }

private:
  void answer(quint64 off, quint64 len, RangeDone done) {
    ++*m_reads;
    RangeResult r;
    const bool refuse = m_fail || (failAfterHead && off != 0);
    if (!refuse && off + len <= quint64(m_bytes.size())) {
      r.ok = true;
      r.data = m_bytes.mid(int(off), int(len));
    } else {
      r.error = QStringLiteral("range refused");
      r.retryAfterMs = retryAfterMs;
    }
    QTimer::singleShot(0, this, [done = std::move(done), r] { done(r); });
  }
  QByteArray m_bytes;
  int *m_reads;
  bool m_fail;
  int *m_resets;
  bool m_changeOnce;
};

struct XY {
  int x, y;
};
// The z1 tile whose id is `id` (1..4).
XY z1(uint64_t id) {
  for (int x = 0; x < 2; ++x)
    for (int y = 0; y < 2; ++y)
      if (tileId(1, uint32_t(x), uint32_t(y)) == id)
        return {x, y};
  return {-1, -1};
}

// root: id1 = "AAAAA" tile, id2 = leaf. leaf: id3 = "BBBB" tile, id4 = leaf
// pointing back at itself (a loop).
struct Fixture {
  QByteArray leafBytes;
  Archive arc;
  Fixture() {
    Directory leaf;
    leaf.push_back({3, 5, 4, 1});
    leaf.push_back({4, 0, 0, 0}); // patched below once the size is known
    const QByteArray probe = encodeDir(leaf);
    leaf[1].length = uint32_t(probe.size());
    leafBytes = encodeDir(leaf);
    Directory root;
    root.push_back({1, 0, 5, 1});
    root.push_back({2, 0, uint32_t(leafBytes.size()), 0});
    arc = build(root, leaf, QByteArray("AAAAABBBB"));
  }
};

} // namespace

class TstPmTilesSource : public QObject {
  Q_OBJECT
private slots:
  void openingServesTilesFromRootAndLeaf() {
    Fixture f;
    int reads = 0;
    PmTilesSource s(std::make_unique<MemReader>(f.arc.bytes, &reads));
    QSignalSpy ready(&s, &PmTilesSource::tileReady);
    const XY a = z1(1), b = z1(3);
    s.requestTile(1, a.x, a.y); // asked before open: held
    s.requestTile(1, b.x, b.y);
    QTRY_COMPARE(ready.count(), 2);
    QVERIFY(s.isOpen());
    QByteArray gotA, gotB;
    for (const auto &args : ready) {
      const int x = args[1].toInt(), y = args[2].toInt();
      (x == a.x && y == a.y ? gotA : gotB) = args[3].toByteArray();
    }
    QCOMPARE(gotA, QByteArray("AAAAA"));
    QCOMPARE(gotB, QByteArray("BBBB"));
  }

  void aLeafIsReadOnceForManyTiles() {
    Fixture f;
    int reads = 0;
    PmTilesSource s(std::make_unique<MemReader>(f.arc.bytes, &reads));
    QSignalSpy opened(&s, &PmTilesSource::opened);
    s.open();
    QTRY_COMPARE(opened.count(), 1);
    QCOMPARE(reads, 1); // header + root in the first fetch
    QSignalSpy ready(&s, &PmTilesSource::tileReady);
    const XY b = z1(3);
    s.requestTile(1, b.x, b.y);
    s.requestTile(1, b.x, b.y); // same leaf, in flight
    QTRY_COMPARE(ready.count(), 2);
    QCOMPARE(reads, 1 + 1 + 2); // one leaf read, two tile reads
    s.requestTile(1, b.x, b.y); // leaf now cached
    QTRY_COMPARE(ready.count(), 3);
    QCOMPARE(reads, 1 + 1 + 2 + 1);
  }

  void tilesNotInTheArchiveAreMissing() {
    Fixture f;
    int reads = 0;
    PmTilesSource s(std::make_unique<MemReader>(f.arc.bytes, &reads));
    QSignalSpy miss(&s, &PmTilesSource::tileMissing);
    s.requestTile(0, 0, 0);  // id 0 is before the first entry
    s.requestTile(20, 0, 0); // beyond the archive's max zoom
    s.requestTile(1, 5, 0);  // outside the grid
    QTRY_COMPARE(miss.count(), 3);
  }

  void aDirectoryLoopStopsAtTheDepthCap() {
    Fixture f;
    int reads = 0;
    PmTilesSource s(std::make_unique<MemReader>(f.arc.bytes, &reads));
    QSignalSpy fail(&s, &PmTilesSource::tileFailed);
    QSignalSpy ready(&s, &PmTilesSource::tileReady);
    const XY c = z1(4);
    s.requestTile(1, c.x, c.y);
    QTRY_COMPARE(fail.count(), 1);
    QCOMPARE(ready.count(), 0);
    QVERIFY(reads <= 1 + PmTilesSource::kMaxLeafDepth + 1); // bounded
  }

  void aVectorArchiveIsRefused() {
    Fixture f;
    const Archive mvt = build({{1, 0, 5, 1}}, {}, "AAAAA", 1);
    int reads = 0;
    PmTilesSource s(std::make_unique<MemReader>(mvt.bytes, &reads));
    QSignalSpy bad(&s, &PmTilesSource::openFailed);
    QSignalSpy fail(&s, &PmTilesSource::tileFailed);
    s.requestTile(1, 0, 0);
    QTRY_COMPARE(bad.count(), 1);
    QTRY_COMPARE(fail.count(), 1); // the held request is answered, not lost
    s.requestTile(1, 0, 0);
    QCOMPARE(fail.count(), 1);     // answered later, never from inside the call
    QTRY_COMPARE(fail.count(), 2); // and later ones fail at once
  }

  // The wait a server asked for (Retry-After) travels with the failed tile, to
  // whoever decides when to ask again.
  void aRetryAfterTravelsWithAFailedTile() {
    Fixture f;
    int reads = 0;
    auto rd = std::make_unique<MemReader>(f.arc.bytes, &reads);
    rd->failAfterHead = true;
    rd->retryAfterMs = 7000;
    PmTilesSource s(std::move(rd));
    QSignalSpy fail(&s, &PmTilesSource::tileFailed);
    const XY c = z1(1);
    s.requestTile(1, c.x, c.y);
    QTRY_COMPARE(fail.count(), 1);
    QCOMPARE(fail.at(0).at(4).toLongLong(), 7000LL);
  }

  void aNetworkFailureFailsTheRequestsNotTheProcess() {
    Fixture f;
    int reads = 0;
    PmTilesSource s(std::make_unique<MemReader>(f.arc.bytes, &reads, true));
    QSignalSpy bad(&s, &PmTilesSource::openFailed);
    s.requestTile(1, 0, 0);
    QTRY_COMPARE(bad.count(), 1);
    QVERIFY(!s.error().isEmpty());
  }

  void aChangedArchiveIsOpenedAgainAndServesTiles() {
    Fixture f;
    int reads = 0, resets = 0;
    PmTilesSource s(
        std::make_unique<MemReader>(f.arc.bytes, &reads, false, &resets, true));
    QSignalSpy opened(&s, &PmTilesSource::opened);
    QSignalSpy fail(&s, &PmTilesSource::tileFailed);
    QSignalSpy ready(&s, &PmTilesSource::tileReady);
    s.open();
    QTRY_COMPARE(opened.count(), 1);
    const XY b = z1(3); // needs a leaf: the first range read says "changed"
    s.requestTile(1, b.x, b.y);
    QTRY_COMPARE(fail.count(), 1);
    QCOMPARE(resets, 1);
    QVERIFY(!s.isOpen());
    // The next request opens it again from the server's current version.
    s.requestTile(1, b.x, b.y);
    QTRY_COMPARE(ready.count(), 1);
    QCOMPARE(opened.count(), 2);
    QVERIFY(s.isOpen());
  }

  void aLeafOutsideTheLeafSectionFails() {
    Directory leaf;
    leaf.push_back({3, 0, 5, 1});
    Directory root;
    root.push_back({1, 0, 5, 1});
    // 40 bytes of leaf directory in a leaf section far shorter than that.
    root.push_back({2, 0, 40, 0});
    const Archive a = build(root, leaf, QByteArray("AAAAA"));
    int reads = 0;
    PmTilesSource s(std::make_unique<MemReader>(a.bytes, &reads));
    QSignalSpy fail(&s, &PmTilesSource::tileFailed);
    QSignalSpy opened(&s, &PmTilesSource::opened);
    s.open();
    QTRY_COMPARE(opened.count(), 1);
    const int before = reads;
    const XY x = z1(3);
    s.requestTile(1, x.x, x.y);
    QTRY_COMPARE(fail.count(), 1);
    QCOMPARE(reads, before); // no Range was issued for it
  }

  void aLeafPointerCannotWrapThePastTheSection() {
    Directory leaf;
    leaf.push_back({3, 0, 5, 1});
    Directory root;
    root.push_back({1, 0, 5, 1});
    root.push_back({2, std::numeric_limits<uint64_t>::max() - 3, 100, 0});
    const Archive a = build(root, leaf, QByteArray("AAAAA"));
    int reads = 0;
    PmTilesSource s(std::make_unique<MemReader>(a.bytes, &reads));
    QSignalSpy fail(&s, &PmTilesSource::tileFailed);
    QSignalSpy opened(&s, &PmTilesSource::opened);
    s.open();
    QTRY_COMPARE(opened.count(), 1);
    const int before = reads;
    const XY x = z1(3);
    s.requestTile(1, x.x, x.y);
    QTRY_COMPARE(fail.count(), 1);
    QCOMPARE(reads, before);
  }

  void aDirectoryWithTooManyEntriesIsRefused() {
    Directory leaf;
    for (uint64_t i = 1; i <= pmtiles::kMaxDirEntries + 1u; ++i)
      leaf.push_back({i, 0, 1, 1});
    Directory root;
    root.push_back({1, 0, uint32_t(encodeDir(leaf).size()), 0});
    const Archive a = build(root, leaf, QByteArray("A"));
    int reads = 0;
    PmTilesSource s(std::make_unique<MemReader>(a.bytes, &reads));
    QSignalSpy fail(&s, &PmTilesSource::tileFailed);
    QSignalSpy ready(&s, &PmTilesSource::tileReady);
    const XY x = z1(1);
    s.requestTile(1, x.x, x.y);
    QTRY_COMPARE(fail.count(), 1);
    QCOMPARE(ready.count(), 0);
  }

  void aTileOutsideTheDataSectionFails() {
    Directory root;
    root.push_back({1, 0, 5, 1});
    root.push_back({2, 7, 5000, 1}); // 5000 bytes from 7 in a 9-byte section
    const Archive a = build(root, {}, QByteArray("AAAAABBBB"));
    int reads = 0;
    PmTilesSource s(std::make_unique<MemReader>(a.bytes, &reads));
    QSignalSpy fail(&s, &PmTilesSource::tileFailed);
    const XY x = z1(2);
    s.requestTile(1, x.x, x.y);
    QTRY_COMPARE(fail.count(), 1);
  }
};

QTEST_MAIN(TstPmTilesSource)
#include "tst_pmtiles_source.moc"
