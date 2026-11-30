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

#include "PmTilesSource.h"

#include <limits>
#include <utility>

namespace {
bool inside(quint64 off, quint64 len, quint64 total) {
  return off <= total && len <= total - off;
}
bool supported(pmtiles::Compression c) {
  return c == pmtiles::Compression::None || c == pmtiles::Compression::Gzip;
}
} // namespace

PmTilesSource::PmTilesSource(std::unique_ptr<RangeReader> reader,
                             QObject *parent)
    : QObject(parent), m_reader(std::move(reader)) {}

PmTilesSource::~PmTilesSource() = default;

void PmTilesSource::fail(const QString &why) {
  m_state = State::Failed;
  m_error = why;
  const QVector<Pending> held = std::move(m_held);
  m_held.clear();
  emit openFailed(why);
  for (const Pending &p : held)
    tileError(p, why);
}

void PmTilesSource::open() {
  if (m_state == State::Opening || m_state == State::Open)
    return;
  m_state = State::Opening;
  m_error.clear();
  m_reader->readHead([this](const RangeResult &r) { onHead(r); });
}

void PmTilesSource::onHead(const RangeResult &r) {
  if (!r.ok)
    return fail(r.error.isEmpty() ? tr("could not read the archive") : r.error);
  const auto h = pmtiles::parseHeader(r.data);
  if (!h)
    return fail(tr("not a PMTiles v3 archive"));
  if (h->tileType != pmtiles::TileType::Png &&
      h->tileType != pmtiles::TileType::Jpeg &&
      h->tileType != pmtiles::TileType::Webp)
    return fail(tr("not a raster archive (png, jpeg or webp)"));
  if (!supported(h->internalCompression) || !supported(h->tileCompression))
    return fail(tr("archive uses a compression this build cannot read"));
  if (h->rootLength == 0 || h->rootLength > quint64(pmtiles::kMaxInflated))
    return fail(tr("archive has no usable root directory"));
  m_header = *h;
  const quint64 have = quint64(r.data.size());
  if (inside(h->rootOffset, h->rootLength, have)) {
    onRoot(r.data.mid(int(h->rootOffset), int(h->rootLength)));
    return;
  }
  m_reader->read(h->rootOffset, h->rootLength, [this](const RangeResult &rr) {
    if (!rr.ok)
      return fail(rr.error.isEmpty() ? tr("could not read the root directory")
                                     : rr.error);
    onRoot(rr.data);
  });
}

void PmTilesSource::onRoot(const QByteArray &bytes) {
  const auto plain = pmtiles::decompress(bytes, m_header.internalCompression);
  const auto dir = plain ? pmtiles::parseDirectory(*plain) : std::nullopt;
  if (!dir)
    return fail(tr("the root directory is damaged"));
  m_root = *dir;
  m_state = State::Open;
  emit opened();
  const QVector<Pending> held = std::move(m_held);
  m_held.clear();
  for (const Pending &p : held)
    start(p);
}

void PmTilesSource::requestTile(int z, int x, int y) {
  Pending p;
  p.z = z;
  p.x = x;
  p.y = y;
  if (m_state == State::Failed) {
    tileError(p, m_error);
    return;
  }
  if (z < 0 || x < 0 || y < 0) {
    tileGone(p);
    return;
  }
  if (m_state != State::Open) {
    if (m_held.size() >= kMaxQueued) {
      tileError(p, tr("too many requests while opening"));
      return;
    }
    m_held.push_back(p);
    open();
    return;
  }
  start(p);
}

void PmTilesSource::start(const Pending &in) {
  Pending p = in;
  if (p.z < m_header.minZoom || p.z > m_header.maxZoom ||
      p.z > pmtiles::kMaxZoom) {
    tileGone(p);
    return;
  }
  p.id = pmtiles::tileId(p.z, quint32(p.x), quint32(p.y));
  if (p.id == std::numeric_limits<uint64_t>::max()) {
    tileGone(p);
    return;
  }
  resolve(p, m_root, 0);
}

// The answers that need no network are queued, so a caller asking for a tile
// is never re-entered from inside its own request.
void PmTilesSource::tileError(const Pending &p, const QString &why) {
  QMetaObject::invokeMethod(
      this, [this, p, why] { emit tileFailed(p.z, p.x, p.y, why); },
      Qt::QueuedConnection);
}

void PmTilesSource::tileGone(const Pending &p) {
  QMetaObject::invokeMethod(
      this, [this, p] { emit tileMissing(p.z, p.x, p.y); },
      Qt::QueuedConnection);
}

void PmTilesSource::resolve(const Pending &p, const pmtiles::Directory &dir,
                            int depth) {
  const pmtiles::Lookup lk = pmtiles::find(dir, p.id);
  switch (lk.hit) {
  case pmtiles::Hit::Missing:
    tileGone(p);
    return;
  case pmtiles::Hit::Leaf:
    if (depth >= kMaxLeafDepth)
      return tileError(p, tr("directory chain is too deep"));
    if (!inside(lk.offset, lk.length, m_header.leafLength) || lk.length == 0 ||
        lk.length > quint64(pmtiles::kMaxInflated))
      return tileError(p, tr("a leaf directory lies outside the archive"));
    loadLeaf(p, lk.offset, lk.length, depth + 1);
    return;
  case pmtiles::Hit::Tile:
    if (lk.length == 0 || lk.length > kMaxTileBytes ||
        !inside(lk.offset, lk.length, m_header.dataLength))
      return tileError(p, tr("a tile lies outside the archive"));
    fetchTile(p, lk);
    return;
  }
}

const pmtiles::Directory *PmTilesSource::cachedDir(const LeafKey &key) {
  const auto it = m_dirs.constFind(key);
  if (it == m_dirs.constEnd())
    return nullptr;
  m_dirOrder.removeOne(key);
  m_dirOrder.push_back(key);
  return &it.value();
}

void PmTilesSource::cacheDir(const LeafKey &key, pmtiles::Directory d) {
  const qint64 bytes = qint64(d.size()) * qint64(sizeof(pmtiles::Entry));
  if (const auto old = m_dirs.constFind(key); old != m_dirs.constEnd())
    m_dirBytes -= qint64(old->size()) * qint64(sizeof(pmtiles::Entry));
  m_dirs.insert(key, std::move(d));
  m_dirBytes += bytes;
  m_dirOrder.removeOne(key);
  m_dirOrder.push_back(key);
  while (!m_dirOrder.isEmpty() && (m_dirOrder.size() > kMaxCachedDirs ||
                                   m_dirBytes > kMaxCachedDirBytes)) {
    const LeafKey victim = m_dirOrder.front();
    m_dirOrder.pop_front();
    if (const auto it = m_dirs.constFind(victim); it != m_dirs.constEnd()) {
      m_dirBytes -= qint64(it->size()) * qint64(sizeof(pmtiles::Entry));
      m_dirs.erase(it);
    }
  }
}

void PmTilesSource::loadLeaf(const Pending &p, quint64 offset, quint32 length,
                             int depth) {
  const LeafKey key{offset, length};
  if (const pmtiles::Directory *d = cachedDir(key)) {
    const pmtiles::Directory copy = *d; // resolve() may touch the cache
    resolve(p, copy, depth);
    return;
  }
  auto &waiters = m_leafWaiters[key];
  waiters.push_back({p, depth});
  if (waiters.size() > 1)
    return; // a read of this leaf is already on its way
  m_reader->read(
      m_header.leafOffset + offset, length, [this, key](const RangeResult &r) {
        const QVector<Waiter> ws = m_leafWaiters.take(key);
        std::optional<pmtiles::Directory> dir;
        QString why;
        if (!r.ok) {
          why = r.error.isEmpty() ? tr("could not read a directory") : r.error;
        } else {
          const auto plain =
              pmtiles::decompress(r.data, m_header.internalCompression);
          if (plain)
            dir = pmtiles::parseDirectory(*plain);
          if (!dir)
            why = tr("a leaf directory is damaged");
        }
        if (dir)
          cacheDir(key, *dir);
        for (const Waiter &w : ws) {
          if (dir)
            resolve(w.p, *dir, w.depth);
          else
            tileError(w.p, why);
        }
      });
}

void PmTilesSource::fetchTile(const Pending &p, const pmtiles::Lookup &lk) {
  m_reader->read(m_header.dataOffset + lk.offset, lk.length,
                 [this, p](const RangeResult &r) {
                   if (!r.ok)
                     return tileError(p, r.error.isEmpty()
                                             ? tr("could not read a tile")
                                             : r.error);
                   const auto plain =
                       pmtiles::decompress(r.data, m_header.tileCompression);
                   if (!plain || plain->isEmpty() ||
                       plain->size() > qsizetype(kMaxTileBytes))
                     return tileError(p, tr("a tile is damaged"));
                   emit tileReady(p.z, p.x, p.y, *plain);
                 });
}
