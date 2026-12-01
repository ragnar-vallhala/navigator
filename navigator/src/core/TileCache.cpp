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

#include "TileCache.h"

#include <QCryptographicHash>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QSaveFile>

#include <algorithm>
#include <cstring>
#include <vector>

namespace {

constexpr char kMagic[] = "NVTC1\n"; // 6 bytes
constexpr int kMagicLen = 6;
constexpr qint64 kMaxKeyBytes = 4096;
constexpr qint64 kMaxEtagBytes = 512;

void put64(QByteArray &b, quint64 v) {
  for (int i = 0; i < 8; ++i)
    b.append(char((v >> (8 * i)) & 0xFF));
}
void put32(QByteArray &b, quint32 v) {
  for (int i = 0; i < 4; ++i)
    b.append(char((v >> (8 * i)) & 0xFF));
}
void put16(QByteArray &b, quint16 v) {
  b.append(char(v & 0xFF));
  b.append(char((v >> 8) & 0xFF));
}
quint64 get64(const char *p) {
  quint64 v = 0;
  for (int i = 7; i >= 0; --i)
    v = (v << 8) | quint8(p[i]);
  return v;
}
quint32 get32(const char *p) {
  quint32 v = 0;
  for (int i = 3; i >= 0; --i)
    v = (v << 8) | quint8(p[i]);
  return v;
}
quint16 get16(const char *p) {
  return quint16(quint8(p[0]) | (quint8(p[1]) << 8));
}

QByteArray encode(const QString &key, const QByteArray &data,
                  const TileCache::Meta &m) {
  const QByteArray k = key.toUtf8();
  QByteArray b;
  b.reserve(
      int(kMagicLen + 4 + k.size() + 8 + 8 + 2 + m.etag.size() + data.size()));
  b.append(kMagic, kMagicLen);
  put32(b, quint32(k.size()));
  b.append(k);
  put64(b, quint64(m.storedMs));
  put64(b, quint64(m.expiresMs));
  put16(b, quint16(m.etag.size()));
  b.append(m.etag);
  b.append(data);
  return b;
}

// Parse a whole file. `key` of the file must equal `expectKey`.
bool decode(const QByteArray &f, const QString &expectKey, QByteArray *data,
            TileCache::Meta *meta) {
  const qint64 n = f.size();
  if (n < kMagicLen + 4 || std::memcmp(f.constData(), kMagic, kMagicLen) != 0)
    return false;
  qint64 at = kMagicLen;
  const quint32 kl = get32(f.constData() + at);
  at += 4;
  if (kl == 0 || kl > kMaxKeyBytes || at + qint64(kl) + 8 + 8 + 2 > n)
    return false;
  const QString key = QString::fromUtf8(f.constData() + at, int(kl));
  at += kl;
  if (key != expectKey)
    return false;
  TileCache::Meta m;
  m.storedMs = qint64(get64(f.constData() + at));
  at += 8;
  m.expiresMs = qint64(get64(f.constData() + at));
  at += 8;
  const quint16 el = get16(f.constData() + at);
  at += 2;
  if (el > kMaxEtagBytes || at + el > n)
    return false;
  m.etag = f.mid(int(at), el);
  at += el;
  if (data)
    *data = f.mid(int(at));
  if (meta)
    *meta = m;
  return true;
}

} // namespace

TileCache::TileCache(const QString &dir, qint64 capBytes)
    : m_dir(dir), m_cap(std::max<qint64>(0, capBytes)) {}

QString TileCache::hashOf(const QString &key) {
  return QString::fromLatin1(
      QCryptographicHash::hash(key.toUtf8(), QCryptographicHash::Sha1).toHex());
}

QString TileCache::pathFor(const QString &hash) const {
  return m_dir + QLatin1Char('/') + hash.left(2) + QLatin1Char('/') + hash +
         QStringLiteral(".tc");
}

QString TileCache::markerPath() const {
  return m_dir + QStringLiteral("/clear-pending");
}

bool TileCache::open() {
  m_index.clear();
  m_lru.clear();
  m_size = 0;
  m_clock = 0;
  m_clearBelow = 0;
  m_marked = false;
  if (!QDir().mkpath(m_dir))
    return false;
  struct Found {
    QString hash;
    qint64 bytes;
    qint64 mtime;
  };
  std::vector<Found> found;
  const QDir root(m_dir);
  for (const QString &sub : root.entryList(QDir::Dirs | QDir::NoDotAndDotDot)) {
    const QDir d(root.filePath(sub));
    for (const QFileInfo &fi : d.entryInfoList(QDir::Files)) {
      if (fi.suffix() != QLatin1String("tc") || fi.baseName().size() != 40) {
        continue; // not ours: leave it alone
      }
      // The key inside is checked when the entry is read; a file that fails
      // that is deleted then. Scanning stays a directory listing.
      found.push_back(
          {fi.baseName(), fi.size(), fi.lastModified().toMSecsSinceEpoch()});
    }
  }
  // Oldest first, so a larger order means used more recently.
  std::sort(found.begin(), found.end(), [](const Found &a, const Found &b) {
    return a.mtime != b.mtime ? a.mtime < b.mtime : a.hash < b.hash;
  });
  // A clear that was cut short: what was stored up to the marker's time is
  // still to go (the entries are in time order, so that is a prefix).
  const QFileInfo marker(markerPath());
  const qint64 clearedAtMs =
      marker.exists() ? marker.lastModified().toMSecsSinceEpoch() : -1;
  for (const Found &f : found) {
    m_index.insert(f.hash, {f.bytes, ++m_clock});
    m_lru.emplace(m_clock, f.hash);
    m_size += f.bytes;
    if (f.mtime <= clearedAtMs)
      m_clearBelow = m_clock;
  }
  if (marker.exists()) {
    m_marked = clearing();
    if (!m_marked)
      QFile::remove(markerPath()); // nothing of it was left
  }
  return true; // over the cap, if it was lowered: the caller trims
}

void TileCache::drop(const QString &hash) {
  const auto it = m_index.find(hash);
  if (it == m_index.end())
    return;
  m_size -= it->bytes;
  m_lru.erase(it->order);
  m_index.erase(it);
  QFile::remove(pathFor(hash));
}

bool TileCache::trim(int maxFiles) {
  while (m_size > m_cap && !m_lru.empty() && maxFiles-- > 0) {
    // A copy: drop() erases the map node the name lives in.
    const QString oldest = m_lru.begin()->second;
    drop(oldest);
  }
  return m_size > m_cap;
}

std::optional<TileCache::Entry> TileCache::get(const QString &key,
                                               qint64 nowMs) {
  const QString h = hashOf(key);
  const auto it = m_index.find(h);
  if (it == m_index.end() || it->order <= m_clearBelow)
    return std::nullopt; // not held, or cleared and its file not yet deleted
  QFile f(pathFor(h));
  Entry e;
  if (!f.open(QIODevice::ReadOnly) ||
      !decode(f.readAll(), key, &e.data, &e.meta)) {
    f.close();
    drop(h);
    return std::nullopt;
  }
  f.close();
  m_lru.erase(it->order);
  it->order = ++m_clock;
  m_lru.emplace(it->order, h);
  // The file's time is its last use across a restart; touching it on every
  // read would be a write per tile, so only when it has gone stale.
  const QFileInfo fi(pathFor(h));
  if (fi.lastModified().secsTo(QDateTime::currentDateTimeUtc()) > 600)
    QFile(pathFor(h))
        .setFileTime(QDateTime::currentDateTimeUtc(),
                     QFileDevice::FileModificationTime);
  e.fresh = e.meta.expiresMs == 0 || nowMs < e.meta.expiresMs;
  return e;
}

bool TileCache::put(const QString &key, const QByteArray &data,
                    const Meta &meta) {
  const QString h = hashOf(key);
  if (key.toUtf8().size() > kMaxKeyBytes || meta.etag.size() > kMaxEtagBytes)
    return false;
  const QByteArray file = encode(key, data, meta);
  if (qint64(file.size()) > m_cap) {
    drop(h); // a stale copy of it must not outlive a refused refresh
    return false;
  }
  const QString path = pathFor(h);
  if (!QDir().mkpath(QFileInfo(path).absolutePath()))
    return false;
  QSaveFile out(path);
  if (!out.open(QIODevice::WriteOnly) || out.write(file) != file.size() ||
      !out.commit()) {
    drop(h);
    return false;
  }
  if (const auto it = m_index.find(h); it != m_index.end()) {
    m_size -= it->bytes;
    m_lru.erase(it->order);
  }
  m_index.insert(h, {qint64(file.size()), ++m_clock});
  m_lru.emplace(m_clock, h);
  m_size += file.size();
  trim(256); // a little each time; never a long stall
  return true;
}

void TileCache::refresh(const QString &key, qint64 nowMs, qint64 newExpiresMs) {
  const auto e = get(key, nowMs);
  if (!e)
    return;
  Meta m = e->meta;
  m.storedMs = nowMs;
  m.expiresMs = newExpiresMs;
  put(key, e->data, m);
}

void TileCache::remove(const QString &key) { drop(hashOf(key)); }

void TileCache::clear() {
  beginClear();
  clearStep(int(std::min<qsizetype>(m_index.size(), 1 << 30)));
}

void TileCache::beginClear() {
  m_clearBelow = m_clock;
  if (m_index.isEmpty())
    return; // nothing to go: no marker
  // Written before any file goes. A byte, so the write sets its time.
  QFile f(markerPath());
  if (f.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
    f.write("1");
    m_marked = true;
  }
}

bool TileCache::clearing() const {
  return !m_lru.empty() && m_lru.begin()->first <= m_clearBelow;
}

bool TileCache::clearStep(int maxFiles) {
  while (maxFiles-- > 0 && clearing()) {
    // A copy: drop() erases the map node the name lives in.
    const QString oldest = m_lru.begin()->second;
    drop(oldest);
  }
  if (m_marked && !clearing()) {
    QFile::remove(markerPath());
    m_marked = false;
  }
  return clearing();
}

void TileCache::setCap(qint64 capBytes) {
  m_cap = std::max<qint64>(0, capBytes);
}

CacheControl parseCacheControl(const QByteArray &headerValue) {
  CacheControl cc;
  for (const QByteArray &raw : headerValue.split(',')) {
    const QByteArray d = raw.trimmed().toLower();
    if (d == "no-store")
      cc.noStore = true;
    else if (d == "no-cache")
      cc.noCache = true;
    else if (d == "immutable")
      cc.immutable = true;
    else if (d.startsWith("max-age=")) {
      bool ok = false;
      const qint64 v = d.mid(8).trimmed().toLongLong(&ok);
      if (ok && v >= 0)
        cc.maxAgeSec = v;
    }
  }
  return cc;
}

qint64 expiryFor(const CacheControl &cc, qint64 storedMs, qint64 fallbackSec) {
  if (cc.noCache)
    return storedMs;
  if (cc.immutable)
    return 0;
  // Ten years is as good as forever, and keeps life * 1000 from overflowing.
  constexpr qint64 kTenYearsSec = qint64(10) * 365 * 24 * 3600;
  const qint64 life =
      std::min(cc.maxAgeSec ? *cc.maxAgeSec : fallbackSec, kTenYearsSec);
  if (life <= 0 && !cc.maxAgeSec)
    return 0;
  return storedMs + life * 1000;
}
