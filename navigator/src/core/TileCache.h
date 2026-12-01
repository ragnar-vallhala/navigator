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

// TileCache.h — a persistent, size-capped cache of downloaded map bytes on
// disk. QNetworkDiskCache cannot hold a 206 (range) response, which is what a
// PMTiles archive is read with, so the bytes are kept here instead.
//
// One file per entry under the cache directory, named by a hash of the key.
// A file starts with the key, when it was stored, when it stops being fresh
// and the server's validator (ETag); the payload follows. The entries are
// kept least-recently-used: when the total goes over the cap the oldest go
// first. A damaged or foreign file is deleted when met, never trusted.
//
// Pure: no network, no GUI. Not thread-safe: one thread uses it. The app runs
// it on a thread of its own through AsyncTileCache, so disk work never stalls
// the GUI.

#include <QByteArray>
#include <QHash>
#include <QString>
#include <cstdint>
#include <map>
#include <optional>

class TileCache {
public:
  struct Meta {
    qint64 storedMs = 0;  // when the payload was fetched (ms since the epoch)
    qint64 expiresMs = 0; // fresh until then; 0 = no expiry was given
    QByteArray etag;      // the server's validator, empty if none
  };
  struct Entry {
    QByteArray data;
    Meta meta;
    bool fresh = false; // within its lifetime at the `nowMs` it was asked at
  };

  // `capBytes` is the most the payloads plus file overhead may take.
  TileCache(const QString &dir, qint64 capBytes);

  // Scan the directory and rebuild the index. False if it cannot be created.
  bool open();

  // The entry for `key` (marks it recently used), or nothing.
  std::optional<Entry> get(const QString &key, qint64 nowMs);
  // Store or replace. An entry bigger than the whole cap is refused (false).
  bool put(const QString &key, const QByteArray &data, const Meta &meta);
  // Extend an entry's life after the server confirmed it (304 / same ETag).
  void refresh(const QString &key, qint64 nowMs, qint64 newExpiresMs);
  void remove(const QString &key);
  // Empty the cache. clear() deletes everything at once; for a big cache use
  // beginClear() and then clearStep() until it returns false. From beginClear
  // on, what was held counts as gone (a get misses) though its files go in
  // steps; what is stored afterwards is kept. A file `clear-pending` is kept in
  // the cache directory from beginClear until the last file is gone: a clear
  // cut short (the app ended) is picked up again by open(), which counts what
  // was stored before the marker as still to go.
  void clear();
  void beginClear();
  // Delete up to `maxFiles` of what beginClear() marked. True while more is left.
  bool clearStep(int maxFiles);
  bool clearing() const;

  // Lower or raise the cap. Going over it is not fixed here: deleting very many
  // files in one go would freeze the GUI. The caller drains it with trim().
  void setCap(qint64 capBytes);
  // Delete least recently used entries while over the cap, at most
  // `maxFiles` of them. True while still over the cap afterwards.
  bool trim(int maxFiles);
  bool overCap() const { return m_size > m_cap; }
  qint64 cap() const { return m_cap; }
  qint64 size() const { return m_size; }
  int count() const { return int(m_index.size()); }

private:
  struct Slot {
    qint64 bytes = 0;
    quint64 order = 0; // larger = used more recently
  };
  QString markerPath() const;
  QString pathFor(const QString &hash) const;
  static QString hashOf(const QString &key);
  void drop(const QString &hash);

  QString m_dir;
  qint64 m_cap;
  qint64 m_size = 0;
  quint64 m_clock = 0;
  bool m_marked = false;        // the clear-pending file is on disk
  quint64 m_clearBelow = 0;     // entries with an order up to this were cleared
  QHash<QString, Slot> m_index; // hash -> slot
  std::map<quint64, QString> m_lru; // order -> hash, oldest first
};

// Cache-Control of a response, reduced to what the cache decides on.
struct CacheControl {
  bool noStore = false;
  bool noCache = false; // must be revalidated before every use
  bool immutable = false;
  std::optional<qint64> maxAgeSec;
};
CacheControl parseCacheControl(const QByteArray &headerValue);

// When a response stored at `storedMs` stops being fresh: 0 when it never does
// (immutable, or no lifetime was given and `fallbackSec` is 0), `storedMs` when
// it must be revalidated at once (no-cache), otherwise stored + lifetime.
qint64 expiryFor(const CacheControl &cc, qint64 storedMs, qint64 fallbackSec);
