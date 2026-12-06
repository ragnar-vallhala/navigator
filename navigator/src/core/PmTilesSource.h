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

// PmTilesSource.h — opens one PMTiles archive through a RangeReader and hands
// out its tiles. Reads the header and the root directory once, walks leaf
// directories on demand (keeping the recent ones), then fetches the tile's
// bytes and inflates them. Raster archives only (png, jpeg, webp): the map
// draws pixmaps. Everything it reads is untrusted; any section that points
// outside the archive, a directory chain that does not end, or a tile of an
// absurd size is an error for that tile, not a crash.
//
// Asynchronous, GUI thread. Results come as signals.

#include <QByteArray>
#include <QHash>
#include <QList>
#include <QObject>
#include <QString>
#include <QVector>
#include <functional>
#include <memory>
#include <utility>

#include "PmTiles.h"
#include "RangeReader.h"

class PmTilesSource : public QObject {
  Q_OBJECT
public:
  // The spec has root + one level of leaves; a deeper chain is a loop or an
  // attack, so refuse it after this many hops.
  static constexpr int kMaxLeafDepth = 3;
  static constexpr int kMaxCachedDirs = 64;
  // The parsed directories kept in memory stay under kMaxCachedDirBytes (one
  // directory's own entry cap is pmtiles::kMaxDirEntries, enforced in the
  // parser before it allocates).
  static constexpr qint64 kMaxCachedDirBytes = 16LL * 1024 * 1024;
  static constexpr quint32 kMaxTileBytes = 8u * 1024 * 1024;
  static constexpr int kMaxQueued = 4096; // tile requests held while opening
  static constexpr qint64 kReopenAfterMs = 10000; // retry a failed open after

  explicit PmTilesSource(std::unique_ptr<RangeReader> reader,
                         QObject *parent = nullptr);
  ~PmTilesSource() override;

  // Whether this build can decode tiles of an image format ("png", "jpeg",
  // "webp"). Default: Qt's QImageReader has a reader for it. A format with no
  // reader (WebP needs Qt's qwebp image plugin, a separate package) fails the
  // OPEN with a message, instead of every tile failing later as "could not be
  // decoded". Replaceable so a test can stand in for a build without it.
  using FormatCheck = std::function<bool(const QByteArray &format)>;
  void setFormatCheck(FormatCheck check);

  // Start opening (reads the header and root directory). Safe to repeat.
  void open();
  bool isOpen() const { return m_state == State::Open; }
  const pmtiles::Header &header() const { return m_header; }
  QString error() const { return m_error; }

  // Ask for a tile; answered with exactly one of the three signals below.
  // Requests made while the archive is still opening are held.
  void requestTile(int z, int x, int y);

signals:
  void opened();
  void openFailed(const QString &why);
  void tileReady(int z, int x, int y, const QByteArray &bytes);
  void tileMissing(int z, int x, int y); // the archive has no such tile
  // retryAfterMs: the server asked for that long a wait (429/503 Retry-After);
  // 0 = no such request.
  void tileFailed(int z, int x, int y, const QString &why,
                  qint64 retryAfterMs = 0);

private:
  enum class State { Idle, Opening, Open, Failed };
  struct Pending {
    int z = 0, x = 0, y = 0;
    quint64 id = 0;
  };

  void fail(const QString &why);
  void onHead(const RangeResult &r);
  void onRoot(const QByteArray &bytes);
  void start(const Pending &p);
  void resolve(const Pending &p, const pmtiles::Directory &dir, int depth);
  void loadLeaf(const Pending &p, quint64 offset, quint32 length, int depth);
  void fetchTile(const Pending &p, const pmtiles::Lookup &lk);
  void tileError(const Pending &p, const QString &why, qint64 retryAfterMs = 0);
  void tileGone(const Pending &p); // not in the archive
  // A read said the archive was replaced: forget everything read from the old
  // one and open again on the next request. True if it did.
  bool reopenIfChanged(const RangeResult &r);
  using LeafKey = std::pair<quint64, quint32>; // offset, length
  const pmtiles::Directory *cachedDir(const LeafKey &key);
  void cacheDir(const LeafKey &key, pmtiles::Directory d);

  std::unique_ptr<RangeReader> m_reader;
  State m_state = State::Idle;
  QString m_error;
  pmtiles::Header m_header;
  pmtiles::Directory m_root;
  QVector<Pending> m_held;
  quint64 m_gen = 0;       // bumped when the archive is reopened
  qint64 m_failedAtMs = 0; // when it last failed to open
  FormatCheck m_canDecode; // never empty after construction

  struct Waiter {
    Pending p;
    int depth;
  };
  QHash<LeafKey, QVector<Waiter>> m_leafWaiters; // leaf -> waiting
  QHash<LeafKey, pmtiles::Directory> m_dirs;     // leaf -> parsed
  QList<LeafKey> m_dirOrder;                     // oldest first
  qint64 m_dirBytes = 0;                         // of the cached dirs
};
