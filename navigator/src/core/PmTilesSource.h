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
#include <memory>

#include "PmTiles.h"
#include "RangeReader.h"

class PmTilesSource : public QObject {
  Q_OBJECT
public:
  // The spec has root + one level of leaves; a deeper chain is a loop or an
  // attack, so refuse it after this many hops.
  static constexpr int kMaxLeafDepth = 3;
  static constexpr int kMaxCachedDirs = 64;
  // One directory may hold this many entries (real ones hold a few thousand);
  // the parsed directories kept in memory stay under kMaxCachedDirBytes.
  static constexpr int kMaxDirEntries = 1 << 18;
  static constexpr qint64 kMaxCachedDirBytes = 16LL * 1024 * 1024;
  static constexpr quint32 kMaxTileBytes = 8u * 1024 * 1024;
  static constexpr int kMaxQueued = 4096; // tile requests held while opening

  explicit PmTilesSource(std::unique_ptr<RangeReader> reader,
                         QObject *parent = nullptr);
  ~PmTilesSource() override;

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
  void tileFailed(int z, int x, int y, const QString &why);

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
  void tileError(const Pending &p, const QString &why);
  const pmtiles::Directory *cachedDir(quint64 key);
  void cacheDir(quint64 key, pmtiles::Directory d);

  std::unique_ptr<RangeReader> m_reader;
  State m_state = State::Idle;
  QString m_error;
  pmtiles::Header m_header;
  pmtiles::Directory m_root;
  QVector<Pending> m_held;

  struct Waiter {
    Pending p;
    int depth;
  };
  QHash<quint64, QVector<Waiter>> m_leafWaiters; // leaf offset -> waiting
  QHash<quint64, pmtiles::Directory> m_dirs;     // leaf offset -> parsed
  QList<quint64> m_dirOrder;                     // oldest first
  qint64 m_dirBytes = 0;                         // of the cached dirs
};
