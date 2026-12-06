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

// HttpRangeReader.h — RangeReader over HTTP Range requests, with every answer
// kept in a TileCache. A fresh cached range is served without the network; a
// stale one is revalidated (If-None-Match) and refreshed on a 304. Cache-Control
// decides how long the head stays fresh; a range of a known version (keyed by
// the ETag below) stays fresh as long as the cache keeps it. A server that
// ignores Range and
// answers 200 with the whole archive is cut off at once: an archive is gigabytes.
//
// The archive's ETag is remembered from the head, and every stored range is
// keyed by it, so ranges of an older version of the file can never be served
// for a newer one. Every range GET carries If-Range with that ETag, and an
// answer with another ETag, or a Content-Range that is not exactly what was
// asked for, is refused. If the archive is replaced under us the reads fail
// until the reader is recreated. A server that sends no ETag cannot be told
// apart from itself later, so its ranges are only served if they were stored
// after the head currently in use.

#include <QByteArray>
#include <QPointer>
#include <QString>
#include <QUrl>
#include <optional>

#include "RangeReader.h"
#include "TileCache.h"

class QNetworkAccessManager;
class QNetworkReply;
class AsyncTileCache;

class HttpRangeReader : public RangeReader {
public:
  static constexpr int kTimeoutMs = 15000;
  static constexpr qint64 kFallbackFreshSec = qint64(24) * 3600;

  // `nam` and `cache` must outlive the reader. `cache` may be null.
  HttpRangeReader(QNetworkAccessManager *nam, AsyncTileCache *cache,
                  const QUrl &url, const QByteArray &userAgent,
                  QObject *parent = nullptr);

  void readHead(RangeDone done) override;
  void read(quint64 offset, quint64 length, RangeDone done) override;
  void reset() override;

private:
  void fetch(quint64 offset, quint64 length, bool head, RangeDone done);
  void afterCache(const QString &key, quint64 offset, quint64 length, bool head,
                  const std::optional<TileCache::Entry> &hit, RangeDone done);
  void network(const QString &key, quint64 offset, quint64 length, bool head,
               const QByteArray &etag, const QByteArray &stale, RangeDone done);
  QString keyFor(quint64 offset, quint64 length, bool head) const;
  // The archive was replaced: drop the cached head (it would come back, fresh,
  // on every open and after a restart) and refuse reads until reset().
  void markChanged();

  QNetworkAccessManager *m_nam;
  AsyncTileCache *m_cache;
  QUrl m_url;
  QByteArray m_agent;
  QByteArray m_archiveEtag;  // of the head; empty until known (or none sent)
  qint64 m_headStoredMs = 0; // when the head in use was stored
  bool m_haveHead = false;   // the head has been read; ETag checks apply
  quint64 m_gen = 0;         // bumped by reset(): older answers are not used
  bool m_changed = false;
};
