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
// stale one is revalidated (If-None-Match) and refreshed on a 304; Cache-Control
// decides how long a stored range stays fresh. A server that ignores Range and
// answers 200 with the whole archive is cut off at once: an archive is gigabytes.
//
// The archive's ETag is remembered from the first answer. If a later answer
// carries another one the archive was replaced under us, and directories read
// earlier no longer match it: those reads fail until the reader is recreated.

#include <QByteArray>
#include <QPointer>
#include <QString>
#include <QUrl>

#include "RangeReader.h"

class QNetworkAccessManager;
class QNetworkReply;
class TileCache;

class HttpRangeReader : public RangeReader {
public:
  static constexpr int kTimeoutMs = 15000;
  static constexpr qint64 kFallbackFreshSec = qint64(24) * 3600;

  // `nam` and `cache` must outlive the reader. `cache` may be null.
  HttpRangeReader(QNetworkAccessManager *nam, TileCache *cache, const QUrl &url,
                  const QByteArray &userAgent, QObject *parent = nullptr);

  void readHead(RangeDone done) override;
  void read(quint64 offset, quint64 length, RangeDone done) override;

private:
  void fetch(quint64 offset, quint64 length, bool head, RangeDone done);
  void network(const QString &key, quint64 offset, quint64 length, bool head,
               const QByteArray &etag, const QByteArray &stale, RangeDone done);
  QString keyFor(quint64 offset, quint64 length, bool head) const;

  QNetworkAccessManager *m_nam;
  TileCache *m_cache;
  QUrl m_url;
  QByteArray m_agent;
  QByteArray m_archiveEtag; // of the first answer; empty until known
  bool m_changed = false;
};
