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

#include "HttpRangeReader.h"

#include "PmTiles.h"
#include "TileCache.h"

#include <QDateTime>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QTimer>

#include <utility>

namespace {
RangeResult okResult(const QByteArray &d) {
  RangeResult r;
  r.ok = true;
  r.data = d;
  return r;
}
RangeResult failResult(const QString &why) {
  RangeResult r;
  r.error = why;
  return r;
}
} // namespace

HttpRangeReader::HttpRangeReader(QNetworkAccessManager *nam, TileCache *cache,
                                 const QUrl &url, const QByteArray &userAgent,
                                 QObject *parent)
    : RangeReader(parent), m_nam(nam), m_cache(cache), m_url(url),
      m_agent(userAgent) {}

QString HttpRangeReader::keyFor(quint64 offset, quint64 length,
                                bool head) const {
  return m_url.toString() +
         (head ? QStringLiteral("#head")
               : QStringLiteral("#%1+%2").arg(offset).arg(length));
}

void HttpRangeReader::readHead(RangeDone done) {
  fetch(0, quint64(pmtiles::kInitialFetch), true, std::move(done));
}

void HttpRangeReader::read(quint64 offset, quint64 length, RangeDone done) {
  fetch(offset, length, false, std::move(done));
}

void HttpRangeReader::fetch(quint64 offset, quint64 length, bool head,
                            RangeDone done) {
  if (m_changed) {
    QTimer::singleShot(0, this, [done = std::move(done)] {
      done(failResult(QObject::tr("the map archive changed on the server")));
    });
    return;
  }
  const QString key = keyFor(offset, length, head);
  QByteArray etag, stale;
  if (m_cache) {
    const qint64 now = QDateTime::currentMSecsSinceEpoch();
    if (const auto hit = m_cache->get(key, now)) {
      // The head defines which archive this is; fresh or not, its ETag counts.
      if (hit->fresh) {
        if (head && m_archiveEtag.isEmpty())
          m_archiveEtag = hit->meta.etag;
        QTimer::singleShot(0, this,
                           [done, d = hit->data] { done(okResult(d)); });
        return;
      }
      etag = hit->meta.etag;
      stale = hit->data;
    }
  }
  network(key, offset, length, head, etag, stale, std::move(done));
}

void HttpRangeReader::network(const QString &key, quint64 offset,
                              quint64 length, bool head, const QByteArray &etag,
                              const QByteArray &stale, RangeDone done) {
  QNetworkRequest req(m_url);
  req.setHeader(QNetworkRequest::UserAgentHeader, m_agent);
  req.setRawHeader("Range", "bytes=" + QByteArray::number(offset) + "-" +
                                QByteArray::number(offset + length - 1));
  if (!etag.isEmpty())
    req.setRawHeader("If-None-Match", etag);
  req.setAttribute(QNetworkRequest::CacheLoadControlAttribute,
                   QNetworkRequest::AlwaysNetwork); // our cache decides
  req.setAttribute(QNetworkRequest::CacheSaveControlAttribute, false);
  req.setTransferTimeout(kTimeoutMs);
  QNetworkReply *rep = m_nam->get(req);
  const QPointer<HttpRangeReader> self(this);

  // A server that ignores Range sends 200 and the whole file: stop at once.
  QObject::connect(rep, &QNetworkReply::metaDataChanged, rep, [rep] {
    const int st =
        rep->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
    if (st == 200)
      rep->abort();
  });
  // And never take more than was asked for.
  QObject::connect(rep, &QNetworkReply::downloadProgress, rep,
                   [rep, length](qint64 got, qint64) {
                     if (quint64(got) > length)
                       rep->abort();
                   });
  QObject::connect(rep, &QNetworkReply::finished, rep, [=]() mutable {
    rep->deleteLater();
    if (!self)
      return;
    const int st =
        rep->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
    const QByteArray newEtag = rep->rawHeader("ETag");
    const CacheControl cc = parseCacheControl(rep->rawHeader("Cache-Control"));
    const qint64 now = QDateTime::currentMSecsSinceEpoch();
    const qint64 expires = expiryFor(cc, now, kFallbackFreshSec);
    if (st == 304 && !stale.isEmpty()) {
      if (self->m_cache)
        self->m_cache->refresh(key, now, expires);
      if (head && self->m_archiveEtag.isEmpty())
        self->m_archiveEtag = etag;
      done(okResult(stale));
      return;
    }
    if (st == 200) {
      done(failResult(
          tr("the server ignores Range requests; refusing to download the "
             "whole archive")));
      return;
    }
    if (rep->error() != QNetworkReply::NoError || st != 206) {
      // A stale copy beats no map when the server is unreachable.
      if (!stale.isEmpty() && st != 404 && st != 416) {
        done(okResult(stale));
        return;
      }
      done(failResult(rep->error() != QNetworkReply::NoError
                          ? rep->errorString()
                          : tr("unexpected HTTP status %1").arg(st)));
      return;
    }
    const QByteArray body = rep->readAll();
    const bool shortHead = head && quint64(body.size()) < length;
    if (!shortHead && quint64(body.size()) != length) {
      done(failResult(tr("the server answered with the wrong byte range")));
      return;
    }
    if (!newEtag.isEmpty()) {
      if (self->m_archiveEtag.isEmpty() && head)
        self->m_archiveEtag = newEtag;
      else if (!self->m_archiveEtag.isEmpty() &&
               newEtag != self->m_archiveEtag) {
        self->m_changed = true;
        done(failResult(tr("the map archive changed on the server")));
        return;
      }
    }
    if (self->m_cache && !cc.noStore) {
      TileCache::Meta m;
      m.storedMs = now;
      m.expiresMs = expires;
      m.etag = newEtag;
      self->m_cache->put(key, body, m);
    }
    done(okResult(body));
  });
}
