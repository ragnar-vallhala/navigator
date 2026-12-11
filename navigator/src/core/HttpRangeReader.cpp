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
#include "AsyncTileCache.h"
#include "RetryAfter.h"

#include <QDateTime>
#include <QNetworkAccessManager>
#include <QNetworkProxy>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QRegularExpression>
#include <QTcpSocket>
#include <QTimer>

#include <functional>
#include <memory>
#include <utility>

namespace {
// `Content-Range: bytes a-b/total` must be exactly [offset, offset+n); a
// multipart answer (several ranges) is never what a single Range asks for.
bool rangeMatches(const QByteArray &cr, const QString &contentType,
                  quint64 offset, quint64 n) {
  if (contentType.startsWith(QLatin1String("multipart/"), Qt::CaseInsensitive))
    return false;
  static const QRegularExpression re(
      QStringLiteral("^bytes (\\d+)-(\\d+)/(\\d+|\\*)$"));
  const auto m = re.match(QString::fromLatin1(cr).trimmed());
  if (!m.hasMatch() || n == 0)
    return false;
  bool a = false, b = false;
  const quint64 first = m.captured(1).toULongLong(&a);
  const quint64 last = m.captured(2).toULongLong(&b);
  return a && b && first == offset && last == offset + n - 1;
}

RangeResult okResult(const QByteArray &d) {
  RangeResult r;
  r.ok = true;
  r.data = d;
  return r;
}
RangeResult failResult(const QString &why, bool changed = false,
                       qint64 retryAfterMs = 0) {
  RangeResult r;
  r.error = why;
  r.changed = changed;
  r.retryAfterMs = retryAfterMs;
  return r;
}

// Qt's network stack on macOS never reports a refused connection (a plain
// QTcpSocket does, at once): the request only ends when its transfer timeout
// fires, 15 s later, and a stale cached copy waits that long. So a request
// that has heard nothing after kRefusedProbeMs gets one plain TCP connect to
// its host; if that is refused the request is aborted, naming the cause. A
// connect that succeeds changes nothing. Linux reports the refusal itself.
#ifdef Q_OS_MACOS
constexpr bool kProbeRefusal = true;
#else
constexpr bool kProbeRefusal = false;
#endif
constexpr int kRefusedProbeMs = 1000;

// Whether a request to `url` goes straight to its host: the proxy the
// network manager would pick for it (its own, else the application's or the
// system's) is "none". Behind a proxy the TCP connect is the proxy's.
bool connectsDirectly(const QNetworkAccessManager *nam, const QUrl &url) {
  const QNetworkProxy own = nam->proxy();
  if (own.type() != QNetworkProxy::DefaultProxy)
    return own.type() == QNetworkProxy::NoProxy;
  const QNetworkProxyQuery query(url);
  const QList<QNetworkProxy> picks =
      nam->proxyFactory() ? nam->proxyFactory()->queryProxy(query)
                          : QNetworkProxyFactory::proxyForQuery(query);
  return !picks.isEmpty() && picks.first().type() == QNetworkProxy::NoProxy;
}

// `onRefused(why)` runs once, from the event loop, when the probe's connect
// fails (macOS reports a refusal as NetworkError, "Connection refused"; a
// timeout proves nothing and is left to the request's own). The stuck request
// itself is aborted too, but on macOS that does not end it either: the caller
// must answer without waiting for its finished().
void watchForRefusal(QNetworkReply *rep, const QUrl &url,
                     std::function<void(const QString &)> onRefused) {
  if constexpr (!kProbeRefusal)
    return;
  auto *timer = new QTimer(rep);
  timer->setSingleShot(true);
  QObject::connect(timer, &QTimer::timeout, rep, [rep, url, onRefused] {
    if (rep->isFinished() ||
        rep->attribute(QNetworkRequest::HttpStatusCodeAttribute).isValid() ||
        rep->bytesAvailable() > 0)
      return; // the server is answering
    auto *sock = new QTcpSocket(rep);
    QObject::connect(sock, &QTcpSocket::errorOccurred, rep,
                     [rep, sock, onRefused](QAbstractSocket::SocketError e) {
                       sock->deleteLater();
                       if (e == QAbstractSocket::SocketTimeoutError)
                         return;
                       onRefused(sock->errorString());
                       rep->abort();
                     });
    // macOS reports connected() and then, in the same millisecond, the
    // refusal: hang up only after the refusal had its chance.
    QObject::connect(sock, &QTcpSocket::connected, sock, [sock] {
      QTimer::singleShot(200, sock, [sock] {
        sock->abort();
        sock->deleteLater();
      });
    });
    sock->connectToHost(
        url.host(),
        quint16(url.port(url.scheme() == QLatin1String("https") ? 443 : 80)));
  });
  timer->start(kRefusedProbeMs);
}

} // namespace

HttpRangeReader::HttpRangeReader(QNetworkAccessManager *nam,
                                 AsyncTileCache *cache, const QUrl &url,
                                 const QByteArray &userAgent, QObject *parent)
    : RangeReader(parent), m_nam(nam), m_cache(cache), m_url(url),
      m_agent(userAgent) {}

QString HttpRangeReader::keyFor(quint64 offset, quint64 length,
                                bool head) const {
  // The head says which version of the file this is; everything else is keyed
  // by that version, so ranges of two versions can never be confused.
  return m_url.toString() + (head ? QStringLiteral("#head")
                                  : QStringLiteral("@%1#%2+%3")
                                        .arg(QString::fromLatin1(m_archiveEtag))
                                        .arg(offset)
                                        .arg(length));
}

void HttpRangeReader::markChanged() {
  m_changed = true;
  if (m_cache)
    m_cache->remove(keyFor(0, 0, true));
}

void HttpRangeReader::reset() {
  ++m_gen; // what was asked before this is of the old archive: not used
  m_changed = false;
  m_archiveEtag.clear();
  m_haveHead = false;
  m_headStoredMs = 0;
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
      done(failResult(QObject::tr("the map archive changed on the server"),
                      true));
    });
    return;
  }
  const QString key = keyFor(offset, length, head);
  if (!m_cache) {
    network(key, offset, length, head, {}, {}, std::move(done));
    return;
  }
  // The cache answers from its own thread; `this` as the context drops the
  // answer if the reader is gone by then.
  m_cache->get(
      this, key, QDateTime::currentMSecsSinceEpoch(),
      [this, gen = m_gen, key, offset, length, head,
       done = std::move(done)](std::optional<TileCache::Entry> hit) mutable {
        if (gen != m_gen) { // reset() since: this is of the old archive
          done(failResult(tr("the map archive was reopened")));
          return;
        }
        afterCache(key, offset, length, head, hit, std::move(done));
      });
}

void HttpRangeReader::afterCache(const QString &key, quint64 offset,
                                 quint64 length, bool head,
                                 const std::optional<TileCache::Entry> &hit,
                                 RangeDone done) {
  if (m_changed) { // found out while the cache was being read
    done(failResult(tr("the map archive changed on the server"), true));
    return;
  }
  QByteArray etag, stale;
  if (hit) {
    // A range must be exactly as long as asked for (the head may be shorter
    // when the archive is); and without an ETag to key it by, it must be
    // newer than the head in use.
    const bool lengthOk = head ? quint64(hit->data.size()) <= length
                               : quint64(hit->data.size()) == length;
    const bool versionOk = head || !m_archiveEtag.isEmpty() ||
                           hit->meta.storedMs >= m_headStoredMs;
    if (!lengthOk || !versionOk) {
      m_cache->remove(key);
    } else if (hit->fresh) {
      if (head) {
        m_archiveEtag = hit->meta.etag;
        m_headStoredMs = hit->meta.storedMs;
        m_haveHead = true;
      }
      done(okResult(hit->data));
      return;
    } else {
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
  // The version being read: if the file changed, the server answers 200
  // (refused below) instead of bytes of another version. Only a strong ETag
  // may be used there.
  if (!head && !m_archiveEtag.isEmpty() && !m_archiveEtag.startsWith("W/"))
    req.setRawHeader("If-Range", m_archiveEtag);
  req.setRawHeader("Accept-Encoding", "identity"); // ranges are of the file
  req.setAttribute(QNetworkRequest::RedirectPolicyAttribute,
                   QNetworkRequest::SameOriginRedirectPolicy);
  req.setAttribute(QNetworkRequest::CacheLoadControlAttribute,
                   QNetworkRequest::AlwaysNetwork); // our cache decides
  req.setAttribute(QNetworkRequest::CacheSaveControlAttribute, false);
  req.setTransferTimeout(kTimeoutMs);
  QNetworkReply *rep = m_nam->get(req);
  const QPointer<HttpRangeReader> self(this);
  const quint64 gen = m_gen;
  // Set once the read has been answered without the reply's finished().
  const auto answered = std::make_shared<bool>(false);
  if (connectsDirectly(m_nam, m_url))
    watchForRefusal(rep, m_url, [=](const QString &why) {
      if (*answered || !self)
        return;
      *answered = true;
      if (gen != self->m_gen)
        done(failResult(tr("the map archive was reopened")));
      else if (!stale.isEmpty()) // a stale copy beats no map
        done(okResult(stale));
      else
        done(failResult(tr("cannot connect: %1").arg(why)));
    });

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
    if (!self || *answered)
      return;
    if (gen != self->m_gen) { // reset() since: an answer about the old archive
      done(failResult(tr("the map archive was reopened")));
      return;
    }
    const int st =
        rep->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
    const QByteArray newEtag = rep->rawHeader("ETag");
    const CacheControl cc = parseCacheControl(rep->rawHeader("Cache-Control"));
    const qint64 now = QDateTime::currentMSecsSinceEpoch();
    // A range read after the head is keyed by the archive's version (its
    // ETag), so it can never be another version's bytes: it stays fresh for as
    // long as the cache keeps it (0 = no expiry), whatever the server's
    // Cache-Control says. The head says which version is current, so it keeps
    // the server's lifetime and a replaced archive is still noticed.
    const bool keyedByVersion = !head && !self->m_archiveEtag.isEmpty();
    const qint64 expires =
        keyedByVersion ? 0 : expiryFor(cc, now, kFallbackFreshSec);
    if (st == 304 && !stale.isEmpty()) {
      if (self->m_cache)
        self->m_cache->refresh(key, now, expires);
      if (head) {
        self->m_archiveEtag = etag;
        self->m_headStoredMs = now;
        self->m_haveHead = true;
      }
      done(okResult(stale));
      return;
    }
    if (st == 200) {
      // With If-Range on, a 200 is also how a server says the file changed.
      const bool changed =
          !head && self->m_haveHead && !self->m_archiveEtag.isEmpty();
      if (changed)
        self->markChanged();
      done(failResult(
          tr("the server ignores Range requests, or the archive changed; "
             "refusing to download the whole file"),
          changed));
      return;
    }
    if (rep->error() != QNetworkReply::NoError || st != 206) {
      // A stale copy beats no map when the server is unreachable.
      if (!stale.isEmpty() && st != 404 && st != 416) {
        done(okResult(stale));
        return;
      }
      // A rate-limited or busy server says how long to leave it alone.
      const qint64 hold =
          retryafter::honoursRetryAfter(st)
              ? retryafter::parseMs(rep->rawHeader("Retry-After").toStdString())
              : 0;
      done(failResult(rep->error() != QNetworkReply::NoError
                          ? rep->errorString()
                          : tr("unexpected HTTP status %1").arg(st),
                      false, hold));
      return;
    }
    const QByteArray body = rep->readAll();
    const bool shortHead = head && quint64(body.size()) < length;
    if (!shortHead && quint64(body.size()) != length) {
      done(failResult(tr("the server answered with the wrong byte range")));
      return;
    }
    // The answer must be the bytes that were asked for, not just as many.
    if (!rangeMatches(
            rep->rawHeader("Content-Range"),
            rep->header(QNetworkRequest::ContentTypeHeader).toString(), offset,
            quint64(body.size()))) {
      done(failResult(tr("the server answered with another byte range")));
      return;
    }
    if (head) {
      self->m_archiveEtag = newEtag; // empty if the server sends none
      self->m_headStoredMs = now;
      self->m_haveHead = true;
    } else if (self->m_haveHead && newEtag != self->m_archiveEtag) {
      self->markChanged();
      done(failResult(tr("the map archive changed on the server"), true));
      return;
    }
    if (self->m_cache && !cc.noStore) {
      TileCache::Meta m;
      m.storedMs = now;
      m.expiresMs = expires;
      m.etag = newEtag;
      self->m_cache->put(self->keyFor(offset, length, head), body, m);
    }
    done(okResult(body));
  });
}
