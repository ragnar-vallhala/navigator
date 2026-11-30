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
#include "AsyncTileCache.h"

#include <QMetaObject>
#include <QTimer>
#include <utility>

AsyncTileCache::AsyncTileCache(const QString &dir, qint64 capBytes,
                               QObject *parent)
    : QObject(parent), m_c(std::make_unique<TileCache>(dir, capBytes)) {
  m_ctx = new QObject;
  m_ctx->moveToThread(&m_thread);
  m_thread.setObjectName(QStringLiteral("tile-cache"));
  m_thread.start(QThread::LowPriority);
}

AsyncTileCache::~AsyncTileCache() {
  QMetaObject::invokeMethod(
      m_ctx,
      [this] {
        delete m_trim; // on its own thread, so no cross-thread timer calls
        m_trim = nullptr;
        // A clear started and not finished would come back after a restart.
        if (m_ok)
          while (m_c->clearStep(300)) {
          }
      },
      Qt::BlockingQueuedConnection); // also lets the queued work finish
  m_thread.quit();
  m_thread.wait();
  delete m_ctx;
}

void AsyncTileCache::post(std::function<void()> work) {
  QMetaObject::invokeMethod(m_ctx, std::move(work), Qt::QueuedConnection);
}

bool AsyncTileCache::ensureOpen() {
  if (!m_tried) {
    m_tried = true;
    m_ok = m_c->open();
    m_ready.store(m_ok);
    publish();
    arm();
  }
  return m_ok;
}

void AsyncTileCache::publish() {
  m_size.store(m_c->size());
  m_count.store(m_c->count());
}

void AsyncTileCache::arm() {
  if (!m_c->overCap() && !m_c->clearing())
    return;
  if (!m_trim) { // made here, on the thread it runs on
    m_trim = new QTimer(m_ctx);
    m_trim->setInterval(50);
    QObject::connect(m_trim, &QTimer::timeout, m_ctx, [this] { sweepStep(); });
  }
  if (!m_trim->isActive())
    m_trim->start();
}

void AsyncTileCache::sweepStep() {
  // A few hundred deletions at a time, so a cap lowered on a big cache or a
  // clear never holds the thread for long: a read queued meanwhile, and the
  // exit, wait for one step only.
  const bool clearing = m_c->clearStep(300);
  const bool trimming = !clearing && m_c->trim(300);
  if (!clearing && !trimming)
    m_trim->stop();
  publish();
}

void AsyncTileCache::warm() {
  post([this] { ensureOpen(); });
}

void AsyncTileCache::get(const QObject *ctx, const QString &key, qint64 nowMs,
                         GetDone done) {
  const QPointer<QObject> who(const_cast<QObject *>(ctx));
  post([this, who, key, nowMs, done = std::move(done)] {
    std::optional<TileCache::Entry> r;
    if (ensureOpen())
      r = m_c->get(key, nowMs);
    publish(); // a damaged file met by the read is deleted
    // Back on the caller's thread; dropped if the caller is gone by then.
    QMetaObject::invokeMethod(
        this,
        [who, done, r = std::move(r)] {
          if (who)
            done(r);
        },
        Qt::QueuedConnection);
  });
}

void AsyncTileCache::put(const QString &key, const QByteArray &data,
                         const TileCache::Meta &meta) {
  post([this, key, data, meta] {
    if (!ensureOpen())
      return;
    m_c->put(key, data, meta);
    publish();
    arm();
  });
}

void AsyncTileCache::refresh(const QString &key, qint64 nowMs,
                             qint64 newExpiresMs) {
  post([this, key, nowMs, newExpiresMs] {
    if (ensureOpen())
      m_c->refresh(key, nowMs, newExpiresMs);
  });
}

void AsyncTileCache::remove(const QString &key) {
  post([this, key] {
    if (!ensureOpen())
      return;
    m_c->remove(key);
    publish();
  });
}

void AsyncTileCache::clear() {
  post([this] {
    if (!ensureOpen())
      return;
    m_c->beginClear(); // what is held counts as gone at once; deleted in steps
    arm();
    publish();
  });
}

void AsyncTileCache::setCap(qint64 capBytes) {
  post([this, capBytes] {
    m_c->setCap(capBytes);
    if (ensureOpen())
      arm();
    publish();
  });
}

void AsyncTileCache::flush() {
  QMetaObject::invokeMethod(m_ctx, [] {}, Qt::BlockingQueuedConnection);
}
