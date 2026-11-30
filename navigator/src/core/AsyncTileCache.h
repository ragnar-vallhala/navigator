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

// AsyncTileCache.h — a TileCache that lives on its own thread. Every disk
// touch (the first directory scan, each file read and write, the sweep that
// deletes over-cap files, "clear") happens there, so none of it can stall the
// GUI. The calls here only queue work and return at once; an answer comes back
// as a callback on the thread the cache was created on (the GUI thread), and
// is dropped if the object it was asked for has been destroyed.
//
// Order is kept: work is run in the order it was queued, so a get queued after
// a put sees that put. The directory scan starts on the first call (or warm()).

#include "TileCache.h"

#include <QObject>
#include <QPointer>
#include <QThread>
#include <atomic>
#include <functional>
#include <memory>
#include <optional>

class QTimer;

class AsyncTileCache : public QObject {
public:
  using GetDone = std::function<void(std::optional<TileCache::Entry>)>;

  AsyncTileCache(const QString &dir, qint64 capBytes,
                 QObject *parent = nullptr);
  // Finishes the queued work, then stops the thread.
  ~AsyncTileCache() override;

  // Start the directory scan now rather than at the first use.
  void warm();
  // `done` runs later on the cache's own (creating) thread, unless `ctx` was
  // destroyed first.
  // An empty answer is also given when the directory cannot be used.
  void get(const QObject *ctx, const QString &key, qint64 nowMs, GetDone done);
  void put(const QString &key, const QByteArray &data,
           const TileCache::Meta &meta);
  void refresh(const QString &key, qint64 nowMs, qint64 newExpiresMs);
  void remove(const QString &key);
  void clear();
  // Lower or raise the cap; the files over it are deleted in small steps.
  void setCap(qint64 capBytes);

  // What the cache held after the work done so far (may lag what is queued).
  qint64 size() const { return m_size.load(); }
  int count() const { return m_count.load(); }
  // True once the directory was scanned; false before, or if it cannot be used.
  bool ready() const { return m_ready.load(); }

  // Block until everything queued so far is done. For shutdown and tests.
  void flush();
  // Run `f(TileCache &)` on the cache's thread and wait for it. For tests.
  template <class F> void onWorker(F &&f) {
    QMetaObject::invokeMethod(
        m_ctx,
        [this, &f] {
          f(*m_c);
          publish();
        },
        Qt::BlockingQueuedConnection);
  }

private:
  void post(std::function<void()> work);
  bool ensureOpen(); // worker thread only
  void publish();    // worker thread only: update size/count
  void arm();        // worker thread only: start the sweep if there is work
  void sweepStep();  // worker thread only

  QThread m_thread;
  QObject *m_ctx = nullptr; // lives on m_thread; the work runs in its loop
  std::unique_ptr<TileCache> m_c; // touched on m_thread only (after start)
  QTimer *m_trim = nullptr;       // on m_thread
  bool m_tried = false, m_ok = false;
  std::atomic<qint64> m_size{0};
  std::atomic<int> m_count{0};
  std::atomic<bool> m_ready{false};
};
