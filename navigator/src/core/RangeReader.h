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

// RangeReader.h — where a PMTiles archive's bytes come from. The source asks
// for byte ranges; whether they come over HTTP (HttpRangeReader), from memory
// (tests) or elsewhere is not its business. Answers arrive later, on the
// thread of the reader, through the callback; a reader never calls back after
// it was destroyed.

#include <QByteArray>
#include <QObject>
#include <QString>
#include <functional>

struct RangeResult {
  bool ok = false;
  QByteArray data;
  QString error; // when !ok: why, for the operator
  // when !ok: the archive was replaced on the server since it was opened.
  // Everything read so far is stale; the owner must reset() and re-open.
  bool changed = false;
  // when !ok: a 429 or 503 answer asked the client to wait this long (ms, from
  // Retry-After, capped; 0 = no such request). See core/RetryAfter.h.
  qint64 retryAfterMs = 0;
};
using RangeDone = std::function<void(const RangeResult &)>;

class RangeReader : public QObject {
public:
  using QObject::QObject;
  // The first bytes of the archive (pmtiles::kInitialFetch, fewer if it is
  // shorter). Also where a reader learns the archive's validator.
  virtual void readHead(RangeDone done) = 0;
  // Exactly `length` bytes from `offset`; a short answer is a failure.
  virtual void read(quint64 offset, quint64 length, RangeDone done) = 0;
  // Forget which version of the archive was open (after `changed`), so the
  // next readHead() starts from the server's current one.
  virtual void reset() {}
};
