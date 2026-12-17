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

#include "BootFrame.h"
#include <QByteArray>
#include <QString>
#include <functional>

// Pushes a signed image into a NavHAL loader: erase, write in 256-byte chunks,
// verify, run. Synchronous and transport-agnostic, so the page runs it on a
// worker thread and the tests run it against a simulated loader.
namespace bootproto {

// One byte stream to the board: a serial port, a CDC device, or a fake.
class BootTransport {
public:
  virtual ~BootTransport() = default;
  virtual bool write(const QByteArray &bytes) = 0;
  // Whatever has arrived, waiting up to timeoutMs for the first bytes. Empty
  // means nothing came.
  virtual QByteArray readSome(int timeoutMs) = 0;
  // Throw away anything already received (a stale reply after a resync).
  virtual void discardInput() = 0;
};

enum class Step { Probe, Erase, Write, Verify, Run };

struct Outcome {
  bool ok = false;
  Step step = Step::Probe;
  int code = -1; // the board's NAK code, or -1 when there was none
  bool timedOut = false;
  bool needErase = false; // a resume is impossible; erase and start again
  QString message;        // plain words, for the page and the log
};

// What the board's INFO answer said. A version 1 loader only gives `protocol`
// (detailed stays false); a version 2 loader sends the 40-byte block, read here
// by its offsets: stage 0, image state 1, board id 2, target base 4, size 8,
// max body 12, loader version 16, installed version 20, floor 24, key
// fingerprint 28 (8 bytes), max chunk 36.
struct BoardInfo {
  int protocol = 0;
  bool detailed = false;
  int stage = 0; // 1 or 2: which loader answered
  int imageState =
      0;           // 0 empty or invalid, 1 valid, 2 valid but below the floor
  int boardId = 0; // 0: not enforced
  quint32 targetBase = 0;
  quint32 targetSize = 0;
  quint32 maxBody = 0;
  quint32 loaderVersion = 0;
  quint32 installed = 0; // 0 when the image state is 0
  quint32 floor = 0;
  QByteArray keyFp; // first 8 bytes of SHA-256 of the board's public key
  int maxChunk = 256;
};

// A v2 loader's STATUS answer: where a transfer stands.
struct LoaderStatus {
  int state = 0; // 0 idle (no erase this session), 1 erased, 2 writing
  quint32 nextOff = 0;
  quint32 crc = 0; // CRC-32/MPEG-2 of the bytes accepted since the erase
};

// Timeouts in milliseconds. Erase is long on purpose: three 128 KiB sectors at
// up to about 2 s each, and the spec asks hosts for at least 8 s.
struct Timeouts {
  int info = 1000;
  int erase = 10000;
  int write = 2000;
  int verify = 3000;
  int run = 3000;
};

using ProgressFn = std::function<void(Step, quint32 done, quint32 total)>;
using CancelFn = std::function<bool()>;

class BootUploader {
public:
  BootUploader(BootTransport &t, const Dialect &d, Timeouts to = {})
      : m_t(t), m_d(d), m_to(to) {}

  Outcome probe(BoardInfo *info = nullptr);
  // v2 only: where the transfer stands.
  Outcome status(LoaderStatus *out);
  Outcome erase();
  // Writes the whole image (header and body) from offset 0, starting at
  // `startOffset` when resuming. A resume needs a loader that can say how far it
  // got; version 1 cannot, so callers pass 0.
  Outcome write(const QByteArray &image, quint32 startOffset,
                const ProgressFn &progress, const CancelFn &cancel);
  // After a dropped link: ask the board where it got to and carry on from there
  // if its running CRC matches the same prefix of `image`. Otherwise the outcome
  // has needErase set and nothing was written.
  Outcome resume(const QByteArray &image, const ProgressFn &progress,
                 const CancelFn &cancel);
  Outcome verify();
  Outcome run();

  // erase, write, verify. Does not run: the page asks first, then calls run().
  Outcome flash(const QByteArray &image, const ProgressFn &progress,
                const CancelFn &cancel);

private:
  struct Exchange {
    bool gotReply = false;
    Reply reply;
  };
  Exchange exchange(uint8_t cmd, const QByteArray &payload, int timeoutMs);
  Outcome fail(Step s, const Exchange &e, const QString &what) const;

  // After a fault mid-write on a v2 loader: find where it got to.
  bool findPosition(const QByteArray &image, quint32 *off, QString *why);

  BootTransport &m_t;
  const Dialect &m_d;
  Timeouts m_to;
  int m_protocol = 1; // learned from INFO
};

} // namespace bootproto
