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
#include "BootUploader.h"

#include <QElapsedTimer>
#include <algorithm>

namespace bootproto {

BootUploader::Exchange
BootUploader::exchange(uint8_t cmd, const QByteArray &payload, int timeoutMs) {
  Exchange e;
  m_t.discardInput();
  if (!m_t.write(encodeFrame(cmd, payload)))
    return e;

  QByteArray buf;
  QElapsedTimer clock;
  clock.start();
  while (m_d.replyBytesNeeded(buf) > 0) {
    const qint64 left = timeoutMs - clock.elapsed();
    if (left <= 0)
      return e;
    buf.append(m_t.readSome(int(left)));
  }
  e.gotReply = m_d.parseReply(buf, &e.reply);
  return e;
}

Outcome BootUploader::fail(Step s, const Exchange &e,
                           const QString &what) const {
  Outcome o;
  o.step = s;
  if (!e.gotReply) {
    o.timedOut = true;
    o.message = what + QStringLiteral(": the board did not answer");
    return o;
  }
  o.code = e.reply.code;
  o.message = what + QStringLiteral(": ") + errorText(e.reply.code);
  return o;
}

Outcome BootUploader::probe(BoardInfo *info) {
  // INFO is harmless, so one retry covers a first byte lost while the port
  // was still settling.
  Exchange e = exchange(kCmdInfo, {}, m_to.info);
  if (!e.gotReply)
    e = exchange(kCmdInfo, {}, m_to.info);
  if (!e.gotReply || !e.reply.ack)
    return fail(Step::Probe, e, QStringLiteral("Reading the board"));
  if (info)
    info->protocol = e.reply.code;
  Outcome o;
  o.ok = true;
  o.step = Step::Probe;
  return o;
}

Outcome BootUploader::erase() {
  const Exchange e = exchange(kCmdErase, {}, m_to.erase);
  if (!e.gotReply || !e.reply.ack)
    return fail(Step::Erase, e, QStringLiteral("Erasing"));
  Outcome o;
  o.ok = true;
  o.step = Step::Erase;
  return o;
}

Outcome BootUploader::write(const QByteArray &image, quint32 startOffset,
                            const ProgressFn &progress,
                            const CancelFn &cancel) {
  const quint32 total = quint32(image.size());
  quint32 off = startOffset;
  while (off < total) {
    if (cancel && cancel()) {
      Outcome o;
      o.step = Step::Write;
      o.message = QStringLiteral("Cancelled");
      return o;
    }
    QByteArray chunk = image.mid(int(off), kMaxChunk);
    const quint32 n = quint32(chunk.size());
    // Flash is programmed a word at a time, so a short final chunk is padded
    // with erased bytes. Anything past the header's length is not signed.
    while (chunk.size() % 4)
      chunk.append(char(0xFF));

    QByteArray payload;
    for (int i = 0; i < 4; ++i)
      payload.append(char((off >> (8 * i)) & 0xFF));
    payload.append(chunk);

    Exchange e = exchange(kCmdWrite, payload, m_to.write);
    // A frame the board saw damaged was not written, so it is safe to send it
    // again. Silence is not: the board may have written it, and a second write
    // of the same offset fails. Only a loader that reports its place (v2) can
    // recover from that, and the caller does it from the start.
    for (int tries = 0;
         tries < 3 && e.gotReply && !e.reply.ack && e.reply.code == kErrCrc;
         ++tries)
      e = exchange(kCmdWrite, payload, m_to.write);
    if (!e.gotReply || !e.reply.ack) {
      Outcome o =
          fail(Step::Write, e, QStringLiteral("Writing at byte %1").arg(off));
      if (o.timedOut)
        o.message +=
            QStringLiteral("; how far it got is unknown, so start again");
      return o;
    }
    off += n;
    if (progress)
      progress(Step::Write, off, total);
  }
  Outcome o;
  o.ok = true;
  o.step = Step::Write;
  return o;
}

Outcome BootUploader::verify() {
  const Exchange e = exchange(kCmdVerify, {}, m_to.verify);
  if (!e.gotReply || !e.reply.ack)
    return fail(Step::Verify, e,
                QStringLiteral("The board's own check of the image"));
  Outcome o;
  o.ok = true;
  o.step = Step::Verify;
  return o;
}

Outcome BootUploader::run() {
  const Exchange e = exchange(kCmdRun, {}, m_to.run);
  if (!e.gotReply || !e.reply.ack)
    return fail(Step::Run, e, QStringLiteral("Starting the new firmware"));
  Outcome o;
  o.ok = true;
  o.step = Step::Run;
  return o;
}

Outcome BootUploader::flash(const QByteArray &image, const ProgressFn &progress,
                            const CancelFn &cancel) {
  Outcome o = erase();
  if (!o.ok)
    return o;
  if (progress)
    progress(Step::Erase, 1, 1);
  o = write(image, 0, progress, cancel);
  if (!o.ok)
    return o;
  o = verify();
  if (o.ok && progress)
    progress(Step::Verify, 1, 1);
  return o;
}

} // namespace bootproto
