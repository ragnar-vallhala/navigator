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

namespace {
// Flash is programmed a word at a time, so the image goes out padded with
// erased bytes to a whole word. The board's next_off and running CRC count the
// padding, so every comparison is made on the padded image. Anything past the
// header's length is not signed.
QByteArray padded(const QByteArray &image) {
  QByteArray p = image;
  while (p.size() % 4)
    p.append(char(0xFF));
  return p;
}
} // namespace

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
  // A framed reply names the command it answers; one for another command is a
  // stale reply from before a resync, not the answer to this frame.
  if (e.gotReply && e.reply.framed && e.reply.cmd != cmd)
    e.gotReply = false;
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
  m_protocol = e.reply.code;
  if (info) {
    *info = BoardInfo();
    info->protocol = e.reply.code;
    const QByteArray &d = e.reply.data;
    auto le = [&d](int off, int n) {
      quint32 v = 0;
      for (int i = 0; i < n; ++i)
        v |= quint32(uint8_t(d[off + i])) << (8 * i);
      return v;
    };
    if (e.reply.framed && d.size() >= 38) {
      info->detailed = true;
      info->stage = uint8_t(d[0]);
      info->imageState = uint8_t(d[1]);
      info->boardId = int(le(2, 2));
      info->targetBase = le(4, 4);
      info->targetSize = le(8, 4);
      info->maxBody = le(12, 4);
      info->loaderVersion = le(16, 4);
      info->installed = le(20, 4);
      info->floor = le(24, 4);
      info->keyFp = d.mid(28, 8);
      info->maxChunk = int(le(36, 2));
    }
  }
  Outcome o;
  o.ok = true;
  o.step = Step::Probe;
  return o;
}

Outcome BootUploader::status(LoaderStatus *out) {
  const Exchange e = exchange(kCmdStatus, {}, m_to.info);
  if (!e.gotReply || !e.reply.ack || e.reply.data.size() < 12)
    return fail(Step::Write, e, QStringLiteral("Asking the board where it is"));
  const QByteArray &d = e.reply.data;
  auto le = [&d](int off) {
    quint32 v = 0;
    for (int i = 0; i < 4; ++i)
      v |= quint32(uint8_t(d[off + i])) << (8 * i);
    return v;
  };
  if (out) {
    out->state = uint8_t(d[0]);
    out->nextOff = le(4);
    out->crc = le(8);
  }
  Outcome o;
  o.ok = true;
  o.step = Step::Write;
  return o;
}

bool BootUploader::findPosition(const QByteArray &image, quint32 *off,
                                QString *why) {
  LoaderStatus st;
  const Outcome o = status(&st);
  if (!o.ok) {
    *why = o.message;
    return false;
  }
  if (st.state != 2 || st.nextOff == 0 ||
      st.nextOff > quint32(padded(image).size())) {
    *why = QStringLiteral("the board does not hold a part-written image");
    return false;
  }
  const QByteArray whole = padded(image);
  if (st.nextOff > quint32(whole.size())) {
    *why = QStringLiteral("the board holds more than this image");
    return false;
  }
  if (crc32(whole.left(int(st.nextOff))) != st.crc) {
    *why =
        QStringLiteral("what the board holds is not the start of this image");
    return false;
  }
  *off = st.nextOff;
  return true;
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

Outcome BootUploader::write(const QByteArray &rawImage, quint32 startOffset,
                            const ProgressFn &progress,
                            const CancelFn &cancel) {
  const QByteArray image = padded(rawImage);
  const quint32 total = quint32(image.size());
  quint32 off = startOffset;
  int recoveries = 0;
  while (off < total) {
    if (cancel && cancel()) {
      Outcome o;
      o.step = Step::Write;
      o.message = QStringLiteral("Cancelled");
      return o;
    }
    const QByteArray chunk = image.mid(int(off), kMaxChunk);

    QByteArray payload;
    for (int i = 0; i < 4; ++i)
      payload.append(char((off >> (8 * i)) & 0xFF));
    payload.append(chunk);

    Exchange e = exchange(kCmdWrite, payload, m_to.write);
    // A frame the board saw damaged was not written, so it is safe to send it
    // again. Silence is not: the board may have written it, and a second write
    // of the same offset fails.
    for (int tries = 0;
         tries < 3 && e.gotReply && !e.reply.ack && e.reply.code == kErrCrc;
         ++tries)
      e = exchange(kCmdWrite, payload, m_to.write);

    const quint32 acceptedEnd = off + quint32(chunk.size());
    bool landed = e.gotReply && e.reply.ack;
    if (landed && m_protocol >= 2 && e.reply.data.size() >= 4) {
      quint32 next = 0;
      for (int i = 0; i < 4; ++i)
        next |= quint32(uint8_t(e.reply.data[i])) << (8 * i);
      landed = next == acceptedEnd;
    }
    if (!landed && m_protocol >= 2 && recoveries < 3 &&
        (!e.gotReply || e.reply.code == kErrOrder || e.reply.ack)) {
      // A v2 loader can say where it got to, so a lost reply or a reply that
      // does not add up is recovered from, not given up on.
      ++recoveries;
      quint32 at = 0;
      QString why;
      if (findPosition(image, &at, &why)) {
        off = at;
        if (progress)
          progress(Step::Write, off, total);
        continue;
      }
      Outcome o;
      o.step = Step::Write;
      o.needErase = true;
      o.timedOut = !e.gotReply;
      o.message = why.contains(QStringLiteral("did not answer"))
                      ? QStringLiteral(
                            "Writing at byte %1: the board stopped answering")
                            .arg(off)
                      : QStringLiteral(
                            "Writing at byte %1 failed and cannot continue: %2")
                            .arg(off)
                            .arg(why);
      return o;
    }
    if (!landed) {
      Outcome o =
          fail(Step::Write, e, QStringLiteral("Writing at byte %1").arg(off));
      if (o.timedOut) {
        o.needErase = true;
        o.message +=
            QStringLiteral("; how far it got is unknown, so start again");
      }
      return o;
    }
    off = acceptedEnd;
    if (progress)
      progress(Step::Write, off, total);
    continue;
  }
  Outcome o;
  o.ok = true;
  o.step = Step::Write;
  return o;
}

Outcome BootUploader::resume(const QByteArray &image,
                             const ProgressFn &progress,
                             const CancelFn &cancel) {
  if (m_protocol < 2) {
    Outcome o;
    o.step = Step::Write;
    o.needErase = true;
    o.message =
        QStringLiteral("This loader cannot say how far it got, so start again");
    return o;
  }
  quint32 at = 0;
  QString why;
  if (!findPosition(image, &at, &why)) {
    Outcome o;
    o.step = Step::Write;
    o.needErase = true;
    o.message = QStringLiteral("Cannot continue: ") + why;
    return o;
  }
  return write(image, at, progress, cancel);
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
