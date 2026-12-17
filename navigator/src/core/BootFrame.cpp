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
#include "BootFrame.h"
#include "crc.h"

namespace bootproto {

uint32_t crc32(const QByteArray &bytes) {
  return CRC32::calculate(reinterpret_cast<const uint8_t *>(bytes.constData()),
                          static_cast<uint32_t>(bytes.size()));
}

QByteArray encodeFrame(uint8_t cmd, const QByteArray &payload) {
  QByteArray body;
  body.reserve(3 + payload.size());
  body.append(char(cmd));
  body.append(char(payload.size() & 0xFF));
  body.append(char((payload.size() >> 8) & 0xFF));
  body.append(payload);
  const uint32_t crc = crc32(body);

  QByteArray f;
  f.reserve(2 + body.size() + 4);
  f.append('N');
  f.append('H');
  f.append(body);
  for (int i = 0; i < 4; ++i)
    f.append(char((crc >> (8 * i)) & 0xFF));
  return f;
}

QString errorText(uint8_t code) {
  switch (code) {
  case kErrNone:
    return QStringLiteral("no error");
  case kErrCrc:
    return QStringLiteral("the board saw a damaged frame");
  case kErrCmd:
    return QStringLiteral("the board does not know that command");
  case kErrLen:
    return QStringLiteral("the board refused the frame length");
  case kErrRange:
    return QStringLiteral("the write was outside the board's partition");
  case kErrFlash:
    return QStringLiteral("the board's flash erase or write failed");
  case kErrVerify:
    return QStringLiteral("the image on the board does not verify");
  case kErrNotErased:
    return QStringLiteral("the board was written before it was erased");
  case kErrRollback:
    return QStringLiteral("the image is older than the board allows");
  case kErrStore:
    return QStringLiteral("the board could not store its rollback floor");
  case kErrOrder:
    return QStringLiteral("the board expected a different write offset");
  case kErrBoard:
    return QStringLiteral("the image is for another board");
  default:
    return QStringLiteral("the board reported error 0x%1")
        .arg(code, 2, 16, QLatin1Char('0'));
  }
}

QByteArray encodeReplyV2(uint8_t status, uint8_t code, uint8_t cmd,
                         const QByteArray &data) {
  QByteArray body;
  body.append(char(status));
  body.append(char(code));
  body.append(char(cmd));
  body.append(char(data.size() & 0xFF));
  body.append(char((data.size() >> 8) & 0xFF));
  body.append(data);
  const uint32_t crc = crc32(body);
  QByteArray f("NH");
  f.append(body);
  for (int i = 0; i < 4; ++i)
    f.append(char((crc >> (8 * i)) & 0xFF));
  return f;
}

namespace {
constexpr int kV2Head = 7; // 'N' 'H' status code cmd len_lo len_hi
}

int DialectAuto::replyBytesNeeded(const QByteArray &b) const {
  if (b.size() < 2)
    return 2 - int(b.size());
  if (b[0] != 'N' || b[1] != 'H')
    return 0; // a v1 reply: status and code are all there is
  if (b.size() < kV2Head)
    return kV2Head - int(b.size());
  const int len = uint8_t(b[5]) | (uint8_t(b[6]) << 8);
  const int total = kV2Head + len + 4;
  return b.size() >= total ? 0 : total - int(b.size());
}

bool DialectAuto::parseReply(const QByteArray &w, Reply *out) const {
  if (w.size() < 2)
    return false;
  if (w[0] != 'N' || w[1] != 'H')
    return DialectV1().parseReply(w, out);
  if (w.size() < kV2Head + 4)
    return false;
  const int len = uint8_t(w[5]) | (uint8_t(w[6]) << 8);
  if (w.size() != kV2Head + len + 4)
    return false;
  const uint8_t status = uint8_t(w[2]);
  if (status != kAck && status != kNak)
    return false;
  uint32_t got = 0;
  for (int i = 0; i < 4; ++i)
    got |= uint32_t(uint8_t(w[kV2Head + len + i])) << (8 * i);
  if (got != crc32(w.mid(2, 5 + len)))
    return false;
  out->ack = status == kAck;
  out->code = uint8_t(w[3]);
  out->cmd = uint8_t(w[4]);
  out->framed = true;
  out->data = w.mid(kV2Head, len);
  return true;
}

int DialectV1::replyBytesNeeded(const QByteArray &buffered) const {
  return buffered.size() >= 2 ? 0 : 2 - int(buffered.size());
}

bool DialectV1::parseReply(const QByteArray &whole, Reply *out) const {
  if (whole.size() < 2)
    return false;
  const uint8_t status = uint8_t(whole[0]);
  if (status != kAck && status != kNak)
    return false;
  out->ack = status == kAck;
  out->code = uint8_t(whole[1]);
  out->data.clear();
  out->framed = false;
  out->cmd = 0;
  return true;
}

} // namespace bootproto
