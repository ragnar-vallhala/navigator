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
  return true;
}

} // namespace bootproto
