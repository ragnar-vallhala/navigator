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

#include <QByteArray>
#include <QString>
#include <cstdint>

// The frame a NavHAL loader accepts (boot/common/updater.h in NavHAL, spec
// "Bootloader: signing, update protocol, provisioning" section 4).
//
//   'N' 'H' | cmd u8 | len u16le | payload[len] | crc32 u32le
//
// The CRC is CRC-32/MPEG-2 (poly 0x04C11DB7, init 0xFFFFFFFF, no reflection, no
// final xor) over cmd, both length bytes and the payload. The loader answers
// one frame with one reply; the reply layout belongs to a Dialect, because
// version 1 and version 2 of the protocol differ there.
namespace bootproto {

constexpr uint8_t kCmdInfo = 'I';
constexpr uint8_t kCmdStatus = 'S'; // v2
constexpr uint8_t kCmdErase = 'E';
constexpr uint8_t kCmdWrite = 'W';
constexpr uint8_t kCmdVerify = 'V';
constexpr uint8_t kCmdRun = 'R';

constexpr uint8_t kAck = 'K';
constexpr uint8_t kNak = 'N';

// Reply codes sent with a NAK (updater.h, plus the two v2 adds).
constexpr uint8_t kErrNone = 0x00;
constexpr uint8_t kErrCrc = 0x01;
constexpr uint8_t kErrCmd = 0x02;
constexpr uint8_t kErrLen = 0x03;
constexpr uint8_t kErrRange = 0x04;
constexpr uint8_t kErrFlash = 0x05;
constexpr uint8_t kErrVerify = 0x06;
constexpr uint8_t kErrNotErased = 0x07;
constexpr uint8_t kErrRollback = 0x08;
constexpr uint8_t kErrStore = 0x09;
constexpr uint8_t kErrOrder = 0x0A; // v2: write offset is not next_off
constexpr uint8_t kErrBoard = 0x0B; // v2: image is for another board

constexpr int kMaxChunk = 256; // data bytes in one write

// What the loader said back to one frame.
struct Reply {
  bool ack = false;
  uint8_t code = 0; // protocol version for an INFO ack, error code for a NAK
  QByteArray data;  // payload of a v2 ACK (INFO block, STATUS block, next_off)
  bool framed = false; // true for a v2 reply ('N' 'H' ... crc32)
  uint8_t cmd = 0;     // v2: the command being answered, 0 for a v1 reply
};

// STM32 hardware CRC-32, as the loader computes it. Not zlib's crc32.
uint32_t crc32(const QByteArray &bytes);

// One complete request frame.
QByteArray encodeFrame(uint8_t cmd, const QByteArray &payload = {});

// A plain-words reason for a NAK code, for the page and the log.
QString errorText(uint8_t code);

// One v2 reply, as a loader sends it:
//   'N' 'H' | status | code | cmd | len u16le | data[len] | crc32 u32le
// The CRC is CRC-32/MPEG-2 over status, code, cmd, len and data. Data is only
// present on an ACK. `cmd` echoes the command answered, which with the next_off
// a write ACK carries is what catches a stale reply.
QByteArray encodeReplyV2(uint8_t status, uint8_t code, uint8_t cmd,
                         const QByteArray &data = {});

// The reply layout of a loader. Version 1 is a bare two-byte status and code.
// Version 2 is the framed reply above. A v1 NAK code is never 'H', so the first
// two bytes tell them apart.
class Dialect {
public:
  virtual ~Dialect() = default;
  // Bytes still needed before `buffered` holds a whole reply; 0 when complete.
  virtual int replyBytesNeeded(const QByteArray &buffered) const = 0;
  // Parse a complete reply. Returns false if it is malformed.
  virtual bool parseReply(const QByteArray &whole, Reply *out) const = 0;
  virtual bool canResume() const = 0;
  virtual int protocol() const = 0;
};

class DialectV1 : public Dialect {
public:
  int replyBytesNeeded(const QByteArray &buffered) const override;
  bool parseReply(const QByteArray &whole, Reply *out) const override;
  bool canResume() const override { return false; }
  int protocol() const override { return 1; }
};

// Reads whichever of the two a loader answers with. The uploader uses this one,
// since it does not know the loader's protocol until INFO has been answered.
class DialectAuto : public Dialect {
public:
  int replyBytesNeeded(const QByteArray &buffered) const override;
  bool parseReply(const QByteArray &whole, Reply *out) const override;
  bool canResume() const override {
    return true;
  } // v2 loaders; v1 ones say so in INFO
  int protocol() const override { return 2; }
};

} // namespace bootproto
