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
  QByteArray data;  // anything after the two status bytes (v2)
};

// STM32 hardware CRC-32, as the loader computes it. Not zlib's crc32.
uint32_t crc32(const QByteArray &bytes);

// One complete request frame.
QByteArray encodeFrame(uint8_t cmd, const QByteArray &payload = {});

// A plain-words reason for a NAK code, for the page and the log.
QString errorText(uint8_t code);

// The reply layout of one protocol version. Version 1 is a bare two-byte
// status and code. Version 2 adds data; its framing is still to be fixed by the
// NavHAL spec, so it is not implemented here yet and the uploader refuses a v2
// loader with a clear message rather than guess.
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

} // namespace bootproto
