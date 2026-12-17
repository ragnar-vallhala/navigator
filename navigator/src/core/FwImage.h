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
#include <QList>
#include <QString>
#include <cstdint>

// A signed NavHAL image, looked at on this computer before anything is sent to
// a board. The board's own verify stays the last word; this is what lets the
// Firmware page say why an image will be refused before 384 KiB goes over a UART.
//
// Header (hal_bootmap.h, 512 bytes at the partition base):
//   +0x00 magic    u32  0x4D49484E   +0x04 version u32   +0x08 length u32
//   +0x0C digest   u8[32]  SHA-256( header[0..12) || body )
//   +0x2C sig      u8[64]  Ed25519( digest )
//   +0x200 body (length bytes)
// The spec proposes a v2 header with image type and board id; its layout is not
// fixed yet, so only the v1 header is read here.
namespace fwimage {

constexpr uint32_t kMagic = 0x4D49484EU;
constexpr int kHeaderSize = 512;
constexpr int kSignedPrefix = 12;

struct Header {
  bool ok = false; // magic matched and the file holds a whole header
  uint32_t version = 0;
  uint32_t length = 0;  // body bytes the header claims
  QByteArray digest;    // 32 bytes
  QByteArray signature; // 64 bytes
};

Header parseHeader(const QByteArray &image);

// SHA-256 over the first 12 header bytes then `length` bytes of body. Empty if
// the image is shorter than its header says.
QByteArray computeDigest(const QByteArray &image, const Header &h);

// First 8 bytes of SHA-256 of a public key: what a board reports as key_fp.
QByteArray keyFingerprint(const QByteArray &publicKey);

// Where the public key comes from. One interface so the source (a bundled
// development key, a file the user picked, later a production key) can change
// without touching the checks.
class KeySource {
public:
  virtual ~KeySource() = default;
  virtual QByteArray publicKey() const = 0; // 32 bytes, or empty if none
  virtual QString description() const = 0;
};

class FixedKey : public KeySource {
public:
  FixedKey(QByteArray key, QString what)
      : m_key(std::move(key)), m_what(std::move(what)) {}
  QByteArray publicKey() const override { return m_key; }
  QString description() const override { return m_what; }

private:
  QByteArray m_key;
  QString m_what;
};

enum class SigState { Valid, Invalid, NotChecked };

// True when this build can verify Ed25519 at all.
bool signatureBackendAvailable();
SigState verifySignature(const QByteArray &digest, const QByteArray &signature,
                         const QByteArray &publicKey);

// What the board said about itself, as far as the checks need it.
struct BoardFacts {
  bool known = false; // an INFO answer was read
  uint32_t floor = 0;
  uint32_t installed = 0; // 0 when none
  uint32_t maxBody = 0;   // 0 when unknown
  QByteArray keyFp;       // 8 bytes, empty when unknown
};

enum class Level { Pass, Warn, Fail, Info };

struct Check {
  QString title;
  Level level = Level::Info;
  QString detail;
};

struct Result {
  Header header;
  QList<Check> checks;
  bool canFlash = true; // false when any check failed
};

// Run every check. `key` may be null (signature then reads "not checked").
Result checkImage(const QByteArray &image, const KeySource *key,
                  const BoardFacts &board);

} // namespace fwimage
