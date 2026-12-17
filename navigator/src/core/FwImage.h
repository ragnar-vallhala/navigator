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
// Header v2 (NavHAL PR 145, 512 bytes at the partition base, little-endian):
//   +0x00 magic    u32  0x3249484E ("NHI2")   +0x04 version u32
//   +0x08 length   u32  body bytes            +0x0C image_type u16 (1 stage-2, 2 app)
//   +0x0E board_id u16  (1 nucleo_f401re, 2 navixsm_f401re)
//   +0x10 digest   u8[32]  SHA-256( header[0..16) || body )
//   +0x30 sig      u8[64]  Ed25519( digest )
//   +0x70 padding 0xFF to 0x200, body at +0x200
// The old v1 header (magic "NHIM") is refused by a v2 loader, so it is refused
// here too.
namespace fwimage {

constexpr uint32_t kMagic = 0x3249484EU;   // "NHI2"
constexpr uint32_t kMagicV1 = 0x4D49484EU; // "NHIM": no longer accepted
constexpr int kHeaderSize = 512;
constexpr int kSignedPrefix = 16;
constexpr int kTypeStage2 = 1;
constexpr int kTypeApp = 2;

struct Header {
  bool ok = false;        // magic matched and the file holds a whole header
  bool oldFormat = false; // a v1 header: recognised, but not accepted
  uint32_t version = 0;
  uint32_t length = 0; // body bytes the header claims
  int imageType = 0;   // kTypeStage2 or kTypeApp
  int boardId = 0;
  QByteArray digest;    // 32 bytes
  QByteArray signature; // 64 bytes
};

Header parseHeader(const QByteArray &image);

// SHA-256 over the first 16 header bytes then `length` bytes of body. Empty if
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
  int stage = 0;          // 1 or 2: the loader that answered; 0 unknown
  int boardId = 0;        // 0: unknown or not enforced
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

// A board id in words ("Navix SM"), or "board 7" for one this build has not
// heard of.
QString boardName(int boardId);
QString imageTypeName(int type);

// A board id in words ("Navix SM"), or "board 7" for one this build has not
// heard of.
QString boardName(int boardId);
QString imageTypeName(int type);

// Run every check. `key` may be null (signature then reads "not checked").
Result checkImage(const QByteArray &image, const KeySource *key,
                  const BoardFacts &board);

} // namespace fwimage
