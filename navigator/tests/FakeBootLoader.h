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
#include "BootUploader.h"
#include <QByteArray>
#include <QThread>
#include <QCryptographicHash>
#include "FwImage.h"
#ifdef NAVIGATOR_HAS_OPENSSL
#include <openssl/evp.h>
#endif

// A simulated NavHAL loader for tests: version 1 (two-byte replies) or version 2
// (framed replies, 40-byte INFO, STATUS, ordered writes), with faults a link
// really has. Shared by the uploader and Firmware page tests.
namespace fakeboot {
using namespace bootproto;

// A loader as updater.h describes version 1: one frame in, a two-byte reply out.
class FakeLoader : public BootTransport {
public:
  QByteArray flash;
  bool erased = false;
  bool running = false;
  int writes = 0;
  int delayPerWriteMs = 0;  // slows each W, so a test can look mid-flash
  int dropLinkAtWrite = -1; // from the Nth W on, nothing gets through
  bool linkDown = false;
  int dropReplyAtWrite = -1; // the Nth W is accepted but its reply is lost
  int corruptWriteNo = -1;   // the Nth W arrives with one byte damaged
  int verifyResult = 0;      // NAK code to give V, 0 for ACK
  int infoProtocol = 1;
  QByteArray keyFp = QByteArray::fromHex("9f3a51c277d0e418");
  int imageStateOverride = -1; // v2 INFO image state; -1 = valid (1)
  bool v2 = false; // answer with framed replies and the 40-byte INFO
  int writing = 0; // v2 session state: 0 idle, 1 erased, 2 writing
  void powerCycle() {
    writing = 0;
    flash.clear();
    erased = false;
  }

  bool write(const QByteArray &bytes) override {
    if (linkDown)
      return true; // swallowed: the cable is out
    QByteArray b = bytes;
    if (b.size() > 3 && b[2] == char(kCmdWrite) && ++m_wSeen == corruptWriteNo)
      b[b.size() - 6] = char(b[b.size() - 6] ^ 0x40);
    m_in.append(b);
    pump();
    return true;
  }
  QByteArray readSome(int) override {
    QByteArray out = m_out;
    m_out.clear();
    return out;
  }
  void discardInput() override { m_out.clear(); }

private:
  void reply(bool ack, int code, uint8_t cmd = 0, const QByteArray &data = {}) {
    if (m_replyMuted) {
      m_replyMuted = false;
      return;
    }
    if (v2) {
      m_out.append(encodeReplyV2(ack ? kAck : kNak, uint8_t(code), cmd, data));
      return;
    }
    m_out.append(char(ack ? kAck : kNak));
    m_out.append(char(code));
  }
  static QByteArray le(uint32_t v, int n) {
    QByteArray b;
    for (int i = 0; i < n; ++i)
      b.append(char((v >> (8 * i)) & 0xFF));
    return b;
  }
  void pump() {
    for (;;) {
      const int s = m_in.indexOf("NH");
      if (s < 0) {
        m_in.clear();
        return;
      }
      m_in.remove(0, s);
      if (m_in.size() < 5)
        return;
      const int len = uint8_t(m_in[3]) | (uint8_t(m_in[4]) << 8);
      if (m_in.size() < 5 + len + 4)
        return;
      const QByteArray body = m_in.mid(2, 3 + len);
      uint32_t got = 0;
      for (int i = 0; i < 4; ++i)
        got |= uint32_t(uint8_t(m_in[5 + len + i])) << (8 * i);
      m_in.remove(0, 5 + len + 4);
      if (got != crc32(body)) {
        reply(false, kErrCrc, uint8_t(body[0]));
        continue;
      }
      handle(uint8_t(body[0]), body.mid(3));
    }
  }
  void handle(uint8_t cmd, const QByteArray &p) {
    switch (cmd) {
    case kCmdInfo: {
      QByteArray d;
      if (v2) {
        d.append(char(2)); // stage
        d.append(char(imageStateOverride < 0 ? 1 : imageStateOverride));
        d.append(le(2, 2));          // board id (Navix SM)
        d.append(le(0x08020000, 4)); // target base
        d.append(le(0x60000, 4));    // target size
        d.append(le(0x5FE00, 4));    // max body
        d.append(le(5, 4));          // loader version
        d.append(le(imageStateOverride == 0 ? 0 : 11, 4)); // installed
        d.append(le(12, 4));                               // floor
        d.append(keyFp);
        d.append(le(256, 2));
        d.append(le(0, 2));
      }
      reply(true, infoProtocol, cmd, d);
      break;
    }
    case kCmdStatus: {
      QByteArray d = le(uint32_t(writing), 4); // state + 3 zero bytes
      d.append(le(uint32_t(flash.size()), 4));
      d.append(le(crc32(flash), 4));
      reply(true, 0, cmd, d);
      break;
    }
    case kCmdErase:
      flash.clear();
      erased = true;
      writing = 1;
      reply(true, 0, cmd);
      break;
    case kCmdWrite: {
      ++writes;
      if (delayPerWriteMs > 0)
        QThread::msleep(unsigned(delayPerWriteMs));
      if (!erased) {
        reply(false, kErrNotErased, cmd);
        break;
      }
      const uint32_t off = uint8_t(p[0]) | (uint8_t(p[1]) << 8) |
                           (uint8_t(p[2]) << 16) |
                           (uint32_t(uint8_t(p[3])) << 24);
      if (off != uint32_t(flash.size())) {
        reply(false, v2 ? kErrOrder : kErrRange, cmd);
        break;
      }
      flash.append(p.mid(4));
      writing = 2;
      if (writes == dropLinkAtWrite) {
        linkDown = true; // this chunk landed, but its reply never arrives
        break;
      }
      if (writes == dropReplyAtWrite)
        m_replyMuted = true;
      reply(true, 0, cmd, le(uint32_t(flash.size()), 4));
      break;
    }
    case kCmdVerify:
      reply(verifyResult == 0, verifyResult, cmd);
      break;
    case kCmdRun:
      running = true;
      reply(true, 0, cmd);
      break;
    default:
      reply(false, kErrCmd, cmd);
    }
  }

  QByteArray m_in, m_out;
  int m_wSeen = 0;
  bool m_replyMuted = false;
};

inline QByteArray patterned(int n) {
  QByteArray b;
  for (int i = 0; i < n; ++i)
    b.append(char((i * 7 + 3) & 0xFF));
  return b;
}

inline Timeouts quick() {
  Timeouts t;
  t.info = t.erase = t.write = t.verify = t.run = 30;
  return t;
}

// A transport that forwards to a loader the test keeps hold of.
class LoaderProxy : public BootTransport {
public:
  explicit LoaderProxy(FakeLoader *l) : m_l(l) {}
  bool write(const QByteArray &b) override { return m_l->write(b); }
  QByteArray readSome(int t) override { return m_l->readSome(t); }
  void discardInput() override { m_l->discardInput(); }

private:
  FakeLoader *m_l;
};

inline void put32(QByteArray &b, int off, uint32_t v) {
  for (int i = 0; i < 4; ++i)
    b[off + i] = char((v >> (8 * i)) & 0xFF);
}

#ifdef NAVIGATOR_HAS_OPENSSL
struct Throwaway {
  QByteArray pub;
  EVP_PKEY *key = nullptr;
  Throwaway() {
    EVP_PKEY_CTX *c = EVP_PKEY_CTX_new_id(EVP_PKEY_ED25519, nullptr);
    EVP_PKEY_keygen_init(c);
    EVP_PKEY_keygen(c, &key);
    EVP_PKEY_CTX_free(c);
    size_t n = 32;
    pub.resize(32);
    EVP_PKEY_get_raw_public_key(
        key, reinterpret_cast<unsigned char *>(pub.data()), &n);
  }
  ~Throwaway() { EVP_PKEY_free(key); }
  QByteArray sign(const QByteArray &digest) const {
    EVP_MD_CTX *m = EVP_MD_CTX_new();
    EVP_DigestSignInit(m, nullptr, nullptr, nullptr, key);
    size_t n = 64;
    QByteArray s(64, 0);
    EVP_DigestSign(m, reinterpret_cast<unsigned char *>(s.data()), &n,
                   reinterpret_cast<const unsigned char *>(digest.constData()),
                   size_t(digest.size()));
    EVP_MD_CTX_free(m);
    return s;
  }
};

// A v2 image: header, then `bodyLen` bytes of body, signed with `k`.
inline QByteArray signedImage(const Throwaway &k, uint32_t version, int bodyLen,
                              int type = fwimage::kTypeApp, int board = 2) {
  QByteArray img(fwimage::kHeaderSize, char(0xFF));
  put32(img, 0, fwimage::kMagic);
  put32(img, 4, version);
  put32(img, 8, uint32_t(bodyLen));
  img[0x0C] = char(type & 0xFF);
  img[0x0D] = char((type >> 8) & 0xFF);
  img[0x0E] = char(board & 0xFF);
  img[0x0F] = char((board >> 8) & 0xFF);
  img.append(patterned(bodyLen));
  const fwimage::Header h = fwimage::parseHeader(img);
  const QByteArray digest = fwimage::computeDigest(img, h);
  img.replace(0x10, 32, digest);
  img.replace(0x30, 64, k.sign(digest));
  return img;
}
#endif

} // namespace fakeboot
