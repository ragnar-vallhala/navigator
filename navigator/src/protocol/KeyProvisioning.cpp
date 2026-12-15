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
#include "KeyProvisioning.h"

#include "TxSeq.h"

extern "C" {
#include "navlink_msgs.h"
#include "monocypher.h"
}

#include <cstring>

namespace KeyProvisioning {
namespace {
constexpr uint8_t kGcsSys = 0xFF; // as every CommandCodec frame
constexpr uint8_t kGcsComp = 1;
constexpr int kHdr = 10;
static_assert(NAVLINK_WIRE_SIZE_KEY_RESULT == 39, "KEY_RESULT layout");
static_assert(NAVLINK_MSGID_KEY_RESULT == kMsgidKeyResult, "KEY_RESULT id");
} // namespace

bool isKeyResult(const QByteArray &f) {
  if (f.size() < kHdr)
    return false;
  const auto *b = reinterpret_cast<const uint8_t *>(f.constData());
  if (b[0] != NAVLINK_SYNC || b[1] != NAVLINK_VERSION || b[3] != 0)
    return false;
  const uint32_t id =
      uint32_t(b[7]) | uint32_t(b[8]) << 8 | uint32_t(b[9]) << 16;
  return id == NAVLINK_MSGID_KEY_RESULT;
}

bool parseKeyResult(const QByteArray &f, Result *out) {
  if (!isKeyResult(f))
    return false;
  const auto *b = reinterpret_cast<const uint8_t *>(f.constData());
  const int plen = b[2];
  if (plen > NAVLINK_WIRE_SIZE_KEY_RESULT || f.size() != kHdr + plen + 2)
    return false;
  uint16_t crc = 0xFFFF;
  for (int i = 1; i < kHdr; ++i)
    navlink_crc_accumulate(b[i], &crc);
  for (int i = 0; i < plen; ++i)
    navlink_crc_accumulate(b[kHdr + i], &crc);
  navlink_crc_accumulate(NAVLINK_CRC_EXTRA_KEY_RESULT, &crc);
  if (b[kHdr + plen] != uint8_t(crc & 0xFF) ||
      b[kHdr + plen + 1] != uint8_t(crc >> 8))
    return false;
  navlink_key_result_wire_t w;
  navlink_key_result_unpack(&w, b + kHdr, size_t(plen)); // zero-extends
  navlink_key_result_t a;
  navlink_key_result_to_aligned(&a, &w);
  out->status = a.status;
  out->keyId = a.key_id;
  out->windowLeftS = a.window_left_s;
  std::memcpy(out->key.data(), a.key, 32);
  crypto_wipe(&w, sizeof w);
  crypto_wipe(&a, sizeof a);
  return true;
}

QByteArray buildKeyGen(const std::array<uint8_t, 32> &gcsRandom) {
  navlink_key_gen_t m{};
  m.version = kRecordVersion;
  std::memcpy(m.gcs_random, gcsRandom.data(), 32);
  uint8_t f[NAVLINK_MAX_FRAME];
  const size_t n =
      navlink_key_gen_encode(f, &m, TxSeq::next(), kGcsSys, kGcsComp);
  QByteArray out(reinterpret_cast<const char *>(f), int(n));
  crypto_wipe(&m, sizeof m);
  return out;
}

QByteArray buildKeyClear() {
  navlink_key_clear_t m{};
  m.version = kRecordVersion;
  uint8_t f[NAVLINK_MAX_FRAME];
  const size_t n =
      navlink_key_clear_encode(f, &m, TxSeq::next(), kGcsSys, kGcsComp);
  return QByteArray(reinterpret_cast<const char *>(f), int(n));
}

void wipe(Result *r) { crypto_wipe(r, sizeof *r); }

void wipe(QByteArray *f) {
  if (f->isEmpty())
    return;
  f->detach();
  crypto_wipe(f->data(), size_t(f->size()));
}

} // namespace KeyProvisioning
