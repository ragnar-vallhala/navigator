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
#include <array>
#include <cstdint>

// The wire side of key provisioning (navlink spec 11.7): build KEY_GEN and
// KEY_CLEAR, check and decode a KEY_RESULT. These three messages are USB only
// and never sealed. KEY_RESULT carries the new key K in the clear, once, so it
// is handled by exactly one path (DroneProtocol hands it to a sink, never to
// the router, the packet signals, the dissector or a log) and every buffer that
// held it is wiped. Only this file includes the key messages of the codec.
namespace KeyProvisioning {

// KEY_RESULT.status (navlink dialect enum key_status).
enum class Status : uint8_t {
  Ok = 0,
  WrongChannel = 1,
  Armed = 2,
  WindowExpired = 3,
  SessionLive = 4,
  BadVersion = 5,
  EntropyFault = 6,
  StorageFault = 7,
};

struct Result {
  uint8_t status = 0xFF;
  uint32_t keyId = 0;
  uint16_t windowLeftS = 0;
  std::array<uint8_t, 32> key{}; // non-zero only in the reply to a good KEY_GEN
};

constexpr uint8_t kRecordVersion = 1;
constexpr uint32_t kMsgidKeyResult = 14;

// True for an unsealed frame whose msgid is KEY_RESULT (no CRC check).
bool isKeyResult(const QByteArray &frame);
// Check the CRC and decode, zero-extending a truncated payload (spec 5.6).
bool parseKeyResult(const QByteArray &frame, Result *out);
// 32 bytes from the caller (the OS random source) become KEY_GEN.
QByteArray buildKeyGen(const std::array<uint8_t, 32> &gcsRandom);
QByteArray buildKeyClear();
// Overwrite a result's key and a frame's bytes.
void wipe(Result *r);
void wipe(QByteArray *frame);

} // namespace KeyProvisioning
