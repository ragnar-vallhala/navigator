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
//
// Shared by the SITL tests that raise the arm switch.
//
// The FC decides an arm on the switch's UP EDGE only, and a refusal latches
// until the switch goes down and up again. So a test must not raise the switch
// until the FC itself says it would accept the arm: it needs a still window and
// a baro sample first, and how long that takes depends on the engine and the
// machine. Never a fixed sleep.
//
// Use: register onFailsafeStatus as the parser's on_failsafe_status handler,
// hold the switch DOWN, then call waitFcReadyToArm() and raise it only if it
// returns an empty string.
#pragma once

#include "FailsafeStatus.h"
#include "navlink_msgs.h"

#include <QElapsedTimer>
#include <QString>
#include <QtTest>

#include <atomic>
#include <cstdint>

namespace sitltest {

// The FC's last reported FAILSAFE_STATUS.arm_refusal; -1 until one arrives.
inline std::atomic<int> g_armRefusal{-1};

inline void onFailsafeStatus(void *, const navlink_frame_hdr_t *,
                             const navlink_failsafe_status_t *m) {
  g_armRefusal.store(int(m->arm_refusal));
}

// A refusal that only means "not yet": it clears by itself once the FC has its
// still window, a baro sample, an estimate and IMU samples. Anything else
// needs an action, not time.
inline bool refusalIsNotYet(int r) {
  return r < 0 || r == NAVLINK_ARM_REFUSAL_PREFLIGHT_STARTING ||
         r == NAVLINK_ARM_REFUSAL_NO_BARO ||
         r == NAVLINK_ARM_REFUSAL_NO_INITIAL_ESTIMATE ||
         r == NAVLINK_ARM_REFUSAL_NO_IMU_SAMPLES;
}

// Wait (up to timeoutMs) for a FAILSAFE_STATUS that reports no refusal, taken
// after this call so it cannot be an old one from before the switch went down.
// Returns "" when the FC is ready, else why it is not: the refusal text the
// app shows, or that no status arrived. elapsedMs, if given, is the wait.
inline QString waitFcReadyToArm(int timeoutMs = 20000,
                                qint64 *elapsedMs = nullptr) {
  g_armRefusal.store(-1);
  QElapsedTimer t;
  t.start();
  while (t.elapsed() < timeoutMs &&
         g_armRefusal.load() != NAVLINK_ARM_REFUSAL_NONE &&
         refusalIsNotYet(g_armRefusal.load()))
    QTest::qWait(50);
  if (elapsedMs)
    *elapsedMs = t.elapsed();
  const int r = g_armRefusal.load();
  if (r == NAVLINK_ARM_REFUSAL_NONE)
    return QString();
  return QStringLiteral("the FC still refuses to arm after %1 ms: %2")
      .arg(t.elapsed())
      .arg(r < 0 ? QStringLiteral("no FAILSAFE_STATUS received")
                 : failsafe::armRefusalText(uint8_t(r)));
}

} // namespace sitltest
