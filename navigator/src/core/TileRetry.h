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

// How long a map tile that failed to load waits before it is asked for again.
// Pure rules, no GUI or network, so they are unit tested.
//
// A dropped connection fails every tile in flight on it at once, and the
// server is usually fine a moment later: such a tile is asked for again after
// a second, then after 2, 4, 8, 16 and at most 30 seconds, so a server that is
// really down or rate limiting is not hammered. A tile the server says does
// not exist (or that cannot be decoded) will not get better by asking again:
// it waits the longest time.

namespace tileretry {

constexpr long long kFirstMs = 1000; // wait after the first transient failure
constexpr long long kMaxMs = 30000;  // the longest wait, and the wait of a
                                     // failure that will not get better
constexpr int kMaxDoublings = 5;     // 1000 << 5 is past kMaxMs

// The wait after a tile's `failures`-th failure in a row (counting the one
// just seen; below 1 counts as 1). `permanent`: asking again cannot help.
inline long long delayMs(int failures, bool permanent) {
  if (permanent)
    return kMaxMs;
  const int n = failures < 1 ? 0 : failures - 1;
  const long long d = kFirstMs << (n < kMaxDoublings ? n : kMaxDoublings);
  return d < kMaxMs ? d : kMaxMs;
}

} // namespace tileretry
