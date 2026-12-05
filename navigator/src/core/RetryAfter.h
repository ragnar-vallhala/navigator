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

// The Retry-After header of a 429 (too many requests) or 503 (unavailable)
// answer: the server says how long to leave it alone. Pure rules, no GUI or
// network, so they are unit tested.
//
// Only the delta-seconds form ("120") is read; the HTTP-date form is treated
// as no header, and the usual growing wait applies. A long hold is capped so
// a wrong or hostile header cannot silence the map for good.

#include <string_view>

namespace retryafter {

constexpr long long kMaxMs = 300000; // the longest hold, 5 minutes

// The hold in ms the header asks for: 0 when there is none, it is not a plain
// number of seconds, or it asks for no wait.
inline long long parseMs(std::string_view value) {
  size_t b = 0, e = value.size();
  while (b < e && (value[b] == ' ' || value[b] == '\t'))
    ++b;
  while (e > b && (value[e - 1] == ' ' || value[e - 1] == '\t' ||
                   value[e - 1] == '\r' || value[e - 1] == '\n'))
    --e;
  if (b == e || e - b > 9)
    return 0;
  long long seconds = 0;
  for (size_t i = b; i < e; ++i) {
    if (value[i] < '0' || value[i] > '9')
      return 0;
    seconds = seconds * 10 + (value[i] - '0');
  }
  const long long ms = seconds * 1000;
  return ms > kMaxMs ? kMaxMs : ms;
}

// True for the statuses whose Retry-After is honoured.
inline bool honoursRetryAfter(int httpStatus) {
  return httpStatus == 429 || httpStatus == 503;
}

} // namespace retryafter
