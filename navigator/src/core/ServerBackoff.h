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

// When a whole tile server is in trouble (down, rate limiting, a dead network),
// every tile asked of it fails, and each tile backing off on its own still
// leaves the map sending a fresh burst of requests every second. After a few
// failures in a row the server as a whole waits, with the same growing wait as
// a tile (see TileRetry.h), and any success ends it at once. Pure rules, no
// GUI or network, so they are unit tested.

#include "TileRetry.h"

#include <map>
#include <string>

namespace serverbackoff {

// Failures in a row (of any tiles) before the server as a whole waits; a
// single dropped connection must not stop the map.
constexpr int kFreeFailures = 3;

class Servers {
public:
  // A transient failure of a request to `host` at `nowMs`.
  void failure(const std::string &host, long long nowMs) {
    if (m_hosts.size() > 64 && m_hosts.find(host) == m_hosts.end())
      m_hosts.clear(); // a safety valve, there are a handful of hosts
    State &s = m_hosts[host];
    // Requests that were already on their way when the wait began fail too:
    // that is the same trouble, not a longer one.
    if (nowMs < s.untilMs)
      return;
    ++s.count;
    if (s.count >= kFreeFailures)
      s.untilMs =
          nowMs + tileretry::delayMs(s.count - kFreeFailures + 1, false);
  }
  // The server asked (Retry-After) to be left alone until `untilMs`. Never
  // shortens a wait already set; the failure count is left as it is.
  void hold(const std::string &host, long long untilMs) {
    State &s = m_hosts[host];
    if (untilMs > s.untilMs)
      s.untilMs = untilMs;
    s.held = true;
  }
  // A tile of `host` arrived: the server is fine.
  void success(const std::string &host) { m_hosts.erase(host); }
  // `host` failed enough times in a row to wait and no tile of it has arrived
  // since: it counts as down until one does (a wait that has ended still counts).
  bool troubled(const std::string &host) const {
    const auto it = m_hosts.find(host);
    return it != m_hosts.end() && it->second.count >= kFreeFailures;
  }
  // `host` is not to be relied on: troubled, or it asked (Retry-After) to be
  // left alone and no tile of it has arrived since. Like troubled(), a wait
  // that has ended still counts: only an answer clears it. A hold alone is not
  // "troubled" (it uses up no free failures), but a host that says "busy, come
  // back in five minutes" is as unavailable as a dead one for that time.
  bool down(const std::string &host) const {
    const auto it = m_hosts.find(host);
    return it != m_hosts.end() &&
           (it->second.count >= kFreeFailures || it->second.held);
  }
  // The time before which nothing is asked of `host` (0 = no wait).
  long long waitUntilMs(const std::string &host) const {
    const auto it = m_hosts.find(host);
    return it == m_hosts.end() ? 0 : it->second.untilMs;
  }
  bool waiting(const std::string &host, long long nowMs) const {
    return waitUntilMs(host) > nowMs;
  }
  // The soonest end of any wait after `nowMs`; 0 = none.
  long long nextWaitEndMs(long long nowMs) const {
    long long next = 0;
    for (const auto &kv : m_hosts)
      if (kv.second.untilMs > nowMs && (next == 0 || kv.second.untilMs < next))
        next = kv.second.untilMs;
    return next;
  }
  void clear() { m_hosts.clear(); }

private:
  struct State {
    int count = 0;
    long long untilMs = 0;
    bool held = false; // a Retry-After hold was set since the last answer
  };
  std::map<std::string, State> m_hosts;
};

} // namespace serverbackoff
