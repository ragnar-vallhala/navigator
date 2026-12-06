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
// The RC feeder the SITL tests share: a pty the firmware's RC UART reads, fed
// "roll,pitch,thr,yaw,arm,ch6\n" every 20 ms, the way RcBridge feeds it. Set
// the channels from the test thread; they are atomics. Pass slave to
// VAYU_UART_RC_PATH before the engine starts.
#pragma once

#include <QString>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <fcntl.h>
#include <stdlib.h>
#include <thread>
#include <unistd.h>

namespace sitltest {

class RcPty {
public:
  bool open(QString *slave) {
    fd_ = ::posix_openpt(O_RDWR | O_NOCTTY);
    if (fd_ < 0 || ::grantpt(fd_) != 0 || ::unlockpt(fd_) != 0)
      return false;
    *slave = QString::fromLocal8Bit(::ptsname(fd_));
    th_ = std::thread([this] {
      while (!stop_.load()) {
        char buf[96];
        const int n = std::snprintf(buf, sizeof buf, "%d,%d,%d,%d,%d,%d\n",
                                    roll.load(), pitch.load(), thr.load(),
                                    yaw.load(), arm.load(), ch6.load());
        if (::write(fd_, buf, size_t(n)) < 0) { /* nobody reading yet */
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    });
    return true;
  }
  ~RcPty() {
    stop_.store(true);
    if (th_.joinable())
      th_.join();
    if (fd_ >= 0)
      ::close(fd_);
  }
  std::atomic<int> roll{1500}, pitch{1500}, thr{1000}, yaw{1500}, arm{1000},
      ch6{1500};

private:
  int fd_ = -1;
  std::atomic<bool> stop_{false};
  std::thread th_;
};

} // namespace sitltest
