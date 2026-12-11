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
#include "PropAudio.h"

#ifdef HAVE_PULSE_SIMPLE
#include <pulse/error.h>
#include <pulse/simple.h>
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>

namespace {
constexpr int kRate = 44100;
constexpr int kFrames = 441;         // ~10 ms per write (paces the loop)
int64_t nowMs() {
  using namespace std::chrono;
  return duration_cast<milliseconds>(steady_clock::now().time_since_epoch())
      .count();
}
} // namespace

PropAudio::PropAudio() {
  for (auto &o : omega_)
    o.store(0.0f, std::memory_order_relaxed);
  alive_.store(true, std::memory_order_release);
  thread_ = std::thread([this] { run(); });
}

PropAudio::~PropAudio() {
  alive_.store(false, std::memory_order_release);
  if (thread_.joinable())
    thread_.join();
}

void PropAudio::setEnabled(bool on) {
  enabled_.store(on, std::memory_order_release);
}

void PropAudio::setMotors(const std::array<float, 4> &w) {
  for (int i = 0; i < 4; ++i)
    omega_[i].store(w[i], std::memory_order_relaxed);
  lastSetMs_.store(nowMs(), std::memory_order_release);
}

void PropAudio::silence() {
  for (auto &o : omega_)
    o.store(0.0f, std::memory_order_relaxed);
  lastSetMs_.store(0, std::memory_order_release); // ancient => stale => silent
}

void PropAudio::run() {
#ifdef HAVE_PULSE_SIMPLE
  pa_simple *s = nullptr;
  double phase[4] = {0, 0, 0, 0};
  float master = 0.0f;       // smoothed master gain (anti-click)
  uint32_t rng = 0x1234567u; // cheap LCG for the noise floor
  int16_t buf[kFrames];
  int64_t silentSince = nowMs(); // when the target gain last became zero

  while (alive_.load(std::memory_order_acquire)) {
    const bool on = enabled_.load(std::memory_order_acquire);
    const int64_t tNow = nowMs();
    const int64_t age = tNow - lastSetMs_.load(std::memory_order_acquire);
    float wNow[4];
    for (int i = 0; i < 4; ++i)
      wNow[i] = std::max(0.0f, omega_[i].load(std::memory_order_relaxed));
    const float tg = propaudio::targetGain(
        {wNow[0], wNow[1], wNow[2], wNow[3]}, age);
    if (tg > 0.0f)
      silentSince = tNow;
    if (!propaudio::streamWanted(on, tNow - silentSince)) {
      // Release the device while muted so we don't hold an audio sink idle.
      if (s) {
        pa_simple_free(s);
        s = nullptr;
        master = 0.0f;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
      continue;
    }
    if (!s) {
      pa_sample_spec ss;
      ss.format = PA_SAMPLE_S16LE;
      ss.rate = kRate;
      ss.channels = 1;
      // Small server-side buffer: whatever is queued keeps playing after we
      // stop writing, so a default multi-second buffer would drone on.
      pa_buffer_attr attr;
      attr.maxlength = static_cast<uint32_t>(-1);
      attr.tlength = kRate / 10 * 2; // ~100 ms of S16 mono
      attr.prebuf = static_cast<uint32_t>(-1);
      attr.minreq = static_cast<uint32_t>(-1);
      attr.fragsize = static_cast<uint32_t>(-1);
      s = pa_simple_new(nullptr, "Vayu GCS", PA_STREAM_PLAYBACK, nullptr,
                        "props", &ss, nullptr, &attr, nullptr);
      if (!s) {
        std::this_thread::sleep_for(std::chrono::milliseconds(250));
        continue;
      }
    }

    // A stale feed plays as zero rpm so the props spool down and stop.
    float w[4];
    float wmax = 0.0f;
    for (int i = 0; i < 4; ++i) {
      w[i] = age > propaudio::kStaleMs ? 0.0f : wNow[i];
      wmax = std::max(wmax, w[i]);
    }
    const float targetGain = tg;

    for (int f = 0; f < kFrames; ++f) {
      master += (targetGain - master) * 0.0008f; // ~28 ms time constant
      float v = 0.0f;
      for (int i = 0; i < 4; ++i) {
        // Blade-pass frequency: 2 blades => 2 rev/s = omega/pi [Hz].
        const double hz = static_cast<double>(w[i]) / M_PI;
        phase[i] += 2.0 * M_PI * hz / kRate;
        if (phase[i] > 2.0 * M_PI)
          phase[i] -= 2.0 * M_PI;
        const float wgt = w[i] / (wmax + 1e-3f); // faster motor = louder
        v += static_cast<float>(std::sin(phase[i]) +
                                0.4 * std::sin(2.0 * phase[i])) *
             wgt;
      }
      v *= 0.22f;
      // Broadband whoosh.
      rng = rng * 1664525u + 1013904223u;
      const float noise = (static_cast<int>(rng >> 9) / 4194304.0f) - 1.0f;
      v += noise * 0.18f;

      float out = v * master;
      out = std::clamp(out, -1.0f, 1.0f);
      buf[f] = static_cast<int16_t>(out * 28000.0f);
    }
    pa_simple_write(s, buf, sizeof(buf), nullptr); // blocks => real-time pace
  }
  if (s)
    pa_simple_free(s);
#else
  while (alive_.load(std::memory_order_acquire))
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
#endif
}

int   throwaway_badly_formatted (int a,int b){return a+b;}
