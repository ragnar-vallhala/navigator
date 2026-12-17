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

#include <QRegularExpression>
#include <QString>
#include <QtGlobal>
#include <optional>

// The barometer-loss countdown. When the barometer fails the flight controller
// holds height for a short time, sends status text once a second, and lands
// unless the pilot moves the height-hold switch out of HOLD:
//
//   "BAROMETER LOST: landing in N s unless the height-hold switch is moved out
//    of HOLD"
//
// The wording is the only thing known so far, so it is read in ONE place,
// parseSeconds(), and only the number is taken. A NavLink field (countdown and a
// barometer cause bit) is planned to replace it; when it exists, feed
// update(seconds, now) from that and delete parseSeconds().
namespace alert {

// Seconds left from a status text line, or nothing if it is not this message.
inline std::optional<int> parseSeconds(const QString &text) {
  static const QRegularExpression re(
      QStringLiteral(
          "BAROMETER\\s+LOST\\b.*?\\blanding\\s+in\\s+(\\d+)\\s*s\\b"),
      QRegularExpression::CaseInsensitiveOption |
          QRegularExpression::DotMatchesEverythingOption);
  const QRegularExpressionMatch m = re.match(text);
  if (!m.hasMatch())
    return std::nullopt;
  bool ok = false;
  const int n = m.captured(1).toInt(&ok);
  if (!ok)
    return std::nullopt;
  return n;
}

// True for the line the flight controller sends when the landing actually
// starts: "barometer lost in height hold: landing". This is certain, where the
// countdown running out is only inferred from the messages stopping. Like
// parseSeconds, this is the one place that reads the wording.
inline bool isLandingStarted(const QString &text) {
  static const QRegularExpression re(
      QStringLiteral(
          "\\bbarometer\\s+lost\\s+in\\s+height[\\s-]*hold\\s*:\\s*landing\\b"),
      QRegularExpression::CaseInsensitiveOption);
  return re.match(text).hasMatch();
}

// What the banner should show. Pure state machine; time is passed in.
//
//  - Counting: a message arrived within kSilenceMs. Shows the last number.
//  - Landing: the messages stopped right after the countdown reached 1 or 0,
//    which is the vehicle landing. Held for kLandingMs, then cleared.
//  - Idle: nothing to show, including after the messages stop with time still
//    left (the pilot moved the switch out of HOLD).
class BaroLostTracker {
public:
  static constexpr qint64 kSilenceMs = 2500;
  static constexpr qint64 kLandingMs = 15000;

  enum class Phase { Idle, Counting, Landing };

  struct View {
    Phase phase = Phase::Idle;
    int secondsLeft = 0;
  };

  // A reading of the countdown (from the status text or, later, a field).
  void update(int secondsLeft, qint64 nowMs) {
    m_seconds = secondsLeft;
    m_lastMs = nowMs;
    m_active = true;
    m_landing = false;
  }

  // The flight controller said the landing has started: show it now, whether or
  // not a countdown was seen first (the link may have come up mid-way).
  void landingStarted(qint64 nowMs) {
    m_active = true;
    m_landing = true;
    m_landingSince = nowMs;
  }

  // Call regularly (a few times a second) and on every update.
  View view(qint64 nowMs) {
    if (!m_active)
      return {};
    if (m_landing) {
      if (nowMs - m_landingSince >= kLandingMs) {
        reset();
        return {};
      }
      return {Phase::Landing, 0};
    }
    if (nowMs - m_lastMs < kSilenceMs)
      return {Phase::Counting, m_seconds};
    if (m_seconds <= 1) {
      m_landing = true;
      m_landingSince = nowMs;
      return {Phase::Landing, 0};
    }
    reset(); // the messages stopped with time left: the pilot acted
    return {};
  }

  // The link went down: nothing is known any more.
  void reset() {
    m_active = false;
    m_landing = false;
  }

private:
  bool m_active = false;
  bool m_landing = false;
  int m_seconds = 0;
  qint64 m_lastMs = 0;
  qint64 m_landingSince = 0;
};

} // namespace alert
