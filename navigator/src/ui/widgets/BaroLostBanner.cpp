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
#include "BaroLostBanner.h"

#include <QHBoxLayout>
#include <QLabel>
#include <QTimer>

BaroLostBanner::BaroLostBanner(QWidget *parent) : QWidget(parent) {
  m_clock.start();
  m_now = [this] { return m_clock.elapsed(); };
  auto *l = new QHBoxLayout(this);
  l->setContentsMargins(0, 0, 0, 0);
  m_label = new QLabel(this);
  m_label->setAlignment(Qt::AlignCenter);
  m_label->setTextFormat(Qt::PlainText);
  m_label->setWordWrap(true);
  l->addWidget(m_label);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  m_timer = new QTimer(this);
  m_timer->setInterval(250);
  connect(m_timer, &QTimer::timeout, this, [this] { refresh(now()); });
}

void BaroLostBanner::onStatusText(const QString &text) {
  if (alert::isLandingStarted(text)) {
    m_tracker.landingStarted(now());
  } else {
    const std::optional<int> s = alert::parseSeconds(text);
    if (!s)
      return;
    m_tracker.update(*s, now());
  }
  refresh(now());
  if (!m_timer->isActive())
    m_timer->start();
}

void BaroLostBanner::onLinkDown() {
  m_tracker.reset();
  refresh(now());
}

QString BaroLostBanner::text() const { return m_label->text(); }

void BaroLostBanner::refresh(qint64 nowMs) {
  const alert::BaroLostTracker::View v = m_tracker.view(nowMs);
  if (v.phase == alert::BaroLostTracker::Phase::Idle) {
    m_timer->stop();
    if (m_active) {
      m_active = false;
      emit activeChanged(false);
    }
    return;
  }
  QString bg = "#7D2B28";
  if (v.phase == alert::BaroLostTracker::Phase::Counting) {
    m_label->setText(
        tr("BAROMETER LOST: landing in %1 s unless the height-hold switch is "
           "moved out of HOLD")
            .arg(v.secondsLeft));
    if (v.secondsLeft > 3)
      bg = "#8a5a00"; // amber until the last three seconds
  } else {
    m_label->setText(tr("BAROMETER LOST: the aircraft is landing"));
  }
  m_label->setStyleSheet(QString("QLabel{background:%1;color:#ffffff;"
                                 "font-size:18px;font-weight:700;"
                                 "padding:8px 14px;border-radius:3px;}")
                             .arg(bg));
  if (!m_active) {
    m_active = true;
    emit activeChanged(true);
  }
}
