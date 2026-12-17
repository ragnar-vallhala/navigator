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

#include "BaroLostAlert.h"
#include <QElapsedTimer>
#include <QString>
#include <QWidget>
#include <functional>

class QLabel;
class QTimer;

// A banner that appears only while the barometer-loss countdown is running (or
// the vehicle is landing because it ran out). Fed the FC's status text; it
// reads the number through alert::parseSeconds and ignores every other line.
class BaroLostBanner : public QWidget {
  Q_OBJECT
public:
  explicit BaroLostBanner(QWidget *parent = nullptr);

  // Feed one status text line.
  void onStatusText(const QString &text);
  // The link went down or closed.
  void onLinkDown();

signals:
  // The banner has something to show (true) or has nothing (false). The host
  // shows and hides the row it sits in.
  void activeChanged(bool active);

public:
  // For tests.
  QString text() const;
  bool bannerVisible() const { return m_active; }
  void tickAt(qint64 nowMs) { refresh(nowMs); }
  void setClock(std::function<qint64()> now) { m_now = std::move(now); }

private:
  void refresh(qint64 nowMs);
  qint64 now() const { return m_now(); }

  alert::BaroLostTracker m_tracker;
  bool m_active = false;
  QLabel *m_label = nullptr;
  QTimer *m_timer = nullptr;
  QElapsedTimer m_clock;
  std::function<qint64()> m_now;
};
