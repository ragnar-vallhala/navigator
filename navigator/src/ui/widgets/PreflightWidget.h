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

// PreflightWidget.h — the preflight checklist: one row per check with its
// status and the measured value, and a verdict banner on top. The rules live in
// core/Preflight.h; this only shows them.

#include <QString>
#include <QWidget>

#include "Preflight.h"

class QLabel;
class QVBoxLayout;

class PreflightWidget : public QWidget {
  Q_OBJECT
public:
  explicit PreflightWidget(QWidget *parent = nullptr);

  // Show these results. Cheap to call at the render rate: the list is rebuilt
  // only when something changed.
  void setChecks(const QVector<preflight::Check> &checks);

  preflight::Verdict verdict() const { return m_verdict; }
  int rowCount() const { return m_rowCount; }

private:
  QLabel *m_banner = nullptr;
  QVBoxLayout *m_rows = nullptr;
  int m_rowCount = 0;
  QString m_signature;
  preflight::Verdict m_verdict = preflight::Verdict::NotReady;
};
