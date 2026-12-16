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

// PreflightWidget.h — the preflight checklist, laid out like Mission Planner's:
// one coloured row per item with a tick box. Automatic rows show a measured
// value and tick themselves when it passes (the rules live in core/Preflight.h);
// manual rows are things only the pilot can see, ticked by hand, and the list of
// them is the user's to edit. Below the list a collapsed Settings
// section holds the vehicle's preflight limits and which switchable checks run
// (navlink PRE_* parameters): it shows the vehicle's values and writes them back
// through ParamApplier as one apply.

#include <QString>
#include <QVector>
#include <QWidget>

#include "Preflight.h"

class QCheckBox;
class QDoubleSpinBox;
class QLabel;
class QFrame;
class QHBoxLayout;
class QPushButton;
class QScrollArea;
class QSpinBox;
class QVBoxLayout;
class CollapsibleSection;

namespace params {
class ParamApplier;
class ParamService;
} // namespace params

class PreflightWidget : public QWidget {
  Q_OBJECT
public:
  explicit PreflightWidget(QWidget *parent = nullptr);

  // Show these results. Cheap to call at the render rate: nothing is touched
  // when nothing changed, and the rows are updated in place (not rebuilt) while
  // the set of checks stays the same, so a scrolled view does not jump.
  void setChecks(const QVector<preflight::Check> &checks);

  preflight::Verdict verdict() const { return m_verdict; }
  int rowCount() const { return m_rowCount; } // automatic rows

  // The pilot's own items. Saved in the settings; blank lines are dropped.
  static QStringList defaultManualItems();
  QStringList manualItems() const { return m_manualItems; }
  void setManualItems(const QStringList &items);
  // Items not ticked yet, and untick everything.
  int manualPending() const;
  void resetManual();

  // The vehicle's parameters: the settings show its values and Apply writes them.
  void setParams(params::ParamService *svc);
  // Gate Apply on the link state (the vehicle cannot take a write otherwise).
  void setConnected(bool connected);
  // The standing line about checks the vehicle runs without (empty: none shown),
  // see preflight::standingLine.
  void setDisabledLine(const QString &text);
  // While armed the vehicle refuses a write (the limits are locked): Apply is off.
  void setArmed(bool armed);

  // For tests.
  QCheckBox *manualBox(int i) const { return m_manualBoxes.value(i); }
  QCheckBox *autoBox(const QString &id) const;
  QString bannerText() const;
  QString disabledBannerText() const;
  bool disabledBannerVisible() const;
  QCheckBox *checkBox(uint16_t bit) const;
  QDoubleSpinBox *levelWarnBox() const { return m_levelWarn; }
  QDoubleSpinBox *levelFailBox() const { return m_levelFail; }
  QPushButton *applyButton() const { return m_apply; }
  QString applyToolTip() const;
  QScrollArea *scrollArea() const { return m_scroll; }
  bool settingsBusy() const { return m_busy; }
  void applyClicked() { onApply(); }

private:
  void syncFromVehicle();
  void onApply();
  void setBusy(bool busy);
  void updateApplyEnabled();
  void buildSettings(QVBoxLayout *lay);
  void buildManualRows();
  void refreshBanner();
  void editManualItems();

  params::ParamService *m_params = nullptr;
  params::ParamApplier *m_applier = nullptr;
  bool m_connected = false;
  bool m_armed = false;
  bool m_busy = false;    // a parameter apply is running
  bool m_dirty = false;   // the user edited a control since it was filled
  bool m_filling = false; // the controls are being set from code

  QLabel *m_disabledBanner = nullptr;
  CollapsibleSection *m_settings = nullptr;
  QCheckBox *m_run[5] = {nullptr, nullptr, nullptr, nullptr, nullptr};
  QDoubleSpinBox *m_levelWarn = nullptr;
  QDoubleSpinBox *m_levelFail = nullptr;
  QDoubleSpinBox *m_accWarn = nullptr;
  QDoubleSpinBox *m_accFail = nullptr;
  QDoubleSpinBox *m_still = nullptr;
  QSpinBox *m_sats = nullptr;
  QDoubleSpinBox *m_hacc = nullptr;
  QPushButton *m_apply = nullptr;
  QLabel *m_note = nullptr;

  struct Row {
    QString id;
    QFrame *frame = nullptr;
    QLabel *text = nullptr;
    QCheckBox *tick = nullptr;
  };
  void fillRow(const Row &r, const preflight::Check &c) const;

  QLabel *m_banner = nullptr;
  QScrollArea *m_scroll = nullptr;
  QVBoxLayout *m_rows = nullptr;
  QVector<Row> m_rowWidgets;
  int m_rowCount = 0;
  QString m_signature;
  QStringList m_manualItems;
  QVector<QCheckBox *> m_manualBoxes;
  QVBoxLayout *m_manualRows = nullptr;
  preflight::Verdict m_verdict = preflight::Verdict::NotReady;
};
