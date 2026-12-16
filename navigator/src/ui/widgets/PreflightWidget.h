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
// manual rows are things only the pilot can see, ticked by hand. Each row opens
// a drawer under itself with its settings: whether it is required (kept on this
// computer) and, where the vehicle has them, its limits and whether it runs
// (navlink PRE_* parameters, written back through ParamApplier as one apply).

#include <QHash>
#include <QPair>
#include <QString>
#include <QStringList>
#include <QVector>
#include <QWidget>

#include "Preflight.h"

class QCheckBox;
class QDoubleSpinBox;
class QFormLayout;
class QLabel;
class QFrame;
class QHBoxLayout;
class QPushButton;
class QScrollArea;
class QSpinBox;
class QVBoxLayout;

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
  // Required items not ticked yet, and untick everything.
  int manualPending() const;
  void resetManual();

  // What does not hold "Ready" back: check ids and manual item texts.
  static QStringList defaultOptionalChecks();
  static QStringList defaultOptionalItems();
  void setCheckOptional(const QString &id, bool optional);
  void setItemOptional(const QString &item, bool optional);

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
  QCheckBox *requiredBox(const QString &id) const;
  QWidget *drawer(const QString &id) const;
  QString bannerText() const;
  QString disabledBannerText() const;
  bool disabledBannerVisible() const;
  QCheckBox *checkBox(uint16_t bit) const;
  QDoubleSpinBox *levelWarnBox() const { return m_levelWarn; }
  QDoubleSpinBox *levelFailBox() const { return m_levelFail; }
  QPushButton *applyButton() const { return m_applyButtons.value(0); }
  QString applyToolTip() const;
  QScrollArea *scrollArea() const { return m_scroll; }
  bool settingsBusy() const { return m_busy; }
  void applyClicked() { onApply(); }

private:
  void syncFromVehicle();
  void onApply();
  void setBusy(bool busy);
  void updateApplyEnabled();
  struct Row {
    QWidget *item = nullptr; // the row and its drawer
    QFrame *frame = nullptr;
    QLabel *text = nullptr;
    QCheckBox *tick = nullptr;
    QWidget *drawer = nullptr;
    QCheckBox *required = nullptr;
  };
  Row makeRow();
  Row &autoRow(const QString &id);
  void buildDrawer(const QString &id, Row &r);
  void fillRow(const Row &r, const preflight::Check &c) const;
  void createControls();
  void buildManualRows();
  void refreshChecks();
  void refreshBanner();
  // The vehicle's limits and switches are shown only once it has reported
  // them: a built-in default must not read as the vehicle's value.
  void refreshVehicleRows();

  params::ParamService *m_params = nullptr;
  params::ParamApplier *m_applier = nullptr;
  bool m_connected = false;
  bool m_armed = false;
  bool m_busy = false;    // a parameter apply is running
  bool m_dirty = false;   // the user edited a control since it was filled
  bool m_filling = false; // the controls are being set from code

  QLabel *m_disabledBanner = nullptr;
  QCheckBox *m_run[5] = {nullptr, nullptr, nullptr, nullptr, nullptr};
  QDoubleSpinBox *m_levelWarn = nullptr;
  QDoubleSpinBox *m_levelFail = nullptr;
  QDoubleSpinBox *m_accWarn = nullptr;
  QDoubleSpinBox *m_accFail = nullptr;
  QDoubleSpinBox *m_still = nullptr;
  QSpinBox *m_sats = nullptr;
  QDoubleSpinBox *m_hacc = nullptr;
  QVector<QPushButton *> m_applyButtons;
  QVector<QLabel *> m_notes;
  QVector<QPair<QFormLayout *, QWidget *>> m_vehicleRows;

  QLabel *m_banner = nullptr;
  QScrollArea *m_scroll = nullptr;
  QVBoxLayout *m_rows = nullptr;
  QHash<QString, Row> m_autoRows; // kept for life: the drawers hold controls
  QStringList m_shown;            // ids in the list, in order
  QVector<preflight::Check> m_checks; // as given, before the pilot's choice
  QStringList m_optionalChecks;
  QStringList m_optionalItems;
  int m_rowCount = 0;
  QString m_signature;
  QStringList m_openItems; // manual drawers that are open
  QStringList m_manualItems;
  QVector<QCheckBox *> m_manualBoxes;
  QVBoxLayout *m_manualRows = nullptr;
  preflight::Verdict m_verdict = preflight::Verdict::NotReady;
};
