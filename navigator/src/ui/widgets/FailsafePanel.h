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

#include "../core/FailsafeSettings.h"

#include <QHash>
#include <QObject>
#include <QSet>
#include <QString>
#include <QWidget>

#include <optional>

class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QVBoxLayout;

namespace params {
class ParamService;
}

// Where the failsafe panel gets its values and sends its changes. The app uses
// the parameter service (ParamServiceFailsafeSource); a test uses a fake, so
// the panel is tested without a vehicle.
class FailsafeParamSource : public QObject {
  Q_OBJECT
public:
  enum class Availability {
    NoVehicle,   // no vehicle offering parameters (yet)
    Reading,     // the table is being read
    Ready,       // the table is read; settings may be present
    Unsupported, // the vehicle's table is not this build's: no known settings
  };
  using QObject::QObject;
  virtual Availability availability() const = 0;
  virtual std::optional<double> value(const QString &id) const = 0;
  virtual bool armed() const = 0;
  // Sends a write. False (with the reason) when refused here, nothing sent;
  // true means writeFinished follows.
  virtual bool set(const QString &id, double value, QString *why) = 0;

signals:
  void changed(); // some value or the availability changed
  void writeFinished(const QString &id, bool applied, const QString &text);
};

// The ParamService as a source.
class ParamServiceFailsafeSource : public FailsafeParamSource {
  Q_OBJECT
public:
  explicit ParamServiceFailsafeSource(params::ParamService *svc,
                                      QObject *parent = nullptr);
  Availability availability() const override;
  std::optional<double> value(const QString &id) const override;
  bool armed() const override;
  bool set(const QString &id, double value, QString *why) override;

private:
  params::ParamService *m_svc;
};

// The "Failsafes" panel: what the flight controller does when a link, the
// battery, the GPS or the fence goes wrong, one drop-down per event with only
// the actions the firmware allows, the events with a fixed action shown
// locked with the reason, the hold time, and a banner that says so when a
// setting is less safe than the default. The vehicle's value is always the
// truth: a refused or failed write puts the old value back.
class FailsafePanel : public QWidget {
  Q_OBJECT
public:
  explicit FailsafePanel(FailsafeParamSource *src, QWidget *parent = nullptr);

  // For tests and the app's banner: the lines of the less-safe banner, empty
  // when nothing is less safe than the default.
  QStringList bannerLines() const;

private slots:
  void refresh();
  void onActivated(int event);
  void onHoldEdited();
  void onWrite(const QString &id, bool applied, const QString &text);

private:
  void build();
  void say(const QString &text); // the result line; empty hides it

  FailsafeParamSource *m_src;
  QLabel *m_status = nullptr; // why there is nothing to set
  QLabel *m_result = nullptr; // the last write refused or failed
  QLabel *m_banner = nullptr;
  QWidget *m_table = nullptr;
  QVector<QComboBox *> m_combo;
  QVector<QLabel *> m_only; // the action as text when there is just one to pick
  QVector<QLabel *> m_note;
  QDoubleSpinBox *m_hold = nullptr;
  QLabel *m_holdNote = nullptr;
  QSet<QString> m_pending; // parameter ids with a write in flight
  bool m_filling = false;  // the controls are being set from code

  friend class TstFailsafePanel;
};
