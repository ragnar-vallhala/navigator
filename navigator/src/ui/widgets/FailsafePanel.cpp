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
#include "FailsafePanel.h"

#include "ParamService.h"

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QLabel>
#include <QVBoxLayout>

#include <cmath>

using failsafe::FsRow;
using failsafe::FsSettings;

// ---------------------------------------------------------------------------
// ParamServiceFailsafeSource
// ---------------------------------------------------------------------------

ParamServiceFailsafeSource::ParamServiceFailsafeSource(
    params::ParamService *svc, QObject *parent)
    : FailsafeParamSource(parent), m_svc(svc) {
  connect(m_svc, &params::ParamService::changed, this,
          &FailsafeParamSource::changed);
  connect(m_svc, &params::ParamService::writeFinished, this,
          [this](const params::Client::WriteEvent &e) {
            if (e.op != params::Client::Op::Set)
              return;
            emit writeFinished(
                e.id, e.outcome == params::Client::Outcome::Applied, e.text);
          });
}

FailsafeParamSource::Availability
ParamServiceFailsafeSource::availability() const {
  using S = params::Client::State;
  switch (m_svc->client().state()) {
  case S::NoCaps:
    return Availability::NoVehicle;
  case S::Ready:
    return Availability::Ready;
  case S::Mismatch:
    return Availability::Unsupported;
  default:
    return Availability::Reading;
  }
}

std::optional<double>
ParamServiceFailsafeSource::value(const QString &id) const {
  if (availability() != Availability::Ready)
    return std::nullopt;
  const params::Client::Value *v = m_svc->client().value(id);
  if (!v || !v->have)
    return std::nullopt;
  return v->v;
}

bool ParamServiceFailsafeSource::armed() const { return m_svc->armed(); }

bool ParamServiceFailsafeSource::set(const QString &id, double value,
                                     QString *why) {
  return m_svc->set(id, value, why);
}

// ---------------------------------------------------------------------------
// FailsafePanel
// ---------------------------------------------------------------------------

FailsafePanel::FailsafePanel(FailsafeParamSource *src, QWidget *parent)
    : QWidget(parent), m_src(src) {
  setObjectName(QStringLiteral("failsafePanel"));
  build();
  connect(m_src, &FailsafeParamSource::changed, this, &FailsafePanel::refresh);
  connect(m_src, &FailsafeParamSource::writeFinished, this,
          &FailsafePanel::onWrite);
  refresh();
}

void FailsafePanel::build() {
  auto *lay = new QVBoxLayout(this);

  m_status = new QLabel(this);
  m_status->setObjectName(QStringLiteral("failsafeStatus"));
  m_status->setWordWrap(true);
  lay->addWidget(m_status);

  m_banner = new QLabel(this);
  m_banner->setObjectName(QStringLiteral("failsafeBanner"));
  m_banner->setWordWrap(true);
  m_banner->setStyleSheet(
      QStringLiteral("QLabel#failsafeBanner { font-weight: bold; }"));
  lay->addWidget(m_banner);

  m_table = new QWidget(this);
  auto *grid = new QGridLayout(m_table);
  grid->setContentsMargins(0, 0, 0, 0);
  int row = 0;
  const auto &events = failsafe::fsEvents();
  for (int i = 0; i < events.size(); ++i, ++row) {
    grid->addWidget(new QLabel(QString::fromLatin1(events[i].label), m_table),
                    row, 0);
    auto *c = new QComboBox(m_table);
    c->setObjectName(QStringLiteral("failsafeAction%1").arg(i));
    c->setSizeAdjustPolicy(QComboBox::AdjustToContents);
    connect(c, &QComboBox::activated, this, [this, i] { onActivated(i); });
    grid->addWidget(c, row, 1);
    m_combo << c;
    // With one action to pick there is nothing to choose: shown as a label.
    auto *one = new QLabel(m_table);
    one->setObjectName(QStringLiteral("failsafeOnly%1").arg(i));
    one->setVisible(false);
    grid->addWidget(one, row, 1);
    m_only << one;
    auto *n = new QLabel(m_table);
    n->setWordWrap(true);
    grid->addWidget(n, row, 2);
    m_note << n;
  }
  // The events whose action is fixed: nothing to set, shown locked with why.
  for (const failsafe::FsFixedInfo &f : failsafe::fsFixedEvents()) {
    grid->addWidget(new QLabel(QString::fromLatin1(f.label), m_table), row, 0);
    auto *v = new QLabel(failsafe::fsActionText(f.action), m_table);
    v->setEnabled(false);
    grid->addWidget(v, row, 1);
    auto *n = new QLabel(
        QStringLiteral("fixed: %1").arg(QString::fromLatin1(f.reason)),
        m_table);
    n->setWordWrap(true);
    grid->addWidget(n, row, 2);
    ++row;
  }
  grid->addWidget(new QLabel(QStringLiteral("Hold time"), m_table), row, 0);
  m_hold = new QDoubleSpinBox(m_table);
  m_hold->setObjectName(QStringLiteral("failsafeHold"));
  m_hold->setRange(failsafe::kHoldMinS, failsafe::kHoldMaxS);
  m_hold->setDecimals(0);
  m_hold->setSuffix(QStringLiteral(" s"));
  connect(m_hold, &QDoubleSpinBox::editingFinished, this,
          &FailsafePanel::onHoldEdited);
  grid->addWidget(m_hold, row, 1);
  m_holdNote = new QLabel(
      QStringLiteral("how long a hold lasts before landing"), m_table);
  m_holdNote->setWordWrap(true);
  grid->addWidget(m_holdNote, row, 2);
  grid->setColumnStretch(2, 1);
  lay->addWidget(m_table);

  m_result = new QLabel(this);
  m_result->setObjectName(QStringLiteral("failsafeResult"));
  m_result->setWordWrap(true);
  lay->addWidget(m_result);
  lay->addStretch(1);
}

QStringList FailsafePanel::bannerLines() const {
  return failsafe::fsBannerLines(failsafe::fsReadSettings(
      [this](const QString &id) { return m_src->value(id); }));
}

void FailsafePanel::say(const QString &text) {
  m_result->setText(text);
  m_result->setVisible(!text.isEmpty());
}

void FailsafePanel::refresh() {
  using A = FailsafeParamSource::Availability;
  const FsSettings s = failsafe::fsReadSettings(
      [this](const QString &id) { return m_src->value(id); });
  const A av = m_src->availability();
  QString status;
  if (av == A::NoVehicle)
    status = QStringLiteral("Connect a vehicle to see its failsafe settings.");
  else if (av == A::Reading)
    status = QStringLiteral("Reading the vehicle's parameters...");
  else if (av == A::Unsupported || !s.supported)
    status =
        QStringLiteral("This flight controller has no configurable failsafes.");
  m_status->setText(status);
  m_status->setVisible(!status.isEmpty());
  m_table->setVisible(status.isEmpty());

  const QStringList lines =
      status.isEmpty() ? failsafe::fsBannerLines(s) : QStringList();
  m_banner->setText(lines.isEmpty()
                        ? QString()
                        : QStringLiteral("Less safe than the default:\n- ") +
                              lines.join(QStringLiteral("\n- ")));
  m_banner->setVisible(!lines.isEmpty());
  if (!status.isEmpty()) {
    // Nothing is known: a write that was in flight has no answer to wait for,
    // and its pick must not outlive a disconnect or a re-read of the table.
    m_pending.clear();
    return;
  }

  const bool armed = m_src->armed();
  const auto &events = failsafe::fsEvents();
  m_filling = true;
  for (int i = 0; i < events.size() && i < s.rows.size(); ++i) {
    const FsRow &r = s.rows[i];
    QComboBox *c = m_combo[i];
    const QString id = QString::fromLatin1(events[i].actParam);
    if (!m_pending.contains(id)) { // a write in flight keeps what was picked
      c->clear();
      for (uint8_t a : r.choices)
        c->addItem(failsafe::fsActionText(a), int(a));
      if (r.known) {
        int at = c->findData(int(r.action));
        if (at < 0) { // a value the firmware does not allow: shown as it is
          c->addItem(failsafe::fsActionText(r.action), int(r.action));
          at = c->count() - 1;
        }
        c->setCurrentIndex(at);
      }
    }
    const QString locked = failsafe::fsRowLockedReason(r, armed);
    c->setEnabled(!r.inert && locked.isEmpty());
    const bool onlyChoice =
        r.known && r.choices.size() == 1 && r.choices.first() == r.action;
    c->setVisible(!onlyChoice);
    m_only[i]->setVisible(onlyChoice);
    m_only[i]->setText(failsafe::fsActionText(r.action));
    m_only[i]->setEnabled(c->isEnabled());
    QStringList note;
    if (r.inert)
      note << QString::fromLatin1(events[i].inertReason);
    else if (!locked.isEmpty())
      note << locked;
    if (r.notAllowed)
      note << QStringLiteral("not an action the flight controller allows");
    if (r.lessSafe)
      note << QStringLiteral("less safe than the default (%1)")
                  .arg(failsafe::fsActionText(events[i].defaultAction));
    m_note[i]->setText(note.join(QStringLiteral("; ")));
  }
  const bool inRange = s.haveHold && s.holdS >= failsafe::kHoldMinS &&
                       s.holdS <= failsafe::kHoldMaxS;
  if (!m_pending.contains(QString::fromLatin1(failsafe::kHoldParam)) && inRange)
    m_hold->setValue(s.holdS);
  m_hold->setEnabled(inRange && !armed);
  m_holdNote->setText(
      !s.haveHold ? QStringLiteral("not read from the vehicle yet")
      : !inRange  ? QStringLiteral("the vehicle holds %1 s, outside %2 to %3 s")
                       .arg(s.holdS)
                       .arg(failsafe::kHoldMinS)
                       .arg(failsafe::kHoldMaxS)
      : armed ? QStringLiteral("locked while armed")
              : QStringLiteral("how long a hold lasts before landing"));
  m_filling = false;
}

void FailsafePanel::onActivated(int event) {
  if (m_filling)
    return;
  const auto &events = failsafe::fsEvents();
  if (event < 0 || event >= events.size())
    return;
  const QVariant d = m_combo[event]->currentData();
  if (!d.isValid())
    return;
  const QString id = QString::fromLatin1(events[event].actParam);
  QString why;
  say(QString());
  if (!m_src->set(id, d.toInt(), &why)) {
    say(QStringLiteral("%1 not changed: %2")
            .arg(QString::fromLatin1(events[event].label), why));
    refresh(); // the vehicle's value is the truth
    return;
  }
  m_pending.insert(id);
}

void FailsafePanel::onHoldEdited() {
  if (m_filling)
    return;
  const QString id = QString::fromLatin1(failsafe::kHoldParam);
  const auto now = m_src->value(id);
  if (!now || std::fabs(*now - m_hold->value()) < 0.5 || m_pending.contains(id))
    return;
  QString why;
  say(QString());
  if (!m_src->set(id, m_hold->value(), &why)) {
    say(QStringLiteral("Hold time not changed: %1").arg(why));
    refresh();
    return;
  }
  m_pending.insert(id);
}

void FailsafePanel::onWrite(const QString &id, bool applied,
                            const QString &text) {
  // A failed write of one of these settings is said whoever sent it, and also
  // after a disconnect has already forgotten the pick.
  bool ours = m_pending.remove(id);
  ours = ours || id == QLatin1String(failsafe::kHoldParam);
  for (const failsafe::FsEventInfo &e : failsafe::fsEvents())
    ours = ours || id == QLatin1String(e.actParam);
  if (!ours)
    return;
  if (!applied) {
    const auto &events = failsafe::fsEvents();
    QString what = id == QLatin1String(failsafe::kHoldParam)
                       ? QStringLiteral("Hold time")
                       : id;
    for (const failsafe::FsEventInfo &e : events)
      if (id == QLatin1String(e.actParam))
        what = QString::fromLatin1(e.label);
    say(QStringLiteral("%1 not changed: %2").arg(what, text));
  }
  refresh(); // applied or not, show what the vehicle holds now
}
