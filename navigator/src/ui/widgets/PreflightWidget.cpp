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
#include "PreflightWidget.h"

#include "../core/Notify.h"
#include "CollapsibleSection.h"
#include "ParamApplier.h"
#include "ParamClient.h"
#include "ParamRoute.h"
#include "ParamService.h"
#include "PreflightSettings.h"

#include <QBrush>
#include <QCheckBox>
#include <QColor>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QScrollArea>
#include <QSettings>
#include <QSpinBox>
#include <QVBoxLayout>

namespace {

const char *const kItemsKey = "preflight/manualItems";

// Row fills. Dark enough for white text on the app's theme.
const char *fillFor(preflight::Status s) {
  switch (s) {
  case preflight::Status::Pass:
    return "#245C32";
  case preflight::Status::Warn:
    return "#6E5300";
  case preflight::Status::Fail:
    return "#7D2B28";
  case preflight::Status::Info:
    return "#2F3540";
  case preflight::Status::Unknown:
    break;
  }
  return "#434B57";
}

// One checklist row: the text on the left, the tick box on the right.
QFrame *makeRow(QWidget *parent, QLabel **text, QCheckBox **tick) {
  auto *row = new QFrame(parent);
  row->setObjectName(QStringLiteral("preflightRow"));
  auto *h = new QHBoxLayout(row);
  h->setContentsMargins(8, 3, 8, 3);
  h->setSpacing(8);
  *text = new QLabel(row);
  (*text)->setWordWrap(true);
  (*text)->setTextFormat(Qt::RichText);
  (*text)->setStyleSheet(QStringLiteral("color:white;"));
  h->addWidget(*text, 1);
  *tick = new QCheckBox(row);
  h->addWidget(*tick);
  return row;
}

void paintRow(QFrame *row, const char *fill) {
  row->setStyleSheet(QStringLiteral("QFrame#preflightRow { background: %1; "
                                    "border-radius: 3px; }")
                         .arg(QString::fromLatin1(fill)));
}

QString bannerColour(preflight::Verdict v) {
  switch (v) {
  case preflight::Verdict::Ready:
    return QStringLiteral("#2E7D32");
  case preflight::Verdict::Caution:
    return QStringLiteral("#9A6B00");
  case preflight::Verdict::NotReady:
    break;
  }
  return QStringLiteral("#A83232");
}

// The switchable checks, in the order the panel lists them.
struct SwitchableCheck {
  uint16_t bit;
  const char *label;
};
const SwitchableCheck kSwitchableChecks[5] = {
    {NAVLINK_PREFLIGHT_CHECK_LEVEL, "Craft level"},
    {NAVLINK_PREFLIGHT_CHECK_STILL, "Craft still"},
    {NAVLINK_PREFLIGHT_CHECK_BARO, "Barometer"},
    {NAVLINK_PREFLIGHT_CHECK_RC, "RC receiver"},
    {NAVLINK_PREFLIGHT_CHECK_GPS, "GPS"}};

QDoubleSpinBox *limitBox(const QString &suffix, int decimals, double step,
                         QWidget *parent) {
  auto *b = new QDoubleSpinBox(parent);
  b->setDecimals(decimals);
  b->setSingleStep(step);
  b->setSuffix(suffix);
  b->setRange(0.0, 1000.0); // the vehicle's own range replaces it
  return b;
}

} // namespace

PreflightWidget::PreflightWidget(QWidget *parent) : QWidget(parent) {
  auto *lay = new QVBoxLayout(this);
  lay->setContentsMargins(6, 6, 6, 6);
  lay->setSpacing(6);

  m_banner = new QLabel(this);
  m_banner->setAlignment(Qt::AlignCenter);
  m_banner->setMinimumHeight(30);
  lay->addWidget(m_banner);

  // Standing line while the vehicle runs without some of its checks: a pilot
  // must not read a short checklist as a full one.
  m_disabledBanner = new QLabel(this);
  m_disabledBanner->setAlignment(Qt::AlignCenter);
  m_disabledBanner->setStyleSheet(QStringLiteral(
      "QLabel { background: #5A4300; color: #FFD27A; font-weight: bold; "
      "border-radius: 4px; padding: 3px; }"));
  m_disabledBanner->setVisible(false);
  lay->addWidget(m_disabledBanner);

  auto *scroll = new QScrollArea(this);
  m_scroll = scroll;
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  // Everything scrolls together: the check rows, then the (collapsed) settings.
  auto *inner = new QWidget;
  auto *outer = new QVBoxLayout(inner);
  outer->setContentsMargins(2, 2, 2, 2);
  outer->setSpacing(8);
  auto *rowsHost = new QWidget(inner);
  m_rows = new QVBoxLayout(rowsHost);
  m_rows->setContentsMargins(0, 0, 0, 0);
  m_rows->setSpacing(2);
  m_rows->addStretch(1);
  outer->setSpacing(2);
  outer->addWidget(rowsHost);

  auto *manualHost = new QWidget(inner);
  m_manualRows = new QVBoxLayout(manualHost);
  m_manualRows->setContentsMargins(0, 0, 0, 0);
  m_manualRows->setSpacing(2);
  outer->addWidget(manualHost);

  auto *buttons = new QHBoxLayout;
  auto *reset = new QPushButton(tr("Untick all"), inner);
  auto *edit = new QPushButton(tr("Edit checklist…"), inner);
  buttons->addStretch(1);
  buttons->addWidget(reset);
  buttons->addWidget(edit);
  outer->addLayout(buttons);
  connect(reset, &QPushButton::clicked, this, [this] { resetManual(); });
  connect(edit, &QPushButton::clicked, this, [this] { editManualItems(); });

  buildSettings(outer);
  outer->addStretch(1);
  scroll->setWidget(inner);
  lay->addWidget(scroll, 1);

  setMinimumSize(200, 140);
  const QSettings st;
  m_manualItems = st.contains(QLatin1String(kItemsKey))
                      ? st.value(QLatin1String(kItemsKey)).toStringList()
                      : defaultManualItems();
  buildManualRows();
  setChecks({}); // nothing judged yet: not ready
}

void PreflightWidget::setChecks(const QVector<preflight::Check> &checks) {
  QString sig;
  for (const preflight::Check &c : checks)
    sig += c.id + QLatin1Char(':') + QString::number(int(c.status)) +
           QLatin1Char(':') + c.detail + QLatin1Char('\n');
  if (sig == m_signature && !m_signature.isEmpty())
    return;
  m_signature = sig;

  m_verdict = checks.isEmpty() ? preflight::Verdict::NotReady
                               : preflight::verdict(checks);
  refreshBanner();

  // Same checks as before, only their values moved: update the rows where they
  // are. Rebuilding them shrinks the scroll area for a moment and the view
  // would snap back to the top, away from the settings below.
  bool sameShape = checks.size() == m_rowWidgets.size();
  for (int i = 0; sameShape && i < checks.size(); ++i)
    sameShape = m_rowWidgets[i].id == checks[i].id;
  if (sameShape) {
    for (int i = 0; i < checks.size(); ++i)
      fillRow(m_rowWidgets[i], checks[i]);
    return;
  }

  // Drop the old rows (everything but the trailing stretch) and build anew.
  while (m_rows->count() > 1) {
    QLayoutItem *it = m_rows->takeAt(0);
    delete it->widget();
    delete it;
  }
  m_rowWidgets.clear();
  m_rowCount = 0;
  for (const preflight::Check &c : checks) {
    Row r;
    r.id = c.id;
    r.frame = makeRow(nullptr, &r.text, &r.tick);
    // Ticked by the measurement, never by hand.
    r.tick->setAttribute(Qt::WA_TransparentForMouseEvents);
    r.tick->setFocusPolicy(Qt::NoFocus);
    fillRow(r, c);
    m_rowWidgets.push_back(r);
    m_rows->insertWidget(m_rowCount++, r.frame);
  }
}

void PreflightWidget::fillRow(const Row &r, const preflight::Check &c) const {
  paintRow(r.frame, fillFor(c.status));
  r.tick->setChecked(c.status == preflight::Status::Pass);
  r.text->setText(QStringLiteral("<b>%1</b>%2: %3")
                      .arg(c.name.toHtmlEscaped(),
                           c.required ? QString() : QObject::tr(" (optional)"),
                           c.detail.toHtmlEscaped()));
  r.text->setToolTip(c.detail);
}

QCheckBox *PreflightWidget::autoBox(const QString &id) const {
  for (const Row &r : m_rowWidgets)
    if (r.id == id)
      return r.tick;
  return nullptr;
}

QStringList PreflightWidget::defaultManualItems() {
  return {tr("Propellers fitted and tight"), tr("Frame and arms tight"),
          tr("Battery strapped down"),       tr("Antennas secured"),
          tr("Transmitter switches set"),    tr("Flying area clear")};
}

void PreflightWidget::buildManualRows() {
  while (QLayoutItem *it = m_manualRows->takeAt(0)) {
    delete it->widget();
    delete it;
  }
  m_manualBoxes.clear();
  for (const QString &item : m_manualItems) {
    QLabel *text = nullptr;
    QCheckBox *tick = nullptr;
    QFrame *row = makeRow(nullptr, &text, &tick);
    text->setText(item.toHtmlEscaped());
    tick->setAccessibleName(item);
    paintRow(row, fillFor(preflight::Status::Fail));
    connect(tick, &QCheckBox::toggled, this, [this, row](bool on) {
      paintRow(row,
               fillFor(on ? preflight::Status::Pass : preflight::Status::Fail));
      refreshBanner();
    });
    m_manualBoxes.push_back(tick);
    m_manualRows->addWidget(row);
  }
  refreshBanner();
}

void PreflightWidget::setManualItems(const QStringList &items) {
  QStringList clean;
  for (const QString &i : items)
    if (!i.trimmed().isEmpty())
      clean << i.trimmed();
  m_manualItems = clean;
  QSettings().setValue(QLatin1String(kItemsKey), clean);
  buildManualRows();
}

int PreflightWidget::manualPending() const {
  int n = 0;
  for (const QCheckBox *b : m_manualBoxes)
    if (!b->isChecked())
      ++n;
  return n;
}

void PreflightWidget::resetManual() {
  for (QCheckBox *b : m_manualBoxes)
    b->setChecked(false);
}

// The measured verdict first; with it clear, the items still to confirm.
void PreflightWidget::refreshBanner() {
  preflight::Verdict v = m_verdict;
  QString text = preflight::verdictText(v);
  const int pending = manualPending();
  if (v != preflight::Verdict::NotReady && pending > 0) {
    v = preflight::Verdict::Caution;
    text = pending == 1 ? tr("Confirm 1 checklist item")
                        : tr("Confirm %1 checklist items").arg(pending);
  }
  m_banner->setText(text);
  m_banner->setStyleSheet(
      QStringLiteral(
          "QLabel { background: %1; color: white; font-weight: bold; "
          "border-radius: 4px; padding: 4px; }")
          .arg(bannerColour(v)));
}

QString PreflightWidget::bannerText() const { return m_banner->text(); }

void PreflightWidget::editManualItems() {
  QDialog d(this);
  d.setWindowTitle(tr("Edit checklist"));
  auto *lay = new QVBoxLayout(&d);
  lay->addWidget(new QLabel(tr("Your own items, one per line."), &d));
  auto *edit = new QPlainTextEdit(m_manualItems.join(QLatin1Char('\n')), &d);
  lay->addWidget(edit);
  auto *bb =
      new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel |
                               QDialogButtonBox::RestoreDefaults,
                           &d);
  lay->addWidget(bb);
  connect(bb, &QDialogButtonBox::accepted, &d, &QDialog::accept);
  connect(bb, &QDialogButtonBox::rejected, &d, &QDialog::reject);
  connect(bb->button(QDialogButtonBox::RestoreDefaults), &QPushButton::clicked,
          edit, [edit] {
            edit->setPlainText(defaultManualItems().join(QLatin1Char('\n')));
          });
  d.resize(360, 300);
  if (d.exec() == QDialog::Accepted)
    setManualItems(edit->toPlainText().split(QLatin1Char('\n')));
}

void PreflightWidget::buildSettings(QVBoxLayout *lay) {
  m_settings = new CollapsibleSection(tr("Settings"), this);
  auto *body = new QWidget;
  auto *form = new QFormLayout(body);
  form->setContentsMargins(6, 4, 6, 6);

  m_note = new QLabel(body);
  m_note->setWordWrap(true);
  m_note->setStyleSheet(QStringLiteral("color:#9AA4B2;"));
  form->addRow(m_note);

  auto *runs = new QWidget(body);
  auto *rl = new QVBoxLayout(runs);
  rl->setContentsMargins(0, 0, 0, 0);
  rl->setSpacing(2);
  for (int i = 0; i < 5; ++i) {
    m_run[i] = new QCheckBox(tr(kSwitchableChecks[i].label), runs);
    m_run[i]->setChecked(true);
    m_run[i]->setToolTip(
        tr("Off: the vehicle does not run this check before an arm"));
    rl->addWidget(m_run[i]);
  }
  auto *fixed = new QLabel(tr("Always run: telemetry link, vehicle state, IMU, "
                              "battery, FC arm permission"),
                           runs);
  fixed->setWordWrap(true);
  fixed->setStyleSheet(QStringLiteral("color:#7A8594;"));
  rl->addWidget(fixed);
  form->addRow(tr("Run checks"), runs);

  m_levelWarn = limitBox(QStringLiteral(" °"), 1, 0.5, body);
  m_levelFail = limitBox(QStringLiteral(" °"), 1, 0.5, body);
  m_accWarn = limitBox(QStringLiteral(" m/s²"), 2, 0.1, body);
  m_accFail = limitBox(QStringLiteral(" m/s²"), 2, 0.1, body);
  m_still = limitBox(QStringLiteral(" °/s"), 2, 0.1, body);
  m_hacc = limitBox(QStringLiteral(" m"), 1, 0.5, body);
  m_sats = new QSpinBox(body);
  m_sats->setRange(0, 100);
  form->addRow(tr("Level: warn above"), m_levelWarn);
  form->addRow(tr("Level: refuse above"), m_levelFail);
  form->addRow(tr("Accel off 1 g: warn above"), m_accWarn);
  form->addRow(tr("Accel off 1 g: refuse above"), m_accFail);
  form->addRow(tr("Still: gyro rate below"), m_still);
  form->addRow(tr("GPS: satellites at least"), m_sats);
  form->addRow(tr("GPS: accuracy within"), m_hacc);

  m_apply = new QPushButton(tr("Apply to vehicle"), body);
  form->addRow(m_apply);

  m_settings->setContentWidget(body);
  m_settings->setExpanded(false);
  lay->addWidget(m_settings);

  // Until a vehicle reports its own, show the defaults the checks use.
  {
    const preflight::Limits d;
    m_filling = true;
    m_levelWarn->setValue(d.levelWarnDeg);
    m_levelFail->setValue(d.levelFailDeg);
    m_accWarn->setValue(d.accWarnMs2);
    m_accFail->setValue(d.accFailMs2);
    m_still->setValue(d.stillDps);
    m_sats->setValue(d.gpsMinSats);
    m_hacc->setValue(d.gpsMaxHAccM);
    m_filling = false;
  }

  const auto edited = [this] {
    if (!m_filling)
      m_dirty = true;
  };
  for (QCheckBox *c : m_run)
    connect(c, &QCheckBox::toggled, this, edited);
  for (QDoubleSpinBox *b :
       {m_levelWarn, m_levelFail, m_accWarn, m_accFail, m_still, m_hacc})
    connect(b, &QDoubleSpinBox::valueChanged, this, edited);
  connect(m_sats, &QSpinBox::valueChanged, this, edited);
  connect(m_apply, &QPushButton::clicked, this, [this] { onApply(); });
  m_note->setText(tr("Connect to a vehicle to change these."));
  updateApplyEnabled();
}

void PreflightWidget::setParams(params::ParamService *svc) {
  m_params = svc;
  m_applier = new params::ParamApplier(svc, this);
  connect(svc, &params::ParamService::changed, this,
          &PreflightWidget::syncFromVehicle);
  connect(m_applier, &params::ParamApplier::finished, this,
          [this](const params::ParamApplier::Result &r) {
            setBusy(false);
            if (r.ok) {
              Notify::ok(this, tr("Preflight settings applied"));
              m_dirty = false;
              syncFromVehicle();
            } else if (r.unknown) {
              Notify::warn(
                  this, tr("Lost the link while applying: the vehicle may or "
                           "may not have taken the preflight settings"));
            } else {
              Notify::error(
                  this, tr("Preflight settings not applied: %1").arg(r.text));
            }
          });
  syncFromVehicle();
}

void PreflightWidget::setConnected(bool connected) {
  if (connected && !m_connected)
    resetManual(); // a new link may be a new craft
  m_connected = connected;
  updateApplyEnabled();
}

void PreflightWidget::updateApplyEnabled() {
  m_apply->setEnabled(m_connected && !m_busy && !m_armed);
  m_apply->setToolTip(m_armed ? tr("Locked while armed") : QString());
}

void PreflightWidget::setArmed(bool armed) {
  if (armed == m_armed)
    return;
  if (!armed)
    resetManual(); // the flight is over: check again before the next
  m_armed = armed;
  updateApplyEnabled();
}

QString PreflightWidget::applyToolTip() const { return m_apply->toolTip(); }

void PreflightWidget::setBusy(bool busy) {
  m_busy = busy;
  for (QWidget *w :
       {static_cast<QWidget *>(m_levelWarn),
        static_cast<QWidget *>(m_levelFail), static_cast<QWidget *>(m_accWarn),
        static_cast<QWidget *>(m_accFail), static_cast<QWidget *>(m_still),
        static_cast<QWidget *>(m_hacc), static_cast<QWidget *>(m_sats)})
    w->setEnabled(!busy);
  for (QCheckBox *c : m_run)
    c->setEnabled(!busy);
  updateApplyEnabled();
}

// With the table ready the controls show the vehicle's values and take their
// ranges from the catalog; an edit of the user's is not overwritten.
void PreflightWidget::syncFromVehicle() {
  if (!m_params || m_busy)
    return;
  const bool ready =
      params::routeFor(m_params->client().state()) == params::Route::Params;
  m_note->setText(
      ready
          ? tr("The vehicle's own preflight limits. A check switched off here "
               "is not run before an arm.")
          : tr("Connect to a vehicle with parameters to change these."));
  if (!ready)
    return;
  const auto &cat = m_params->catalog();
  const auto &cl = m_params->client();
  const preflight::ValueFn get =
      [&](const QString &id) -> std::optional<double> {
    if (const auto *v = cl.value(id); v && v->have)
      return v->v;
    return std::nullopt;
  };
  m_filling = true;
  const auto range = [&](const QString &id, QDoubleSpinBox *b) {
    if (const params::Entry *e = cat.byId(id))
      b->setRange(e->min, e->max);
  };
  range(preflight::pid::kLevelWarn, m_levelWarn);
  range(preflight::pid::kLevelFail, m_levelFail);
  range(preflight::pid::kAccWarn, m_accWarn);
  range(preflight::pid::kAccFail, m_accFail);
  range(preflight::pid::kStillDps, m_still);
  range(preflight::pid::kGpsHAcc, m_hacc);
  if (const params::Entry *e = cat.byId(preflight::pid::kGpsSats))
    m_sats->setRange(int(e->min), int(e->max));
  if (!m_dirty) {
    const preflight::Limits l = preflight::limitsFrom(get);
    m_levelWarn->setValue(l.levelWarnDeg);
    m_levelFail->setValue(l.levelFailDeg);
    m_accWarn->setValue(l.accWarnMs2);
    m_accFail->setValue(l.accFailMs2);
    m_still->setValue(l.stillDps);
    m_sats->setValue(l.gpsMinSats);
    m_hacc->setValue(l.gpsMaxHAccM);
    const uint16_t on = preflight::enabledFrom(get);
    for (int i = 0; i < 5; ++i)
      m_run[i]->setChecked((on & kSwitchableChecks[i].bit) != 0);
  }
  m_filling = false;
}

void PreflightWidget::onApply() {
  if (!m_params || !m_applier || m_armed)
    return; // the vehicle refuses a write while armed
  switch (params::routeFor(m_params->client().state())) {
  case params::Route::Params:
    break;
  case params::Route::NotReady:
    Notify::warn(this, tr("The vehicle's parameters are not loaded yet — try "
                          "again in a moment"));
    return;
  case params::Route::Legacy:
    Notify::warn(this, tr("This vehicle's firmware has no preflight settings"));
    return;
  }
  preflight::Limits l;
  l.levelWarnDeg = m_levelWarn->value();
  l.levelFailDeg = m_levelFail->value();
  l.accWarnMs2 = m_accWarn->value();
  l.accFailMs2 = m_accFail->value();
  l.stillDps = m_still->value();
  l.gpsMinSats = m_sats->value();
  l.gpsMaxHAccM = m_hacc->value();
  if (const QString bad = preflight::validate(l); !bad.isEmpty()) {
    Notify::warn(this, tr("Preflight settings not applied: %1").arg(bad));
    return;
  }
  uint16_t on = 0;
  for (int i = 0; i < 5; ++i)
    if (m_run[i]->isChecked())
      on |= kSwitchableChecks[i].bit;
  QVector<params::ParamApplier::Item> items;
  for (const auto &p : preflight::toValues(l, on))
    items.push_back({p.first, p.second});
  QString why;
  if (!m_applier->apply(items, &why)) {
    Notify::warn(this, tr("Preflight settings not applied: %1").arg(why));
    return;
  }
  setBusy(true);
}

void PreflightWidget::setDisabledLine(const QString &t) {
  m_disabledBanner->setText(t);
  m_disabledBanner->setVisible(!t.isEmpty());
}

QString PreflightWidget::disabledBannerText() const {
  return m_disabledBanner->text();
}
bool PreflightWidget::disabledBannerVisible() const {
  return !m_disabledBanner->isHidden();
}

QCheckBox *PreflightWidget::checkBox(uint16_t bit) const {
  for (int i = 0; i < 5; ++i)
    if (kSwitchableChecks[i].bit == bit)
      return m_run[i];
  return nullptr;
}
