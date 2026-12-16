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
#include "ParamApplier.h"
#include "ParamClient.h"
#include "ParamRoute.h"
#include "ParamService.h"
#include "PreflightSettings.h"

#include <QBrush>
#include <QCheckBox>
#include <QColor>
#include <QEvent>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QFrame>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QLabel>
#include <QLineEdit>
#include <QMouseEvent>
#include <QPushButton>
#include <QScrollArea>
#include <QSettings>
#include <QSpinBox>
#include <QToolButton>
#include <QVBoxLayout>

namespace {

const char *const kItemsKey = "preflight/manualItems";
const char *const kOptionalChecksKey = "preflight/optionalChecks";
const char *const kOptionalItemsKey = "preflight/optionalItems";

QStringList stored(const char *key, const QStringList &fallback) {
  const QSettings st;
  return st.contains(QLatin1String(key))
             ? st.value(QLatin1String(key)).toStringList()
             : fallback;
}

// A click on the row (not on its tick box) opens or closes its drawer.
class RowClicks : public QObject {
public:
  RowClicks(QToolButton *toggle, QObject *parent)
      : QObject(parent), m_toggle(toggle) {}
  bool eventFilter(QObject *o, QEvent *e) override {
    if (e->type() == QEvent::MouseButtonRelease &&
        static_cast<QMouseEvent *>(e)->button() == Qt::LeftButton) {
      m_toggle->click();
      return true;
    }
    return QObject::eventFilter(o, e);
  }

private:
  QToolButton *m_toggle;
};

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
  const char *id;
};
const SwitchableCheck kSwitchableChecks[5] = {
    {NAVLINK_PREFLIGHT_CHECK_LEVEL, "level"},
    {NAVLINK_PREFLIGHT_CHECK_STILL, "still"},
    {NAVLINK_PREFLIGHT_CHECK_BARO, "baro"},
    {NAVLINK_PREFLIGHT_CHECK_RC, "rc"},
    {NAVLINK_PREFLIGHT_CHECK_GPS, "gps"}};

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
  createControls();
  m_optionalChecks = stored(kOptionalChecksKey, defaultOptionalChecks());
  m_optionalItems = stored(kOptionalItemsKey, defaultOptionalItems());

  auto *rowsHost = new QWidget(inner);
  m_rows = new QVBoxLayout(rowsHost);
  m_rows->setContentsMargins(0, 0, 0, 0);
  m_rows->setSpacing(2);
  outer->setSpacing(2);
  outer->addWidget(rowsHost);
  // Every known check has its row from the start: the drawers hold the
  // controls that show the vehicle's values.
  for (const char *id : {"link", "state", "imu", "level", "still", "baro",
                         "battery", "rc", "gps", "fcarm", "failsafe"})
    autoRow(QString::fromLatin1(id));

  auto *manualHost = new QWidget(inner);
  m_manualRows = new QVBoxLayout(manualHost);
  m_manualRows->setContentsMargins(0, 0, 0, 0);
  m_manualRows->setSpacing(2);
  outer->addWidget(manualHost);

  auto *buttons = new QHBoxLayout;
  auto *reset = new QPushButton(tr("Untick all"), inner);
  auto *add = new QPushButton(tr("Add item…"), inner);
  buttons->addStretch(1);
  buttons->addWidget(reset);
  buttons->addWidget(add);
  outer->addLayout(buttons);
  connect(reset, &QPushButton::clicked, this, [this] { resetManual(); });
  connect(add, &QPushButton::clicked, this, [this] {
    const QString item = QInputDialog::getText(this, tr("Add checklist item"),
                                               tr("What to check:"));
    if (!item.trimmed().isEmpty())
      setManualItems(m_manualItems + QStringList{item});
  });
  outer->addStretch(1);
  scroll->setWidget(inner);
  lay->addWidget(scroll, 1);

  setMinimumSize(200, 140);
  m_manualItems = stored(kItemsKey, defaultManualItems());
  refreshVehicleRows();
  updateApplyEnabled();
  buildManualRows();
  setChecks({}); // nothing judged yet: not ready
}

void PreflightWidget::createControls() {
  for (int i = 0; i < 5; ++i) {
    m_run[i] = new QCheckBox(tr("Run this check before an arm"), this);
    m_run[i]->setChecked(true);
    m_run[i]->setToolTip(
        tr("Off: the vehicle does not run this check before an arm"));
  }
  m_levelWarn = limitBox(QStringLiteral(" °"), 1, 0.5, this);
  m_levelFail = limitBox(QStringLiteral(" °"), 1, 0.5, this);
  m_accWarn = limitBox(QStringLiteral(" m/s²"), 2, 0.1, this);
  m_accFail = limitBox(QStringLiteral(" m/s²"), 2, 0.1, this);
  m_still = limitBox(QStringLiteral(" °/s"), 2, 0.1, this);
  m_hacc = limitBox(QStringLiteral(" m"), 1, 0.5, this);
  m_sats = new QSpinBox(this);
  m_sats->setRange(0, 100);

  // Until a vehicle reports its own, show the defaults the checks use.
  const preflight::Limits d;
  m_levelWarn->setValue(d.levelWarnDeg);
  m_levelFail->setValue(d.levelFailDeg);
  m_accWarn->setValue(d.accWarnMs2);
  m_accFail->setValue(d.accFailMs2);
  m_still->setValue(d.stillDps);
  m_sats->setValue(d.gpsMinSats);
  m_hacc->setValue(d.gpsMaxHAccM);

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
}

// A row: chevron, text, tick box, and under them the (closed) drawer.
PreflightWidget::Row PreflightWidget::makeRow() {
  Row r;
  r.item = new QWidget(this);
  auto *v = new QVBoxLayout(r.item);
  v->setContentsMargins(0, 0, 0, 0);
  v->setSpacing(0);

  r.frame = new QFrame(r.item);
  r.frame->setObjectName(QStringLiteral("preflightRow"));
  auto *h = new QHBoxLayout(r.frame);
  h->setContentsMargins(4, 3, 8, 3);
  h->setSpacing(6);
  auto *toggle = new QToolButton(r.frame);
  toggle->setArrowType(Qt::RightArrow);
  toggle->setCheckable(true);
  toggle->setAutoRaise(true);
  toggle->setToolTip(tr("Settings"));
  toggle->setStyleSheet(
      QStringLiteral("QToolButton { background: transparent; border: none; }"));
  h->addWidget(toggle);
  r.text = new QLabel(r.frame);
  r.text->setWordWrap(true);
  r.text->setTextFormat(Qt::RichText);
  r.text->setStyleSheet(QStringLiteral("color:white;"));
  h->addWidget(r.text, 1);
  r.tick = new QCheckBox(r.frame);
  h->addWidget(r.tick);
  v->addWidget(r.frame);

  r.drawer = new QWidget(r.item);
  auto *form = new QFormLayout(r.drawer);
  form->setContentsMargins(28, 4, 8, 6);
  r.drawer->hide();
  v->addWidget(r.drawer);

  QWidget *drawer = r.drawer;
  connect(toggle, &QToolButton::toggled, r.item, [toggle, drawer](bool on) {
    toggle->setArrowType(on ? Qt::DownArrow : Qt::RightArrow);
    drawer->setVisible(on);
  });
  auto *clicks = new RowClicks(toggle, r.item);
  r.frame->installEventFilter(clicks);
  r.text->installEventFilter(clicks);
  return r;
}

PreflightWidget::Row &PreflightWidget::autoRow(const QString &id) {
  auto it = m_autoRows.find(id);
  if (it != m_autoRows.end())
    return it.value();
  Row r = makeRow();
  // Ticked by the measurement, never by hand.
  r.tick->setAttribute(Qt::WA_TransparentForMouseEvents);
  r.tick->setFocusPolicy(Qt::NoFocus);
  buildDrawer(id, r);
  r.item->hide();
  return m_autoRows.insert(id, r).value();
}

void PreflightWidget::buildDrawer(const QString &id, Row &r) {
  auto *form = static_cast<QFormLayout *>(r.drawer->layout());
  const auto say = [&](const QString &text) {
    auto *l = new QLabel(text, r.drawer);
    l->setWordWrap(true);
    l->setStyleSheet(QStringLiteral("color:#9AA4B2;"));
    form->addRow(l);
  };
  if (preflight::canBeOptional(id)) {
    r.required = new QCheckBox(tr("Required for \"Ready to arm\""), r.drawer);
    r.required->setChecked(!m_optionalChecks.contains(id));
    form->addRow(r.required);
    connect(r.required, &QCheckBox::toggled, this,
            [this, id](bool on) { setCheckOptional(id, !on); });
  }

  int run = -1;
  for (int i = 0; i < 5; ++i)
    if (id == QLatin1String(kSwitchableChecks[i].id))
      run = i;
  if (run >= 0)
    form->addRow(m_run[run]);

  bool writes = run >= 0;
  const int first = run >= 0 ? form->rowCount() - 1 : form->rowCount();
  if (id == QLatin1String("level")) {
    form->addRow(tr("Warn above"), m_levelWarn);
    form->addRow(tr("Refuse above"), m_levelFail);
  } else if (id == QLatin1String("still")) {
    form->addRow(tr("Gyro rate below"), m_still);
  } else if (id == QLatin1String("gps")) {
    form->addRow(tr("Satellites at least"), m_sats);
    form->addRow(tr("Accuracy within"), m_hacc);
  } else if (id == QLatin1String("imu")) {
    form->addRow(tr("Off 1 g: warn above"), m_accWarn);
    form->addRow(tr("Off 1 g: refuse above"), m_accFail);
    writes = true;
  } else if (id == QLatin1String("link")) {
    say(tr("Attitude and IMU must both be streaming. Always required."));
  } else if (id == QLatin1String("state")) {
    say(tr("The flight controller's state: not armed, not in failsafe."));
  } else if (id == QLatin1String("battery")) {
    say(tr("The flight controller judges the battery level."));
  } else if (id == QLatin1String("fcarm")) {
    say(tr("The flight controller's own answer. Always required."));
  } else if (id == QLatin1String("failsafe")) {
    say(tr("A stored failsafe setting is less safe than the default. Change "
           "it in the Failsafes panel."));
  }
  if (!writes)
    return;
  for (int i = first; i < form->rowCount(); ++i) {
    QLayoutItem *field = form->itemAt(i, QFormLayout::FieldRole);
    if (!field)
      field = form->itemAt(i, QFormLayout::SpanningRole);
    if (field && field->widget())
      m_vehicleRows.push_back({form, field->widget()});
  }
  auto *note = new QLabel(r.drawer);
  note->setWordWrap(true);
  note->setStyleSheet(QStringLiteral("color:#9AA4B2;"));
  form->addRow(note);
  m_notes.push_back(note);
  auto *apply = new QPushButton(tr("Apply to vehicle"), r.drawer);
  form->addRow(apply);
  m_applyButtons.push_back(apply);
  m_vehicleRows.push_back({form, apply});
  connect(apply, &QPushButton::clicked, this, [this] { onApply(); });
}

void PreflightWidget::refreshVehicleRows() {
  const params::Route route = m_params && m_connected
                                  ? params::routeFor(m_params->client().state())
                                  : params::Route::NotReady;
  const bool have = route == params::Route::Params;
  for (const auto &row : m_vehicleRows)
    row.first->setRowVisible(row.second, have);
  QString note =
      tr("These values come from the flight controller. Connect to it to see "
         "and change them.");
  if (have)
    note = tr("The flight controller's own values. A check switched off here "
              "is not run before an arm.");
  else if (route == params::Route::Legacy)
    note = tr("This firmware has no preflight settings. Navigator judges this "
              "row by the standard limits.");
  for (QLabel *l : m_notes)
    l->setText(note);
}

void PreflightWidget::setChecks(const QVector<preflight::Check> &checks) {
  m_checks = checks;
  refreshChecks();
}

void PreflightWidget::refreshChecks() {
  QVector<preflight::Check> checks = m_checks;
  preflight::applyOptional(checks, m_optionalChecks);
  QString sig;
  for (const preflight::Check &c : checks)
    sig += c.id + QLatin1Char(':') + QString::number(int(c.status)) +
           QLatin1Char(':') + QString::number(int(c.required)) +
           QLatin1Char(':') + c.detail + QLatin1Char('\n');
  if (sig == m_signature && !m_signature.isEmpty())
    return;
  m_signature = sig;

  m_verdict = checks.isEmpty() ? preflight::Verdict::NotReady
                               : preflight::verdict(checks);
  refreshBanner();

  QStringList ids;
  for (const preflight::Check &c : checks) {
    ids << c.id;
    fillRow(autoRow(c.id), c);
  }
  // The rows are moved only when the set of checks changes, so a scrolled view
  // does not jump while the values update.
  if (ids == m_shown)
    return;
  for (const QString &id : m_shown) {
    const Row &r = autoRow(id);
    m_rows->removeWidget(r.item);
    r.item->hide();
  }
  for (const QString &id : ids) {
    const Row &r = autoRow(id);
    m_rows->addWidget(r.item);
    r.item->show();
  }
  m_shown = ids;
  m_rowCount = ids.size();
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
  return m_autoRows.value(id).tick;
}

QCheckBox *PreflightWidget::requiredBox(const QString &id) const {
  return m_autoRows.value(id).required;
}

QWidget *PreflightWidget::drawer(const QString &id) const {
  return m_autoRows.value(id).drawer;
}

QStringList PreflightWidget::defaultManualItems() {
  return {tr("Propellers fitted and tight"), tr("Frame and arms tight"),
          tr("Battery strapped down"),       tr("Antennas secured"),
          tr("Transmitter switches set"),    tr("Flying area clear")};
}

QStringList PreflightWidget::defaultOptionalChecks() {
  return {QStringLiteral("gps"), QStringLiteral("baro"),
          QStringLiteral("still")};
}

QStringList PreflightWidget::defaultOptionalItems() {
  return {tr("Antennas secured")};
}

void PreflightWidget::setCheckOptional(const QString &id, bool optional) {
  m_optionalChecks.removeAll(id);
  if (optional)
    m_optionalChecks << id;
  QSettings().setValue(QLatin1String(kOptionalChecksKey), m_optionalChecks);
  if (QCheckBox *b = requiredBox(id))
    b->setChecked(!optional);
  refreshChecks();
}

void PreflightWidget::setItemOptional(const QString &item, bool optional) {
  m_optionalItems.removeAll(item);
  if (optional)
    m_optionalItems << item;
  QSettings().setValue(QLatin1String(kOptionalItemsKey), m_optionalItems);
  buildManualRows();
}

void PreflightWidget::buildManualRows() {
  QStringList ticked;
  for (const QCheckBox *b : m_manualBoxes)
    if (b->isChecked())
      ticked << b->accessibleName();
  while (QLayoutItem *it = m_manualRows->takeAt(0)) {
    if (QWidget *w = it->widget()) {
      w->hide();
      w->deleteLater(); // one of its own controls may be asking for this
    }
    delete it;
  }
  m_manualBoxes.clear();
  for (const QString &item : m_manualItems) {
    Row r = makeRow();
    const bool optional = m_optionalItems.contains(item);
    r.text->setText(item.toHtmlEscaped() +
                    (optional ? tr(" (optional)") : QString()));
    r.tick->setAccessibleName(item);
    r.tick->setChecked(ticked.contains(item));
    const char *open =
        fillFor(optional ? preflight::Status::Info : preflight::Status::Fail);
    paintRow(r.frame,
             r.tick->isChecked() ? fillFor(preflight::Status::Pass) : open);
    QFrame *frame = r.frame;
    connect(r.tick, &QCheckBox::toggled, this, [this, frame, open](bool on) {
      paintRow(frame, on ? fillFor(preflight::Status::Pass) : open);
      refreshBanner();
    });

    auto *form = static_cast<QFormLayout *>(r.drawer->layout());
    auto *name = new QLineEdit(item, r.drawer);
    form->addRow(tr("Text"), name);
    auto *required =
        new QCheckBox(tr("Required for \"Ready to arm\""), r.drawer);
    required->setChecked(!optional);
    form->addRow(required);
    auto *remove = new QPushButton(tr("Remove item"), r.drawer);
    form->addRow(remove);
    connect(required, &QCheckBox::toggled, this,
            [this, item](bool on) { setItemOptional(item, !on); });
    connect(name, &QLineEdit::editingFinished, this, [this, name, item] {
      const QString to = name->text().trimmed();
      if (to.isEmpty() || to == item || m_manualItems.contains(to))
        return;
      QStringList items = m_manualItems;
      items.replace(items.indexOf(item), to);
      if (m_optionalItems.removeAll(item))
        m_optionalItems << to;
      if (m_openItems.removeAll(item))
        m_openItems << to;
      QSettings().setValue(QLatin1String(kOptionalItemsKey), m_optionalItems);
      setManualItems(items);
    });
    connect(remove, &QPushButton::clicked, this, [this, item] {
      QStringList items = m_manualItems;
      items.removeAll(item);
      setManualItems(items);
    });

    auto *toggle = r.frame->findChild<QToolButton *>();
    connect(toggle, &QToolButton::toggled, this, [this, item](bool on) {
      m_openItems.removeAll(item);
      if (on)
        m_openItems << item;
    });
    toggle->setChecked(m_openItems.contains(item));

    m_manualBoxes.push_back(r.tick);
    m_manualRows->addWidget(r.item);
    r.item->show();
  }
  refreshBanner();
}

void PreflightWidget::setManualItems(const QStringList &items) {
  QStringList clean;
  for (const QString &i : items)
    if (!i.trimmed().isEmpty() && !clean.contains(i.trimmed()))
      clean << i.trimmed();
  m_manualItems = clean;
  QSettings().setValue(QLatin1String(kItemsKey), clean);
  buildManualRows();
}

int PreflightWidget::manualPending() const {
  int n = 0;
  for (const QCheckBox *b : m_manualBoxes)
    if (!b->isChecked() && !m_optionalItems.contains(b->accessibleName()))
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
  refreshVehicleRows();
  updateApplyEnabled();
}

void PreflightWidget::updateApplyEnabled() {
  for (QPushButton *b : m_applyButtons) {
    b->setEnabled(m_connected && !m_busy && !m_armed);
    b->setToolTip(m_armed ? tr("Locked while armed") : QString());
  }
}

void PreflightWidget::setArmed(bool armed) {
  if (armed == m_armed)
    return;
  if (!armed)
    resetManual(); // the flight is over: check again before the next
  m_armed = armed;
  updateApplyEnabled();
}

QString PreflightWidget::applyToolTip() const {
  return m_applyButtons.value(0)->toolTip();
}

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
  refreshVehicleRows();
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
