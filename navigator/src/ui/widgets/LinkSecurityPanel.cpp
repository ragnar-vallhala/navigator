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
#include "LinkSecurityPanel.h"
#include "core/Theme.h"
#include "protocol/SecureLink.h"
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QVBoxLayout>

namespace {

QLabel *muted(const QString &t) {
  auto *l = new QLabel(t);
  l->setWordWrap(true);
  l->setStyleSheet(
      QString("color:%1; font-size:11px;").arg(Theme::hex(Theme::kTextMuted)));
  return l;
}

QColor stateColor(SecureLink::State s) {
  switch (s) {
  case SecureLink::State::Secured:
    return Theme::kOk;
  case SecureLink::State::Handshaking:
    return Theme::kAccent;
  case SecureLink::State::Unsecured:
    return Theme::kTextMuted;
  case SecureLink::State::KeyMissing:
  case SecureLink::State::KeyDamaged:
    return Theme::kWarn;
  case SecureLink::State::KeyMismatch:
  case SecureLink::State::WrongVehicle:
  case SecureLink::State::Rollback:
    return Theme::kDanger;
  }
  return Theme::kTextMuted;
}

} // namespace

LinkSecurityPanel::LinkSecurityPanel(QWidget *parent) : QWidget(parent) {
  confirm = [this](const QString &title, const QString &text) {
    return QMessageBox::question(this, title, text,
                                 QMessageBox::Yes | QMessageBox::Cancel,
                                 QMessageBox::Cancel) == QMessageBox::Yes;
  };

  auto *v = new QVBoxLayout(this);
  v->setContentsMargins(0, 0, 0, 0);
  v->setSpacing(4);

  m_banner = new QLabel(this);
  m_banner->setObjectName("linkSecurityBanner");
  m_banner->setWordWrap(true);
  v->addWidget(m_banner);

  m_downgrade = new QLabel(
      "This vehicle was secured earlier and now says it has no key. Treat it "
      "as untrusted until you pair it again over USB.",
      this);
  m_downgrade->setObjectName("linkSecurityDowngrade");
  m_downgrade->setWordWrap(true);
  m_downgrade->setVisible(false); // only once a downgrade was seen
  m_downgrade->setStyleSheet(
      QString("color:%1; font-size:11px;").arg(Theme::hex(Theme::kDanger)));
  v->addWidget(m_downgrade);

  auto *g = new QGridLayout;
  g->setHorizontalSpacing(14);
  g->setVerticalSpacing(2);
  auto name = [](const QString &t) {
    auto *l = new QLabel(t);
    l->setStyleSheet(
        QString("color:%1; font-weight:600;").arg(Theme::hex(Theme::kText)));
    return l;
  };
  m_keyId = new QLabel(this);
  m_keyId->setObjectName("linkSecurityKeyId");
  m_keyId->setTextInteractionFlags(Qt::TextSelectableByMouse);
  m_fingerprint = new QLabel(this);
  m_fingerprint->setObjectName("linkSecurityFingerprint");
  m_fingerprint->setTextInteractionFlags(Qt::TextSelectableByMouse);
  g->addWidget(name("Key id"), 0, 0);
  g->addWidget(m_keyId, 0, 1);
  g->addWidget(name("Fingerprint"), 1, 0);
  g->addWidget(m_fingerprint, 1, 1);
  g->setColumnStretch(1, 1);
  v->addLayout(g);
  v->addWidget(muted("Compare these four words with another PC paired to this "
                     "vehicle."));

  auto *row = new QHBoxLayout;
  m_pairBtn = new QPushButton("Pair over USB", this);
  m_pairBtn->setObjectName("linkSecurityPair");
  m_clearBtn = new QPushButton("Clear key", this);
  m_clearBtn->setObjectName("linkSecurityClear");
  row->addWidget(m_pairBtn);
  row->addWidget(m_clearBtn);
  row->addStretch();
  v->addLayout(row);
  v->addWidget(muted(
      "Pairing makes a new key in the vehicle and sends it to this PC over "
      "the USB cable only. Connect the vehicle by USB, disarmed, and press the "
      "button within the vehicle's pairing window. Clearing removes the key "
      "from the vehicle and from this PC."));

  auto *ks = new QHBoxLayout;
  m_keystore = new QLabel(this);
  m_keystore->setObjectName("linkSecurityKeystore");
  m_keystore->setWordWrap(true);
  m_keystore->setVisible(false);
  m_retryBtn = new QPushButton("Retry", this);
  m_retryBtn->setObjectName("linkSecurityRetry");
  m_retryBtn->setVisible(false);
  ks->addWidget(m_keystore, 1);
  ks->addWidget(m_retryBtn);
  v->addLayout(ks);
  connect(m_retryBtn, &QPushButton::clicked, this,
          &LinkSecurityPanel::retryKeyRequested);

  m_result = new QLabel(this);
  m_result->setObjectName("linkSecurityResult");
  m_result->setWordWrap(true);
  v->addWidget(m_result);

  connect(m_pairBtn, &QPushButton::clicked, this, &LinkSecurityPanel::onPair);
  connect(m_clearBtn, &QPushButton::clicked, this, &LinkSecurityPanel::onClear);
  refresh();
}

void LinkSecurityPanel::setState(int state) {
  m_state = state;
  refresh();
}

void LinkSecurityPanel::setKeyInfo(bool hasKey, const QString &keyId,
                                   const QString &fingerprint, bool downgrade) {
  m_hasKey = hasKey;
  m_keyIdText = hasKey ? keyId : QString();
  m_keyId->setText(hasKey ? keyId : QStringLiteral("none"));
  m_fingerprint->setText(!hasKey
                             ? QStringLiteral("none")
                             : (fingerprint.isEmpty()
                                    ? QStringLiteral("shown once the vehicle "
                                                     "answers")
                                    : fingerprint));
  m_downgrade->setVisible(downgrade);
  m_downgradeSeen = downgrade;
  refresh();
}

void LinkSecurityPanel::setKeyStoreStatus(int fetch, const QString &text) {
  // -1 fetching, 0 Ok, 1 Missing, 2 Locked, 3 Unavailable (KeyVault).
  const bool show = fetch != 0 && !text.isEmpty();
  m_keystore->setVisible(show);
  m_keystore->setText(text);
  m_keystore->setStyleSheet(
      QString("color:%1;")
          .arg(Theme::hex(fetch == -1 ? Theme::kTextMuted : Theme::kWarn)));
  m_retryBtn->setVisible(fetch == 2);
}

void LinkSecurityPanel::showResult(const QString &text, bool ok) {
  m_busy = false;
  m_result->setStyleSheet(
      QString("color:%1;").arg(Theme::hex(ok ? Theme::kOk : Theme::kWarn)));
  m_result->setText(text);
  refresh();
}

QString LinkSecurityPanel::bannerText() const { return m_banner->text(); }
QString LinkSecurityPanel::resultText() const { return m_result->text(); }

void LinkSecurityPanel::refresh() {
  const auto s = static_cast<SecureLink::State>(m_state);
  const QColor c = stateColor(s);
  // A keyed vehicle that now says it has no key is refused (KeyMismatch); say
  // that, not "does not accept this key".
  m_banner->setText(
      m_downgradeSeen && s == SecureLink::State::KeyMismatch
          ? QStringLiteral("Vehicle was keyed and now reports no key. "
                           "Commands unavailable.")
          : SecureLink::describe(s));
  m_banner->setStyleSheet(
      QString("color:%1; font-weight:700; padding:4px 10px; "
              "border:1px solid %1; border-radius:6px; background:%2;")
          .arg(Theme::hex(c), Theme::hex(Theme::kSurface)));
  m_pairBtn->setEnabled(!m_busy);
  m_clearBtn->setEnabled(!m_busy && m_hasKey);
  if (m_keyId->text().isEmpty())
    m_keyId->setText(QStringLiteral("none"));
  if (m_fingerprint->text().isEmpty())
    m_fingerprint->setText(QStringLiteral("none"));
}

void LinkSecurityPanel::onPair() {
  if (m_busy)
    return;
  if (m_hasKey &&
      !confirm("Replace the link key?",
               QString("This PC already has key %1. Pairing makes a new key in "
                       "the vehicle and replaces it. The old key stops "
                       "working.")
                   .arg(m_keyIdText)))
    return;
  m_busy = true;
  m_result->setStyleSheet(
      QString("color:%1;").arg(Theme::hex(Theme::kTextMuted)));
  m_result->setText("Pairing... keep the USB cable connected.");
  refresh();
  emit pairRequested();
}

void LinkSecurityPanel::onClear() {
  if (m_busy || !m_hasKey)
    return;
  if (!confirm("Clear the link key?",
               QString("Key %1 is removed from the vehicle and from this PC. "
                       "The link becomes unsecured. The vehicle must be "
                       "connected by USB.")
                   .arg(m_keyIdText)))
    return;
  m_busy = true;
  m_result->setStyleSheet(
      QString("color:%1;").arg(Theme::hex(Theme::kTextMuted)));
  m_result->setText("Clearing... keep the USB cable connected.");
  refresh();
  emit clearRequested();
}
