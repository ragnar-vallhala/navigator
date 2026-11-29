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

#include <QBrush>
#include <QColor>
#include <QLabel>
#include <QFrame>
#include <QScrollArea>
#include <QHBoxLayout>
#include <QVBoxLayout>

namespace {

const char *colourFor(preflight::Status s) {
  switch (s) {
  case preflight::Status::Pass:
    return "#4CAF50";
  case preflight::Status::Warn:
    return "#E5A50A";
  case preflight::Status::Fail:
    return "#E5534B";
  case preflight::Status::Info:
    return "#7A8594";
  case preflight::Status::Unknown:
    break;
  }
  return "#5C6672";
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

} // namespace

PreflightWidget::PreflightWidget(QWidget *parent) : QWidget(parent) {
  auto *lay = new QVBoxLayout(this);
  lay->setContentsMargins(6, 6, 6, 6);
  lay->setSpacing(6);

  m_banner = new QLabel(this);
  m_banner->setAlignment(Qt::AlignCenter);
  m_banner->setMinimumHeight(30);
  lay->addWidget(m_banner);

  auto *scroll = new QScrollArea(this);
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  auto *inner = new QWidget;
  m_rows = new QVBoxLayout(inner);
  m_rows->setContentsMargins(2, 2, 2, 2);
  m_rows->setSpacing(8);
  m_rows->addStretch(1);
  scroll->setWidget(inner);
  lay->addWidget(scroll, 1);

  setMinimumSize(200, 140);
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
  m_banner->setText(preflight::verdictText(m_verdict));
  m_banner->setStyleSheet(
      QStringLiteral(
          "QLabel { background: %1; color: white; font-weight: bold; "
          "border-radius: 4px; padding: 4px; }")
          .arg(bannerColour(m_verdict)));

  // Drop the old rows (everything but the trailing stretch) and build anew.
  while (m_rows->count() > 1) {
    QLayoutItem *it = m_rows->takeAt(0);
    delete it->widget();
    delete it;
  }
  m_rowCount = 0;
  for (const preflight::Check &c : checks) {
    auto *row = new QWidget;
    auto *h = new QHBoxLayout(row);
    h->setContentsMargins(0, 0, 0, 0);
    h->setSpacing(8);

    auto *dot = new QFrame(row);
    dot->setFixedSize(12, 12);
    dot->setStyleSheet(
        QStringLiteral("QFrame { background: %1; border-radius: 6px; }")
            .arg(QString::fromLatin1(colourFor(c.status))));
    h->addWidget(dot, 0, Qt::AlignTop);

    auto *text = new QLabel(row);
    text->setWordWrap(true);
    text->setTextFormat(Qt::RichText);
    text->setText(
        QStringLiteral("<b>%1</b>%2<br><span style=\"color:#9AA4B2\">%3</span>")
            .arg(c.name.toHtmlEscaped(),
                 c.required ? QString() : QObject::tr(" (optional)"),
                 c.detail.toHtmlEscaped()));
    text->setToolTip(c.detail);
    h->addWidget(text, 1);

    m_rows->insertWidget(m_rowCount++, row);
  }
}
