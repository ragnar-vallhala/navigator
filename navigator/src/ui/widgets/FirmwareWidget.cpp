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
#include "FirmwareWidget.h"

#include "PortArbiter.h"
#include "SerialBootTransport.h"

#include <QComboBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QProgressBar>
#include <QPushButton>
#include <QScrollArea>
#include <QSerialPortInfo>
#include <QShowEvent>
#include <QTime>
#include <QTimer>
#include <QVBoxLayout>
#include <cmath>

using bootproto::Step;
using fwimage::Level;

namespace {

constexpr qint64 kMaxImage = qint64(8) * 1024 * 1024; // far above any partition

QString kv(quint32 v) { return QString::number(v); }

QString background(Level l, const QString &mark) {
  if (mark == QStringLiteral("▶"))
    return "#21324f";
  switch (l) {
  case Level::Pass:
    return "#1d3a26";
  case Level::Warn:
    return "#3a3010";
  case Level::Fail:
    return "#3a1f1e";
  case Level::Info:
    break;
  }
  return "#232832";
}

QString defaultMark(Level l) {
  switch (l) {
  case Level::Pass:
    return QStringLiteral("✓");
  case Level::Warn:
    return QStringLiteral("!");
  case Level::Fail:
    return QStringLiteral("✕");
  case Level::Info:
    break;
  }
  return QStringLiteral("○");
}

QString rate(double bytesPerSec) {
  return QStringLiteral("%1 KiB/s").arg(bytesPerSec / 1024.0, 0, 'f', 1);
}

} // namespace

FirmwareWidget::FirmwareWidget(QWidget *parent)
    : FirmwareWidget(
          [](const QString &port,
             QString *err) -> std::unique_ptr<bootproto::BootTransport> {
            return SerialBootTransport::open(port, err);
          },
          parent) {}

FirmwareWidget::FirmwareWidget(FirmwareWorker::TransportFactory factory,
                               QWidget *parent)
    : QWidget(parent) {
  setWindowTitle(tr("Firmware"));
  m_confirm = [this](const QString &text) {
    return QMessageBox::question(this, tr("Flash firmware"), text) ==
           QMessageBox::Yes;
  };
  build();
  startWorker(std::move(factory));
  connect(&PortArbiter::instance(), &PortArbiter::revoked, this,
          [this](const QString &port, QObject *owner) {
            // Another part of the app took the port while we held it.
            if (owner == this &&
                PortArbiter::normalize(port) ==
                    PortArbiter::normalize(m_port) &&
                m_state != State::Flashing)
              releasePort();
          });
  setState(State::Idle);
  refreshPorts();
}

FirmwareWidget::~FirmwareWidget() {
  if (m_worker)
    m_worker->requestCancel();
  releasePort();
  if (m_thread) {
    m_thread->quit();
    m_thread->wait();
  }
}

void FirmwareWidget::startWorker(FirmwareWorker::TransportFactory factory) {
  m_thread = std::make_unique<QThread>();
  m_worker = new FirmwareWorker(std::move(factory));
  m_worker->moveToThread(m_thread.get());
  connect(m_thread.get(), &QThread::finished, m_worker, &QObject::deleteLater);
  connect(this, &FirmwareWidget::doOpen, m_worker, &FirmwareWorker::openPort);
  connect(this, &FirmwareWidget::doClose, m_worker, &FirmwareWorker::closePort);
  connect(this, &FirmwareWidget::doProbe, m_worker, &FirmwareWorker::probe);
  connect(this, &FirmwareWidget::doFlash, m_worker, &FirmwareWorker::flash);
  connect(this, &FirmwareWidget::doResume, m_worker, &FirmwareWorker::resume);
  connect(this, &FirmwareWidget::doRun, m_worker, &FirmwareWorker::runApp);
  connect(m_worker, &FirmwareWorker::opened, this, &FirmwareWidget::onOpened);
  connect(m_worker, &FirmwareWorker::probed, this, &FirmwareWidget::onProbed);
  connect(m_worker, &FirmwareWorker::progress, this,
          &FirmwareWidget::onProgress);
  connect(m_worker, &FirmwareWorker::finished, this,
          &FirmwareWidget::onFinished);
  connect(m_worker, &FirmwareWorker::ran, this, &FirmwareWidget::onRan);
  connect(m_worker, &FirmwareWorker::log, this, &FirmwareWidget::appendLog);
  m_thread->start();
}

FirmwareWidget::Row FirmwareWidget::makeRow(const QString &title) {
  Row r;
  r.frame = new QFrame(this);
  auto *l = new QHBoxLayout(r.frame);
  l->setContentsMargins(8, 5, 8, 5);
  r.mark = new QLabel(r.frame);
  r.mark->setFixedWidth(16);
  r.mark->setAlignment(Qt::AlignCenter);
  r.title = new QLabel(title, r.frame);
  r.title->setStyleSheet("color:#dbe1ee;");
  r.mark->setStyleSheet("color:#dbe1ee;font-weight:700;");
  r.detail = new QLabel(r.frame);
  r.detail->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  r.detail->setWordWrap(true);
  r.detail->setStyleSheet("color:#9aa3b5;font-size:12px;");
  l->addWidget(r.mark);
  l->addWidget(r.title);
  l->addStretch(1);
  l->addWidget(r.detail, 2);
  setRow(r, Level::Info, QString());
  return r;
}

void FirmwareWidget::setRow(Row &r, Level level, const QString &detail,
                            const QString &mark) {
  const QString m = mark.isEmpty() ? defaultMark(level) : mark;
  r.level = int(level);
  r.mark->setText(m);
  r.detail->setText(detail);
  r.frame->setStyleSheet(QString("QFrame{background:%1;border-radius:3px;}"
                                 "QLabel{background:transparent;}")
                             .arg(background(level, m)));
}

void FirmwareWidget::build() {
  auto *outer = new QVBoxLayout(this);
  outer->setContentsMargins(0, 0, 0, 0);
  auto *scroll = new QScrollArea(this);
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  outer->addWidget(scroll);
  auto *page = new QWidget;
  scroll->setWidget(page);
  auto *root = new QVBoxLayout(page);
  root->setContentsMargins(14, 12, 14, 12);

  m_banner = new QLabel(page);
  m_banner->setWordWrap(true);
  m_banner->setTextFormat(Qt::PlainText);
  m_banner->hide();
  root->addWidget(m_banner);

  // Port row.
  auto *portRow = new QHBoxLayout;
  portRow->addWidget(new QLabel(tr("Port:"), page));
  m_ports = new QComboBox(page);
  m_ports->setMinimumWidth(260);
  // Editable: a path can be typed for a loader that is not listed (an older
  // loader with no USB name, or a port the OS does not describe).
  m_ports->setEditable(true);
  m_ports->setInsertPolicy(QComboBox::NoInsert);
  portRow->addWidget(m_ports);
  m_refresh = new QPushButton(tr("Refresh"), page);
  portRow->addWidget(m_refresh);
  m_read = new QPushButton(tr("Read board"), page);
  portRow->addWidget(m_read);
  portRow->addStretch(1);
  root->addLayout(portRow);
  auto *hint = new QLabel(
      tr("A board is flashed from update mode. This firmware cannot enter "
         "update mode from the link yet; a board waiting in update mode shows "
         "up in the list as NavHAL Loader."),
      page);
  hint->setWordWrap(true);
  hint->setStyleSheet("color:#7f889b;font-size:12px;");
  root->addWidget(hint);

  auto *cols = new QHBoxLayout;
  root->addLayout(cols, 1);

  // ---- Board card ----
  auto *left = new QVBoxLayout;
  cols->addLayout(left, 0);
  auto *boardBox = new QGroupBox(tr("Board"), page);
  boardBox->setFixedWidth(330);
  auto *bg = new QGridLayout(boardBox);
  const QStringList keys = {
      tr("Mode"),           tr("Board"),  tr("Port"),       tr("Installed"),
      tr("Rollback floor"), tr("Loader"), tr("Signing key")};
  for (int i = 0; i < keys.size(); ++i) {
    auto *k = new QLabel(keys[i], boardBox);
    k->setStyleSheet("color:#7f889b;");
    auto *v = new QLabel(QStringLiteral("—"), boardBox);
    v->setTextInteractionFlags(Qt::TextSelectableByMouse);
    v->setWordWrap(true);
    bg->addWidget(k, i, 0);
    bg->addWidget(v, i, 1);
    m_boardKeys << k;
    m_boardVals << v;
  }
  bg->setColumnStretch(1, 1);
  left->addWidget(boardBox);
  auto *before = new QGroupBox(tr("Before you start"), page);
  before->setFixedWidth(330);
  auto *bl = new QVBoxLayout(before);
  auto *bt = new QLabel(
      tr("The board is erased, written, checked by its own loader, then "
         "restarted into the new firmware. Keep the cable connected and the "
         "battery out of the loop until it finishes. Not while armed."),
      before);
  bt->setWordWrap(true);
  bt->setStyleSheet("color:#98a1b4;");
  bl->addWidget(bt);
  left->addWidget(before);
  left->addStretch(1);

  // ---- Right column ----
  auto *right = new QVBoxLayout;
  cols->addLayout(right, 1);

  auto *imageBox = new QGroupBox(tr("Image"), page);
  auto *il = new QVBoxLayout(imageBox);
  auto *pick = new QHBoxLayout;
  m_imageFile = new QLabel(tr("No image chosen"), imageBox);
  m_imageFile->setStyleSheet("font-family:'DejaVu Sans Mono',monospace;");
  m_imageFile->setTextInteractionFlags(Qt::TextSelectableByMouse);
  pick->addWidget(m_imageFile, 1);
  m_chooseKey = new QPushButton(tr("Choose key…"), imageBox);
  m_chooseImage = new QPushButton(tr("Choose image…"), imageBox);
  pick->addWidget(m_chooseKey);
  pick->addWidget(m_chooseImage);
  il->addLayout(pick);
  m_keyNote = new QLabel(imageBox);
  m_keyNote->setStyleSheet("color:#7f889b;font-size:12px;");
  m_keyNote->setWordWrap(true);
  il->addWidget(m_keyNote);
  m_imageFacts = new QLabel(imageBox);
  il->addWidget(m_imageFacts);
  m_checkHost = new QWidget(imageBox);
  auto *cl = new QVBoxLayout(m_checkHost);
  cl->setContentsMargins(0, 0, 0, 0);
  cl->setSpacing(4);
  il->addWidget(m_checkHost);
  right->addWidget(imageBox);

  auto *updBox = new QGroupBox(tr("Update"), page);
  auto *ul = new QVBoxLayout(updBox);
  ul->setSpacing(4);
  const QStringList titles = {
      tr("Enter update mode"),   tr("Read board"),
      tr("Erase application"),   tr("Write image"),
      tr("Verify on the board"), tr("Run new firmware")};
  for (int i = 0; i < 6; ++i) {
    m_steps[i] = makeRow(titles[i]);
    ul->addWidget(m_steps[i].frame);
  }
  m_bar = new QProgressBar(updBox);
  m_bar->setRange(0, 1000);
  m_bar->setTextVisible(false);
  m_bar->setFixedHeight(14);
  ul->addWidget(m_bar);
  m_stats = new QLabel(updBox);
  m_stats->setStyleSheet("color:#9aa3b5;");
  ul->addWidget(m_stats);
  auto *btns = new QHBoxLayout;
  m_flash = new QPushButton(tr("Flash"), updBox);
  m_cancel = new QPushButton(tr("Cancel"), updBox);
  m_resume = new QPushButton(tr("Resume"), updBox);
  m_startOver = new QPushButton(tr("Start over (erase)"), updBox);
  btns->addWidget(m_flash);
  btns->addWidget(m_resume);
  btns->addWidget(m_startOver);
  btns->addWidget(m_cancel);
  btns->addStretch(1);
  ul->addLayout(btns);
  m_log = new QPlainTextEdit(updBox);
  m_log->setReadOnly(true);
  m_log->setMaximumBlockCount(500);
  m_log->setFixedHeight(110);
  m_log->setStyleSheet(
      "font-family:'DejaVu Sans Mono',monospace;font-size:11px;");
  ul->addWidget(m_log);
  right->addWidget(updBox);
  right->addStretch(1);

  connect(m_refresh, &QPushButton::clicked, this,
          &FirmwareWidget::refreshPorts);
  connect(m_ports, &QComboBox::editTextChanged, this,
          [this] { updateButtons(); });
  connect(m_read, &QPushButton::clicked, this, &FirmwareWidget::onReadBoard);
  connect(m_chooseImage, &QPushButton::clicked, this,
          &FirmwareWidget::onChooseImage);
  connect(m_chooseKey, &QPushButton::clicked, this,
          &FirmwareWidget::onChooseKey);
  connect(m_flash, &QPushButton::clicked, this, &FirmwareWidget::onFlash);
  connect(m_resume, &QPushButton::clicked, this, &FirmwareWidget::onResume);
  connect(m_startOver, &QPushButton::clicked, this,
          &FirmwareWidget::onStartOver);
  connect(m_cancel, &QPushButton::clicked, this, &FirmwareWidget::onCancel);

  m_portTimer = new QTimer(this);
  m_portTimer->setInterval(2000);
  connect(m_portTimer, &QTimer::timeout, this, [this] {
    if (m_state == State::Idle || m_state == State::Ready)
      refreshPorts();
  });
  setKeySource(nullptr);
}

void FirmwareWidget::showEvent(QShowEvent *e) {
  QWidget::showEvent(e);
  refreshPorts();
  m_portTimer->start();
}

void FirmwareWidget::hideEvent(QHideEvent *e) {
  QWidget::hideEvent(e);
  m_portTimer->stop();
}

void FirmwareWidget::setKeySource(std::shared_ptr<fwimage::KeySource> key) {
  m_key = std::move(key);
  if (m_key && !m_key->publicKey().isEmpty())
    m_keyNote->setText(
        tr("Public key: %1 (fingerprint %2)")
            .arg(m_key->description(),
                 QString::fromLatin1(
                     fwimage::keyFingerprint(m_key->publicKey()).toHex())));
  else
    m_keyNote->setText(tr("No public key chosen, so this computer cannot check "
                          "the signature. The board still checks it."));
  recheckImage();
}

void FirmwareWidget::setArmed(bool armed) {
  m_armed = armed;
  updateButtons();
}

void FirmwareWidget::refreshPorts() {
  const QString keep = m_ports->currentData().toString();
  QStringList want;
  QStringList labels;
  QString loader;
  for (const QSerialPortInfo &p : QSerialPortInfo::availablePorts()) {
    QString label = p.portName();
    if (p.productIdentifier() || !p.description().isEmpty())
      label += QStringLiteral(" — ") + p.description();
    if (p.description().startsWith(QStringLiteral("NavHAL Loader"))) {
      if (loader.isEmpty())
        loader = p.portName();
    }
    want << p.portName();
    labels << label;
  }
  // Only rebuild when the list changed, so the user's choice is not reset.
  QStringList have;
  for (int i = 0; i < m_ports->count(); ++i)
    have << m_ports->itemData(i).toString();
  if (have == want)
    return;
  m_ports->clear();
  for (int i = 0; i < want.size(); ++i)
    m_ports->addItem(labels[i], want[i]);
  int idx = m_ports->findData(keep);
  if (idx < 0 && !loader.isEmpty())
    idx = m_ports->findData(loader);
  if (idx >= 0)
    m_ports->setCurrentIndex(idx);
  updateButtons();
}

void FirmwareWidget::setState(State s) {
  m_state = s;
  updateButtons();
}

void FirmwareWidget::updateButtons() {
  const bool busy = m_state == State::Opening || m_state == State::Flashing;
  const bool imageOk = m_haveCheck && m_check.canFlash;
  m_read->setEnabled(!busy && !m_ports->currentText().trimmed().isEmpty());
  m_ports->setEnabled(!busy);
  m_refresh->setEnabled(!busy);
  m_chooseImage->setEnabled(!busy);
  m_chooseKey->setEnabled(!busy);
  m_flash->setEnabled(m_state == State::Ready && imageOk && !m_armed);
  m_flash->setText(m_haveCheck && m_check.header.ok
                       ? tr("Flash version %1").arg(m_check.header.version)
                       : tr("Flash"));
  m_flash->setToolTip(m_armed ? tr("Not while the vehicle is armed")
                              : QString());
  m_cancel->setVisible(m_state == State::Flashing);
  m_resume->setVisible(m_state == State::Interrupted && m_info.protocol >= 2);
  m_startOver->setVisible(m_state == State::Interrupted);
  m_flash->setVisible(m_state != State::Interrupted);
}

void FirmwareWidget::setBanner(Level level, const QString &text) {
  QString bg = "#232832", border = "#3a4358";
  if (level == Level::Fail) {
    bg = "#3a1f1e";
    border = "#7D2B28";
  } else if (level == Level::Warn) {
    bg = "#3a3010";
    border = "#6E5300";
  } else if (level == Level::Pass) {
    bg = "#1d3a26";
    border = "#245C32";
  }
  m_banner->setStyleSheet(QString("QLabel{background:%1;border:1px solid %2;"
                                  "border-radius:3px;padding:8px 12px;}")
                              .arg(bg, border));
  m_banner->setText(text);
  m_banner->show();
}

void FirmwareWidget::clearBanner() {
  m_banner->clear();
  m_banner->hide();
}

QString FirmwareWidget::bannerText() const { return m_banner->text(); }
bool FirmwareWidget::bannerVisible() const { return !m_banner->isHidden(); }

QString FirmwareWidget::boardField(const QString &name) const {
  for (int i = 0; i < m_boardKeys.size(); ++i)
    if (m_boardKeys[i]->text() == name)
      return m_boardVals[i]->text();
  return {};
}

QString FirmwareWidget::imageCheckText() const {
  QStringList l;
  for (const Row &r : m_checkRows)
    l << r.title->text() + ": " + r.detail->text();
  return l.join('\n');
}

QString FirmwareWidget::stepDetail(int row) const {
  return m_steps[row].detail->text();
}
int FirmwareWidget::stepLevel(int row) const { return m_steps[row].level; }
int FirmwareWidget::progressPercent() const { return m_bar->value() / 10; }
QString FirmwareWidget::logText() const { return m_log->toPlainText(); }

void FirmwareWidget::appendLog(const QString &line) {
  m_log->appendPlainText(QTime::currentTime().toString("[HH:mm:ss] ") + line);
}

void FirmwareWidget::resetSteps() {
  for (Row &r : m_steps)
    setRow(r, Level::Info, QString());
  m_bar->setValue(0);
  m_stats->clear();
}

// ---- image ----

void FirmwareWidget::onChooseImage() {
  const QString path = QFileDialog::getOpenFileName(
      this, tr("Choose a signed firmware image"), m_imagePath,
      tr("Firmware images (*.img *.bin);;All files (*)"));
  if (!path.isEmpty())
    loadImageFile(path);
}

void FirmwareWidget::onChooseKey() {
  const QString path = QFileDialog::getOpenFileName(
      this, tr("Choose the public key (32 bytes, raw or 64 hex digits)"));
  if (path.isEmpty())
    return;
  QFile f(path);
  if (!f.open(QIODevice::ReadOnly)) {
    setBanner(Level::Fail, tr("Could not read %1").arg(path));
    return;
  }
  QByteArray b = f.read(1024);
  const QByteArray hex = QByteArray::fromHex(b.trimmed());
  if (b.size() != 32 && hex.size() == 32)
    b = hex;
  if (b.size() != 32) {
    setBanner(Level::Fail,
              tr("%1 is not a public key: expected 32 bytes or 64 hex digits")
                  .arg(QFileInfo(path).fileName()));
    return;
  }
  clearBanner();
  // Labelled by the file it came from: nothing here is a "development key"
  // until one is bundled.
  setKeySource(std::make_shared<fwimage::FixedKey>(
      b, tr("file %1").arg(QFileInfo(path).fileName())));
}

void FirmwareWidget::loadImageFile(const QString &path) {
  QFile f(path);
  if (!f.open(QIODevice::ReadOnly) || f.size() > kMaxImage) {
    setBanner(Level::Fail,
              f.size() > kMaxImage
                  ? tr("%1 is too large to be a firmware image").arg(path)
                  : tr("Could not read %1").arg(path));
    return;
  }
  m_image = f.readAll();
  m_imagePath = path;
  m_imageFile->setText(path);
  clearBanner();
  recheckImage();
}

void FirmwareWidget::recheckImage() {
  for (Row &r : m_checkRows)
    r.frame->deleteLater();
  m_checkRows.clear();
  m_haveCheck = false;
  m_imageFacts->clear();
  if (m_image.isEmpty()) {
    updateButtons();
    return;
  }
  m_check = fwimage::checkImage(m_image, m_key.get(), m_facts);
  m_haveCheck = true;
  if (m_check.header.ok)
    m_imageFacts->setText(tr("Version %1  ·  %2 bytes")
                              .arg(m_check.header.version)
                              .arg(m_image.size()));
  auto *lay = qobject_cast<QVBoxLayout *>(m_checkHost->layout());
  for (const fwimage::Check &c : m_check.checks) {
    Row r = makeRow(c.title);
    r.frame->setParent(m_checkHost);
    setRow(r, c.level, c.detail);
    lay->addWidget(r.frame);
    r.frame->show();
    m_checkRows.append(r);
  }
  updateButtons();
}

// ---- board ----

void FirmwareWidget::onReadBoard() {
  const int idx = m_ports->findText(m_ports->currentText());
  readBoard(idx >= 0 ? m_ports->itemData(idx).toString()
                     : m_ports->currentText().trimmed());
}

void FirmwareWidget::readBoard(const QString &port) {
  if (port.isEmpty())
    return;
  clearBanner();
  resetSteps();
  m_haveInfo = false;
  m_facts = {};
  releasePort();
  PortArbiter::instance().acquire(port, this); // the main link lets go of it
  m_port = port;
  setState(State::Opening);
  appendLog(tr("opening %1").arg(port));
  emit doOpen(port);
}

void FirmwareWidget::onOpened(bool ok, const QString &msg) {
  appendLog(msg);
  if (!ok) {
    releasePort();
    setBanner(Level::Fail, msg);
    setState(State::Idle);
    return;
  }
  emit doProbe();
}

void FirmwareWidget::onProbed(bool ok, const bootproto::BoardInfo &info,
                              const QString &msg) {
  if (!ok) {
    releasePort();
    setBanner(Level::Fail,
              tr("No loader answered on this port. The board has to be in "
                 "update mode to be flashed. %1")
                  .arg(msg));
    setRow(m_steps[1], Level::Fail, tr("no answer"));
    setState(State::Idle);
    return;
  }
  m_info = info;
  m_haveInfo = true;
  const QString dash = QStringLiteral("—");
  auto set = [this](const QString &key, const QString &v) {
    for (int i = 0; i < m_boardKeys.size(); ++i)
      if (m_boardKeys[i]->text() == key)
        m_boardVals[i]->setText(v);
  };
  set(tr("Port"), m_port);
  m_facts = {};
  m_facts.known = true;
  setRow(m_steps[0], Level::Pass, tr("the board is in a loader"));
  if (info.detailed) {
    set(tr("Mode"), tr("Update mode (loader %1)").arg(info.stage));
    set(tr("Board"),
        info.boardId ? tr("id 0x%1").arg(info.boardId, 4, 16, QLatin1Char('0'))
                     : tr("not enforced"));
    set(tr("Installed"),
        info.imageState == 0
            ? tr("none, or does not verify")
            : tr("version %1%2")
                  .arg(info.installed)
                  .arg(info.imageState == 2 ? tr(" (below the floor)")
                                            : QString()));
    set(tr("Rollback floor"), kv(info.floor));
    set(tr("Loader"),
        tr("stage %1 · v%2").arg(info.stage).arg(info.loaderVersion));
    set(tr("Signing key"), QString::fromLatin1(info.keyFp.toHex()));
    m_facts.floor = info.floor;
    m_facts.installed = info.imageState == 0 ? 0 : info.installed;
    m_facts.maxBody = info.maxBody;
    m_facts.stage = info.stage;
    m_facts.boardId = info.boardId;
    m_facts.keyFp = info.keyFp;
    setRow(m_steps[1], Level::Pass,
           tr("stage %1, installed %2, floor %3")
               .arg(info.stage)
               .arg(info.imageState == 0 ? tr("none") : kv(info.installed))
               .arg(info.floor));
    if (info.imageState == 0)
      setBanner(Level::Fail,
                tr("This board is waiting in update mode. The application on "
                   "it does not verify, so it will not start. Flash a signed "
                   "application to bring it back. Nothing else is needed: no "
                   "debugger, no BOOT button."));
  } else {
    set(tr("Mode"),
        tr("Update mode (older loader, protocol %1)").arg(info.protocol));
    for (const QString &k : {tr("Board"), tr("Installed"), tr("Rollback floor"),
                             tr("Loader"), tr("Signing key")})
      set(k, tr("not reported by this loader"));
    setRow(m_steps[1], Level::Warn,
           tr("an older loader: it reports no version, floor or key, and "
              "cannot resume"));
  }
  appendLog(tr("loader answered: protocol %1").arg(info.protocol));
  recheckImage();
  setState(State::Ready);
}

// ---- flashing ----

void FirmwareWidget::onFlash() {
  if (m_state != State::Ready || !m_haveCheck || !m_check.canFlash || m_armed)
    return;
  const QString text =
      tr("Flash version %1 (%2 bytes) to the board on %3?\n\nThe firmware on "
         "it is erased first. Do not unplug it until this finishes.")
          .arg(m_check.header.version)
          .arg(m_image.size())
          .arg(m_port);
  if (!m_confirm(text))
    return;
  clearBanner();
  for (int i = 2; i < 6; ++i)
    setRow(m_steps[i], Level::Info, QString());
  m_bar->setValue(0);
  setRow(m_steps[2], Level::Info, tr("up to 8 s"), QStringLiteral("▶"));
  m_writeClock.invalidate();
  setState(State::Flashing);
  appendLog(tr("flashing version %1").arg(m_check.header.version));
  emit doFlash(m_image);
}

void FirmwareWidget::onResume() {
  clearBanner();
  setRow(m_steps[3], Level::Info, tr("asking the board where it got to"),
         QStringLiteral("▶"));
  m_writeClock.invalidate();
  setState(State::Flashing);
  appendLog(tr("resuming"));
  emit doResume(m_image);
}

void FirmwareWidget::onStartOver() {
  // A full flash from the erase: the same path as the first time.
  setState(State::Ready);
  onFlash();
}

void FirmwareWidget::onCancel() {
  if (m_worker)
    m_worker->requestCancel();
  m_cancel->setEnabled(false);
}

void FirmwareWidget::onProgress(int step, quint32 done, quint32 total) {
  switch (Step(step)) {
  case Step::Erase:
    setRow(m_steps[2], Level::Pass, tr("done"));
    setRow(m_steps[3], Level::Info, QString(), QStringLiteral("▶"));
    m_writeClock.start();
    break;
  case Step::Write: {
    if (!m_writeClock.isValid())
      m_writeClock.start();
    const double pct = total ? double(done) / total : 0.0;
    m_bar->setValue(int(pct * 1000));
    const qint64 ms = m_writeClock.elapsed();
    QString stats = tr("Written %1 / %2 bytes").arg(done).arg(total);
    if (ms > 500 && done) {
      const double bps = done * 1000.0 / ms;
      stats += tr("  ·  %1  ·  %2 s left")
                   .arg(rate(bps))
                   .arg(std::lround((total - done) / bps));
    }
    m_stats->setText(stats);
    setRow(m_steps[3], Level::Info, tr("%1 of %2 bytes").arg(done).arg(total),
           QStringLiteral("▶"));
    if (done >= total) {
      setRow(m_steps[3], Level::Pass, tr("%1 bytes").arg(total));
      setRow(m_steps[4], Level::Info,
             tr("the board checks the signature itself"), QStringLiteral("▶"));
    }
    break;
  }
  case Step::Verify:
    setRow(m_steps[4], Level::Pass, tr("the board accepts the image"));
    break;
  default:
    break;
  }
}

void FirmwareWidget::onFinished(bool ok, bool needErase, bool timedOut,
                                const QString &msg) {
  appendLog(ok ? tr("verified on the board") : msg);
  if (ok) {
    setRow(m_steps[4], Level::Pass, tr("the board accepts the image"));
    setRow(m_steps[5], Level::Info, tr("restarting"), QStringLiteral("▶"));
    emit doRun();
    return;
  }
  // Which step stopped it.
  int at = 3;
  for (int i = 2; i < 6; ++i)
    if (m_steps[i].mark->text() == QStringLiteral("▶")) {
      at = i;
      break;
    }
  setRow(m_steps[at], timedOut ? Level::Warn : Level::Fail, msg);
  const bool cancelled = msg == QStringLiteral("Cancelled");
  const bool canResume = !needErase && m_info.protocol >= 2 && at == 3;
  if (cancelled && canResume)
    setBanner(Level::Warn,
              tr("Stopped. The board kept what was written; you can carry on "
                 "from there or start over."));
  else if (canResume || (timedOut && m_info.protocol >= 2 && at == 3))
    setBanner(Level::Warn,
              tr("The link dropped. The board may have kept what was "
                 "written, and you can try to carry on from there instead of "
                 "starting again."));
  else
    setBanner(Level::Fail,
              tr("The update did not finish: %1. The board stays in update "
                 "mode, so you can flash again.")
                  .arg(msg));
  setState(State::Interrupted);
  if (!(canResume || (timedOut && m_info.protocol >= 2 && at == 3)))
    m_resume->hide();
}

void FirmwareWidget::onRan(bool ok, const QString &msg) {
  if (!ok) {
    setRow(m_steps[5], Level::Fail, msg);
    setBanner(Level::Fail, tr("The image is in the board, but it would not "
                              "start: %1")
                               .arg(msg));
    setState(State::Ready);
    return;
  }
  setRow(m_steps[5], Level::Pass, tr("the board restarted"));
  m_bar->setValue(1000);
  m_stats->clear();
  appendLog(tr("run: the board restarted"));
  setBanner(Level::Pass,
            tr("Version %1 is installed and the board restarted. Read the "
               "board again once it is back to confirm.")
                .arg(m_check.header.version));
  releasePort();
  setState(State::Done);
}

void FirmwareWidget::releasePort() {
  if (m_port.isEmpty())
    return;
  emit doClose();
  PortArbiter::instance().release(m_port, this);
  m_port.clear();
}
