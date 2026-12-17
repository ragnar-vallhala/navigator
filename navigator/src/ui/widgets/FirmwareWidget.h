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

#include "BootUploader.h"
#include "FirmwareWorker.h"
#include "FwImage.h"
#include <QByteArray>
#include <QElapsedTimer>
#include <QList>
#include <QThread>
#include <QWidget>
#include <functional>
#include <memory>

class QComboBox;
class QFrame;
class QLabel;
class QPlainTextEdit;
class QProgressBar;
class QPushButton;
class QTimer;

// The Firmware page: pick a signed image, read the board in update mode, check
// the image against it on this computer, flash with progress, resume after a
// dropped link, and recover a board whose application will not start. The board's
// own verify stays the last word.
class FirmwareWidget : public QWidget {
  Q_OBJECT
public:
  enum class State { Idle, Opening, Ready, Flashing, Interrupted, Done };

  explicit FirmwareWidget(QWidget *parent = nullptr);
  // For tests: the way a port is opened. Default: a real serial port.
  explicit FirmwareWidget(FirmwareWorker::TransportFactory factory,
                          QWidget *parent = nullptr);
  ~FirmwareWidget() override;

  // The public key images are checked against. Null: the board checks alone.
  void setKeySource(std::shared_ptr<fwimage::KeySource> key);
  // The courtesy half of "not while armed" (the board is the authority).
  void setArmed(bool armed);
  // Asked before anything is erased. Default: a message box.
  void setConfirm(std::function<bool(const QString &)> confirm) {
    m_confirm = std::move(confirm);
  }

  // Load and check an image file (what Choose image... does).
  void loadImageFile(const QString &path);
  // Open the port and read the board (what Read board does).
  void readBoard(const QString &port);

  // For tests.
  State state() const { return m_state; }
  QPushButton *flashButton() const { return m_flash; }
  QPushButton *resumeButton() const { return m_resume; }
  QPushButton *startOverButton() const { return m_startOver; }
  QPushButton *cancelButton() const { return m_cancel; }
  QString bannerText() const;
  bool bannerVisible() const;
  QString boardField(const QString &name) const;
  QString imageCheckText() const;
  QString stepDetail(int row) const;
  int stepLevel(int row) const; // fwimage::Level as int
  int progressPercent() const;
  QString logText() const;
  void flashClicked() { onFlash(); }

protected:
  void showEvent(QShowEvent *e) override;
  void hideEvent(QHideEvent *e) override;

signals:
  // Worker requests (queued onto the worker thread).
  void doOpen(const QString &port);
  void doClose();
  void doProbe();
  void doFlash(const QByteArray &image);
  void doResume(const QByteArray &image);
  void doRun();

private slots:
  void onOpened(bool ok, const QString &msg);
  void onProbed(bool ok, const bootproto::BoardInfo &info, const QString &msg);
  void onProgress(int step, quint32 done, quint32 total);
  void onFinished(bool ok, bool needErase, bool timedOut, const QString &msg);
  void onRan(bool ok, const QString &msg);

private:
  struct Row {
    QFrame *frame = nullptr;
    QLabel *mark = nullptr;
    QLabel *title = nullptr;
    QLabel *detail = nullptr;
    int level = int(fwimage::Level::Info);
  };

  void build();
  void startWorker(FirmwareWorker::TransportFactory factory);
  Row makeRow(const QString &title);
  void setRow(Row &r, fwimage::Level level, const QString &detail,
              const QString &mark = QString());
  void setState(State s);
  void setBanner(fwimage::Level level, const QString &text);
  void clearBanner();
  void refreshPorts();
  void recheckImage();
  void onChooseImage();
  void onChooseKey();
  void onReadBoard();
  void onFlash();
  void onResume();
  void onStartOver();
  void onCancel();
  void updateButtons();
  void releasePort();
  void appendLog(const QString &line);
  void resetSteps();

  std::unique_ptr<QThread> m_thread;
  FirmwareWorker *m_worker = nullptr;
  std::function<bool(const QString &)> m_confirm;

  State m_state = State::Idle;
  bool m_armed = false;
  QString m_port; // the port the worker has open, if any
  QByteArray m_image;
  QString m_imagePath;
  fwimage::Result m_check;
  bool m_haveCheck = false;
  fwimage::BoardFacts m_facts;
  bootproto::BoardInfo m_info;
  bool m_haveInfo = false;
  std::shared_ptr<fwimage::KeySource> m_key;
  QElapsedTimer m_writeClock;

  QComboBox *m_ports = nullptr;
  QPushButton *m_refresh = nullptr;
  QPushButton *m_read = nullptr;
  QLabel *m_banner = nullptr;
  QList<QLabel *> m_boardKeys, m_boardVals;
  QLabel *m_imageFile = nullptr;
  QPushButton *m_chooseImage = nullptr;
  QPushButton *m_chooseKey = nullptr;
  QLabel *m_keyNote = nullptr;
  QLabel *m_imageFacts = nullptr;
  QWidget *m_checkHost = nullptr;
  QList<Row> m_checkRows;
  Row m_steps[6];
  QProgressBar *m_bar = nullptr;
  QLabel *m_stats = nullptr;
  QPushButton *m_flash = nullptr;
  QPushButton *m_cancel = nullptr;
  QPushButton *m_resume = nullptr;
  QPushButton *m_startOver = nullptr;
  QPlainTextEdit *m_log = nullptr;
  QTimer *m_portTimer = nullptr;
};
