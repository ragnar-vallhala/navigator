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
#include <QByteArray>
#include <QObject>
#include <QString>
#include <atomic>
#include <functional>
#include <memory>

// Runs the uploader off the GUI thread. It owns the open port: opened once,
// then probe / flash / resume / run reuse it, and closePort() lets it go.
// All slots run on the worker's thread; requestCancel() is safe from any thread.
class FirmwareWorker : public QObject {
  Q_OBJECT
public:
  using TransportFactory =
      std::function<std::unique_ptr<bootproto::BootTransport>(
          const QString &port, QString *error)>;

  explicit FirmwareWorker(TransportFactory factory, QObject *parent = nullptr);

  void requestCancel() { m_cancel = true; }

public slots:
  void openPort(const QString &port);
  void closePort();
  void probe();
  void flash(const QByteArray &image);
  void resume(const QByteArray &image);
  void runApp();

signals:
  void opened(bool ok, const QString &message);
  void probed(bool ok, const bootproto::BoardInfo &info,
              const QString &message);
  void progress(int step, quint32 done, quint32 total);
  // `step` is the last step reached; `outcome` describes why it stopped.
  void finished(bool ok, bool needErase, bool timedOut, const QString &message);
  void ran(bool ok, const QString &message);
  void log(const QString &line);

private:
  void report(const bootproto::Outcome &o);

  TransportFactory m_factory;
  std::unique_ptr<bootproto::BootTransport> m_transport;
  bootproto::DialectAuto m_dialect;
  std::unique_ptr<bootproto::BootUploader> m_uploader;
  std::atomic<bool> m_cancel{false};
};
