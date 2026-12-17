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
#include "FirmwareWorker.h"

#include <QMetaType>

using namespace bootproto;

FirmwareWorker::FirmwareWorker(TransportFactory factory, QObject *parent)
    : QObject(parent), m_factory(std::move(factory)) {
  qRegisterMetaType<bootproto::BoardInfo>("bootproto::BoardInfo");
}

void FirmwareWorker::openPort(const QString &port) {
  m_uploader.reset();
  m_transport.reset();
  QString err;
  m_transport = m_factory(port, &err);
  if (!m_transport) {
    emit opened(false, QStringLiteral("Could not open %1: %2").arg(port, err));
    return;
  }
  m_uploader = std::make_unique<BootUploader>(*m_transport, m_dialect);
  emit opened(true, QStringLiteral("Opened %1").arg(port));
}

void FirmwareWorker::closePort() {
  m_uploader.reset();
  m_transport.reset();
}

void FirmwareWorker::probe() {
  BoardInfo info;
  if (!m_uploader) {
    emit probed(false, info, QStringLiteral("The port is not open"));
    return;
  }
  const Outcome o = m_uploader->probe(&info);
  emit probed(o.ok, info, o.message);
}

void FirmwareWorker::report(const Outcome &o) {
  emit finished(o.ok, o.needErase, o.timedOut, o.message);
}

void FirmwareWorker::flash(const QByteArray &image) {
  m_cancel = false;
  if (!m_uploader) {
    emit finished(false, false, false, QStringLiteral("The port is not open"));
    return;
  }
  emit log(QStringLiteral("erasing"));
  const auto prog = [this](Step s, quint32 d, quint32 t) {
    emit progress(int(s), d, t);
  };
  const auto cancel = [this] { return m_cancel.load(); };
  report(m_uploader->flash(image, prog, cancel));
}

void FirmwareWorker::resume(const QByteArray &image) {
  m_cancel = false;
  if (!m_uploader) {
    emit finished(false, false, false, QStringLiteral("The port is not open"));
    return;
  }
  const auto prog = [this](Step s, quint32 d, quint32 t) {
    emit progress(int(s), d, t);
  };
  const auto cancel = [this] { return m_cancel.load(); };
  Outcome o = m_uploader->resume(image, prog, cancel);
  if (o.ok) {
    o = m_uploader->verify();
    if (o.ok)
      emit progress(int(Step::Verify), 1, 1);
  }
  report(o);
}

void FirmwareWorker::runApp() {
  if (!m_uploader) {
    emit ran(false, QStringLiteral("The port is not open"));
    return;
  }
  const Outcome o = m_uploader->run();
  emit ran(o.ok, o.message);
}
