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
#include <QSerialPort>
#include <QString>
#include <memory>

// A loader on a serial port or a USB CDC device: 115200 8N1, which is what
// stage-1, stage-2 and the application console all use. Blocking, and meant to
// live on the worker thread that runs the uploader.
class SerialBootTransport : public bootproto::BootTransport {
public:
  // Opens `portName`. On failure returns null and fills `error`.
  static std::unique_ptr<SerialBootTransport> open(const QString &portName,
                                                   QString *error);

  bool write(const QByteArray &bytes) override;
  QByteArray readSome(int timeoutMs) override;
  void discardInput() override;

private:
  SerialBootTransport() = default;
  QSerialPort m_port;
};
