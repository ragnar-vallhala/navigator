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
#include "SerialBootTransport.h"

std::unique_ptr<SerialBootTransport>
SerialBootTransport::open(const QString &portName, QString *error) {
  std::unique_ptr<SerialBootTransport> t(new SerialBootTransport());
  t->m_port.setPortName(portName);
  t->m_port.setBaudRate(115200);
  t->m_port.setDataBits(QSerialPort::Data8);
  t->m_port.setParity(QSerialPort::NoParity);
  t->m_port.setStopBits(QSerialPort::OneStop);
  t->m_port.setFlowControl(QSerialPort::NoFlowControl);
  if (!t->m_port.open(QIODevice::ReadWrite)) {
    if (error)
      *error = t->m_port.errorString();
    return nullptr;
  }
  t->m_port.clear();
  return t;
}

bool SerialBootTransport::write(const QByteArray &bytes) {
  if (m_port.write(bytes) != bytes.size())
    return false;
  return m_port.waitForBytesWritten(2000);
}

QByteArray SerialBootTransport::readSome(int timeoutMs) {
  if (m_port.bytesAvailable() == 0 && !m_port.waitForReadyRead(timeoutMs))
    return {};
  // A frame arrives in pieces; give the rest a moment so one call returns it.
  m_port.waitForReadyRead(5);
  return m_port.readAll();
}

void SerialBootTransport::discardInput() {
  m_port.waitForReadyRead(0);
  m_port.readAll();
  m_port.clear(QSerialPort::Input);
}
