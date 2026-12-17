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
#include "DroneProtocol.h"

#include "KeyProvisioning.h"
#include <QRandomGenerator>
#include <cstring>
#include "NavState.h"
#include <QString>
#include <cstdint>

void DroneProtocol::flushPendingLog() { m_v2Router.flushAll(); }

uint32_t DroneProtocol::secureNowMs() const {
  return static_cast<uint32_t>(m_secClock.elapsed());
}

QByteArray DroneProtocol::secureTransmit(const QByteArray &frame) {
  return m_sec.transmit(frame, secureNowMs());
}

DroneProtocol::DroneProtocol(QObject *parent) : QObject(parent) {
  m_secClock.start();
  m_sec.setRandom([](uint8_t *out, size_t n) {
    QRandomGenerator::system()->generate(out, out + n);
  });
  m_sec.onStateChanged = [this](SecureLink::State s) {
    emit linkSecurityChanged(static_cast<int>(s));
  };
  m_secTimer = new QTimer(this);
  m_secTimer->setInterval(1000);
  connect(m_secTimer, &QTimer::timeout, this, [this] {
    const QByteArrayList out = m_sec.tick(secureNowMs());
    for (const QByteArray &f : out)
      emit secureFrameToSend(f);
  });
  m_secTimer->start();

  // The router is not thread-safe and feed() runs on the engine's worker
  // thread (this object is a child of TelemetryEngine, which is moved there).
  // A child timer follows its parent through moveToThread(), so this fires on
  // the same thread as feed(): a half-received STATUSTEXT is flushed even when
  // the link goes quiet.
  m_flushTimer = new QTimer(this);
  m_flushTimer->setInterval(500);
  connect(m_flushTimer, &QTimer::timeout, this,
          [this] { m_v2Router.flushStale(); });
  m_flushTimer->start();
  // Wire the v2 router's leaf hooks to our existing Qt signals. Adding a leaf is
  // a one-liner here; the generated codec stays inside NavlinkRouter.
  m_v2Router.onAttitude = [this](const AttitudeData &a) {
    emit attitudeReceived(a);
  };
  m_v2Router.onImu = [this](const ImuData &d) { emit imuReceived(d); };
  m_v2Router.onRc = [this](const RcData &d) { emit rcReceived(d); };
  m_v2Router.onMotor = [this](const MotorData &d) { emit motorReceived(d); };
  m_v2Router.onControlLoop = [this](const ControlLoopData &d) {
    emit controlLoopDataReceived(d);
  };
  m_v2Router.onEstPerf = [this](const EstPerfData &d) {
    emit estPerfReceived(d);
  };
  m_v2Router.onBaro = [this](const BaroData &d) { emit baroReceived(d); };
  m_v2Router.onBattery = [this](const BatteryData &d) {
    emit batteryReceived(d);
  };
  m_v2Router.onFailsafeStatus = [this](const FailsafeStatusData &d) {
    emit failsafeStatusReceived(d);
  };
  m_v2Router.onGpsRaw = [this](const GpsRawData &d) { emit gpsRawReceived(d); };
  m_v2Router.onVerticalState = [this](const VerticalStateData &d) {
    emit verticalStateReceived(d);
  };
  m_v2Router.onNotchStatus = [this](const NotchStatusData &d) {
    emit notchStatusReceived(d);
  };
  m_v2Router.onHslStatus = [this](const HslStatusData &d) {
    emit hslStatusReceived(d);
  };
  m_v2Router.onFlightMode = [this](uint8_t mode, uint8_t source) {
    emit flightModeReceived(mode, source);
  };
  m_v2Router.onHeartbeat = [this](uint8_t navState, uint64_t ts, uint8_t dev) {
    // nav_state -> the state name TelemetryEngine matches on. A value this
    // build does not know is shown as UNKNOWN (and counts as armed), not dropped.
    emit statusReceived(QString::fromLatin1(navstate::name(navState)));
    emit heartbeatReceived(ts, dev);
  };
  m_v2Router.onHeartbeatCaps = [this](uint8_t navState, uint32_t caps) {
    emit capabilitiesReceived(navState, caps);
  };
  m_v2Router.onParamValue = [this](const params::ParamCodec::ValueMsg &m) {
    emit paramValueReceived(m);
  };
  m_v2Router.onLog = [this](const QString &line) { emit logReceived(line); };
  m_v2Router.onStatusText = [this](uint8_t severity, uint16_t,
                                   const QString &text) {
    emit statusTextReceived(severity, text);
  };
  m_v2Router.onFault = [this](const FaultEvent &f) { emit faultReceived(f); };
  m_v2Router.onCalibration = [this](const CalibrationUpdate &u) {
    emit calibrationUpdateReceived(u);
  };
  m_v2Router.onPerf = [this](const PerfReport &r) { emit perfReceived(r); };
  m_v2Router.onTaskName = [this](int id, const QString &name) {
    emit taskNameReceived(id, name);
  };
  m_v2Router.onTimeSync = [this](uint8_t seq, uint64_t t1, uint64_t t2,
                                 uint64_t t3, uint64_t t4) {
    emit timeSyncResponse(seq, t1, t2, t3, t4);
  };
  m_v2Router.onCommandAck = [this](uint32_t command, uint8_t reqSeq,
                                   uint8_t result) {
    static const char *const kRes[] = {"ACCEPTED", "TEMPORARILY_REJECTED",
                                       "DENIED",   "UNSUPPORTED",
                                       "FAILED",   "IN_PROGRESS"};
    const QString res = result < 6 ? QString::fromLatin1(kRes[result])
                                   : QString::number(result);
    emit commandAckReceived(command, reqSeq, result);
    emit logReceived(QStringLiteral("[ack] cmd %1 #%2 → %3")
                         .arg(command)
                         .arg(reqSeq)
                         .arg(res));
  };
  m_v2Router.onXferInfo = [this](uint8_t session, uint8_t result,
                                 uint16_t chunk, uint32_t total) {
    emit xferInfoReceived(session, result, chunk, total);
  };
  m_v2Router.onXferAck = [this](uint8_t session, uint8_t flags, uint8_t result,
                                uint32_t next) {
    emit xferAckReceived(session, flags, result, next);
  };
  // onSystemHealth intentionally left unset: no GCS consumer (parity with v1).
  m_v2Router.onDefault = [this](uint32_t msgid, int len) {
    emit logReceived(
        QStringLiteral("[navlink] v2 msgid %1 (%2 B)").arg(msgid).arg(len));
  };
}

void DroneProtocol::processData(const QByteArray &data) {
  m_buffer.append(data);
  parseBuffer();
}

void DroneProtocol::parseBuffer() {
  // Pure NavLink v2: every frame is sync(0x56) + version(0x02) + 10-byte header
  // + payload + CRC-16. Slice whole frames and hand them to the router, which
  // CRC-checks and dispatches to the typed hooks wired in the ctor. Anything
  // that isn't a v2 frame is surfaced as an unknown packet. The v1 wire path is
  // retired.
  while (true) {
    if (m_buffer.isEmpty())
      break;

    int syncIdx = m_buffer.indexOf(0x56);
    if (syncIdx == -1) {
      emit unknownPacket(m_buffer);
      m_buffer.clear();
      break;
    }
    if (syncIdx > 0) {
      emit unknownPacket(m_buffer.left(syncIdx));
      m_buffer.remove(0, syncIdx);
    }

    constexpr int kV2HeaderLen = 10; // sync,ver,len,flags,seq,sys,comp,msgid(3)
    if (m_buffer.size() < kV2HeaderLen)
      break; // wait for a full header (payload_len at [2])

    if (static_cast<quint8>(m_buffer[1]) != 0x02) {
      // Not a NavLink v2 frame — drop the false sync byte and rescan.
      emit unknownPacket(m_buffer.left(1));
      m_buffer.remove(0, 1);
      continue;
    }

    // A sealed frame (incompat flag 0x02, spec 11.2) carries a 6-byte counter and
    // a 16-byte tag where an ordinary one carries the 2-byte CRC.
    const bool sealed = static_cast<quint8>(m_buffer[3]) == 0x02;
    const int total =
        kV2HeaderLen + static_cast<uint8_t>(m_buffer[2]) + (sealed ? 22 : 2);
    if (m_buffer.size() < total)
      break; // wait for the rest of the frame

    {
      // KEY_RESULT holds the key in the clear: one path, then wiped.
      QByteArray head = m_buffer.left(kV2HeaderLen);
      if (!sealed && KeyProvisioning::isKeyResult(head)) {
        QByteArray kr = m_buffer.left(total);
        if (keyResultSink)
          keyResultSink(kr);
        KeyProvisioning::wipe(&kr);
        m_buffer.detach();
        std::memset(m_buffer.data(), 0, size_t(total));
        m_buffer.remove(0, total);
        continue;
      }
    }

    const QByteArray raw = m_buffer.left(total);
    // The secured link opens a sealed frame, takes the handshake reply, and
    // refuses what a keyed link must not accept. What it returns is an ordinary
    // cleartext frame (or nothing).
    const QByteArray frame = m_sec.receive(raw, secureNowMs());
    if (!frame.isEmpty()) {
      emit packetReceived(frame);
      m_v2Router.feed(frame); // CRC-check + typed dispatch (codec lives here)
    }
    m_buffer.remove(0, total);
  }
}
