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

#include "NavlinkRouter.h"
#include "ParamValueMsg.h"
#include "SecureLink.h"
#include "Types.h"
#include <QByteArray>
#include <QElapsedTimer>
#include <QObject>
#include <QString>
#include <QTimer>
#include <functional>

/**
 * Decodes the binary NavLink v2 telemetry stream emitted by the Vayu firmware
 * (sync 0x56, version byte, length, payload, CRC). Frames are parsed by
 * `NavlinkRouter` against the generated codec and surfaced as typed signals
 * (attitude, IMU, motor, flight-mode, calibration, etc.). No ASCII framing.
 */
class DroneProtocol : public QObject {
  Q_OBJECT

public:
  explicit DroneProtocol(QObject *parent = nullptr);

public slots:
  void processData(const QByteArray &data);
  // Retained for the Advanced ▸ CRC toggle, but now a no-op: the NavLink v2
  // parser always verifies CRC-16 and there is no bypass.
  void setCrcCheck(bool) {}
  // Link went down / closed: emit any half-received STATUSTEXT as incomplete.
  void flushPendingLog();

public:
  // The secured link (navlink spec 11). Same thread as processData().
  SecureLink &secureLink() { return m_sec; }
  // What to write for a frame the GCS built: sealed, unchanged, or empty when it
  // must not be sent (the link is keyed and not secured yet).
  QByteArray secureTransmit(const QByteArray &frame);
  // Where an unsealed KEY_RESULT goes (it carries the new key in the clear): it
  // never reaches the router, the packet signals or the dissector. Unset, or
  // when nothing is waiting for one, it is dropped. The sink must wipe it.
  std::function<void(const QByteArray &frame)> keyResultSink;
  // Milliseconds on the clock SecureLink uses.
  uint32_t secureNowMs() const;

signals:
  // Frames SecureLink wants on the wire by itself: HS_HELLO, the promoting PING.
  // Written raw by the engine (already sealed or exempt).
  void secureFrameToSend(const QByteArray &frame);
  // The link security state changed (SecureLink::State as an int).
  void linkSecurityChanged(int state);
  void imuReceived(const ImuData &data);
  void attitudeReceived(const AttitudeData &data);
  void rcReceived(const RcData &data);
  void motorReceived(const MotorData &data);
  void controlLoopDataReceived(const ControlLoopData &data);
  void estPerfReceived(const EstPerfData &data);
  void baroReceived(const BaroData &data);
  void batteryReceived(const BatteryData &data);
  void failsafeStatusReceived(const FailsafeStatusData &data);
  void gpsRawReceived(const GpsRawData &data);
  void verticalStateReceived(const VerticalStateData &data);
  void notchStatusReceived(const NotchStatusData &data);
  void hslStatusReceived(const HslStatusData &data);
  void flightModeReceived(quint8 mode, quint8 source);
  void logReceived(const QString &message);
  // The whole text of one FC status message, after chunk reassembly.
  void statusTextReceived(quint8 severity, const QString &text);
  void faultReceived(const FaultEvent &fault);
  void statusReceived(const QString &message);
  void calibrationUpdateReceived(const CalibrationUpdate &update);
  void heartbeatReceived(uint64_t timestamp, uint8_t deviceId);
  // HEARTBEAT's nav_state and capabilities word (the parameter service reads
  // PARAMS from it and derives the armed state from nav_state).
  void capabilitiesReceived(quint8 navState, quint32 capabilities);
  void paramValueReceived(const params::ParamCodec::ValueMsg &m);
  // Time-sync RESPONSE (0xB): the four NTP timestamps (t4 captured on receipt,
  // on the worker thread). MainWindow feeds these to TimeSyncEstimator.
  void timeSyncResponse(quint8 seq, quint64 t1, quint64 t2, quint64 t3,
                        quint64 t4);
  void perfReceived(const PerfReport &report);
  void taskNameReceived(int taskId, const QString &name);
  // FC's COMMAND_ACK for a sent command, correlated by (command msgid, reqSeq).
  void commandAckReceived(quint32 command, quint8 reqSeq, quint8 result);
  // Upload-session replies (XFER_INFO / XFER_ACK); feed core/XferUploader.
  void xferInfoReceived(quint8 session, quint8 result, quint16 chunkSize,
                        quint32 totalSize);
  void xferAckReceived(quint8 session, quint8 flags, quint8 result,
                       quint32 nextOffset);
  void timeSyncRequested();
  void unknownPacket(const QByteArray &raw);
  void packetReceived(const QByteArray &packet);

private:
  QByteArray m_buffer;
  QTimer *m_flushTimer = nullptr; // stale STATUSTEXT groups, router thread
  QTimer *m_secTimer = nullptr;   // SecureLink handshake / resync, 1 Hz
  QElapsedTimer m_secClock;
  SecureLink m_sec;
  void parseBuffer();

  // NavLink v2 receive path (navlink/INTEGRATION.md). parseBuffer() demuxes v2
  // frames (byte1 == 0x02) off the shared byte stream and hands them to the
  // router, which decodes + dispatches. Its hooks (set in our ctor) re-emit the
  // existing Qt signals, so TelemetryEngine / VehicleState / the UI are
  // unchanged. The generated codec lives only inside NavlinkRouter.
  NavlinkRouter m_v2Router;
};
