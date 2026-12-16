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
#include "TelemetryEngine.h"

#include "SerialManager.h"
#include "UdpManager.h"

#include "NavState.h"
#include <QDateTime>
#include <QMetaType>
#include <QStringList>
#include <cstring>
#include <optional>

TelemetryEngine::TelemetryEngine(QObject *parent)
    : QObject(parent), m_protocol(new DroneProtocol(this)),
      m_serial(new SerialManager(this)), m_udp(new UdpManager(this)) {

  // The parser now lives on the worker thread, so DroneProtocol's struct-carrying
  // signals reach the GUI widgets (control-loop / perf / calibration) via QUEUED
  // connections — register the payload metatypes so the copies marshal correctly.
  qRegisterMetaType<ImuData>("ImuData");
  qRegisterMetaType<AttitudeData>("AttitudeData");
  qRegisterMetaType<RcData>("RcData");
  qRegisterMetaType<MotorData>("MotorData");
  qRegisterMetaType<ControlLoopData>("ControlLoopData");
  qRegisterMetaType<EstPerfData>("EstPerfData");
  qRegisterMetaType<CalibrationUpdate>("CalibrationUpdate");
  qRegisterMetaType<PerfReport>("PerfReport");
  qRegisterMetaType<FaultEvent>("FaultEvent");
  qRegisterMetaType<params::ParamCodec::ValueMsg>(
      "params::ParamCodec::ValueMsg");

  m_elapsed.start();

  // Link keys, and the pairing flow that makes them (spec 11.7). The folder is
  // set by the app (setKeyStoreDir); until then the store is empty.
  m_keyStore = new LinkKeyStore(QString());
  m_vault = new KeyVault(m_keyStore, this);
  m_pairing = new PairingService(m_protocol, m_vault, this);
  connect(m_pairing, &PairingService::sendFrame, this,
          &TelemetryEngine::writeRaw);
  connect(m_pairing, &PairingService::finished, this,
          [this](PairingService::Outcome o, quint16 w, const QString &id,
                 const QString &fp) {
            emit pairingFinished(static_cast<int>(o), w, id, fp);
            publishKeyInfo();
          });
  // A keyed vehicle announces its key id: use the stored key with that id. The
  // key may come from the OS keychain, which can take long; the link stays
  // "no key" meanwhile and nothing here waits.
  m_protocol->secureLink().onKeyWanted = [this](uint32_t keyId) {
    if (keyId != m_wantedKeyId)
      m_keyBlocked = false;
    m_wantedKeyId = keyId;
    loadWantedKey();
  };
  // The rollback watermark survives a restart.
  m_protocol->secureLink().onBootCounter = [this](uint32_t boot) {
    const SecureLink::Uid uid = m_protocol->secureLink().vehicleUid();
    m_keyStore->noteBootCounter(uid, boot);
  };

  // Frames the secured link sends on its own (HELLO, the promoting PING).
  connect(m_protocol, &DroneProtocol::secureFrameToSend, this,
          &TelemetryEngine::writeRaw);
  connect(m_protocol, &DroneProtocol::linkSecurityChanged, this,
          &TelemetryEngine::linkSecurityChanged);
  connect(m_protocol, &DroneProtocol::linkSecurityChanged, this,
          [this](int) { publishKeyInfo(); });

  // --- Live transports → parser. Both transports are children of the engine,
  // so after moveToThread() these are same-thread (direct) connections and the
  // socket is drained on the worker thread. onLiveBytes() tees to the recorder
  // and (unless replaying) feeds the parser. ---
  connect(m_serial, &SerialManager::dataReceived, this,
          &TelemetryEngine::onLiveBytes);
  connect(m_udp, &UdpManager::dataReceived, this,
          &TelemetryEngine::onLiveBytes);

  // --- Forward transport status/error/tx to the GUI (auto-queued). ---
  connect(m_serial, &SerialManager::connectionStateChanged, this,
          [this](bool c) {
            if (!c)
              m_protocol->flushPendingLog();
            emit connectionStateChanged(c, /*isUdp=*/false);
          });
  connect(m_udp, &UdpManager::connectionStateChanged, this, [this](bool c) {
    if (!c)
      m_protocol->flushPendingLog();
    emit connectionStateChanged(c, /*isUdp=*/true);
  });
  connect(m_serial, &SerialManager::errorOccurred, this,
          [this](const QString &m) { emit errorOccurred(m, /*isUdp=*/false); });
  connect(m_udp, &UdpManager::errorOccurred, this,
          [this](const QString &m) { emit errorOccurred(m, /*isUdp=*/true); });
  connect(m_serial, &SerialManager::dataSent, this,
          [this](const QByteArray &p) { emit txPacket(p); });
  connect(m_udp, &UdpManager::dataSent, this,
          [this](const QByteArray &p) { emit txPacket(p); });

  // --- Wire-packet counter: one tick per valid + unknown packet. This is the
  // true inbound packet rate (DroneProtocol emits packetReceived for every
  // valid packet, unknownPacket for malformed). ---
  auto bumpCount = [this] {
    QMutexLocker lock(&m_mutex);
    ++m_state.packetCount;
  };
  connect(m_protocol, &DroneProtocol::packetReceived, this, bumpCount);
  connect(m_protocol, &DroneProtocol::unknownPacket, this, bumpCount);

  // Live packet-type-filtered export: write each kept wire packet verbatim to a
  // replayable .bin. Runs on the worker thread (same as the recorder).
  connect(m_protocol, &DroneProtocol::packetReceived, this,
          [this](const QByteArray &pkt) {
            if (!m_exporting || pkt.size() < 2)
              return;
            const int type = (static_cast<quint8>(pkt[1]) >> 4) & 0x0F;
            if (m_exportMask & static_cast<quint16>(1u << type))
              m_exporter.writeFrame(quint64(m_elapsed.nsecsElapsed() / 1000),
                                    pkt);
          });

  // --- High-rate state signals: consumed here to update the store. These are
  // NEVER re-wired to the UI; the UI pulls snapshot() at the render rate. ---
  connect(m_protocol, &DroneProtocol::imuReceived, this,
          [this](const ImuData &d) {
            QMutexLocker lock(&m_mutex);
            m_state.imu = d;
            m_state.lastImuMs = QDateTime::currentMSecsSinceEpoch();
          });

  connect(m_protocol, &DroneProtocol::attitudeReceived, this,
          [this](const AttitudeData &d) {
            QMutexLocker lock(&m_mutex);
            m_state.attitude = d;
            m_state.lastAttMs = QDateTime::currentMSecsSinceEpoch();
            // Per-packet std-dev accumulation (must not be down-sampled to the
            // render rate); computed values are published in the snapshot.
            m_attStats[0].push(d.roll);
            m_attStats[1].push(d.pitch);
            m_attStats[2].push(d.yaw);
            m_state.rollStd = m_attStats[0].stdDev();
            m_state.pitchStd = m_attStats[1].stdDev();
            m_state.yawStd = m_attStats[2].stdDev();
          });

  connect(m_protocol, &DroneProtocol::rcReceived, this,
          [this](const RcData &d) {
            QMutexLocker lock(&m_mutex);
            m_state.rc = d;
            m_state.lastRcMs = QDateTime::currentMSecsSinceEpoch();
          });

  connect(m_protocol, &DroneProtocol::motorReceived, this,
          [this](const MotorData &d) {
            QMutexLocker lock(&m_mutex);
            m_state.motors = d;
            m_state.lastMotorMs = QDateTime::currentMSecsSinceEpoch();
          });

  connect(m_protocol, &DroneProtocol::baroReceived, this,
          [this](const BaroData &d) {
            QMutexLocker lock(&m_mutex);
            m_state.baro = d;
            m_state.lastBaroMs = QDateTime::currentMSecsSinceEpoch();
          });

  connect(m_protocol, &DroneProtocol::batteryReceived, this,
          [this](const BatteryData &d) {
            QMutexLocker lock(&m_mutex);
            m_state.battery = d;
            m_state.lastBatteryMs = QDateTime::currentMSecsSinceEpoch();
          });

  connect(m_protocol, &DroneProtocol::failsafeStatusReceived, this,
          [this](const FailsafeStatusData &d) {
            QMutexLocker lock(&m_mutex);
            m_state.failsafe = d;
            m_state.lastFailsafeMs = QDateTime::currentMSecsSinceEpoch();
          });

  connect(m_protocol, &DroneProtocol::gpsRawReceived, this,
          [this](const GpsRawData &d) {
            QMutexLocker lock(&m_mutex);
            m_state.gps = d;
            m_state.lastGpsMs = QDateTime::currentMSecsSinceEpoch();
          });

  connect(m_protocol, &DroneProtocol::verticalStateReceived, this,
          [this](const VerticalStateData &d) {
            QMutexLocker lock(&m_mutex);
            m_state.vertical = d;
            m_state.lastVerticalMs = QDateTime::currentMSecsSinceEpoch();
          });

  connect(m_protocol, &DroneProtocol::flightModeReceived, this,
          [this](quint8 mode, quint8 source) {
            QMutexLocker lock(&m_mutex);
            m_state.flightMode = mode;
            m_state.flightModeSource = source;
          });

  connect(m_protocol, &DroneProtocol::statusReceived, this,
          [this](const QString &msg) {
            // PACKET_TYPE_SYSTEM_STATUS is multiplexed across origins; only the
            // SYS_STATE origin decodes to a real state name. Ignore anything
            // that isn't a recognised state (the binary HEALTH counters get
            // stringified to non-printable bytes upstream).
            bool isState = false;
            const bool armed = navstate::armedByName(msg, &isState);
            if (!isState)
              return;
            QMutexLocker lock(&m_mutex);
            m_state.vehicleState = msg;
            // ARMED / IN_AIR / FAILSAFE and UNKNOWN count as armed (one rule,
            // protocol/NavState.h) so the operator can always recover (DISARM
            // stays available) and locks stay on for a state we do not know.
            m_state.armed = armed;
          });
}

void TelemetryEngine::onLiveBytes(const QByteArray &b) {
  // While a key request is outstanding the answer may carry the new key in the
  // clear: no raw copy of the stream may be kept.
  if (m_recorder.isOpen() && !m_pairing->quiet())
    m_recorder.writeFrame(quint64(m_elapsed.nsecsElapsed() / 1000), b);
  if (m_acceptLive)
    feedBytes(b);
}

void TelemetryEngine::feedBytes(const QByteArray &data) {
  m_protocol->processData(data);
}

VehicleState TelemetryEngine::snapshot() const {
  QMutexLocker lock(&m_mutex);
  return m_state;
}

// ---- Command API (runs on the worker thread) -------------------------------

void TelemetryEngine::openSerial(const QString &port, int baud) {
  const bool ok = m_serial->open(port, baud);
  emit linkOpened(ok, port, /*isUdp=*/false);
}

void TelemetryEngine::bindUdp(int port) {
  const bool ok = m_udp->bind(static_cast<quint16>(port));
  emit linkOpened(ok, QStringLiteral("udp:%1").arg(port), /*isUdp=*/true);
}

void TelemetryEngine::closeLinks() {
  m_protocol->flushPendingLog(); // before the transports close
  m_udp->close();
  m_serial->close();
}

void TelemetryEngine::send(const QByteArray &frame) {
  // The secured link seals it (or lets it through, or refuses it: a keyed vehicle
  // we have no session with gets nothing in the clear).
  const QByteArray pkt = m_protocol->secureTransmit(frame);
  if (pkt.isEmpty())
    return;
  writeRaw(pkt);
}

void TelemetryEngine::writeRaw(const QByteArray &pkt) {
  // Route to the active transport: UDP (ESP bridge) wins, else the wired serial.
  if (m_udp->isOpen())
    m_udp->write(pkt);
  else if (m_serial->isOpen())
    m_serial->write(pkt);
}

void TelemetryEngine::setAutoReconnect(bool on) {
  m_serial->setAutoReconnect(on);
}

void TelemetryEngine::setReconnectInterval(int ms) {
  m_serial->setReconnectIntervalMs(ms);
}

void TelemetryEngine::setReplayMode(bool on) { setLiveFeed(!on); }

void TelemetryEngine::setLiveFeed(bool on) { m_acceptLive = on; }

void TelemetryEngine::startRecording(const QString &path,
                                     qulonglong startWallClockMs) {
  if (m_recorder.isOpen())
    return;
  m_recorder.open(path, /*protocolVersion=*/1, startWallClockMs);
}

void TelemetryEngine::stopRecording() {
  if (m_recorder.isOpen())
    m_recorder.close();
}

void TelemetryEngine::startExport(const QString &path, int typeMask) {
  if (m_exporter.isOpen())
    m_exporter.close();
  m_exportMask = static_cast<quint16>(typeMask);
  m_exporting = m_exporter.open(path, /*protocolVersion=*/1,
                                quint64(QDateTime::currentMSecsSinceEpoch()));
  emit exportStateChanged(m_exporting, m_exporting ? path : QString());
}

void TelemetryEngine::stopExport() {
  if (m_exporter.isOpen())
    m_exporter.close();
  m_exporting = false;
  emit exportStateChanged(false, QString());
}

void TelemetryEngine::setKeyStoreDir(const QString &dir) {
  LinkKeyStore *old = m_keyStore;
  m_keyStore = new LinkKeyStore(dir);
  m_vault->setStore(m_keyStore);
  delete old;
  m_vault->migrate([](KeyVault::MigrateReport) {});
}

void TelemetryEngine::setSecretBackend(SecretBackend *backend) {
  m_vault->setBackend(backend);
  m_vault->migrate([](KeyVault::MigrateReport) {});
}

void TelemetryEngine::retryKeyLoad() {
  m_keyBlocked = false;
  loadWantedKey();
}

void TelemetryEngine::loadWantedKey() {
  // m_keyBlocked: a failed fetch is not repeated on every CAPABILITIES (each
  // would raise another unlock prompt); only Retry, or a new key id, asks again.
  if (m_keyLoading || m_keyBlocked || m_wantedKeyId == 0)
    return;
  SecureLink &sec = m_protocol->secureLink();
  if (sec.hasKey() && sec.keyId() == m_wantedKeyId)
    return;
  for (const LinkKeyStore::Meta &m : m_keyStore->metas()) {
    if (m.keyId != m_wantedKeyId)
      continue;
    m_keyLoading = true;
    emit keyStoreStatus(-1, QStringLiteral("Getting the key..."));
    const uint32_t wanted = m_wantedKeyId;
    m_vault->fetch(m.uid, [this,
                           wanted](KeyVault::FetchResult r,
                                   std::optional<LinkKeyStore::Record> rec) {
      m_keyLoading = false;
      m_keyBlocked = r != KeyVault::FetchResult::Ok;
      if (r == KeyVault::FetchResult::Ok && rec.has_value() &&
          wanted == m_wantedKeyId) {
        m_protocol->secureLink().setKey(rec->key, rec->uid, rec->lastBootCtr);
        std::memset(rec->key.data(), 0, rec->key.size());
      }
      QString text = KeyVault::describe(r);
      if (r == KeyVault::FetchResult::Ok && rec.has_value())
        text =
            QStringLiteral("Key stored in the ") + m_vault->whereText(rec->uid);
      emit keyStoreStatus(static_cast<int>(r), text);
    });
    return;
  }
}

void TelemetryEngine::publishKeyInfo() {
  const SecureLink &sec = m_protocol->secureLink();
  if (!sec.hasKey()) {
    emit linkKeyInfo(false, QString(), QString(), sec.downgradeSeen());
    return;
  }
  const uint32_t id = sec.keyId();
  QString fp;
  for (const LinkKeyStore::Meta &m : m_keyStore->metas()) {
    if (m.keyId == id) {
      fp = LinkKeyStore::fingerprint(id, m.uid);
      break;
    }
  }
  emit linkKeyInfo(true, LinkKeyStore::keyIdText(id), fp, sec.downgradeSeen());
}

void TelemetryEngine::startPairing() {
  // A direct USB cable: the wired serial port, and not the network bridge.
  m_pairing->startPairing(m_serial->isOpen() && !m_udp->isOpen());
}

void TelemetryEngine::startKeyClear() {
  m_pairing->startClear(m_serial->isOpen() && !m_udp->isOpen());
}
