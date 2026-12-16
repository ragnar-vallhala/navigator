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
#include "MainWindow.h"
#include "protocol/PairingService.h"
#ifdef NAVIGATOR_HAS_KEYCHAIN
#include "protocol/QtKeychainBackend.h"
#endif
#include "ui/widgets/LinkSecurityPanel.h"
#include "ParamRoute.h"
#include "ParamService.h"
#include "PreflightSettings.h"
#ifdef NAVIGATOR_HAS_SITL
#include "ParamApplier.h"
#include "../widgets/AutotuneParamMap.h"
#endif
#include "ParamsPanel.h"
#include "DockPanelIds.h"
#include "DockShell.h"
#include "WindowFit.h"
#include "../core/ArmGate.h"
#include "../core/AckText.h"
#include "../core/FaultsModel.h"
#include "../core/Notify.h"
#include "../core/SettingsManager.h"
#include "../core/XferUploader.h"
#include "../protocol/CommandCodec.h"
#include "../protocol/XferWireLink.h"
#include "../replay/ReplaySource.h"
#include "../ui/widgets/AboutDialog.h"
#include "../ui/widgets/BatteryCalibDialog.h"
#include "../ui/widgets/AttitudePanel.h"
#include "../ui/widgets/LogsPanel.h"
#include "../ui/widgets/NumbersPanel.h"
#include "../ui/widgets/CommandPalette.h"
#include "../ui/widgets/RecentViewsOverlay.h"
#include "../ui/widgets/ReplayBar.h"
#include "../ui/widgets/ShortcutsEditorDialog.h"

#include <QDesktopServices>
#include <QFileDialog>
#include <QToolBar>
#include <QUrl>
#include "../core/Theme.h"
#include "../core/Units.h"
#include "../core/ui/Icons.h"
#include "comm/PortArbiter.h"

#include <QAction>
#include <QApplication>
#include <QButtonGroup>
#include <QCheckBox>
#include <QCloseEvent>
#include <QDateTime>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QFileInfo>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QPushButton>
#include <QScreen>
#include <QStringList>
#include <QSettings>
#include <QStandardPaths>
#include <QStatusBar>
#include <QVBoxLayout>
#include <QWidget>
#include <cmath>
#include <cstdint>
#include <cstring>

#ifdef NAVIGATOR_HAS_SITL
#include "../../vsim/SitlModule.h"
#include "../../vsim/VfsDir.h"
// Commands reach the in-app sim as NavLink frames through SitlModule::send(),
// the same frames a real FC gets. The firmware then runs its own CMD_SET_PID
// handler, which validates, applies to the live controllers AND persists to
// 0:pid.bin (host VFS -> $VAYU_VFS_DIR, default /tmp/vayu_vfs), so a tune
// survives a sim restart.
#endif

MainWindow::~MainWindow() = default;

MainWindow::MainWindow(QWidget *parent) : QMainWindow(parent) {
  setWindowTitle("Vayu GCS — Ground Control Station");
  setMinimumSize(1100, 700);
  resize(1300, 820);

  // Palette + stylesheet are applied in main() via Theme::apply() so
  // every dialog/secondary window picks them up; nothing to do here.

  // Back-end engine (Phase B): owns the parser + the live transports (serial +
  // UDP) + the recorder. It runs on a worker thread so the socket is drained the
  // instant data arrives, regardless of GUI/GL load. Created without a parent so
  // it can move to the worker; deleted when the worker finishes (a cross-thread
  // ~QObject from MainWindow's dtor would crash).
  m_engine = new TelemetryEngine();
  // The per-vehicle link keys (NavLink secured link) live under the app config.
  m_engine->setKeyStoreDir(
      QStandardPaths::writableLocation(QStandardPaths::AppConfigLocation) +
      QStringLiteral("/link-keys"));
  m_worker = new QThread(this);
  m_worker->setObjectName("telemetry");
  m_engine->moveToThread(m_worker);
  m_worker->start();
#ifdef NAVIGATOR_HAS_KEYCHAIN
  // The OS keychain, created on the worker (its jobs answer into that thread's
  // event loop, so nothing here waits for a locked keyring). NAVIGATOR_KEY_STORE
  // =file keeps the keys in the protected file instead (tests, support).
  if (qEnvironmentVariable("NAVIGATOR_KEY_STORE").toLower() !=
      QStringLiteral("file")) {
    TelemetryEngine *eng = m_engine;
    QMetaObject::invokeMethod(
        eng, [eng] { eng->setSecretBackend(new QtKeychainBackend(eng)); },
        Qt::QueuedConnection);
  }
#endif

  // If another subsystem (the in-sim RC bridge) claims our serial port, drop
  // the board connection so we never contend for the same tty.
  connect(&PortArbiter::instance(), &PortArbiter::revoked, this,
          [this](const QString &, QObject *owner) {
            if (owner == this && m_serialOpen) {
              m_logPanel->appendLog(
                  "[GCS] Port taken by the simulator RC — disconnected.");
              QMetaObject::invokeMethod(m_engine, "closeLinks",
                                        Qt::QueuedConnection);
            }
          });
  m_uiTimer = new QTimer(this);
  m_syncTimer = new QTimer(this);
  m_elapsed.start();

  // The dock host is the window: every page is a dock panel, laid out by the
  // workspace system (DockShell). There is no other layout.
  m_dock = new DockShell(this);
  connect(m_dock, &DockShell::layoutReset, this,
          [this] { Notify::info(this, tr("Layout reset")); });
  connect(m_dock, &DockShell::layoutProblem, this,
          [this](const QString &t) { Notify::warn(this, t); });

  // Command layer: built before the menu bar / shortcuts so both draw their
  // QActions from it (Phase-1 1g / FR-UX-19).
  m_cmds = new CommandRegistry(this);

  // Telemetry-source state machine (gcs-source-state-machine.md): the single
  // authority for tx-gating, the engine feed, and the toolbar/pill. In Replay
  // the toolbar goes read-only; the serial controls are usable only in Idle/Fc.
  buildSourceHooks();
  connect(&m_source, &SourceController::stateChanged, this,
          [this](SourceState now, SourceState was) {
            // A level reached under one source says nothing about the next:
            // without this, a level from a replayed log would carry into a live
            // link and hide the alert for a pack that is already low.
            if ((now == SourceState::Replay) != (was == SourceState::Replay))
              m_batteryAlert.reset();
            // The in-app sim's firmware rejects every command until its clock
            // is disciplined, and nothing else starts the handshake for it.
            if (now == SourceState::Sim) {
              m_tsEst.reset(); // a (re)started firmware: fresh clock
              startTimeSync();
            } else if (was == SourceState::Sim)
              stopTimeSync();
            if (m_toolbar) {
              m_toolbar->setReplayMode(now == SourceState::Replay);
              m_toolbar->setSerialControlsEnabled(now == SourceState::Idle ||
                                                  now == SourceState::Fc);
            }
            refreshConnectionPill();
            // The in-app sim has no transport and so no connection edge: the
            // preflight settings are applicable there from the source state.
            if (m_preflightWidget)
              m_preflightWidget->setConnected(
                  now == SourceState::Sim ||
                  (now == SourceState::Fc && (m_serialOpen || m_udpOpen)));
            updateExportEnabled();
            refreshXferAvailability();
          });

  // XFER upload client: frames go out through the single tx choke point, and
  // only on a real vehicle link (never Sim / Replay, see xferUploadAvailability).
  m_xferLink = std::make_unique<XferWireLink>([this](const QByteArray &f) {
    if (m_source.state() != SourceState::Fc)
      return false;
    sendToFc(f);
    return true;
  });
  m_xfer = new XferUploader(m_xferLink.get(), this);
  connect(m_engine->protocol(), &DroneProtocol::xferInfoReceived, m_xfer,
          &XferUploader::onXferInfo);
  connect(m_engine->protocol(), &DroneProtocol::xferAckReceived, m_xfer,
          &XferUploader::onXferAck);
  connect(m_engine->protocol(), &DroneProtocol::commandAckReceived, m_xfer,
          &XferUploader::onCommandAck);

  // Engine link signals — forwarded from the (worker-thread) transports, so
  // these arrive auto-queued on the GUI thread. The live byte→parser path is
  // entirely inside the engine now (serial+UDP drained on the worker).
  connect(m_engine, &TelemetryEngine::connectionStateChanged, this,
          [this](bool connected, bool isUdp) {
            if (isUdp)
              m_udpOpen = connected;
            else
              m_serialOpen = connected;
            onConnectionStateChanged(m_serialOpen || m_udpOpen);
          });
  connect(m_engine, &TelemetryEngine::errorOccurred, this,
          [this](const QString &m, bool isUdp) {
            if (isUdp)
              m_logPanel->appendLog("[UDP] " + m);
            else
              onSerialError(m);
          });
  // Async result of openSerial/bindUdp (open() can't return across the thread
  // hop): persist the good setting; release the PortArbiter on serial failure.
  connect(m_engine, &TelemetryEngine::linkOpened, this,
          [this](bool ok, const QString &label, bool isUdp) {
            if (ok) {
              persistPortBaud();
              if (isUdp)
                m_logPanel->appendLog("[UDP] listening on " + label);
            } else {
              // The optimistic Fc transition didn't actually open — demote to
              // Idle (teardownFc releases the PortArbiter + closes the links).
              runTransition([this] { m_source.forceIdle(); });
            }
          });
  // Live-export state → flip the menu label + log (engine runs it on the worker).
  connect(m_engine, &TelemetryEngine::exportStateChanged, this,
          [this](bool active, const QString &path) {
            m_exportActive = active;
            updateExportEnabled();
            if (m_exportAction)
              m_exportAction->setText(active ? tr("Stop Log &Export")
                                             : tr("&Export Log…"));
            m_logPanel->appendLog(active ? "[GCS] Exporting telemetry → " + path
                                         : "[GCS] Export stopped");
            // The engine has opened the file by now — an exported .bin is a
            // replayable log, so add it to the recent list.
            if (active)
              addRecentLog(path);
          });

  // Low-rate / event-like protocol signals stay wired directly to the GUI (they
  // are auto-queued across the thread boundary). Per-packet telemetry is consumed
  // inside the engine and surfaced via snapshot() at the render rate — onUiTimer.
  DroneProtocol *proto = m_engine->protocol();
  connect(proto, &DroneProtocol::logReceived, this, &MainWindow::onLogReceived);
  connect(proto, &DroneProtocol::faultReceived, this,
          [this](const FaultEvent &f) { m_faultsPanel->model()->apply(f); });
  connect(proto, &DroneProtocol::unknownPacket, this,
          [this](const QByteArray &raw) {
            onLogReceived(QString("[raw] ") + QString::fromLatin1(raw));
          });
  connect(proto, &DroneProtocol::heartbeatReceived, this,
          &MainWindow::onHeartbeatReceived);
  // The vehicle parameter service: fed by the worker-thread parser through
  // queued connections, it ticks and sends on the GUI thread. Frames go out
  // only on a commandable link (never in replay).
  m_params = new params::ParamService(this);
  m_params->loadCatalog();
  m_params->setSendFrame([this](const QByteArray &f) {
    if (m_source.txAllowed())
      sendToFc(f);
  });
  connect(m_params, &params::ParamService::logLine, this,
          &MainWindow::onLogReceived);
#ifdef NAVIGATOR_HAS_SITL
  // The tuning screens write through this; the toast follows its one result,
  // never the send.
  m_applier = new params::ParamApplier(m_params, this);
  connect(m_applier, &params::ParamApplier::finished, this,
          [this](const params::ParamApplier::Result &r) {
            const bool sim = m_source.state() == SourceState::Sim;
            m_logPanel->appendLog(
                QStringLiteral("[GCS] Gains: %1").arg(r.text));
            if (r.ok) {
              Notify::ok(this, sim ? tr("Applied gains to sim")
                                   : tr("Applied gains to firmware"));
              if (m_simulatorWidget)
                m_simulatorWidget->notifyPidGainsSent();
            } else if (r.unknown) {
              Notify::warn(this, tr("Lost the link while applying gains: the "
                                    "vehicle may or may not have taken them"));
            } else {
              Notify::error(this, tr("Gains not applied: %1").arg(r.text));
            }
          });
#endif
  connect(proto, &DroneProtocol::capabilitiesReceived, m_params,
          &params::ParamService::onHeartbeat);
  connect(proto, &DroneProtocol::paramValueReceived, m_params,
          &params::ParamService::onParamValue);
  connect(proto, &DroneProtocol::commandAckReceived, m_params,
          &params::ParamService::onCommandAck);
  // A refused ARM / DISARM / flight-mode command is shown, not only logged.
  connect(proto, &DroneProtocol::commandAckReceived, this,
          [this](quint32 command, quint8 /*reqSeq*/, quint8 result) {
            // The vehicle's latest reason an arm would be refused (from its
            // FAILSAFE_STATUS, about 1 Hz), so a denied ARM says why.
            const QString why = acktext::ackFailure(
                command, result,
                m_failsafeSeen ? m_lastFailsafe.armRefusal
                               : uint8_t(NAVLINK_ARM_REFUSAL_NONE));
            if (why.isEmpty())
              return;
            m_logPanel->appendLog(QStringLiteral("[GCS] ") + why);
            Notify::warn(this, why);
          });
  connect(proto, &DroneProtocol::timeSyncResponse, this,
          &MainWindow::onTimeSyncResponse);
  connect(proto, &DroneProtocol::timeSyncRequested, this,
          &MainWindow::onTimeSyncRequested);
  // HSL_STATUS arrives at 1 Hz -- low-rate and event-like, so it goes straight
  // to the status bar rather than through the engine snapshot.
  connect(proto, &DroneProtocol::hslStatusReceived, this,
          [this](const HslStatusData &d) {
            if (m_statusBar)
              m_statusBar->setHslStatus(d);
          });

  m_rcWidget = new RcChannelsWidget(this);

  connect(m_rcWidget, &RcChannelsWidget::backToHomeRequested, this,
          &MainWindow::showHome);

  // Periodic status refresh at 20 Hz for smoother fade
  connect(m_uiTimer, &QTimer::timeout, this, &MainWindow::onUiTimer);
  m_uiTimer->start(33); // ~30 Hz UI render pump (decoupled from packet rate)

  connect(m_syncTimer, &QTimer::timeout, this,
          &MainWindow::onTimeSyncRequested);

  buildUi(); // Built as m_homeWidget

  // Build Packet Analyzer
  m_analyzerWidget = new PacketAnalyzerWidget(this);
  m_analyzerWidget->setProtocol(m_engine->protocol());

  // Wire Protocol and Serial to Analyzer
  connect(m_engine->protocol(), &DroneProtocol::packetReceived,
          m_analyzerWidget, &PacketAnalyzerWidget::logRxPacket);
  connect(m_engine->protocol(), &DroneProtocol::unknownPacket, m_analyzerWidget,
          &PacketAnalyzerWidget::logRxPacket);
  // TX frames for the analyzer come from the engine (serial+UDP dataSent are
  // forwarded as txPacket from the worker thread → auto-queued here).
  connect(m_engine, &TelemetryEngine::txPacket, m_analyzerWidget,
          &PacketAnalyzerWidget::logTxPacket);
  connect(m_analyzerWidget, &PacketAnalyzerWidget::backToHomeRequested, this,
          &MainWindow::showHome);

  // Build Settings
  m_settingsWidget = new SettingsWidget(this);
  connect(m_settingsWidget, &SettingsWidget::backToHomeRequested, this,
          &MainWindow::showHome);
  // Settings are edited in a staged form; Apply commits the whole set and
  // persists once. applyAllSettings(true) does both.
  connect(m_settingsWidget, &SettingsWidget::applyRequested, this,
          [this] { applyAllSettings(true); });
  connect(m_settingsWidget, &SettingsWidget::batteryCalibrationRequested, this,
          &MainWindow::openBatteryCalibration);

  // Link security: the pane shows the engine's live state; pairing and clear
  // run on the worker thread and answer with pairingFinished.
  {
    LinkSecurityPanel *ls = m_settingsWidget->linkSecurity();
    connect(m_engine, &TelemetryEngine::linkSecurityChanged, ls,
            &LinkSecurityPanel::setState);
    connect(m_engine, &TelemetryEngine::linkKeyInfo, ls,
            &LinkSecurityPanel::setKeyInfo);
    connect(m_engine, &TelemetryEngine::pairingFinished, this,
            [ls](int outcome, quint16, const QString &, const QString &) {
              const auto o = static_cast<PairingService::Outcome>(outcome);
              ls->showResult(PairingService::describe(o),
                             o == PairingService::Outcome::Paired ||
                                 o == PairingService::Outcome::Cleared);
            });
    connect(m_engine, &TelemetryEngine::keyStoreStatus, ls,
            &LinkSecurityPanel::setKeyStoreStatus);
    connect(ls, &LinkSecurityPanel::retryKeyRequested, m_engine,
            &TelemetryEngine::retryKeyLoad, Qt::QueuedConnection);
    connect(ls, &LinkSecurityPanel::pairRequested, m_engine,
            &TelemetryEngine::startPairing, Qt::QueuedConnection);
    connect(ls, &LinkSecurityPanel::clearRequested, m_engine,
            &TelemetryEngine::startKeyClear, Qt::QueuedConnection);
  }

  // The recorder now lives inside the engine and tees live bytes on the worker
  // thread (Phase B), so no GUI-side byte tee is needed.

  // Load and apply persistent settings (apply without re-saving).
  GcsSettings savedSettings;
  if (SettingsManager::load(savedSettings)) {
    m_settingsWidget->setSettings(savedSettings);
    applyAllSettings(false);
  }

  buildMenuBar();

  // Toolbar + status bar are pulled out into their own classes
  // (Phase-1 1a). MainWindow only wires their intent signals to
  // serial/protocol side-effects.
  m_toolbar = new MainToolbar(this);
  addToolBar(m_toolbar);
  m_statusBar = new MainStatusBar(this);
  setStatusBar(m_statusBar);

  connect(m_toolbar, &MainToolbar::connectRequested, this,
          &MainWindow::onConnectRequested);
  connect(m_toolbar, &MainToolbar::disconnectRequested, this,
          &MainWindow::onDisconnectRequested);
  connect(m_toolbar, &MainToolbar::armClicked, this, &MainWindow::onArmClicked);

  m_toolbar->refreshPorts(); // populate port list on startup
  setConnected(false);
  // Build Calibration
  m_calibrationWidget = new CalibrationWidget(this);
  m_calibrationWidget->setProtocol(m_engine->protocol());
  connect(m_calibrationWidget, &CalibrationWidget::backToHomeRequested, this,
          &MainWindow::showHome);
  connect(m_calibrationWidget, &CalibrationWidget::commandRequested,
          [this](const QByteArray &data) {
            if (m_source.txAllowed() && !m_linkLost)
              sendToFc(data);
          });

  // Build Motor Status
  m_motorWidget = new MotorStatusWidget(this);
  connect(m_motorWidget, &MotorStatusWidget::backToHomeRequested, this,
          &MainWindow::showHome);

  // Build Control Loop Plot
  m_controlLoopWidget = new ControlLoopPlot(this);
  m_controlLoopWidget->setProtocol(m_engine->protocol());
  connect(m_controlLoopWidget, &ControlLoopPlot::backToHomeRequested, this,
          &MainWindow::showHome);

  // Build Gyro Notch tuning
  m_gyroNotchWidget = new GyroNotchWidget(this);
  m_gyroNotchWidget->setProtocol(m_engine->protocol());
  m_gyroNotchWidget->setParams(m_params);
  connect(m_gyroNotchWidget, &GyroNotchWidget::backToHomeRequested, this,
          &MainWindow::showHome);
  connect(m_gyroNotchWidget, &GyroNotchWidget::commandRequested,
          [this](const QByteArray &data) {
            if (m_source.txAllowed())
              sendToFc(data);
          });

  m_mapWidget = new MapWidget(this);
  m_preflightWidget = new PreflightWidget(this);
  m_preflightWidget->setParams(m_params);

  // Build Kernel Observability (vaios perf telemetry)
  m_perfWidget = new PerfWidget(this);
  connect(m_perfWidget, &PerfWidget::backToHomeRequested, this,
          &MainWindow::showHome);
  connect(m_engine->protocol(), &DroneProtocol::perfReceived, m_perfWidget,
          &PerfWidget::updateReport);
  // On-demand task-name resolution: widget asks, FC replies, widget caches.
  connect(m_engine->protocol(), &DroneProtocol::taskNameReceived, m_perfWidget,
          &PerfWidget::setTaskName);
  connect(m_perfWidget, &PerfWidget::requestTaskName, this,
          &MainWindow::sendTaskNameRequest);

#ifdef NAVIGATOR_HAS_SITL
  // Build Simulator (in-app SITL: physics + sensors + firmware threads).
  // Only present when sim_host was found at configure time — see the
  // CMake guard around vayu_sitl_core. When omitted, the Simulator menu
  // entry below is suppressed and Ctrl+8 has no target.
  m_simulatorWidget = new SimulatorWidget(this);
  connect(m_simulatorWidget, &SimulatorWidget::backToHomeRequested, this,
          &MainWindow::showHome);
  // Pipe the firmware's UART2 byte stream into the same DroneProtocol
  // parser the real serial path feeds. This means every telemetry panel
  // (IMU, attitude, log, motor, control loop, ...) lights up off the
  // in-app sim with no further per-widget plumbing. The signature
  // matches SerialManager::dataReceived so the receiver doesn't care
  // which source is feeding it.
  // Route the sim's UART2 byte stream through SimSource so the controller can
  // attach/detach it as the Sim state is entered/left (applyFeed) — same seam as
  // replay. The signature matches; SimSource just re-emits as an ITelemetrySource.
  connect(m_simulatorWidget, &SimulatorWidget::dataReceived, m_simSource,
          &SimSource::feed);
  // The firmware's COMMAND_ACKs come back through the same parser; the widget
  // uses them to retry its Start commands until they land.
  connect(m_engine->protocol(), &DroneProtocol::commandAckReceived,
          m_simulatorWidget, &SimulatorWidget::onCommandAck);
  // AT-1: the autotune tab proposes gains; applying to firmware is an explicit
  // operator action. Turn the proposal into CMD_SET_PID frames and send them
  // over the live link (sendToFc refuses in replay; we also require a link).
  connect(
      m_simulatorWidget, &SimulatorWidget::applyPidGainsRequested, this,
      [this](const QVector<PidSetCmd> &cmds) {
        // Two apply targets, picked by what's live:
        //   Fc        -> send CMD_SET_PID over the live link (real board).
        //   sim core  -> apply in-process to the in-app firmware, which
        //                persists to 0:pid.bin so the tune survives a sim
        //                restart (same path the real FC uses; no link).
        // A live FC link wins. Otherwise, if the in-process firmware has
        // been started this session (true even in the Idle window right
        // after an autotune run), apply there.
        const SourceState st = m_source.state();
        if (st == SourceState::Fc || st == SourceState::Sim) {
          // A vehicle that offers PARAMS takes the gains as parameters (one
          // commit, one result); one that does not takes the old command.
          switch (autotune_params::routeFor(m_params->client().state())) {
          case autotune_params::Route::Params:
            applyPidGainsAsParams(cmds);
            return;
          case autotune_params::Route::NotReady:
            m_logPanel->appendLog(
                "[GCS] Apply gains ignored — the vehicle's parameters are "
                "not loaded");
            Notify::warn(this, tr("The vehicle's parameters are not loaded "
                                  "yet — try again in a moment"));
            return;
          case autotune_params::Route::Legacy:
            break;
          }
          // Legacy CMD_SET_PID: gains are locked while armed (as the
          // parameters are), and nothing that is not a gain goes out. The
          // whole batch is checked first, so a bad slot sends no slot.
          if (m_linkLost) {
            m_logPanel->appendLog(
                "[GCS] Apply gains refused — link lost (stale state)");
            Notify::warn(this, tr("Link lost — gains not sent"));
            return;
          }
          if (m_armed) {
            m_logPanel->appendLog(
                "[GCS] Apply gains refused — the vehicle is armed");
            Notify::warn(this, tr("Disarm before applying gains"));
            return;
          }
          for (const PidSetCmd &c : cmds) {
            if (!armgate::pidGainsValid(c.kp, c.ki, c.kd, c.kff)) {
              m_logPanel->appendLog(
                  "[GCS] Apply gains refused — a gain is not a finite, "
                  "non-negative number");
              Notify::error(this, tr("Invalid gain value — nothing was "
                                     "sent"));
              return;
            }
          }
          const uint32_t now =
              static_cast<uint32_t>(QDateTime::currentMSecsSinceEpoch());
          for (const PidSetCmd &c : cmds)
            sendToFc(CommandCodec::encodeSetPid(c.controller, c.axis, c.kp,
                                                c.ki, c.kd, c.kff, 42, now));
          const bool sim = st == SourceState::Sim;
          m_logPanel->appendLog(
              QString("[GCS] Applied %1 PID slot(s) to %2 (CMD_SET_PID)")
                  .arg(cmds.size())
                  .arg(sim ? "sim" : "firmware"));
          Notify::ok(this, sim ? tr("Applied gains to sim")
                               : tr("Applied gains to firmware"));
          m_simulatorWidget->notifyPidGainsSent();
          return;
        }
#ifdef NAVIGATOR_HAS_SITL
        // A stopped sim is not commandable. It used to be: the gains were
        // poked straight into the in-process firmware, which also skipped the
        // persistence and gating a real apply goes through. Start the sim and
        // apply again.
        if (m_simulatorWidget && m_simulatorWidget->sitlCoreStarted()) {
          m_logPanel->appendLog(
              "[GCS] Sim is not running — start it to apply gains");
          Notify::warn(this, tr("Start the sim to apply gains"));
          return;
        }
#endif
        m_logPanel->appendLog(
            "[GCS] Apply gains ignored — connect an FC or start the sim");
        Notify::warn(this, tr("No FC link or sim — can't apply gains"));
      });
  // Reflect the firmware's reported flight mode (stabilise/acro + RC/GCS source)
  // back onto the simulator's Acro toggle.
  connect(m_engine->protocol(), &DroneProtocol::flightModeReceived,
          m_simulatorWidget, &SimulatorWidget::setFlightModeStatus);
  // The flight-mode pill itself is driven by the render clock from snapshot().
  // Reflect the in-app sim as "Connected: SIM" in the bottom status bar.
  // The sim Start/Stop buttons drive the widget directly; reconcile the FSM to
  // match (Sim when running, Idle when stopped). runTransition suppresses the
  // re-entrant simRunningChanged that a teardown-driven stop would fire. The
  // pill, export-enable, and serial-control lock follow from stateChanged.
  // Reconcile the button-driven sim into the FSM. State-guarded so a stale
  // "stopped" (e.g. fired by a teardown when we've already moved to another
  // state) can't wrongly demote that state to Idle.
  connect(m_simulatorWidget, &SimulatorWidget::simRunningChanged, this,
          [this](bool running) {
            if (running) {
              if (m_source.state() != SourceState::Sim)
                runTransition([this] { m_source.requestSim(); });
            } else if (m_source.state() == SourceState::Sim) {
              runTransition([this] { m_source.requestIdle(); });
            }
          });
  // Autotune is its own source state: an isolated tuner run that doesn't feed
  // the GCS engine (read-only, no pill feed). startAutotune already stopped the
  // interactive sim (→ simRunningChanged(false) → Idle) before this fires.
  connect(m_simulatorWidget, &SimulatorWidget::autotuneRunningChanged, this,
          [this](bool running) {
            if (running) {
              if (m_source.state() != SourceState::Autotune)
                runTransition([this] { m_source.requestAutotune(); });
            } else if (m_source.state() == SourceState::Autotune) {
              runTransition([this] { m_source.requestIdle(); });
            }
          });
#endif

  // Recent-views (MRU) switcher (FR-UX-21). Record every page
  // change centrally and build the index->label map the overlay displays.
  buildViewTitles();
  m_recentOverlay = new RecentViewsOverlay(this);
  connect(m_recentOverlay, &RecentViewsOverlay::activated, this,
          [this](int idx) { showPageIndex(idx); });

  // Replay transport bar (FR-LOG-05), docked at the bottom, shown only in
  // replay. Exit returns to the live session.
  m_replayBar = new ReplayBar(this);
  connect(m_replayBar, &ReplayBar::exitRequested, this,
          &MainWindow::exitReplay);
  m_replayToolbar = new QToolBar(tr("Replay"), this);
  // QMainWindow::saveState() needs a stable objectName for every toolbar/dock,
  // else it warns and can't restore this bar's position.
  m_replayToolbar->setObjectName(QStringLiteral("ReplayToolbar"));
  m_replayToolbar->setMovable(false);
  m_replayToolbar->addWidget(m_replayBar);
  addToolBar(Qt::BottomToolBarArea, m_replayToolbar);
  m_replayToolbar->setVisible(false);

  installShortcuts();

  // Editable shortcut overrides on top of the registry defaults (FR-UX-19–23).
  // Created after every command is registered, then load() applies any saved
  // overrides to the shared QActions.
  m_shortcuts = new ShortcutsManager(m_cmds, this);
  m_shortcuts->load();

  // Docked mode: hand every page to the dock host (after all are built).
  setupDockHost();

  // Restore window geometry, splitter sizes, last page, port/baud.
  // Must run after every widget the state references has been built.
  restoreUiState();

  // restoreState() above can bring back the replay toolbar's visibility if the
  // app was last closed mid-replay — but no ReplaySource exists at launch, so
  // that would be an orphaned, undismissable bar. Replay is never active at
  // startup; force it hidden.
  if (m_replayToolbar)
    m_replayToolbar->setVisible(false);

  // Apply the explicit Link & Connection launch defaults on top of the
  // restored last-used port/baud (an explicit default wins; an empty default
  // port means "Ask each time" → keep whatever restoreUiState picked).
  if (m_toolbar) {
    m_toolbar->setTransport(savedSettings.defaultTransport);
    if (savedSettings.defaultTransport == 1) { // UDP: defaultPort is a number
      if (!savedSettings.defaultPort.isEmpty())
        m_toolbar->setUdpPort(savedSettings.defaultPort.toInt());
    } else { // Serial: defaultPort is a device path; baud applies
      if (!savedSettings.defaultPort.isEmpty())
        m_toolbar->setPort(savedSettings.defaultPort);
      m_toolbar->setBaud(savedSettings.defaultBaud);
    }
  }

  // Once the window is up: the last layout (the default Fly one if none), then
  // the explicit startup page, if any.
  QTimer::singleShot(0, this, [this] {
    m_dock->restoreLast();
    if (m_startupPage == 1)
      showHome();
#ifdef NAVIGATOR_HAS_SITL
    else if (m_startupPage == 2)
      showSimulator();
#endif
  });
}

void MainWindow::setupDockHost() {
  // `numbers` stays inside view3d for now; the rest of the home page is the
  // three panels the splitters held. The empty home page itself is never shown.
  m_dock->addPanel(dockpanel::kView3d, m_attPanel);
  m_dock->addPanel(dockpanel::kImu, m_imuPanel);
  m_dock->addPanel(dockpanel::kLogs, m_bottomTabs);
  m_dock->addPanel(dockpanel::kRc, m_rcWidget);
  m_dock->addPanel(dockpanel::kPackets, m_analyzerWidget);
  m_dock->addPanel(dockpanel::kCalibration, m_calibrationWidget);
  m_dock->addPanel(dockpanel::kMotors, m_motorWidget);
  m_dock->addPanel(dockpanel::kControlLoop, m_controlLoopWidget);
  m_dock->addPanel(dockpanel::kGyroNotch, m_gyroNotchWidget);
  m_dock->addPanel(dockpanel::kPerf, m_perfWidget);
  m_dock->addPanel(dockpanel::kMap, m_mapWidget);
  m_dock->addPanel(dockpanel::kPreflight, m_preflightWidget);
  m_fsSource = new ParamServiceFailsafeSource(m_params, this);
  m_dock->addPanel(dockpanel::kFailsafes, new FailsafePanel(m_fsSource, this));
  m_dock->addPanel(dockpanel::kParams, new params::ParamsPanel(m_params, this));
#ifdef NAVIGATOR_HAS_SITL
  m_dock->addPanel(dockpanel::kSim, m_simulatorWidget); // the whole page
#endif
  m_dock->addPanel(dockpanel::kSettings, m_settingsWidget);
  m_homeWidget->hide();
  // The layout is applied once, by restoreLast() after the window is up.
  m_dock->start(false);
  connect(m_dock, &DockShell::panelShown, this, [this](const QString &id) {
    const int idx = dockPageIndex(id);
    if (idx >= 0)
      m_viewHistory.visit(idx);
  });
  m_dock->addMenus(menuBar(), m_windowMenuAction);
}

void MainWindow::closeEvent(QCloseEvent *event) {
  m_dock->persistLast();
  saveUiState();
  // After the save (the floated layout is what the next start restores): a
  // visible floating window would cancel the quit and outlive the main window.
  m_dock->closeFloating();

  // Tear down the worker thread before the engine (and its transports/recorder)
  // are destroyed. forceIdle first so any GUI-side source (replay/sim) stops.
  m_source.forceIdle();
  if (m_worker) {
    m_worker->quit();
    m_worker->wait();
  }

  QMainWindow::closeEvent(event);
}

// ---------------------------------------------------------------------------
// Navigation
// ---------------------------------------------------------------------------

void MainWindow::showHome() { showPage(dockpanel::kView3d); }

void MainWindow::showPacketAnalyzer() { showPage(dockpanel::kPackets); }

void MainWindow::showRcMonitor() { showPage(dockpanel::kRc); }

void MainWindow::showSettings() { showPage(dockpanel::kSettings); }

void MainWindow::showCalibration() { showPage(dockpanel::kCalibration); }

void MainWindow::showMotorStatus() { showPage(dockpanel::kMotors); }

void MainWindow::showGyroNotch() { showPage(dockpanel::kGyroNotch); }

void MainWindow::showControlLoopPlot() { showPage(dockpanel::kControlLoop); }

void MainWindow::showPerf() { showPage(dockpanel::kPerf); }

void MainWindow::sendTaskNameRequest(int taskId) {
  if (taskId < 0 || taskId > 255)
    return;
  // Background request (the Perf page resolves task names on its own). Skip it
  // silently when tx isn't allowed — e.g. replaying a recording, where it would
  // otherwise spam "Read-only in replay" once per unknown task.
  if (!m_source.txAllowed())
    return;
  sendToFc(CommandCodec::encodeTaskNameRequest(taskId));
}

void MainWindow::showSimulator() {
#ifdef NAVIGATOR_HAS_SITL
  if (m_simulatorWidget)
    showPage(dockpanel::kSim);
#endif
}

// ---- page hosting: the legacy stack, or the dock host when it is on ----

void MainWindow::showPage(const char *panelId) {
  if (m_dock->showPanel(QString::fromLatin1(panelId))) {
    const int idx = dockPageIndex(QString::fromLatin1(panelId));
    if (idx >= 0)
      m_viewHistory.visit(idx);
  }
}

int MainWindow::dockPageIndex(const QString &id) const {
  const auto &infos = DockShell::panelInfos();
  for (size_t i = 0; i < infos.size(); ++i)
    if (infos[i].id == id)
      return int(i);
  return -1;
}

void MainWindow::showPageIndex(int idx) {
  const auto &infos = DockShell::panelInfos();
  if (idx >= 0 && size_t(idx) < infos.size()) {
    m_dock->showPanel(infos[size_t(idx)].id);
    m_viewHistory.visit(idx);
  }
}

void MainWindow::buildUi() {
  // The home page is three panels (ids in HomePanelIds.h / DockPanelIds.h).
  // m_homeWidget is only their initial parent: the dock host takes them over
  // (setupDockHost) and it is never shown itself.
  m_homeWidget = new QWidget(this);

  // ---- Attitude group (view3d) with the roll/pitch/yaw numbers inside ----
  auto *attPanel = new AttitudePanel(m_homeWidget, true);
  m_attPanel = attPanel;
  m_statusLabel = attPanel->statusLabel();
  m_attStack = attPanel->stack();
  m_attitude = attPanel->attitude();
  m_drone3d = attPanel->drone3d();
  m_flightModeLabel = attPanel->flightModeLabel();
  connect(attPanel, &AttitudePanel::view3dToggled, this,
          &MainWindow::onToggle3d);

  auto *numbers = new NumbersPanel(attPanel);
  m_rollLabel = numbers->rollLabel();
  m_pitchLabel = numbers->pitchLabel();
  m_yawLabel = numbers->yawLabel();
  m_rollStd = numbers->rollStd();
  m_pitchStd = numbers->pitchStd();
  m_yawStd = numbers->yawStd();
  attPanel->bodyLayout()->addWidget(numbers);

  // ---- IMU Panel ----
  m_imuPanel = new ImuPanel(m_homeWidget);

  // ---- Logs + Faults ----
  auto *logs = new LogsPanel(m_homeWidget);
  m_bottomTabs = logs;
  m_logPanel = logs->logPanel();
  m_faultsPanel = logs->faultsPanel();

  // Status bar widgets are owned by MainStatusBar, constructed in the
  // ctor after the home page is built.
}

void MainWindow::buildMenuBar() {
  QMenuBar *menu = menuBar();

  // Mockup parity: File / View / Flight / Tools / Window / Help menus, plus a
  // bare "Settings" menu-bar action that opens the page directly. Every item is
  // a registered command (FR-UX-19): the registry owns the QAction and adding it
  // to a menu also activates its shortcut, so a command is hosted in exactly one
  // place (never re-added to the window).

  // ---- File ----
  QMenu *fileMenu = menu->addMenu("&File");
  fileMenu->addAction(m_cmds->add("link.toggle", "&Connect / Disconnect",
                                  "Link", QKeySequence("Ctrl+K"),
                                  CmdContext::Always, [this] {
                                    if (m_toolbar)
                                      m_toolbar->onConnectClicked();
                                  }));
  fileMenu->addSeparator();
  fileMenu->addAction(m_cmds->add(
      "replay.open", "&Open Flight Log…", "Replay", QKeySequence("Ctrl+O"),
      CmdContext::Always, [this] {
        const QString path = QFileDialog::getOpenFileName(
            this, tr("Open Telemetry Log"), QDir::home().filePath("vayu-logs"),
            tr("Telemetry recordings (*.bin)"));
        if (!path.isEmpty())
          enterReplay(path);
      }));
  // Open Recent Log — MRU of the last logs opened or recorded. Rebuilt every
  // time it's shown so it reflects new recordings and prunes deleted files.
  m_recentLogsMenu = fileMenu->addMenu(tr("Open &Recent Log"));
  m_recentLogsMenu->setToolTipsVisible(true); // show full path on hover
  connect(m_recentLogsMenu, &QMenu::aboutToShow, this,
          &MainWindow::rebuildRecentLogsMenu);
  rebuildRecentLogsMenu();
  // Jump straight to the most recent log (opened, recorded, or exported).
  fileMenu->addAction(m_cmds->add("replay.openLast", "Open &Last Log", "Replay",
                                  QKeySequence("Ctrl+Shift+O"),
                                  CmdContext::Always,
                                  [this] { openLastRecentLog(); }));
  // Live, packet-type-filtered telemetry export (toggles start/stop). The action
  // text flips to "Stop Log Export" while running (engine.exportStateChanged).
  m_exportAction =
      m_cmds->add("log.export", "&Export Log…", "Log", QKeySequence("Ctrl+E"),
                  CmdContext::Always, [this] { onExportLogToggle(); });
  fileMenu->addAction(m_exportAction);
  updateExportEnabled(); // disabled until a source is feeding
  fileMenu->addSeparator();
  fileMenu->addAction(m_cmds->add("app.exit", "E&xit", "Application",
                                  QKeySequence(QKeySequence::Quit),
                                  CmdContext::Always, [this] { close(); }));

  // ---- Navigation helper (Tools menu entries; Ctrl+1‑8 are workspaces) ----
  // Helper: register a command, give it the mockup's line-icon, and add it.
  auto addNav = [&](QMenu *m, const QString &id, const QString &text,
                    const QKeySequence &key, ui::Icon icon,
                    std::function<void()> fn) {
    QAction *a =
        m_cmds->add(id, text, "View", key, CmdContext::Always, std::move(fn));
    a->setIcon(ui::svgIcon(icon));
    m->addAction(a);
    return a;
  };

  // There is no View menu: the old pages are built-in workspaces (Workspaces
  // menu, DockShell::builtins()) with the same Ctrl+1..6/8 keys.
  QAction *fullscreen =
      m_cmds->add("window.fullscreen", "&Fullscreen", "Window",
                  QKeySequence(Qt::Key_F11), CmdContext::Always, [this] {
                    if (isFullScreen())
                      showNormal();
                    else
                      showFullScreen();
                  });

  // ---- Flight ----
  QMenu *flightMenu = menu->addMenu("F&light");
  {
    // ARM and DISARM are separate commands, neither on Ctrl+A (select-all, one
    // stray chord must never cut the motors). Disarm in flight asks first
    // (requestDisarm).
    QAction *arm = m_cmds->add("flight.arm", "&Arm", "Flight",
                               QKeySequence("Ctrl+Shift+A"), CmdContext::Always,
                               [this] { requestArm(); });
    arm->setIcon(ui::svgIcon(ui::Icon::Arm));
    flightMenu->addAction(arm);
    QAction *disarm = m_cmds->add(
        "flight.disarm", "&Disarm", "Flight", QKeySequence("Ctrl+Shift+D"),
        CmdContext::Always, [this] { requestDisarm(); });
    disarm->setIcon(ui::svgIcon(ui::Icon::Arm));
    flightMenu->addAction(disarm);
  }

  // ---- Tools ----
  QMenu *toolsMenu = menu->addMenu("&Tools");
  addNav(toolsMenu, "nav.calibration", "&Calibration", QKeySequence("Ctrl+7"),
         ui::Icon::Calib, [this] { showCalibration(); });
  addNav(toolsMenu, "nav.gyronotch", "&Gyro Notch", QKeySequence("Ctrl+9"),
         ui::Icon::Control, [this] { showGyroNotch(); });
#ifdef NAVIGATOR_HAS_SITL
  toolsMenu->addSeparator();
  toolsMenu->addAction(m_cmds->add(
      "tools.resetFirmwareSettings", "Reset &Firmware Settings…", "Tools",
      QKeySequence(), CmdContext::Always, [this] {
        // Only the app's private VFS dir is ever cleared; a user-set
        // VAYU_VFS_DIR is refused (see vsim::resetPrivateVfs).
        const QString priv = vsim::privateVfsDir();
        const QString env = qEnvironmentVariable("VAYU_VFS_DIR");
        const bool userSet = !env.isEmpty() && env != priv;
        if (userSet) {
          QMessageBox::information(
              this, tr("Reset firmware settings"),
              tr("Not reset: VAYU_VFS_DIR is set by you (%1). Clear that "
                 "directory yourself.")
                  .arg(env));
          return;
        }
        if (QMessageBox::question(
                this, tr("Reset firmware settings"),
                tr("Stop the simulator and erase the simulator firmware's "
                   "saved settings (tuned gains) in\n%1 ?\n\nThe running "
                   "app keeps a copy in memory: restart Navigator before "
                   "starting the simulator again.")
                    .arg(priv),
                QMessageBox::Yes | QMessageBox::Cancel,
                QMessageBox::Cancel) != QMessageBox::Yes)
          return;
        if (m_simulatorWidget)
          m_simulatorWidget->stopInAppSim();
        QString why;
        const QString appData =
            QStandardPaths::writableLocation(QStandardPaths::AppDataLocation);
        if (vsim::resetPrivateVfs(priv, appData, false, &why)) {
          m_logPanel->appendLog("[GCS] firmware settings erased: " + priv +
                                " (restart Navigator to apply)");
          if (m_simulatorWidget)
            m_simulatorWidget->blockStartUntilRestart(
                tr("Firmware settings were reset. Restart Navigator to start "
                   "the simulator again."));
          // The firmware module caches 0:pid.bin in RAM and is never
          // unloaded, so until a restart the next Start or gain save would
          // write the old settings back.
          QMessageBox::information(
              this, tr("Reset firmware settings"),
              tr("Saved settings erased. Restart Navigator before starting "
                 "the simulator again; until then the firmware still holds "
                 "the old values in memory and would save them back."));
        } else
          QMessageBox::warning(this, tr("Reset firmware settings"), why);
      }));
#endif

  // ---- Settings (a bare menu-bar action — clicking it opens the page
  // directly, no submenu) ----
  menu->addAction(m_cmds->add("view.settings", "&Settings", "View",
                              QKeySequence(), CmdContext::Always,
                              [this] { showSettings(); }));

  // ---- Window ----
  QMenu *windowMenu = menu->addMenu("&Window");
  // Reset layout lives in Workspaces; the command stays for the palette.
  m_cmds->add("window.resetLayout", "&Reset Layout", "Window", QKeySequence(),
              CmdContext::Always, [this] { resetLayout(); });
  windowMenu->addAction(fullscreen);
  m_windowMenuAction = windowMenu->menuAction();

  // ---- Help ----
  QMenu *helpMenu = menu->addMenu("&Help");
  helpMenu->addAction(
      m_cmds->add("help.docs", "&Documentation", "Help",
                  QKeySequence(Qt::Key_F1), CmdContext::Always, [this] {
                    const QString docs = AboutDialog::docsPath();
                    if (docs.isEmpty())
                      Notify::warn(this, tr("Bundled documentation not found"));
                    else
                      QDesktopServices::openUrl(QUrl::fromLocalFile(docs));
                  }));
  helpMenu->addAction(
      m_cmds->add("help.shortcuts", "&Keyboard Shortcuts…", "Help",
                  QKeySequence("Ctrl+Alt+K"), CmdContext::Always, [this] {
                    ShortcutsEditorDialog dlg(m_cmds, m_shortcuts, this);
                    dlg.exec();
                  }));
  helpMenu->addSeparator();
  helpMenu->addAction(m_cmds->add("help.about", "&About Navigator", "Help",
                                  QKeySequence(), CmdContext::Always, [this] {
                                    AboutDialog dlg(this);
                                    dlg.exec();
                                  }));
}

void MainWindow::resetLayout() {
  m_dock->resetLayout(); // the current workspace back to its built-in form
  Notify::info(this, tr("Layout reset"));
}

// ---------------------------------------------------------------------------
// Toolbar intent slots — toolbar emits, MainWindow drives serial.
// ---------------------------------------------------------------------------

void MainWindow::onConnectRequested(const QString &port, int baud) {
  // Route through the FSM: Fc setup (buildSourceHooks) tears down any other
  // source and opens the link. Connecting from replay just transitions out.
  runTransition([&] { m_source.requestFc(port, baud); });
}

void MainWindow::onDisconnectRequested() {
  runTransition([&] { m_source.requestIdle(); });
}

void MainWindow::enterReplay(const QString &path) {
  runTransition([&] { m_source.requestReplay(path); });
}

void MainWindow::exitReplay() {
  runTransition([&] { m_source.requestIdle(); });
  // Safety for an orphaned bar (restored visible with no source): the Replay
  // teardown hook hides it, but requestIdle from a non-Replay state won't run it.
  if (m_replayToolbar)
    m_replayToolbar->setVisible(false);
}

#ifdef NAVIGATOR_HAS_SITL
void MainWindow::applyPidGainsAsParams(const QVector<PidSetCmd> &cmds) {
  QVector<params::ParamApplier::Item> items;
  QString why;
  if (!autotune_params::pidCmdsToItems(cmds, m_params->catalog(), items,
                                       &why) ||
      !m_applier->apply(items, &why)) {
    m_logPanel->appendLog(
        QStringLiteral("[GCS] Gains not applied: %1").arg(why));
    Notify::warn(this, tr("Gains not applied: %1").arg(why));
    return;
  }
  m_logPanel->appendLog(
      QStringLiteral("[GCS] Applying %1 gain(s) as parameters")
          .arg(items.size()));
}
#endif

void MainWindow::sendToFc(const QByteArray &pkt) {
  // Single tx choke point — only Fc/Sim are commandable; Replay/Idle/Autotune
  // are read-only, so one guard covers ARM / PID / calibrate / time-sync.
  if (!m_source.txAllowed()) {
    Notify::warn(this, tr("Read-only — not connected"));
    return;
  }
#ifdef NAVIGATOR_HAS_SITL
  // The in-app sim has no transport: its "wire" is the module's UART2 receiver.
  // Routing here means ARM, PID, calibrate, flight mode and time-sync all reach
  // the simulated FC through the SAME frames and the SAME firmware code as a
  // real board -- so a command that works in the sim works on hardware, and one
  // the firmware refuses is refused in both.
  if (m_source.state() == SourceState::Sim) {
    if (!SitlModule::instance().send(pkt))
      m_logPanel->appendLog("[GCS] sim tx failed: no SITL module loaded");
    return;
  }
#endif
  // The transports live on the worker thread; route the write there. The engine
  // picks the active transport (UDP-else-serial).
  QMetaObject::invokeMethod(m_engine, "send", Qt::QueuedConnection,
                            Q_ARG(QByteArray, pkt));
}

void MainWindow::runTransition(const std::function<void()> &body) {
  // A deliberate transition's teardown may stop the sim, which fires
  // simRunningChanged → a reconcile request; suppress that re-entry.
  if (m_fsmBusy)
    return;
  m_fsmBusy = true;
  body();
  m_fsmBusy = false;
}

void MainWindow::applyFeed(SourceState s) {
  // Point the parser at the new state's source: detach the previously-wired
  // source, attach the new one (GUI-thread connect, like the old replay path),
  // and enable the live transport feed only for Fc.
  ITelemetrySource *want = nullptr;
  if (s == SourceState::Replay)
    want = m_replaySource;
  else if (s == SourceState::Sim)
    want = m_simSource;
  if (want != m_activeFeedSource) {
    if (m_activeFeedSource)
      disconnect(m_activeFeedSource, &ITelemetrySource::bytesReceived, m_engine,
                 &TelemetryEngine::feedBytes);
    m_activeFeedSource = want;
    if (m_activeFeedSource)
      connect(m_activeFeedSource, &ITelemetrySource::bytesReceived, m_engine,
              &TelemetryEngine::feedBytes);
  }
  QMetaObject::invokeMethod(m_engine, "setLiveFeed", Qt::QueuedConnection,
                            Q_ARG(bool, s == SourceState::Fc));
}

void MainWindow::buildSourceHooks() {
  m_simSource = new SimSource(this);

  SourceController::Hooks h;

  // ---- Fc (live serial / UDP). Open is async; setup returns optimistically and
  //      engine.linkOpened(false) demotes back to Idle (see the ctor). ----
  h.setupFc = [this](const QString &port, int baud) -> bool {
    if (port.isEmpty()) {
      m_logPanel->appendLog("[GCS] No port specified");
      return false;
    }
    if (port.startsWith("udp", Qt::CaseInsensitive)) {
      quint16 udpPort = 14555; // "udp" / "udp:<port>" — ESP8266 WiFi bridge
      const int colon = port.indexOf(':');
      if (colon >= 0) {
        const quint16 p = port.mid(colon + 1).toUShort();
        if (p)
          udpPort = p;
      }
      m_currentPort = QStringLiteral("udp:%1").arg(udpPort);
      QMetaObject::invokeMethod(m_engine, "bindUdp", Qt::QueuedConnection,
                                Q_ARG(int, int(udpPort)));
      return true;
    }
    // Claim the port (revokes the in-sim RC bridge if it holds the same tty).
    PortArbiter::instance().acquire(port, this);
    m_currentPort = port;
    QMetaObject::invokeMethod(m_engine, "openSerial", Qt::QueuedConnection,
                              Q_ARG(QString, port), Q_ARG(int, baud));
    return true;
  };
  h.teardownFc = [this] {
    if (!m_currentPort.isEmpty())
      PortArbiter::instance().release(m_currentPort, this);
    QMetaObject::invokeMethod(m_engine, "closeLinks", Qt::QueuedConnection);
  };

  // ---- Replay ----
  h.setupReplay = [this](const QString &path) -> bool {
    auto *rs = new ReplaySource(this);
    if (!rs->open(path)) {
      Notify::error(this, tr("Could not open recording: %1").arg(path));
      rs->deleteLater();
      return false;
    }
    stopRecording(); // a live recording must not capture replayed frames
    m_replaySource = rs;
    m_replayBar->bind(rs);
    m_replayBar->setLogName(QFileInfo(path).fileName());
    m_replayToolbar->setVisible(true);
    m_logPanel->appendLog("[GCS] Replay: " + path);
    addRecentLog(path);
    return true; // applyFeed(Replay) wires rs → feedBytes
  };
  h.teardownReplay = [this] {
    if (m_replaySource) {
      m_replaySource->pause();
      m_replayBar->bind(nullptr);
      m_replaySource->deleteLater();
      m_replaySource = nullptr;
    }
    if (m_replayToolbar)
      m_replayToolbar->setVisible(false);
    m_logPanel->appendLog("[GCS] Exited replay — live");
  };

  // Sim/Autotune are started by their buttons and reconciled into the FSM via
  // sim/autotuneRunningChanged; the teardowns enforce strict single source —
  // entering any other state stops the sim daemon / cancels the tuner. Both are
  // idempotent; the re-entrant *RunningChanged they fire is suppressed by
  // runTransition (m_fsmBusy) and the state-guarded reconcile handlers.
#ifdef NAVIGATOR_HAS_SITL
  h.teardownSim = [this] {
    if (m_simulatorWidget)
      m_simulatorWidget->stopInAppSim();
  };
  h.teardownAutotune = [this] {
    if (m_simulatorWidget)
      m_simulatorWidget->stopAutotune();
  };
#endif
  h.applyFeed = [this](SourceState s) { applyFeed(s); };
  m_source.setHooks(std::move(h));
}

void MainWindow::onExportLogToggle() {
  // Already exporting → stop (the menu label is in the "Stop" state).
  if (m_exportActive) {
    QMetaObject::invokeMethod(m_engine, "stopExport", Qt::QueuedConnection);
    return;
  }

  // Stream picker: each row is a packet-type group; ticking it keeps those
  // packet types in the exported (replayable) .bin. Defaults to everything.
  struct Stream {
    const char *label;
    int mask;
  };
  static const Stream kStreams[] = {
      {"IMU (accel / gyro / mag)", (1 << 0x1) | (1 << 0x2)},
      {"Attitude", (1 << 0x4)},
      {"RC channels", (1 << 0x5)},
      {"Motors", (1 << 0x8)},
      {"System status / control", (1 << 0x6)},
      {"Log messages", (1 << 0x7)},
      {"Heartbeat", (1 << 0x0)},
      {"Perf / kernel stats", (1 << 0x9) | (1 << 0xA)},
  };

  QDialog dlg(this);
  dlg.setWindowTitle(tr("Export telemetry"));
  auto *lay = new QVBoxLayout(&dlg);
  lay->addWidget(
      new QLabel(tr("Select the telemetry streams to export:"), &dlg));
  QList<QCheckBox *> boxes;
  for (const auto &s : kStreams) {
    auto *cb = new QCheckBox(tr(s.label), &dlg);
    cb->setChecked(true);
    lay->addWidget(cb);
    boxes.append(cb);
  }
  auto *bb = new QDialogButtonBox(
      QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
  bb->button(QDialogButtonBox::Ok)->setText(tr("Start Export"));
  lay->addWidget(bb);
  connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
  connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
  if (dlg.exec() != QDialog::Accepted)
    return;

  int mask = 0;
  for (int i = 0; i < boxes.size(); ++i)
    if (boxes[i]->isChecked())
      mask |= kStreams[i].mask;
  if (mask == 0) {
    Notify::warn(this, tr("Select at least one stream to export"));
    return;
  }

  // Destination file: a Save dialog pre-filled with the default name inside
  // ~/vayu-logs, so the user can keep the auto name or rename/relocate it.
  QDir logDir(QDir::home().filePath("vayu-logs"));
  if (!logDir.exists())
    logDir.mkpath(".");
  const QString stamp =
      QDateTime::currentDateTime().toString("yyyyMMdd-HHmmss");
  const QString defaultPath =
      logDir.filePath(QStringLiteral("export-%1.bin").arg(stamp));
  QString path =
      QFileDialog::getSaveFileName(this, tr("Export telemetry to"), defaultPath,
                                   tr("Telemetry recordings (*.bin)"));
  if (path.isEmpty())
    return;
  if (!path.endsWith(".bin", Qt::CaseInsensitive))
    path += ".bin";

  QMetaObject::invokeMethod(m_engine, "startExport", Qt::QueuedConnection,
                            Q_ARG(QString, path), Q_ARG(int, mask));
  // The recent-list entry is added when the engine confirms the file is open
  // (exportStateChanged), avoiding a race with the menu's missing-file prune.
}

// The toolbar button toggles on the last-known state; the menu/chords call the
// two requests directly.
void MainWindow::onArmClicked() {
  if (m_armed)
    requestDisarm();
  else
    requestArm();
}

void MainWindow::requestArm() {
  if (!m_source.txAllowed()) {
    m_logPanel->appendLog("[GCS] ARM ignored — not connected");
    return;
  }
  if (m_linkLost) {
    m_logPanel->appendLog("[GCS] ARM refused — link lost (stale state)");
    Notify::warn(this, tr("Link lost — ARM not sent"));
    return;
  }
  if (m_armed) {
    m_logPanel->appendLog("[GCS] ARM ignored — already armed");
    return;
  }

  // Confirm before ARM (Settings ▸ Alerts & Audio).
  if (m_confirmBeforeArm) {
    const auto btn = QMessageBox::question(
        this, tr("Confirm ARM"),
        tr("Arm the airframe? The motors will spin up once the throttle is "
           "raised."),
        QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel);
    if (btn != QMessageBox::Yes) {
      m_logPanel->appendLog("[GCS] ARM cancelled");
      return;
    }
  }

  // The firmware checks the arm preconditions (throttle low, RC healthy,
  // estimator OK) on its next RC frame. Framing lives in CommandCodec.
  sendToFc(CommandCodec::encodeArm());
  m_logPanel->appendLog("[GCS] Sent CMD_ARM (lower throttle to arm)");
}

void MainWindow::requestDisarm() {
  if (!m_source.txAllowed()) {
    m_logPanel->appendLog("[GCS] DISARM ignored — not connected");
    return;
  }
  if (m_linkLost) {
    m_logPanel->appendLog("[GCS] DISARM refused — link lost (stale state)");
    Notify::warn(this, tr("Link lost — DISARM not sent"));
    return;
  }

  // On the ground (or already off) disarm goes at once. In ARMED (still
  // climbing or hovering low), IN_AIR / FAILSAFE or an unknown state it cuts the motors of a possibly flying aircraft, so it
  // needs an explicit Yes; Cancel is the default and Enter does not confirm.
  if (armgate::disarmPolicy(m_lastPushedState) ==
      armgate::DisarmPolicy::Confirm) {
    QMessageBox box(QMessageBox::Warning, tr("Confirm DISARM"),
                    tr("The vehicle may be in flight (state: %1).\n\nDISARM "
                       "stops the motors immediately and the aircraft will "
                       "fall.")
                        .arg(m_lastPushedState.isEmpty() ? tr("unknown")
                                                         : m_lastPushedState),
                    QMessageBox::NoButton, this);
    QPushButton *yes =
        box.addButton(tr("Stop motors"), QMessageBox::DestructiveRole);
    QPushButton *no = box.addButton(tr("Cancel"), QMessageBox::RejectRole);
    box.setDefaultButton(no);
    box.setEscapeButton(no);
    box.exec();
    if (box.clickedButton() != yes) {
      m_logPanel->appendLog("[GCS] DISARM cancelled");
      return;
    }
  }

  sendToFc(CommandCodec::encodeDisarm());
  m_logPanel->appendLog("[GCS] Sent CMD_DISARM");
}

void MainWindow::onToggle3d(bool checked) {
  if (m_attStack) {
    m_attStack->setCurrentIndex(checked ? 1 : 0);
  }
}

// ---------------------------------------------------------------------------
// Data Slots
// ---------------------------------------------------------------------------

void MainWindow::onLogReceived(const QString &msg) {
  // Log lines are sparse and stay event-wired; the wire-packet counter lives in
  // the TelemetryEngine now (counted per packet, surfaced via snapshot()).
  m_logPanel->appendLog(msg);
}

// Firmware system-state pill (attitude page) + dashboard graph state band + sim
// HUD. Render-clock driven: called from onUiTimer only when the snapshot's
// vehicleState changes (the kStateNames filter already happened in the engine).
void MainWindow::applyVehicleStatePill(const QString &msg) {
#ifdef NAVIGATOR_HAS_SITL
  if (m_simulatorWidget)
    m_simulatorWidget->hudSetStatus(msg);
#endif

  // Drive the dashboard graph state band (mockup .g-status SCOL).
  if (m_imuPanel) {
    QColor sc(0x61, 0xAF, 0xEF); // init blue
    if (msg == "FAILSAFE")
      sc = QColor(0xE0, 0x82, 0x2E); // orange
    else if (msg == "ARMED" || msg == "IN_AIR")
      sc = QColor(0xE0, 0x6C, 0x75); // red
    else if (msg == "STANDBY" || msg == "PREARM")
      sc = QColor(0x98, 0xC3, 0x79); // green
    m_imuPanel->setVehicleState(sc);
  }

  if (m_statusLabel) {
    m_statusLabel->setText(msg.toUpper());
    QString style = "font-size: 18px; font-weight: bold; border-radius: 4px; "
                    "padding: 4px; margin-bottom: 8px;";

    if (msg.contains("FAILSAFE") || msg.contains("ERROR") ||
        msg.contains("FATAL")) {
      style +=
          " color: #E06C75; background: #4A2A2A; border: 1px solid #E06C75;";
    } else if (msg.contains("ARMED") || msg.contains("IN_AIR")) {
      style +=
          " color: #E06C75; background: #3A1A1A; border: 1px solid #E06C75;";
    } else if (msg.contains("INIT") || msg.contains("PREARM")) {
      style +=
          " color: #61AFEF; background: #1A2A3A; border: 1px solid #61AFEF;";
    } else if (msg.contains("STANDBY")) {
      style +=
          " color: #98C379; background: #1A2D23; border: 1px solid #98C379;";
    } else {
      style +=
          " color: #98C379; background: #1A1D27; border: 1px solid #2A3347;";
    }
    m_statusLabel->setStyleSheet(style);
  }
}

// Flight-mode pill (STABILISE/ACRO + RC/GCS). Render-clock driven, called only
// when the snapshot's mode/source changes.
void MainWindow::applyFlightModePill(quint8 mode, quint8 source) {
  if (!m_flightModeLabel)
    return;
  const bool acro = (mode == 1);
  const bool gcs = (source == 1);
  m_flightModeLabel->setText(
      QString("%1  ·  %2")
          .arg(acro ? "ACRO" : "STABILISE", gcs ? "GCS" : "RC"));
  QString style = "font-size: 13px; font-weight: bold; border-radius: 4px; "
                  "padding: 3px; margin-bottom: 8px;";
  if (acro) // rate mode: amber, no bank-angle limit
    style += " color: #E5C07B; background: #2D2616; border: 1px solid #E5C07B;";
  else // stabilise: blue/calm
    style += " color: #61AFEF; background: #1A2A3A; border: 1px solid #61AFEF;";
  m_flightModeLabel->setStyleSheet(style);
}

// ---------------------------------------------------------------------------
// Serial State
// ---------------------------------------------------------------------------

void MainWindow::onConnectionStateChanged(bool connected) {
  setConnected(connected);
  const QString msg = connected
                          ? QString("[GCS] Connected to %1").arg(m_currentPort)
                          : "[GCS] Disconnected";
  m_logPanel->appendLog(msg);

  // Telemetry recording follows the link.
  if (connected) {
    if (m_recordOnConnect)
      startRecording();
  } else {
    stopRecording();
    // Export-on-disconnect: dump the System Log buffer to a .log under the log
    // directory (Settings ▸ Logging & Recording).
    if (m_exportOnDisconnect && m_logPanel) {
      const QString stamp =
          QDateTime::currentDateTime().toString("yyyyMMdd-hhmmss");
      const QString path =
          QDir(resolveLogDir()).filePath(QString("session_%1.log").arg(stamp));
      if (m_logPanel->exportToFile(path))
        m_logPanel->appendLog("[GCS] Session log exported → " + path);
      else
        m_logPanel->appendLog("[ERROR] Failed to export session log → " + path);
    }
  }
}

void MainWindow::applyAllSettings(bool persist) {
  const GcsSettings s = m_settingsWidget->getSettings();
  // Remember the steady-state period; only apply it live once locked, otherwise
  // keep the fast acquisition cadence (see onTimeSyncResponse).
  m_syncPeriodMs = s.syncPeriodMs;
  if (m_syncTimer && m_syncLocked)
    m_syncTimer->setInterval(m_syncPeriodMs);
  if (m_imuPanel) {
    m_imuPanel->setGraphWindow(s.graphWindowSec);
    m_imuPanel->setGraphDropout(s.graphDropoutRate);
    m_imuPanel->setSigmaTraces(s.sigmaTraces);
    m_imuPanel->setStateBand(s.stateBand);
    m_imuPanel->setTraceWidth(s.traceWidth);
    m_imuPanel->setAntialias(s.antialias);
  }
  QMetaObject::invokeMethod(m_engine, "setAutoReconnect", Qt::QueuedConnection,
                            Q_ARG(bool, s.autoReconnect));
  QMetaObject::invokeMethod(m_engine, "setReconnectInterval",
                            Qt::QueuedConnection,
                            Q_ARG(int, int(s.reconnectIntervalSec * 1000)));
  m_linkLossTimeoutMs = s.linkLossTimeoutMs;
  m_viewHistory.setDepth(s.recentViewsCount);

  // Units & Display: the live readouts (attitude labels, Sim HUD tapes) pull
  // these every render tick, so pushing them here takes effect next frame.
  Units::setAngleUnit(s.angleUnit == 1 ? Units::AngleUnit::Radians
                                       : Units::AngleUnit::Degrees);
  Units::setAltUnit(s.altitudeUnit == 1 ? Units::AltUnit::Feet
                                        : Units::AltUnit::Meters);
  Units::setSpeedUnit(s.speedUnit == 2   ? Units::SpeedUnit::Mph
                      : s.speedUnit == 1 ? Units::SpeedUnit::Kmh
                                         : Units::SpeedUnit::Mps);
  Units::setDecimals(s.decimals);
  // Launch behaviour — consumed by restoreUiState() (which runs after the
  // startup applyAllSettings(false), so these are set in time).
  m_startupPage = s.startupPage;
  m_restoreLayout = s.restoreLayout;

  // Logging & Recording.
  if (m_logPanel) {
    m_logPanel->setTimestampMode(s.timestampMode); // Local/UTC/Elapsed
    m_logPanel->setMaxLines(s.maxLogLines);
  }
  m_logDir = s.logDirectory;
  m_exportOnDisconnect = s.exportOnDisconnect;

  // Alerts & Audio.
  Notify::setEnabled(s.toastNotifications);
  m_chime.setEnabled(s.audioAlerts);
  m_confirmBeforeArm = s.confirmBeforeArm;
  m_battery.setCellsOverride(s.batteryCells);
  m_batteryAlert.setThresholds(s.batteryWarnV, s.batteryCritV);
#ifdef NAVIGATOR_HAS_SITL
  if (m_simulatorWidget)
    m_simulatorWidget->setPropAudioDefault(s.simPropAudio);
#endif

  // Advanced.
  if (m_analyzerWidget)
    m_analyzerWidget->setPacketCapacity(s.packetBufferRows);
  if (m_engine && m_engine->protocol())
    QMetaObject::invokeMethod(m_engine->protocol(), "setCrcCheck",
                              Qt::QueuedConnection, Q_ARG(bool, s.crcCheck));

  // Record-on-connect: start/stop now if the state actually changed and a feed
  // is live (no-op at startup, where nothing is connected yet).
  const bool wasRec = m_recordOnConnect;
  m_recordOnConnect = s.recordOnConnect;
  if (s.recordOnConnect && !wasRec && m_source.txAllowed())
    startRecording();
  else if (!s.recordOnConnect && wasRec)
    stopRecording();

  // Theme is persisted only (Dark is the only themed palette today). The
  // transport/port/baud launch defaults are applied to the toolbar at startup,
  // not here, since they describe next-launch behaviour.
  if (persist) {
    SettingsManager::save(s);
    if (m_logPanel)
      m_logPanel->appendLog("[GCS] Settings applied");
  }
}

void MainWindow::updateExportEnabled() {
  if (!m_exportAction)
    return;
  // Enabled when telemetry is arriving (live link or in-app sim), or while an
  // export is already running so the user can stop it.
  m_exportAction->setEnabled(m_source.txAllowed() || m_exportActive);
}

QString MainWindow::resolveLogDir() const {
  // Settings override wins; otherwise the ~/vayu-logs default. Created on demand.
  const QString path =
      m_logDir.isEmpty() ? QDir::home().filePath("vayu-logs") : m_logDir;
  QDir d(path);
  if (!d.exists())
    d.mkpath(".");
  return path;
}

void MainWindow::startRecording() {
  if (!m_recordingPath.isEmpty())
    return; // already recording this session
  QDir logDir(resolveLogDir());
  const QString stamp =
      QDateTime::currentDateTime().toString("yyyyMMdd-hhmmss");
  const QString path = logDir.filePath(QString("rec_%1.bin").arg(stamp));

  // The recorder lives on the worker thread; open it there. protocolVersion is a
  // forward-compat field; record 1 and let replay degrade gracefully.
  QMetaObject::invokeMethod(
      m_engine, "startRecording", Qt::QueuedConnection, Q_ARG(QString, path),
      Q_ARG(qulonglong, qulonglong(QDateTime::currentMSecsSinceEpoch())));
  m_recordingPath = path;
  m_logPanel->appendLog("[GCS] Recording telemetry → " + path);
  // Surface the recording in the recent list immediately — it counts even if
  // the user never opens it for replay, and survives a crash mid-recording.
  addRecentLog(path);
}

void MainWindow::stopRecording() {
  if (m_recordingPath.isEmpty())
    return;
  QMetaObject::invokeMethod(m_engine, "stopRecording", Qt::QueuedConnection);
  m_logPanel->appendLog("[GCS] Stopped recording → " + m_recordingPath);
  m_recordingPath.clear();
}

void MainWindow::onSerialError(const QString &msg) {
  m_logPanel->appendLog("[ERROR] " + msg);
  if (m_statusBar)
    m_statusBar->setError(msg);
  setConnected(false);
}

void MainWindow::setConnected(bool on) {
  // `on` = the live transport is up/down (from connectionStateChanged). The FSM
  // (m_source) owns the mode; this drives the transport-tied UI side effects.
  m_linkLost = false; // reset the watchdog on any connect/disconnect edge
  CommandCodec::resetTarget(); // the next heartbeat picks the vehicle
  m_foreignSysid = -1;
  updateExportEnabled();
  if (m_imuPanel)
    m_imuPanel->setLinkUp(on);

  // Page-level gating: any page whose actions only make sense with a
  // live serial link is told to disable its action surface here.
  // Read-only display pages (Motor / ControlLoop) are intentionally
  // left interactive so the last known data stays visible.
  if (m_calibrationWidget) {
    if (!on)
      m_calibrationWidget->setVehicleState(QString()); // state unknown again
    m_calibrationWidget->setConnected(on);
  }
  if (m_gyroNotchWidget)
    m_gyroNotchWidget->setConnected(on);
  if (m_preflightWidget)
    // The in-app sim has no transport, so a transport edge says nothing about it.
    m_preflightWidget->setConnected(on || m_source.state() == SourceState::Sim);

  if (m_toolbar)
    m_toolbar->setConnected(on, m_currentPort);
  refreshConnectionPill();

  // ARM/DISARM is reachable whenever the link is up; the firmware enforces
  // the arm preconditions (throttle, RC, estimator). On disconnect reset the
  // cached arm state and the button label back to ARM.
  if (m_toolbar)
    m_toolbar->setArmEnabled(on);
  if (!on) {
    m_armed = false;
    if (m_faultsPanel)
      m_faultsPanel->setArmed(false);
    if (m_toolbar)
      m_toolbar->setArmState(false);
  }

  // System-state pill on the attitude page. Stays here because it's
  // tied to firmware status packets, not to the connection per se.
  if (m_statusLabel) {
    if (on) {
      m_statusLabel->setText("WAITING");
      m_statusLabel->setStyleSheet(
          QString("font-size: 18px; font-weight: bold; color: %1; "
                  "background: %2; border: 1px solid %3; "
                  "border-radius: 4px; padding: 4px; margin-bottom: 8px;")
              .arg(Theme::hex(Theme::kAccent), Theme::hex(Theme::kBg),
                   Theme::hex(Theme::kAccent)));
    } else {
      m_statusLabel->setText("—");
      m_statusLabel->setStyleSheet(
          QString("font-size: 18px; font-weight: bold; color: %1; "
                  "background: %2; border: 1px solid %3; "
                  "border-radius: 4px; padding: 4px; margin-bottom: 8px;")
              .arg(Theme::hex(Theme::kTextDim), Theme::hex(Theme::kBg),
                   Theme::hex(Theme::kBorder)));
    }
  }

  if (on) {
    // Re-baseline the status-bar packet count to this connection and reset the
    // rate window + pill edge-guards so the next packets re-drive the pills.
    m_pktBase = m_engine->snapshot().packetCount;
    m_pktAtLastRate = m_pktBase;
    m_lastRateTime = 0;
    m_lastPushedState.clear();
    m_lastFlightMode = -1;
    m_lastFlightSrc = -1;
    startTimeSync();
  } else {
    m_armed = false;
    if (m_faultsPanel)
      m_faultsPanel->setArmed(false);
    // The in-app sim has no transport, so a transport going down must not stop
    // the handshake the running sim is using.
    if (m_source.state() != SourceState::Sim)
      stopTimeSync();
  }
}

void MainWindow::refreshConnectionPill() {
  if (!m_statusBar)
    return;
  // Driven by the FSM: a live Fc link (transport actually up) shows the port;
  // Sim shows SIM; everything else (Idle/Autotune/Replay) shows disconnected
  // (Replay is surfaced by the toolbar REPLAY pill instead).
  const SourceState st = m_source.state();
  if (st == SourceState::Fc && (m_serialOpen || m_udpOpen))
    m_statusBar->setConnectionStatus(true, m_currentPort);
  else if (st == SourceState::Sim)
    m_statusBar->setConnectionStatus(true, QStringLiteral("SIM"));
  else if (st == SourceState::Autotune)
    m_statusBar->setConnectionStatus(true, QStringLiteral("AUTOTUNE"));
  else if (st == SourceState::Replay)
    m_statusBar->setReplayStatus();
  else
    m_statusBar->setConnectionStatus(false, QString());
}

// ---------------------------------------------------------------------------
// Periodic UI update (10 Hz)
// ---------------------------------------------------------------------------

void MainWindow::onUiTimer() {
  static int tick = 0;
  tick++;

  // The render clock: pull one snapshot of the whole vehicle state and push it
  // to every high-rate widget. No widget is driven at the packet rate anymore —
  // per-packet updates happen inside the TelemetryEngine; the UI samples here at
  // ~30 Hz. See docs/telemetry-engine-architecture.md (Phase A).
  const VehicleState s = m_engine->snapshot();
  const qint64 nowMs = QDateTime::currentMSecsSinceEpoch();

  // Inbound packet rate (Hz) for the status bar — sampled once a second from the
  // engine's monotonic wire-packet counter (mockup "Rate: N Hz").
  if (m_lastRateTime == 0)
    m_lastRateTime = nowMs;
  if (nowMs - m_lastRateTime >= 1000) {
    const double hz =
        (s.packetCount - m_pktAtLastRate) * 1000.0 / (nowMs - m_lastRateTime);
    if (m_statusBar)
      m_statusBar->setPacketRate(hz);
    m_pktAtLastRate = s.packetCount;
    m_lastRateTime = nowMs;
  }
  const int pktShown = static_cast<int>(s.packetCount - m_pktBase);

  // A telemetry feed is present when connected / running the in-app sim / in
  // replay. The sparse pills (state, flight-mode, arm) only follow the snapshot
  // while a feed is active; otherwise setConnected() owns them.
  const bool feedActive = m_source.feedActive();

  // IMU panel — mark unavailable (numeric labels + temp gauge show "-") once the
  // feed goes stale / was never seen. Mirror the IMU onto the sim FPV HUD.
  const bool imuFresh =
      s.lastImuMs != 0 && (nowMs - s.lastImuMs) < kTelemetryStaleMs;
  m_imuPanel->updateImu(s.imu, imuFresh);
  // VERTICAL_STATE freshness — gates both the FC-authoritative AGL (D4) and the
  // fused-vs-raw chart below. Valid means the VERT filter has been seeded.
  const bool vertFresh =
      s.lastVerticalMs != 0 && (nowMs - s.lastVerticalMs) < kTelemetryStaleMs;
  const bool vertUsable = vertFresh && s.vertical.valid;

  // BARO altitude → the IMU panel's Baro Altitude graph (separate feed/stamp).
  // MSL is the absolute sea-level height from the barometer. AGL is height above
  // the ground reference: when the FC publishes its authoritative AGL (VERT,
  // captured while disarmed and frozen at arm — decision D4) we show that;
  // otherwise we fall back to the legacy GCS-side ground-ref (older firmware).
  const bool baroFresh =
      s.lastBaroMs != 0 && (nowMs - s.lastBaroMs) < kTelemetryStaleMs;
  if (baroFresh) {
    const float msl = s.baro.altitudeM;
    if (!m_haveBaroRef || !s.armed) {
      m_baroGroundRefM = msl;
      m_haveBaroRef = true;
    }
    const float agl = vertUsable ? s.vertical.aglM : (msl - m_baroGroundRefM);
    m_imuPanel->setBaroAltitude(msl, agl, true);
  } else {
    m_imuPanel->setBaroAltitude(0.0f, 0.0f, false);
  }
  // VERTICAL_STATE → the fused-vs-raw "Vertical Estimate" graph (own feed/stamp).
  // Before the first baro fix the fused outputs are meaningless, so the trace
  // stays NA until the filter is seeded.
  if (vertUsable) {
    m_imuPanel->setVerticalState(
        s.vertical.altitudeM, s.vertical.baroAltitudeM, s.vertical.climbRateMs,
        s.vertical.accelBiasMs2, s.vertical.accelUnhealthy, true);
  } else {
    m_imuPanel->setVerticalState(0.0f, 0.0f, 0.0f, 0.0f, false, false);
  }
#ifdef NAVIGATOR_HAS_SITL
  if (m_simulatorWidget)
    m_simulatorWidget->hudSetImu(s.imu.acc, s.imu.gyr);
#endif

  // Attitude instruments (2D ADI + 3D airframe) render here at the timer rate
  // from the snapshot, decoupled from the packet rate.
  const bool attFresh =
      s.lastAttMs != 0 && (nowMs - s.lastAttMs) < kTelemetryStaleMs;
  if (attFresh) {
    m_attitude->setAttitude(s.attitude);
    m_drone3d->setAttitude(s.attitude);
  }

  // RC + motors: push the latest snapshot while the feed is live (the panels'
  // history graphs buffer + repaint internally). Sampled at the render rate, not
  // per packet.
  const bool rcFresh =
      s.lastRcMs != 0 && (nowMs - s.lastRcMs) < kTelemetryStaleMs;
  if (rcFresh)
    m_rcWidget->updateChannels(s.rc);
  const bool motorFresh =
      s.lastMotorMs != 0 && (nowMs - s.lastMotorMs) < kTelemetryStaleMs;
  if (motorFresh) {
    QVector<float> speeds;
    for (int i = 0; i < 4; ++i)
      speeds.append(s.motors.speeds[i]);
    m_motorWidget->setMotorSpeeds(speeds);
  }

  // BATTERY → the IMU panel's gauge (percent; volts + cells in its tooltip) and
  // Motor Status' Battery field. Whether it is a pack at all comes from the
  // flags, not the voltage: an unplugged pack still reads a few volts.
  const bool battFresh =
      s.lastBatteryMs != 0 && (nowMs - s.lastBatteryMs) < kTelemetryStaleMs;
  // FAILSAFE_STATUS: what the FC itself decided. Fresh = one arrived recently;
  // never before the first (that reads "unknown", not OK).
  const bool fsFresh = preflight::failsafeFresh(s, nowMs);
  if (m_batteryCalibDialog) {
    // Counts are evidence of the divider whether or not a pack is PRESENT.
    const uint8_t f = s.battery.flags;
    m_batteryCalibDialog->setLive(
        s.battery.counts, battFresh && (f & NAVLINK_BATTERY_FLAGS_CONVERTED) &&
                              !(f & NAVLINK_BATTERY_FLAGS_RAILED));
  }
  if (!battFresh) {
    m_battery.reset();
    m_batteryAlert.noPack(nowMs);
    m_imuPanel->setBatteryUnavailable(tr("no battery telemetry"));
    m_motorWidget->setBattery(QStringLiteral("-"));
  } else {
    const battery::Reading b =
        m_battery.update(s.battery.voltage, s.battery.flags);
    // The tracker keeps judging so its level is right when replay ends, but a
    // replayed log must not raise a live alarm (toast, chime) for a pack that
    // was low when it was recorded.
    const battery::AlertTracker::Result alert = m_batteryAlert.update(b, nowMs);
    // The FC's own level wins once it sends one for a board that has a battery
    // to judge (cells > 0); this local alert is the fallback for an FC that
    // never sends it, and for a board whose battery logic is off.
    if (m_source.state() != SourceState::Replay &&
        !failsafe::fcOwnsBatteryAlert(fsFresh, s.failsafe))
      announceBattery(alert);
    if (b.pack) {
      const QString volts = QString("%1 V").arg(b.volts, 0, 'f', 1);
      const QString cells = QString("%1S%2").arg(b.cells).arg(
          b.cellsInferred ? tr(" (auto)") : QString());
      m_imuPanel->setBattery(b.percent, volts + QStringLiteral(" · ") + cells);
      m_motorWidget->setBattery(QString("%1 · %2S · %3%")
                                    .arg(volts)
                                    .arg(b.cells)
                                    .arg(b.percent, 0, 'f', 0));
    } else {
      // Not a pack: say why, with the reading the flags are judging.
      const QString why =
          QString("%1 (%2 V)").arg(b.status).arg(b.volts, 0, 'f', 1);
      m_imuPanel->setBatteryUnavailable(why);
      m_motorWidget->setBattery(why);
    }
  }

  if (fsFresh) {
    if (m_source.state() != SourceState::Replay)
      announceFailsafe(s.failsafe, s.armed);
    else
      m_armRefusal.reset();
    m_lastFailsafe = s.failsafe;
    m_failsafeSeen = true;
    m_motorWidget->setFailsafe(failsafe::statusLine(true, s.armed, s.failsafe)
                                   .remove(QStringLiteral("Failsafe: ")),
                               failsafe::isAlarm(s.failsafe));
  } else {
    m_failsafeSeen = false;
    m_armRefusal.reset(); // the next refusal is news
    m_motorWidget->setFailsafe(tr("unknown"), false);
  }
  // Preflight checklist: judged from the same snapshot. While replaying a log
  // it still shows the recorded vehicle's checks against the replay clock.
  // The checks judge by the limits the vehicle itself reports (so the GCS and the
  // flight controller agree), and a check the vehicle has switched off shows as
  // such. Without parameters the vehicle's defaults apply.
  {
    preflight::Limits limits;
    if (params::routeFor(m_params->client().state()) == params::Route::Params)
      limits = preflight::limitsFrom(
          [this](const QString &id) -> std::optional<double> {
            if (const auto *v = m_params->client().value(id); v && v->have)
              return v->v;
            return std::nullopt;
          });
    const uint16_t chkOff = fsFresh ? s.failsafe.chkOff : uint16_t(0);
    // A stale or missing FAILSAFE_STATUS cannot say which checks are off, so the
    // line says "unknown" there rather than showing none. It stands in the
    // status bar too, where it is seen before an arm.
    const bool linkLive = preflight::fresh(s.lastAttMs, nowMs) ||
                          preflight::fresh(s.lastImuMs, nowMs);
    const QString line = preflight::standingLine(fsFresh, linkLive, chkOff);
    m_preflightWidget->setDisabledLine(line);
    m_preflightWidget->setArmed(s.armed);
    // Failsafe settings read from the vehicle that are less safe than the
    // default: a standing line (with the disabled checks) and a preflight warning.
    const QStringList lessSafe =
        failsafe::fsBannerLines(failsafe::fsReadSettings(
            [this](const QString &id) { return m_fsSource->value(id); }));
    const QString fsLine = failsafe::fsStandingLine(lessSafe);
    m_statusBar->setChecksLine(line.isEmpty() ? fsLine
                               : fsLine.isEmpty()
                                   ? line
                                   : line + QStringLiteral(" | ") + fsLine);
    m_preflightWidget->setChecks(
        preflight::evaluate(s, nowMs, limits, chkOff, lessSafe));
  }
  // GPS_RAW: the receiver's fix and satellites; "no GPS" until one arrives, and
  // the FC's own GPS_UNTRUSTED verdict (from FAILSAFE_STATUS) is added to it.
  {
    const bool gpsFresh = gpsstatus::isFresh(s.lastGpsMs, nowMs);
    const uint8_t fsFlags = fsFresh ? s.failsafe.flags : uint8_t(0);
    m_motorWidget->setGps(gpsstatus::statusLine(gpsFresh, s.gps, fsFlags),
                          gpsstatus::isAlarm(gpsFresh, s.gps, fsFlags));
    // The map shows the receiver's own position, and only while it is fresh
    // and usable: no fix means no marker, never a stale one. The heading is
    // the GPS course over the ground (north-referenced), and is left unknown
    // when too slow to mean anything.
    if (m_mapWidget) {
      const QString line = gpsstatus::statusLine(gpsFresh, s.gps, fsFlags);
      if (gpsFresh && gpsstatus::hasPosition(s.gps)) {
        const double vn = s.gps.velNedMmS[0] / 1000.0;
        const double ve = s.gps.velNedMmS[1] / 1000.0;
        double course = -1.0;
        if (std::hypot(vn, ve) >= 1.0) {
          course = std::atan2(ve, vn) * 180.0 / 3.14159265358979323846;
          if (course < 0.0)
            course += 360.0;
        }
        m_mapWidget->setVehicle(s.gps.latE7 / 1e7, s.gps.lonE7 / 1e7, course,
                                line);
      } else {
        m_mapWidget->clearVehicle(line);
      }
    }
  }

  // Sparse pills + arm state — edge-guarded so we only restyle on change.
  if (feedActive) {
    // What the vehicle did on this state change, as opposed to what the arm UI
    // below shows: FAILSAFE counts as armed there (DISARM stays available), but
    // STANDBY -> FAILSAFE never armed, so it is no arm event.
    navstate::ArmEdges edges;
    if (!s.vehicleState.isEmpty() && s.vehicleState != m_lastPushedState) {
      const bool enteringFailsafe = s.vehicleState.contains("FAILSAFE") &&
                                    !m_lastPushedState.contains("FAILSAFE");
      const QString leftState = m_lastPushedState;
      m_lastPushedState = s.vehicleState;
      edges = m_armTrack.updateByName(s.vehicleState);
#ifdef NAVIGATOR_HAS_SITL
      if (edges.failsafe && m_simulatorWidget)
        m_simulatorWidget->noteFailsafe(leftState, edges.failsafeWhileArmed);
#endif
      applyVehicleStatePill(s.vehicleState);
      if (m_calibrationWidget)
        m_calibrationWidget->setVehicleState(s.vehicleState);
      if (enteringFailsafe) {
        m_chime.play(ChimeAudio::Kind::Failsafe);
        Notify::error(this, tr("FAILSAFE"));
      }
    }
    // The arm UI: buttons, locks, the faults panel. FAILSAFE counts as armed.
    if (s.armed != m_armed) {
      m_armed = s.armed;
      refreshXferAvailability();
      if (m_faultsPanel)
        m_faultsPanel->setArmed(m_armed);
      if (m_toolbar)
        m_toolbar->setArmState(m_armed);
    }
    // The vehicle actually armed (ARMED / IN_AIR reached) or disarmed after
    // having armed: the toast, the chime, the home point and the event log.
    // Independent of the UI flag above, which FAILSAFE -> ARMED leaves set.
    if (edges.armed || edges.disarmed) {
#ifdef NAVIGATOR_HAS_SITL
      if (m_simulatorWidget)
        m_simulatorWidget->noteArmed(edges.armed, s.vehicleState);
#endif
      m_chime.play(edges.armed ? ChimeAudio::Kind::Arm
                               : ChimeAudio::Kind::Disarm);
      // Home is where the vehicle armed, if the receiver had a position then.
      if (edges.armed && m_mapWidget &&
          gpsstatus::isFresh(s.lastGpsMs, nowMs) &&
          gpsstatus::hasPosition(s.gps))
        m_mapWidget->setHome(s.gps.latE7 / 1e7, s.gps.lonE7 / 1e7);
      if (edges.armed)
        Notify::ok(this, tr("Armed"));
      else
        Notify::info(this, tr("Disarmed"));
    }
    if (s.flightMode != m_lastFlightMode ||
        s.flightModeSource != m_lastFlightSrc) {
      m_lastFlightMode = s.flightMode;
      m_lastFlightSrc = s.flightModeSource;
      applyFlightModePill(s.flightMode, s.flightModeSource);
    }
  }

  // Throttled updates for numeric labels (update every 4 ticks)
  if (tick % 4 != 0) {
    // Still update packet count and live blinker every tick for smoothness
    if (m_statusBar)
      m_statusBar->setPacketCount(pktShown);
    updateLiveBlinker();
    return;
  }

  // Update attitude numeric labels (stable ~7.5 Hz update). Angle unit +
  // precision come from Settings ▸ Units & Display via the Units:: helper.
  auto fmtVal = [](float v) { return Units::angle(static_cast<double>(v), 7); };
  auto fmtStd = [](float v) {
    return QString("± σ %1").arg(Units::toAngle(static_cast<double>(v)), 6, 'f',
                                 Units::decimals() + 1);
  };

  // Attitude readouts: "-" when no fresh attitude telemetry (never seen / stale
  // / link down) so an absent feed is distinct from a real 0.00°. (attFresh is
  // computed once per tick above, shared with the instrument repaint.)
  if (attFresh) {
    m_rollLabel->setText(fmtVal(s.attitude.roll));
    m_pitchLabel->setText(fmtVal(s.attitude.pitch));
    m_yawLabel->setText(fmtVal(s.attitude.yaw));
    m_rollStd->setText(fmtStd(s.rollStd));
    m_pitchStd->setText(fmtStd(s.pitchStd));
    m_yawStd->setText(fmtStd(s.yawStd));
  } else {
    for (QLabel *l : {m_rollLabel, m_pitchLabel, m_yawLabel})
      l->setText("-");
    for (QLabel *l : {m_rollStd, m_pitchStd, m_yawStd})
      l->setText("± σ -");
  }

  if (m_statusBar)
    m_statusBar->setPacketCount(pktShown);
  updateLiveBlinker();
}

void MainWindow::updateLiveBlinker() {
  if (!m_toolbar)
    return;
  // In replay the pill shows a static REPLAY; don't let the heartbeat fade
  // fight it (Phase-2 2c).
  if (m_source.isReplay())
    return;
  QLabel *live = m_toolbar->liveLabel();
  if (!live)
    return;

  if (m_lastHbTime == 0) {
    // Never received a heartbeat — leave the idle qss styling in place.
    live->setStyleSheet(QString());
    return;
  }
  const qint64 elapsed = QDateTime::currentMSecsSinceEpoch() - m_lastHbTime;
  MainStatusBar::fadeLive(live, elapsed);

  // Link-loss watchdog (live links only; the sim/replay don't heartbeat the
  // same way). On timeout, flag the connection pill disconnected — the
  // transport stays open, so auto-reconnect still handles genuine drops.
  const bool lost =
      m_source.state() == SourceState::Fc && elapsed > m_linkLossTimeoutMs;
  if (lost != m_linkLost) {
    m_linkLost = lost;
    // While the link is lost the last-known state (armed, in flight, ...) is
    // stale and a command would go nowhere: disable ARM/DISARM and treat the
    // vehicle state as unknown for calibration until heartbeats resume.
    if (m_toolbar)
      m_toolbar->setArmEnabled(!lost && m_source.txAllowed());
    if (m_calibrationWidget)
      m_calibrationWidget->setVehicleState(lost ? QString()
                                                : m_lastPushedState);
    if (lost)
      m_logPanel->appendLog(
          "[GCS] Link lost — ARM/DISARM and calibration "
          "commands are disabled until the heartbeat returns");
    if (m_statusBar) {
      if (lost)
        m_statusBar->setError(
            tr("Link lost — no heartbeat for %1 ms").arg(elapsed));
      else
        refreshConnectionPill(); // heartbeat resumed → restore the pill
    }
  }
}

void MainWindow::onHeartbeatReceived(uint64_t timestamp, uint8_t deviceId) {
  Q_UNUSED(timestamp);
  // Address commands to the vehicle that sent the first heartbeat after
  // connect, and stay with it: a heartbeat from another sysid only warns.
  switch (CommandCodec::observeHeartbeat(deviceId)) {
  case CommandCodec::TargetEvent::Latched:
    m_foreignSysid = -1;
    m_logPanel->appendLog(
        QStringLiteral("[GCS] commanding vehicle %1").arg(deviceId));
    break;
  case CommandCodec::TargetEvent::Conflict:
    if (m_foreignSysid != deviceId) { // once per craft, not once per heartbeat
      m_foreignSysid = deviceId;
      const QString msg = tr("Heartbeat from another vehicle (id %1): still "
                             "commanding vehicle %2")
                              .arg(deviceId)
                              .arg(CommandCodec::targetSys());
      m_logPanel->appendLog(QStringLiteral("[GCS] ") + msg);
      Notify::warn(this, msg);
    }
    break;
  default:
    break;
  }
  // Heartbeat is liveness-only now; clock alignment moved to the time-sync
  // handshake (onTimeSyncResponse). The wire-packet counter lives in the engine.
  m_lastHbTime = QDateTime::currentMSecsSinceEpoch();
  // Flash the LIVE label bright; the UI tick will fade it back.
  if (m_toolbar)
    MainStatusBar::flashLive(m_toolbar->liveLabel());
}

// Start the clock-discipline handshake in fast acquisition mode;
// onTimeSyncResponse relaxes to the configured period once the clock locks.
// Fc starts it from setConnected(true); the in-app Sim has no transport (so no
// connectionStateChanged) and starts it on entering the Sim state.
void MainWindow::startTimeSync() {
  m_syncLocked = false;
  if (m_params)
    m_params->onSynced(false);
#ifdef NAVIGATOR_HAS_SITL
  if (m_simulatorWidget)
    m_simulatorWidget->setTimeSynced(false);
#endif
  m_syncWide = false;
  m_syncTimer->start(kSyncFastMs);
  onTimeSyncRequested();
}

void MainWindow::stopTimeSync() {
  m_syncTimer->stop();
  m_syncLocked = false;
  if (m_params)
    m_params->linkDown();
#ifdef NAVIGATOR_HAS_SITL
  if (m_simulatorWidget)
    m_simulatorWidget->setTimeSynced(false);
#endif
}

void MainWindow::onTimeSyncRequested() {
  // Both commandable sources need this. The firmware's §10.5 gate rejects
  // EVERY command until the clock is disciplined, and that applies to the
  // in-app sim, which runs the same router.
  if (!m_source.txAllowed())
    return;

  const quint64 t1 = static_cast<quint64>(QDateTime::currentMSecsSinceEpoch());
  // A deviation beyond int32 ms (e.g. the FC's uptime clock vs GCS epoch on cold
  // start) goes via the REQUEST_WIDE two-word path. It is jammed on the FIRST
  // valid sample (no synced() gate): a multi-decade offset is unambiguous, so
  // waiting for the filter just delays the first correction by several
  // round-trips. Small residuals still wait for synced() to filter jitter.
  if (m_syncWide) {
    sendToFc(CommandCodec::encodeTimeSyncRequestWide(m_syncSeq++, t1,
                                                     m_syncWideOffset));
  } else {
    const qint32 cmd = m_tsEst.synced() ? m_syncCorrection : (-2147483647 - 1);
    sendToFc(CommandCodec::encodeTimeSyncRequest(m_syncSeq++, t1, cmd));
  }
}

void MainWindow::onTimeSyncResponse(quint8 seq, quint64 t1, quint64 t2,
                                    quint64 t3, quint64 t4) {
  Q_UNUSED(seq);
  m_lastHbTime = QDateTime::currentMSecsSinceEpoch(); // counts as liveness
  if (m_toolbar)
    MainStatusBar::flashLive(m_toolbar->liveLabel());

  TimeSyncEstimator::Sample s;
  s.t1 = static_cast<qint64>(t1);
  s.t2 = static_cast<qint64>(t2);
  s.t3 = static_cast<qint64>(t3);
  s.t4 = static_cast<qint64>(t4);
  if (!m_tsEst.addSample(s))
    return; // implausible round-trip — keep the last good reading

  // The FC now keeps a full 64-bit ms clock, so we discipline against the full
  // offset (no modular-u32 games). The correction to apply is -offset; if it
  // fits int32 we use the usual field, otherwise the REQUEST_WIDE two-word path
  // (cold start: FC uptime clock vs GCS epoch is ~decades, far beyond int32).
  const qint64 off = ((s.t2 - s.t1) + (s.t3 - s.t4)) / 2; // per-sample FC - GCS
  const qint64 corr = -off;                               // apply to the FC
  constexpr qint64 kSyncEpsilonMs = 50; // in-sync deadband / lock threshold
  const bool locked = qAbs(corr) < kSyncEpsilonMs;
  constexpr qint64 kI32Min = -2147483647 - 1, kI32Max = 2147483647;
  if (locked) {
    m_syncWide = false;
    m_syncCorrection = static_cast<qint32>(kI32Min); // no command
  } else if (corr > kI32Min && corr <= kI32Max) { // fits int32 (avoid sentinel)
    m_syncWide = false;
    m_syncCorrection = static_cast<qint32>(corr);
  } else {
    m_syncWide = true;
    m_syncWideOffset = corr;
  }

  // Poll fast while acquiring; relax to the configured period only once the
  // clock is both locked (inside the deadband) AND synced (enough samples that
  // the drift display is live). Until then keep the fast cadence so the first
  // correction and the first drift readout land within a second or two, not
  // after several steady-period round-trips. Touch the timer only on change.
  const bool relax = locked && m_tsEst.synced();
  if (m_syncLocked != relax) {
    m_syncLocked = relax;
    if (m_params)
      m_params->onSynced(
          relax); // the sync edge starts (or ends) the table read
#ifdef NAVIGATOR_HAS_SITL
    if (m_simulatorWidget)
      m_simulatorWidget->setTimeSynced(relax);
#endif
    if (m_syncTimer)
      m_syncTimer->setInterval(relax ? m_syncPeriodMs : kSyncFastMs);
  }

  if (m_statusBar && m_tsEst.synced())
    m_statusBar->showSyncDrift(
        static_cast<qint32>(qBound<qint64>(kI32Min, off, kI32Max)));
}

// ---------------------------------------------------------------------------
// Shortcuts (Phase-0 0l) and UI state persistence (0c + 0m)
// ---------------------------------------------------------------------------
//
// QSettings is namespaced by the org/app name set in main.cpp, so we
// just use grouped string keys. Splitter state goes through Qt's
// built-in saveState()/restoreState() — opaque blob, version-tagged
// by Qt internally, robust to widget add/remove as long as the
// splitter shape doesn't change.

namespace {
constexpr const char *kGeomKey = "ui/geometry";
constexpr const char *kWinStateKey = "ui/windowState";
constexpr const char *kPortKey = "comm/lastPort";
constexpr const char *kBaudKey = "comm/lastBaud";
constexpr const char *kRecentLogsKey = "replay/recentLogs";
constexpr int kMaxRecentLogs = 10;
} // namespace

void MainWindow::installShortcuts() {
  // Page navigation (Ctrl+1‑8), Connect (Ctrl+K), Arm (Ctrl+A), Calibration
  // (Ctrl+7), Fullscreen (F11) and Documentation (F1) are hosted on the menu
  // bar (buildMenuBar), which activates their shortcuts. Only menuless
  // shortcut-commands are registered here and bound to the window directly.

  // Ctrl+L — clear the log panel.
  addAction(m_cmds->add("log.clear", "Clear Log", "Log", QKeySequence("Ctrl+L"),
                        CmdContext::Always, [this] {
                          if (m_logPanel)
                            m_logPanel->clearLog();
                        }));

  // Ctrl+Shift+P — fuzzy command palette over the registry (FR-UX-20).
  addAction(m_cmds->add("command.palette", "Command Palette…", "View",
                        QKeySequence("Ctrl+Shift+P"), CmdContext::Always,
                        [this] {
                          CommandPalette pal(m_cmds, this);
                          pal.move(geometry().center() -
                                   QPoint(pal.width() / 2, pal.height() / 2));
                          pal.exec();
                        }));

  // Ctrl+Tab — recent-views (MRU) switcher (FR-UX-21).
  addAction(m_cmds->add("view.recent", "Recent Views", "View",
                        QKeySequence("Ctrl+Tab"), CmdContext::Always,
                        [this] { showRecentViews(); }));
}

void MainWindow::buildViewTitles() {
  m_viewTitles.clear();
  // index = position in DockShell::panelInfos()
  const auto &infos = DockShell::panelInfos();
  for (size_t i = 0; i < infos.size(); ++i)
    m_viewTitles[int(i)] = infos[i].title;
}

void MainWindow::showRecentViews() {
  const QList<int> mru = m_viewHistory.mru();
  if (mru.size() < 2)
    return; // nothing to switch between yet
  QList<QPair<int, QString>> items;
  for (int idx : mru)
    items.append({idx, m_viewTitles.value(idx, tr("View %1").arg(idx + 1))});
  m_recentOverlay->setItems(items);
  m_recentOverlay->startCycle(1);
}

void MainWindow::saveUiState() {
  QSettings s;
  s.setValue(kGeomKey, saveGeometry());
  s.setValue(kWinStateKey, saveState());
  // The layout itself (panels, splitters) is saved by the dock host.
  persistPortBaud();
}

void MainWindow::restoreUiState() {
  QSettings s;
  // Window geometry + splitter sizes are gated by "Restore layout" (Settings ▸
  // Units & Display). Off ⇒ open at the default size with default splitters.
  if (m_restoreLayout) {
    if (s.contains(kGeomKey))
      restoreGeometry(s.value(kGeomKey).toByteArray());
    if (s.contains(kWinStateKey))
      restoreState(s.value(kWinStateKey).toByteArray());
  }

  // Never open larger than the screen, or partly off it. Qt refuses a saved geometry that does
  // not fit the current screen (a window saved on a bigger monitor), which
  // leaves the default size, and that default is itself wider than a 1280 px
  // screen. A maximized or full-screen window already fills it.
  if (!isMaximized() && !isFullScreen()) {
    if (const QScreen *scr = screen()) {
      const QRect want(pos(), size());
      const QRect fit =
          windowfit::fitRect(want, scr->availableGeometry(), minimumSize());
      if (fit != want) {
        resize(fit.size());
        move(fit.topLeft());
      }
    }
  }

  // Restore last-used port / baud through the toolbar's typed accessors (this is
  // connection state, not layout, so it's kept regardless of "Restore layout").
  // setPort handles both "matches a known item" and "custom path" cases.
  if (m_toolbar) {
    m_toolbar->setPort(s.value(kPortKey).toString());
    m_toolbar->setBaud(s.value(kBaudKey).toInt());
  }
  // Startup page (Settings ▸ Units & Display) is applied once the window is up
  // (see the ctor), after the dock layout is restored.
}

void MainWindow::persistPortBaud() {
  if (!m_toolbar)
    return;
  QSettings s;
  s.setValue(kPortKey, m_toolbar->currentPort());
  s.setValue(kBaudKey, m_toolbar->currentBaud());
}

void MainWindow::addRecentLog(const QString &path) {
  if (path.isEmpty())
    return;
  const QString abs = QFileInfo(path).absoluteFilePath();
  QSettings s;
  QStringList logs = s.value(kRecentLogsKey).toStringList();
  logs.removeAll(abs); // dedup: move to front if already present
  logs.prepend(abs);
  while (logs.size() > kMaxRecentLogs)
    logs.removeLast();
  s.setValue(kRecentLogsKey, logs);
  rebuildRecentLogsMenu();
}

void MainWindow::rebuildRecentLogsMenu() {
  if (!m_recentLogsMenu)
    return;
  m_recentLogsMenu->clear();

  QSettings s;
  QStringList logs = s.value(kRecentLogsKey).toStringList();

  // Prune entries whose files have since been deleted, but keep the currently
  // recording file even though it may not exist on disk yet.
  QStringList live;
  for (const QString &p : logs)
    if (p == m_recordingPath || QFileInfo::exists(p))
      live.append(p);
  if (live != logs)
    s.setValue(kRecentLogsKey, live);

  if (live.isEmpty()) {
    QAction *none = m_recentLogsMenu->addAction(tr("(no recent logs)"));
    none->setEnabled(false);
    return;
  }

  int n = 1;
  for (const QString &path : live) {
    // &1..&9, then plain — the leading digit is an Alt-accelerator.
    const QString prefix = n <= 9 ? QString("&%1  ").arg(n) : QString();
    QAction *a =
        m_recentLogsMenu->addAction(prefix + QFileInfo(path).fileName());
    a->setData(path);
    a->setToolTip(path);
    connect(a, &QAction::triggered, this, [this, path] { enterReplay(path); });
    ++n;
  }
  m_recentLogsMenu->addSeparator();
  QAction *clear = m_recentLogsMenu->addAction(tr("Clear Recent Logs"));
  connect(clear, &QAction::triggered, this, [this] {
    QSettings cs;
    cs.remove(kRecentLogsKey);
    rebuildRecentLogsMenu();
  });
}

void MainWindow::openLastRecentLog() {
  QSettings s;
  const QStringList logs = s.value(kRecentLogsKey).toStringList();
  for (const QString &path : logs) {
    if (QFileInfo::exists(path)) {
      enterReplay(path);
      return;
    }
  }
  Notify::warn(this, tr("No recent log to open"));
}

// A step up in battery level is announced once: a log line, a toast, a chime.
// Recovery and the held level in between are silent (AlertTracker debounces).
void MainWindow::announceBattery(const battery::AlertTracker::Result &r) {
  if (!r.escalated)
    return;
  const bool crit = r.level == battery::AlertLevel::Critical;
  const QString msg =
      tr("Battery %1: %2 V/cell (limit %3)")
          .arg(crit ? tr("CRITICAL") : tr("low"))
          .arg(r.perCellV, 0, 'f', 2)
          .arg(crit ? m_batteryAlert.critV() : m_batteryAlert.warnV(), 0, 'f',
               2);
  m_logPanel->appendLog("[GCS] " + msg);
  if (crit)
    Notify::error(this, msg);
  else
    Notify::warn(this, msg);
  m_chime.play(crit ? ChimeAudio::Kind::BatteryCritical
                    : ChimeAudio::Kind::BatteryWarn);
}

// The FC's safety decision, announced once per step up: a battery level above
// the last one, or an automatic landing that was not there before. The first
// message after a (re)connect counts against "nothing wrong". The reason an arm
// would be refused (while disarmed) gets one log line when it starts or
// changes and nothing more until it clears; no toast, since nothing was
// attempted. The status field shows it the whole time.
void MainWindow::announceFailsafe(const FailsafeStatusData &now, bool armed) {
  const QString notReady = m_armRefusal.next(armed, now);
  if (!notReady.isEmpty())
    m_logPanel->appendLog("[FC] " + notReady);

  const FailsafeStatusData before =
      m_failsafeSeen ? m_lastFailsafe : FailsafeStatusData{};
  if (!failsafe::shouldAnnounce(before, now))
    return;
  const QString msg = failsafe::statusLine(true, armed, now)
                          .remove(QStringLiteral("Failsafe: "));
  const bool severe =
      now.battLevel >= NAVLINK_BATT_LEVEL_LAND || failsafe::isLanding(now);
  m_logPanel->appendLog("[FC] " + msg);
  if (severe)
    Notify::error(this, msg);
  else
    Notify::warn(this, msg);
  m_chime.play(now.battLevel >= NAVLINK_BATT_LEVEL_CRITICAL
                   ? ChimeAudio::Kind::BatteryCritical
               : failsafe::isLanding(now) ? ChimeAudio::Kind::Failsafe
                                          : ChimeAudio::Kind::BatteryWarn);
}

void MainWindow::openBatteryCalibration() {
  if (m_batteryCalibDialog) {
    m_batteryCalibDialog->raise();
    m_batteryCalibDialog->activateWindow();
    return;
  }
  auto *d = new BatteryCalibDialog(this);
  d->setAttribute(Qt::WA_DeleteOnClose);
  d->setUploader(m_xfer);
  m_batteryCalibDialog = d;
  refreshXferAvailability();
  d->show();
}

// Upload needs a live, commandable vehicle link. Choice: Fc only.
//  - Replay and Idle: txAllowed() is false, nothing can be sent.
//  - Sim: txAllowed() is true, but the XFER service (a task that needs the
//    card/VFS and the xfer providers) has not been verified to run inside the
//    in-app SITL module, so an upload there could only hang until it times out.
//    It stays refused until that is confirmed on the module.
bool MainWindow::xferUploadAvailability(QString *why) const {
  QString w;
  bool ok = false;
  if (m_armed && m_source.state() == SourceState::Fc) {
    // The firmware does not refuse XFER when armed, but an SD write competes
    // with logging on the filesystem owner: keep it to the ground.
    w = tr("Disarm the vehicle before uploading.");
  } else if (!m_source.txAllowed()) {
    w = m_source.isReplay() ? tr("Read-only while replaying a log.")
                            : tr("Connect to the vehicle first.");
  } else if (m_source.state() == SourceState::Sim) {
    w = tr("File upload is not supported in the in-app simulator; connect to "
           "a real vehicle.");
  } else {
    ok = true;
  }
  if (why)
    *why = w;
  return ok;
}

void MainWindow::refreshXferAvailability() {
  if (!m_batteryCalibDialog)
    return;
  QString why;
  const bool ok = xferUploadAvailability(&why);
  m_batteryCalibDialog->setUploadAvailable(ok, why);
}
