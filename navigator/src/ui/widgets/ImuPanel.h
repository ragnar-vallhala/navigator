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

#include "RealTimeGraph.h"
#include "RollingStats.h"
#include "Types.h"
#include "VGauge.h"
#include <QColor>
#include <QLabel>
#include <QWidget>

/**
 * Dashboard IMU telemetry panel (mockup parity): a header (icon + title),
 * a 2×2 grid of self-contained graphs — Accelerometer, Gyroscope, Magnetometer
 * and Baro Altitude — beside a right-hand column with the device-temp + battery
 * vertical gauges, with a vehicle-state legend under the grid. Each graph plots
 * its axes plus rolling-σ traces and the vehicle-state colour band.
 */
class ImuPanel : public QWidget {
  Q_OBJECT

public:
  explicit ImuPanel(QWidget *parent = nullptr);

public slots:
  // `available` = live IMU telemetry is fresh. When false the temp gauge reads
  // "-" and the graphs go NA on their own (no new samples).
  void updateImu(const ImuData &data, bool available = true);
  // Baro altitude (m) for the "Baro Altitude" graph: MSL (sea-level height) and
  // AGL (height above the ground reference). `available` = fresh BARO telemetry;
  // when false the graph stops getting samples and goes NA.
  void setBaroAltitude(float mslM, float aglM, bool available = true);
  // Fused vertical estimate (VERTICAL_STATE) for the "Vertical Estimate" graph:
  // fused altitude vs raw baro altitude (left axis, m) + fused climb rate (right
  // axis, m/s) — the fused-vs-raw validation chart. `available` = fresh
  // VERTICAL_STATE telemetry AND the filter is seeded (valid); when false the
  // graph stops getting samples and ages out to NA.
  // accelBiasMs2 is the filter's accel-bias state (the vibration read-out);
  // accelUnhealthy turns its trace red to say the FC no longer trusts climbRate.
  void setVerticalState(float fusedAltM, float baroAltM, float climbRateMs,
                        float accelBiasMs2, bool accelUnhealthy,
                        bool available = true);
  // The transport is up/down. Until telemetry arrives the panel shows one
  // message saying why there is no data ("not connected" / "waiting for
  // telemetry") in place of the graphs; the first sample brings them back.
  void setLinkUp(bool up);
  void setSensor(const QString &name); // the part name, e.g. "BMX160"
  void setGraphWindow(int seconds);
  void setGraphDropout(double rate);
  // Settings ▸ Plots & Graphs appearance toggles, fanned out to every graph.
  void setSigmaTraces(bool on); // rolling-σ overlay (acc/gyr/mag)
  void setStateBand(bool on);   // vehicle-state colour band
  void setTraceWidth(double w); // trace pen width
  void setAntialias(bool on);   // antialiased trace painting
  // Battery gauge: a pack at `pct` (0..100), with volts/cells as the tooltip;
  // or no usable pack, with the reason (or "no telemetry") as the tooltip.
  void setBattery(double pct, const QString &detail);
  void setBatteryUnavailable(const QString &why);
  // Vehicle-state colour for the graphs' state band (advanced per IMU update).
  void setVehicleState(const QColor &c) { m_state = c; }

private:
  QLabel *m_header = nullptr; // the part name; hidden until known
  QLabel *m_headerIcon = nullptr;
  QWidget *m_content = nullptr; // graphs, legend, gauges
  QLabel *m_noData = nullptr;   // shown in place of m_content until data
  bool m_linkUp = false;
  bool m_hasData = false;
  void refreshNoData();
  void noteData();
  RealTimeGraph *m_accG = nullptr;
  RealTimeGraph *m_gyrG = nullptr;
  RealTimeGraph *m_magG = nullptr;
  RealTimeGraph *m_baroG = nullptr; // fed by BARO telemetry (setBaroAltitude)
  RealTimeGraph *m_vertG = nullptr; // fed by VERTICAL_STATE (setVerticalState)
  bool m_biasUnhealthy = false;     // last accel_unhealthy, to avoid re-penning
  RollingStats m_accStats[3];
  RollingStats m_gyrStats[3];
  RollingStats m_magStats[3];
  VGauge *m_tempGauge = nullptr;
  VGauge *m_battGauge = nullptr;
  QColor m_state{0x98, 0xC3, 0x79}; // standby green by default
};
