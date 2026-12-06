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

// MapWidget.h — flight map: slippy tiles with the vehicle, its track and home
// on top. Layers: Street (OpenStreetMap), Terrain (OpenTopoMap), Satellite
// (Esri World Imagery); see core/MapLayers.h.
//
//   * The vehicle position is the receiver's own (GPS_RAW); with no usable fix
//     the map says so and shows no marker, it never invents a position.
//   * Tiles come from tile.openstreetmap.org by default, following the OSM tile
//     usage policy: an identifying User-Agent, at most two connections, a disk
//     cache that honours the server's expiry, nothing prefetched, and the
//     attribution always drawn. NAVIGATOR_MAP_TILE_URL ({z}/{x}/{y}) points the
//     panel at another server. The "Online tiles" switch turns every request
//     off; the map then draws a grid with the vehicle and track only.
//   * Drag pans (and stops following), the wheel zooms about the cursor.

#include <QCache>
#include <QHash>
#include <QList>
#include <QPixmap>
#include <QPointF>
#include <QRect>
#include <QSet>
#include <QString>
#include <QStringList>
#include <QUrl>
#include <QVector>
#include <QWidget>
#include <memory>
#include <string>

#include "../../core/ServerBackoff.h"

namespace maplayers {
struct Layer;
}

class QAction;

class QNetworkAccessManager;
class PmTilesSource;
class AsyncTileCache;
class QNetworkReply;
class QTimer;
class QToolButton;

class MapWidget : public QWidget {
  Q_OBJECT
public:
  explicit MapWidget(QWidget *parent = nullptr);
  ~MapWidget() override;

  // A usable position from the receiver. headingDeg < 0 means unknown.
  void setVehicle(double latDeg, double lonDeg, double headingDeg,
                  const QString &status);
  // No usable position: drop the marker and say why ("no GPS", "no fix", ...).
  void clearVehicle(const QString &why);
  void setHome(double latDeg, double lonDeg);
  void clearHome();
  void clearTrack();

  bool followVehicle() const { return m_follow; }
  bool onlineTiles() const { return m_online; }
  int zoom() const { return m_zoom; }
  // The view's centre (what the map is looking at, not the vehicle).
  double centerLat() const { return m_centerLat; }
  double centerLon() const { return m_centerLon; }
  int trackPointCount() const { return m_track.size(); }
  // Why the last tile failed ("" = none); never holds the Esri key.
  QString tileError() const { return m_lastError; }

  // The street layer's template ({z},{x},{y}): NAVIGATOR_MAP_TILE_URL or OSM.
  static QString tileUrlTemplate();

  int baseLayer() const { return m_base; }
  void setBaseLayer(int index);
  // Terrain shading drawn over the base layer (the hillshade archive).
  bool hillshade() const { return m_hillshade; }
  void setHillshade(bool on);

  // The downloaded-archive tile cache (PMTiles layers): what it holds, its
  // size limit, and a way to empty it.
  qint64 downloadedMapBytes();
  // False until the cache directory was scanned (then the size is partial).
  bool downloadedMapSizeKnown();
  int downloadedMapCapMb() const { return m_cacheCapMb; }
  void setDownloadedMapCapMb(int mb);
  void clearDownloadedMaps();

protected:
  bool event(QEvent *e) override;
  void paintEvent(QPaintEvent *) override;
  void mousePressEvent(QMouseEvent *e) override;
  void mouseMoveEvent(QMouseEvent *e) override;
  void mouseReleaseEvent(QMouseEvent *e) override;
  void mouseDoubleClickEvent(QMouseEvent *e) override;
  void wheelEvent(QWheelEvent *e) override;

private:
  // The layer is the index into the base layers, part of the tile key.
  struct Tile {
    int layer, z, x, y;
    double dist; // screen px from the view centre to the tile's centre
  };
  static quint64 keyOf(int layer, int z, int x, int y);
  QString layerUrl(int layer) const;
  // The base layer whose tile z/x/y is drawn for `layer` (a hybrid layer's
  // own archive inside India, its outside layer elsewhere).
  int sourceLayer(int layer, int z, int x, int y) const;
  // A hybrid layer's own archive host keeps failing: its tiles are drawn from
  // the outside layer until a request to it gets an answer again.
  bool archiveDown(int layer) const;
  // An archive read is on its way or waiting in the queue.
  bool archiveReadPending() const;
  // The archive of a hybrid layer for tile zoom `z`: NAVIGATOR_MAP_ARCHIVE_URL
  // (a test or mirror base, one archive for every hybrid layer) or its own.
  static QString archiveUrlFor(const maplayers::Layer &l, int z);
  // The text without the Esri key (error texts can hold the request URL).
  QString scrub(const QString &text) const;
  // The tile server (host) a layer's tiles come from.
  std::string hostOf(int layer) const;
  // A transient failure of a request to the layer's server: after a run of
  // them the whole server waits (see ServerBackoff.h).
  void noteServerFailure(int layer);
  int maxZoom() const;
  QString attributionText() const;
  // One credit per source drawn (and the hillshade's), in the order shown.
  QStringList attributionLines() const;
  void drawLayer(QPainter &p, int layer);

  QPointF centerWorld() const;
  QPointF worldToScreen(const QPointF &w) const;
  void setCenterWorld(const QPointF &w);
  void zoomTo(int zoom, const QPointF &anchorScreen);
  void setFollow(bool on);
  void setOnline(bool on);
  const QPixmap *tileFor(int layer, int z, int x, int y);
  void drawTiles(QPainter &p);
  void drawTrackAndMarkers(QPainter &p);
  void drawOverlay(QPainter &p);
  // The deepest zoom the layer has tiles for (the map goes kOverZoom past it).
  int tileMaxZoom() const;
  QUrl creditUrl() const; // the https link of the credit, or an invalid url
  void request(int layer, int z, int x, int y, double dist);
  void pump();
  void onReply(QNetworkReply *r);
  PmTilesSource *sourceFor(int layer, int z);
  void ensureArchiveCache();
  void onArchiveTile(int layer, int z, int x, int y, const QByteArray &bytes);
  void onArchiveMissing(int layer, int z, int x, int y);
  void onArchiveFailed(int layer, int z, int x, int y, const QString &why,
                       qint64 retryAfterMs);
  // A tile failed: it may be asked for again after a wait (see TileRetry.h),
  // and the map repaints by itself then, so a hole fills in without any input.
  // `permanent`: asking again cannot help (not there, not an image).
  void noteFailure(quint64 key, bool permanent);
  void armRetry();

  QNetworkAccessManager *m_net = nullptr;
  // PMTiles layers: their own network access (no shared HTTP cache, which
  // cannot hold range answers) and a size-capped disk cache.
  QNetworkAccessManager *m_archiveNet = nullptr;
  std::unique_ptr<AsyncTileCache> m_archiveCache;
  QHash<int, PmTilesSource *> m_sources;
  int m_cacheCapMb = 2048;
  QCache<quint64, QPixmap> m_tiles{512};
  QSet<quint64> m_inFlight;
  struct Failed {
    qint64 untilMs = 0; // not asked for again before this
    int count = 0;      // failures in a row, for the growing wait
    bool retry = false; // the map repaints at untilMs to ask again
  };
  QHash<quint64, Failed> m_failed;
  QTimer *m_retryTimer = nullptr; // wakes the map for the next due retry
  QList<Tile> m_queue;            // wanted, not yet requested
  QSet<quint64> m_wanted;         // visible and not drawn, this paint
  QHash<quint64, QNetworkReply *> m_replies; // online tiles in flight
  int m_active = 0;        // online tiles in flight (OSM policy: 2)
  int m_activeArchive = 0; // archive range reads in flight
  int m_failures = 0;
  QString m_lastError;
  serverbackoff::Servers m_servers;
  mutable QHash<int, std::string> m_hosts; // hostOf(), per layer
  QString m_creditFull;      // the whole credit when the drawn one is cut short
  QString m_esriKey;         // "" = none; a secret, never logged or shown
  QSet<quint64> m_noArchive; // hybrid tiles the archive has none of
  quint32 m_usedSources = 0; // base layers drawn from in the last paint

  double m_centerLon = 0.0, m_centerLat = 20.0;
  int m_zoom = 2;
  bool m_follow = true;
  bool m_online = true;
  int m_base = 0; // index into maplayers::baseLayers()
  bool m_hillshade = false;
  QString m_overlayError; // why the hillshade tiles failed; "" = none
  bool m_dragging = false;
  QRect m_creditRect;           // where the credit was drawn last; empty = none
  bool m_creditPressed = false; // a press that began on a linked credit
  QPointF m_dragLast;

  bool m_haveVehicle = false;
  double m_vLat = 0.0, m_vLon = 0.0, m_vHeading = -1.0;
  QString m_status = QStringLiteral("no GPS");
  bool m_haveHome = false;
  double m_homeLat = 0.0, m_homeLon = 0.0;
  QVector<QPointF> m_track; // (lon, lat)

  QToolButton *m_followBtn = nullptr;
  QToolButton *m_onlineBtn = nullptr;
  QToolButton *m_layerBtn = nullptr;
  QAction *m_hillshadeAct = nullptr;
};
