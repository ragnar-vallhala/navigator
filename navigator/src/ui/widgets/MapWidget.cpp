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
#include "MapWidget.h"

#include "../../core/EsriKey.h"
#include "../../core/HttpRangeReader.h"
#include "../../core/MapLayers.h"
#include "../../core/PmTilesSource.h"
#include "../../core/RetryAfter.h"
#include "ElideLines.h"
#include "../../core/AsyncTileCache.h"
#include "../../core/TileOrder.h"
#include "../../core/TileRetry.h"
#include "../../core/WebMercator.h"
#include "core/ui/ButtonIcons.h"

#include <QActionGroup>
#include <QCoreApplication>
#include <QDesktopServices>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QHBoxLayout>
#include <QHelpEvent>
#include <QImage>
#include <QMenu>
#include <QMouseEvent>
#include <QNetworkAccessManager>
#include <QNetworkDiskCache>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QPainter>
#include <QPainterPath>
#include <QUrl>
#include <QMessageBox>
#include <QSettings>
#include <QStandardPaths>
#include <QTimer>
#include <QToolButton>
#include <QToolTip>
#include <QUrl>
#include <QVBoxLayout>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>
#include <utility>

namespace {
constexpr int kMaxConnections = 2;         // OSM tile usage policy
constexpr int kMaxArchiveReads = 8;        // our own server: not OSM's policy
constexpr double kHillshadeOpacity = 0.55; // of the multiplied shading
constexpr int kMaxTrackPoints = 20000;
constexpr double kTrackStepM = 2.0; // a new track point after this much travel
constexpr int kFixZoom = 16;        // first fix zooms in to about street level
} // namespace

QString MapWidget::tileUrlTemplate() {
  const QString env = qEnvironmentVariable("NAVIGATOR_MAP_TILE_URL");
  if (!env.isEmpty() && maplayers::templateValid(env.toStdString()))
    return env;
  return QString::fromLatin1(
      maplayers::baseLayers()[size_t(maplayers::findBase("street"))].url);
}

namespace {
// The user's Esri API key: the NAVIGATOR_ESRI_API_KEY environment variable, or
// the first line of <config>/navigator/esri-api-key. "" = none (or not a
// usable key). Never logged or shown; see core/EsriKey.h.
QString loadEsriKey() {
  std::string key = esrikey::parse(
      qEnvironmentVariable("NAVIGATOR_ESRI_API_KEY").toStdString());
  if (key.empty()) {
    QFile f(QStandardPaths::writableLocation(
                QStandardPaths::GenericConfigLocation) +
            QStringLiteral("/navigator/esri-api-key"));
    if (f.open(QIODevice::ReadOnly | QIODevice::Text))
      key = esrikey::parse(f.read(1024).toStdString());
  }
  return QString::fromStdString(key);
}
} // namespace

std::string MapWidget::hostOf(int layer) const {
  // Asked for every tile on every paint: worked out once per layer (the url
  // depends on the environment and the key, both fixed at start).
  const auto it = m_hosts.constFind(layer);
  if (it != m_hosts.constEnd())
    return *it;
  const std::string host = QUrl(layerUrl(layer)).host().toStdString();
  m_hosts.insert(layer, host);
  return host;
}

QString MapWidget::scrub(const QString &text) const {
  return QString::fromStdString(
      esrikey::redact(text.toStdString(), m_esriKey.toStdString()));
}

int MapWidget::sourceLayer(int layer, int z, int x, int y) const {
  if (maplayers::isOverlay(layer))
    return layer;
  // What the layer's open archive says it covers, in place of the rough box.
  maplayers::GeoBox box{};
  bool haveBox = false;
  const auto &l = maplayers::layerAt(layer);
  const int key = layer * 2 + (maplayers::sourceUrlFor(l, z) != l.url ? 1 : 0);
  if (const PmTilesSource *s = m_sources.value(key)) {
    if (s->isOpen() && s->header().hasBounds) {
      const auto &h = s->header();
      box = {h.minLon, h.maxLon, h.minLat, h.maxLat};
      haveBox = true;
    }
  }
  // The archive host is down: as if the archive had no tile (outside layer).
  return maplayers::sourceLayerFor(
      layer, z, x, y, !m_esriKey.isEmpty(),
      m_noArchive.contains(keyOf(layer, z, x, y)) || archiveDown(layer),
      haveBox ? &box : nullptr);
}

bool MapWidget::archiveReadPending() const {
  if (m_activeArchive > 0)
    return true;
  for (const Tile &t : m_queue)
    if (maplayers::layerAt(t.layer).archive)
      return true;
  return false;
}

bool MapWidget::archiveDown(int layer) const {
  return maplayers::layerAt(layer).coverMaxZoom > 0 &&
         m_servers.down(hostOf(layer));
}

quint64 MapWidget::keyOf(int layer, int z, int x, int y) {
  return (quint64(z) << 56) | (quint64(layer) << 48) | (quint64(x) << 28) |
         quint64(y);
}

QString MapWidget::layerUrl(int layer) const {
  const auto &l = maplayers::layerAt(layer);
  if (std::string_view(l.id) == "street")
    return tileUrlTemplate();
  if (l.keyedUrl[0] != '\0' && !m_esriKey.isEmpty()) {
    // NAVIGATOR_ESRI_TILE_URL points the keyed Esri layers at another server
    // (a mirror, or a test server); it may hold {key} too.
    const QString env = qEnvironmentVariable("NAVIGATOR_ESRI_TILE_URL");
    const std::string tmpl =
        !env.isEmpty() && maplayers::templateValid(env.toStdString())
            ? env.toStdString()
            : std::string(l.keyedUrl);
    return QString::fromStdString(
        esrikey::withKey(tmpl, m_esriKey.toStdString()));
  }
  if (l.archive && l.coverMaxZoom > 0)
    return archiveUrlFor(l, 0);
  return QString::fromLatin1(l.url);
}

QString MapWidget::archiveUrlFor(const maplayers::Layer &l, int z) {
  // NAVIGATOR_MAP_ARCHIVE_URL points every hybrid layer at one archive (a
  // mirror, or a test server); it must be a plain http(s) URL.
  const QString env = qEnvironmentVariable("NAVIGATOR_MAP_ARCHIVE_URL");
  if (!env.isEmpty() && maplayers::archiveUrlValid(env.toStdString()))
    return env;
  return QString::fromLatin1(maplayers::sourceUrlFor(l, z));
}

int MapWidget::tileMaxZoom() const {
  return std::min(webmerc::kMaxZoom,
                  maplayers::baseLayers()[size_t(m_base)].maxZoom);
}

int MapWidget::maxZoom() const { return tileMaxZoom() + maplayers::kOverZoom; }

QStringList MapWidget::attributionLines() const {
  // The credits of the sources the tiles on screen came from (a hybrid layer
  // draws from two); with nothing drawn yet, the chosen layer's own.
  QStringList lines;
  const auto &layers = maplayers::baseLayers();
  const quint32 used = m_usedSources ? m_usedSources : (1u << m_base);
  for (size_t i = 0; i < layers.size(); ++i) {
    if (!(used & (1u << i)))
      continue;
    const QString c = QString::fromUtf8(layers[i].attribution);
    if (!lines.contains(c))
      lines << c;
  }
  if (m_hillshade) // the DEM's credit is shown for as long as it is drawn
    lines << QStringLiteral("Hillshade: ") +
                 QString::fromUtf8(maplayers::overlayLayers()[0].attribution);
  return lines;
}

QString MapWidget::attributionText() const {
  return attributionLines().join(QStringLiteral(" | "));
}

MapWidget::MapWidget(QWidget *parent) : QWidget(parent) {
  setMinimumSize(240, 180);
  setFocusPolicy(Qt::StrongFocus);

  // Until a vehicle position arrives the map looks at IIT Jammu, not at the
  // whole world; the first fix moves it to the vehicle.
  m_centerLat = maplayers::kStartLat;
  m_centerLon = maplayers::kStartLon;
  m_zoom = maplayers::kStartZoom;

  m_net = new QNetworkAccessManager(this);
  auto *cache = new QNetworkDiskCache(m_net);
  cache->setCacheDirectory(
      QStandardPaths::writableLocation(QStandardPaths::CacheLocation) +
      QStringLiteral("/maptiles"));
  cache->setMaximumCacheSize(256LL * 1024 * 1024);
  m_net->setCache(cache);
  connect(m_net, &QNetworkAccessManager::finished, this, &MapWidget::onReply);

  // Archive layers read through a second access manager so their range
  // answers never reach the shared HTTP cache above.
  m_archiveNet = new QNetworkAccessManager(this);
  // A failed tile is asked for again on its own: this wakes the map when the
  // soonest wait ends (the paint then asks for every due tile in view).
  m_retryTimer = new QTimer(this);
  m_retryTimer->setSingleShot(true);
  connect(m_retryTimer, &QTimer::timeout, this, [this] {
    update();
    armRetry();
  });
  {
    QSettings cs;
    m_cacheCapMb = std::clamp(
        cs.value(QStringLiteral("map/cacheMb"), 2048).toInt(), 64, 64 * 1024);
    // The cache (and its thread) is made when an archive layer is first used
    // (ensureArchiveCache), not paid for by every start of the map.
  }

  QSettings st;
  m_online = st.value(QStringLiteral("map/online"), true).toBool();
  m_esriKey = loadEsriKey();
  {
    QString id = st.value(QStringLiteral("map/base")).toString();
    if (id == QLatin1String("satellite")) // the Esri-only layer left the menu
      id = QStringLiteral("satellite-india");
    // Nothing chosen yet: Street (ours inside India), unless the panel was
    // pointed at another tile server, which is then what it shows.
    if (id.isEmpty() &&
        !qEnvironmentVariable("NAVIGATOR_MAP_TILE_URL").isEmpty())
      id = QStringLiteral("street");
    m_base = maplayers::baseIndexOf(id.toStdString());
  }
  m_hillshade = st.value(QStringLiteral("map/hillshade"), false).toBool();
  m_zoom = std::min(m_zoom, maxZoom());

  auto *bar = new QHBoxLayout;
  bar->setContentsMargins(6, 6, 6, 6);
  bar->setSpacing(4);
  bar->addStretch(1);
  const auto mk = [this, bar](const QString &text, const QString &tip,
                              bool checkable) {
    auto *b = new QToolButton(this);
    b->setText(text);
    b->setToolTip(tip);
    b->setCheckable(checkable);
    b->setAutoRaise(false);
    b->setFocusPolicy(Qt::NoFocus);
    b->setFixedHeight(26);
    bar->addWidget(b);
    return b;
  };
  m_followBtn = mk(tr("Follow"), tr("Keep the vehicle centred"), true);
  m_followBtn->setChecked(m_follow);
  connect(m_followBtn, &QToolButton::toggled, this, &MapWidget::setFollow);
  m_onlineBtn = mk(tr("Online tiles"),
                   tr("Load map tiles from the internet. Off: no network "
                      "requests, grid only."),
                   true);
  m_onlineBtn->setChecked(m_online);
  connect(m_onlineBtn, &QToolButton::toggled, this, &MapWidget::setOnline);

  // Base layer: one of Street / Terrain / Satellite.
  m_layerBtn = mk(QString(), tr("Map type"), false);
  m_layerBtn->setPopupMode(QToolButton::InstantPopup);
  // The style's own drop-down arrow sat on top of the last letter; the arrow is
  // part of the text instead.
  m_layerBtn->setStyleSheet(
      QStringLiteral("QToolButton::menu-indicator { image: none; width: 0; }"));
  auto *menu = new QMenu(m_layerBtn);
  auto *group = new QActionGroup(menu);
  group->setExclusive(true);
  const auto &layers = maplayers::baseLayers();
  for (size_t i = 0; i < layers.size(); ++i) {
    if (!layers[i].inMenu)
      continue;
    QAction *a = menu->addAction(QString::fromUtf8(layers[i].name));
    a->setCheckable(true);
    a->setChecked(int(i) == m_base);
    group->addAction(a);
    connect(a, &QAction::triggered, this, [this, i] { setBaseLayer(int(i)); });
  }
  // Overlays, each on or off over whichever base layer is chosen.
  menu->addSeparator();
  m_hillshadeAct = menu->addAction(tr("Hillshade"));
  m_hillshadeAct->setCheckable(true);
  m_hillshadeAct->setChecked(m_hillshade);
  m_hillshadeAct->setToolTip(
      tr("Terrain shading over the map (Copernicus DEM GLO-30)"));
  connect(m_hillshadeAct, &QAction::toggled, this, &MapWidget::setHillshade);
  // Downloaded archive maps: how much disk they may take, and a way to empty it.
  menu->addSeparator();
  auto *capMenu = menu->addMenu(tr("Downloaded map space"));
  auto *capGroup = new QActionGroup(capMenu);
  capGroup->setExclusive(true);
  for (const int mb : {512, 1024, 2048, 5120, 10240}) {
    QAction *a = capMenu->addAction(mb >= 1024 ? tr("%1 GB").arg(mb / 1024.0)
                                               : tr("%1 MB").arg(mb));
    a->setCheckable(true);
    a->setChecked(mb == m_cacheCapMb);
    capGroup->addAction(a);
    connect(a, &QAction::triggered, this,
            [this, mb] { setDownloadedMapCapMb(mb); });
  }
  QAction *clearAct = menu->addAction(tr("Clear downloaded maps"));
  clearAct->setIcon(ui::icon(ui::Icon::Trash));
  connect(clearAct, &QAction::triggered, this, [this] {
    const double mb = double(downloadedMapBytes()) / (1024.0 * 1024.0);
    // The size is read from disk on the cache's own thread; right after the
    // first use it may not be known yet.
    const QString what =
        downloadedMapSizeKnown()
            ? tr("%1 MB of downloaded map data").arg(mb, 0, 'f', 1)
            : tr("the downloaded map data");
    if (QMessageBox::question(
            this, tr("Clear downloaded maps"),
            tr("Delete %1? It downloads again when needed.").arg(what)) ==
        QMessageBox::Yes)
      clearDownloadedMaps();
  });
  m_layerBtn->setMenu(menu);
  m_layerBtn->setText(QString::fromUtf8(layers[size_t(m_base)].name));
  // The drop-down arrow goes after the name; the menu keeps its own direction.
  m_layerBtn->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
  m_layerBtn->setLayoutDirection(Qt::RightToLeft);
  menu->setLayoutDirection(Qt::LeftToRight);
  ui::setButtonIcon(m_layerBtn, ui::Icon::ChevronDown);

  auto *zin = mk(QString(), tr("Zoom in"), false);
  ui::setButtonIcon(zin, ui::Icon::Plus);
  connect(zin, &QToolButton::clicked, this,
          [this] { zoomTo(m_zoom + 1, rect().center()); });
  auto *zout = mk(QString(), tr("Zoom out"), false);
  ui::setButtonIcon(zout, ui::Icon::Minus);
  connect(zout, &QToolButton::clicked, this,
          [this] { zoomTo(m_zoom - 1, rect().center()); });
  auto *clr = mk(tr("Clear track"), tr("Forget the flown track"), false);
  connect(clr, &QToolButton::clicked, this, &MapWidget::clearTrack);

  auto *outer = new QVBoxLayout(this);
  outer->setContentsMargins(0, 0, 0, 0);
  outer->addLayout(bar);
  outer->addStretch(1);
}

MapWidget::~MapWidget() {
  // The sources and their readers use the cache and the network access: they
  // go first.
  qDeleteAll(m_sources);
  m_sources.clear();
  m_archiveCache.reset(); // finishes what it was writing, then ends its thread
}

// ---------------------------------------------------------------------------
// Data in
// ---------------------------------------------------------------------------

void MapWidget::setVehicle(double latDeg, double lonDeg, double headingDeg,
                           const QString &status) {
  const bool first = !m_haveVehicle;
  m_haveVehicle = true;
  m_vLat = webmerc::clampLat(latDeg);
  m_vLon = webmerc::wrapLon(lonDeg);
  m_vHeading = headingDeg;
  m_status = status;

  if (m_track.isEmpty()) {
    m_track.append(QPointF(m_vLon, m_vLat));
  } else {
    const QPointF &l = m_track.last();
    const webmerc::PointD d =
        webmerc::offsetMeters(l.y(), l.x(), m_vLat, m_vLon);
    if (std::hypot(d.x, d.y) >= kTrackStepM) {
      m_track.append(QPointF(m_vLon, m_vLat));
      if (m_track.size() > kMaxTrackPoints)
        m_track.remove(0, m_track.size() - kMaxTrackPoints * 9 / 10);
    }
  }

  if (first && m_zoom < kFixZoom - 2)
    m_zoom = kFixZoom; // the first fix: leave the world view
  if (m_follow || first) {
    m_centerLon = m_vLon;
    m_centerLat = m_vLat;
  }
  update();
}

void MapWidget::clearVehicle(const QString &why) {
  if (!m_haveVehicle && m_status == why)
    return;
  m_haveVehicle = false;
  m_status = why;
  update();
}

void MapWidget::setHome(double latDeg, double lonDeg) {
  m_haveHome = true;
  m_homeLat = webmerc::clampLat(latDeg);
  m_homeLon = webmerc::wrapLon(lonDeg);
  update();
}

void MapWidget::clearHome() {
  m_haveHome = false;
  update();
}

void MapWidget::clearTrack() {
  m_track.clear();
  if (m_haveVehicle)
    m_track.append(QPointF(m_vLon, m_vLat));
  update();
}

// ---------------------------------------------------------------------------
// View geometry
// ---------------------------------------------------------------------------

QPointF MapWidget::centerWorld() const {
  const webmerc::PointD c =
      webmerc::lonLatToWorld(m_centerLon, m_centerLat, m_zoom);
  return {c.x, c.y};
}

QPointF MapWidget::worldToScreen(const QPointF &w) const {
  const QPointF c = centerWorld();
  const double size = webmerc::worldSize(m_zoom);
  double dx = w.x() - c.x();
  // The world repeats east-west: take the copy nearest the centre.
  if (dx > size / 2)
    dx -= size;
  else if (dx < -size / 2)
    dx += size;
  return {width() / 2.0 + dx, height() / 2.0 + (w.y() - c.y())};
}

void MapWidget::setCenterWorld(const QPointF &w) {
  const double size = webmerc::worldSize(m_zoom);
  const webmerc::LonLat ll =
      webmerc::worldToLonLat(w.x(), std::clamp(w.y(), 0.0, size), m_zoom);
  m_centerLon = ll.lonDeg;
  m_centerLat = webmerc::clampLat(ll.latDeg);
}

void MapWidget::zoomTo(int zoom, const QPointF &anchor) {
  zoom = std::clamp(zoom, webmerc::kMinZoom, maxZoom());
  if (zoom == m_zoom)
    return;
  // Keep the geographic point under `anchor` under it (the centre when
  // following, so the vehicle stays put).
  const QPointF a = (m_follow && m_haveVehicle)
                        ? QPointF(width() / 2.0, height() / 2.0)
                        : anchor;
  const QPointF c = centerWorld();
  const webmerc::LonLat under =
      webmerc::worldToLonLat(c.x() + (a.x() - width() / 2.0),
                             c.y() + (a.y() - height() / 2.0), m_zoom);
  m_zoom = zoom;
  const webmerc::PointD w =
      webmerc::lonLatToWorld(under.lonDeg, under.latDeg, m_zoom);
  setCenterWorld(
      QPointF(w.x - (a.x() - width() / 2.0), w.y - (a.y() - height() / 2.0)));
  update();
}

void MapWidget::setFollow(bool on) {
  m_follow = on;
  if (m_followBtn && m_followBtn->isChecked() != on) {
    const QSignalBlocker b(m_followBtn);
    m_followBtn->setChecked(on);
  }
  if (on && m_haveVehicle) {
    m_centerLon = m_vLon;
    m_centerLat = m_vLat;
  }
  update();
}

void MapWidget::setOnline(bool on) {
  m_online = on;
  QSettings().setValue(QStringLiteral("map/online"), on);
  if (!on) {
    m_queue.clear(); // requests already in flight finish; nothing new starts
  } else {
    m_failed.clear();
    m_failures = 0;
  }
  update();
}

void MapWidget::ensureArchiveCache() {
  if (m_archiveCache)
    return;
  // Its own thread does the directory scan, every file read and write and the
  // deleting; if the directory cannot be used it answers "not cached" and the
  // archives still work, uncached.
  m_archiveCache = std::make_unique<AsyncTileCache>(
      QStandardPaths::writableLocation(QStandardPaths::CacheLocation) +
          QStringLiteral("/pmtiles"),
      qint64(m_cacheCapMb) * 1024 * 1024);
  m_archiveCache->warm();
}

bool MapWidget::downloadedMapSizeKnown() {
  ensureArchiveCache();
  return m_archiveCache->ready();
}

qint64 MapWidget::downloadedMapBytes() {
  ensureArchiveCache();
  return m_archiveCache->size(); // what the scan found so far
}

void MapWidget::setDownloadedMapCapMb(int mb) {
  m_cacheCapMb = std::clamp(mb, 64, 64 * 1024);
  QSettings().setValue(QStringLiteral("map/cacheMb"), m_cacheCapMb);
  ensureArchiveCache();
  m_archiveCache->setCap(qint64(m_cacheCapMb) * 1024 * 1024); // drained there
}

void MapWidget::clearDownloadedMaps() {
  ensureArchiveCache();
  m_archiveCache->clear(); // on the cache's thread, in order with the rest
  m_failed.clear();
  m_servers.clear();
  m_noArchive.clear();
  update();
}

void MapWidget::setBaseLayer(int index) {
  const int n = int(maplayers::baseLayers().size());
  m_base = std::clamp(index, 0, n - 1);
  QSettings().setValue(
      QStringLiteral("map/base"),
      QString::fromLatin1(maplayers::baseLayers()[size_t(m_base)].id));
  if (m_layerBtn)
    m_layerBtn->setText(
        QString::fromUtf8(maplayers::baseLayers()[size_t(m_base)].name));
  if (m_zoom > maxZoom()) // deeper than this layer may be scaled up
    zoomTo(maxZoom(), QPointF(width() / 2.0, height() / 2.0));
  m_failures = 0;
  update();
}

void MapWidget::setHillshade(bool on) {
  m_hillshade = on;
  QSettings().setValue(QStringLiteral("map/hillshade"), on);
  if (m_hillshadeAct && m_hillshadeAct->isChecked() != on)
    m_hillshadeAct->setChecked(on);
  m_overlayError.clear();
  update();
}

// ---------------------------------------------------------------------------
// Tiles
// ---------------------------------------------------------------------------

const QPixmap *MapWidget::tileFor(int layer, int z, int x, int y) {
  return m_tiles.object(keyOf(layer, z, x, y));
}

void MapWidget::request(int layer, int z, int x, int y, double dist) {
  if (!m_online || !webmerc::tileYValid(y, z))
    return;
  const quint64 k = keyOf(layer, z, x, y);
  m_wanted.insert(k);
  if (m_tiles.contains(k) || m_inFlight.contains(k))
    return;
  const qint64 now = QDateTime::currentMSecsSinceEpoch();
  const auto f = m_failed.constFind(k);
  if (f != m_failed.constEnd() && now < f->untilMs)
    return;
  // The whole server is waiting after a run of failures.
  if (m_servers.waiting(hostOf(layer), now))
    return;
  m_inFlight.insert(k);
  m_queue.append({layer, z, x, y, dist});
}

void MapWidget::pump() {
  // The queue is nearest-the-centre first. Our own archive reads and the
  // online tiles have separate limits: only the online ones follow the OSM
  // policy, so a slow archive read must not hold a free OSM slot, nor the
  // other way round.
  for (int i = 0; i < m_queue.size();) {
    const bool archive = maplayers::layerAt(m_queue[i].layer).archive;
    if (archive ? m_activeArchive >= kMaxArchiveReads
                : m_active >= kMaxConnections) {
      ++i; // this kind is full; a later tile of the other kind may start
      if (m_active >= kMaxConnections && m_activeArchive >= kMaxArchiveReads)
        break;
      continue;
    }
    // The tile's server went into a wait after it was queued: not now, the
    // next paint asks again once the wait is over.
    if (m_servers.waiting(hostOf(m_queue[i].layer),
                          QDateTime::currentMSecsSinceEpoch())) {
      const Tile &w = m_queue[i];
      m_inFlight.remove(keyOf(w.layer, w.z, w.x, w.y));
      m_queue.removeAt(i);
      continue;
    }
    const Tile t = m_queue.takeAt(i);
    if (archive) {
      ++m_activeArchive;
      sourceFor(t.layer, t.z)->requestTile(t.z, t.x, t.y);
      continue;
    }
    const QString url = QString::fromStdString(
        maplayers::expand(layerUrl(t.layer).toStdString(), t.z, t.x, t.y));
    QNetworkRequest req{QUrl(url)};
    req.setHeader(QNetworkRequest::UserAgentHeader,
                  QStringLiteral("Navigator/%1 (+https://github.com/"
                                 "ragnar-vallhala/navigator)")
                      .arg(QCoreApplication::applicationVersion().isEmpty()
                               ? QStringLiteral("dev")
                               : QCoreApplication::applicationVersion()));
    req.setAttribute(QNetworkRequest::CacheLoadControlAttribute,
                     QNetworkRequest::PreferCache);
    req.setAttribute(QNetworkRequest::RedirectPolicyAttribute,
                     QNetworkRequest::NoLessSafeRedirectPolicy);
    req.setTransferTimeout(15000);
    QNetworkReply *r = m_net->get(req);
    const quint64 key = keyOf(t.layer, t.z, t.x, t.y);
    r->setProperty("tileKey", QVariant::fromValue<quint64>(key));
    m_replies.insert(key, r);
    ++m_active;
  }
}

void MapWidget::noteFailure(quint64 key, bool permanent) {
  // A safety valve: a long pan over a dead network must not grow this forever.
  if (m_failed.size() > 4096)
    m_failed.clear();
  Failed &f = m_failed[key];
  ++f.count;
  f.untilMs = QDateTime::currentMSecsSinceEpoch() +
              tileretry::delayMs(f.count, permanent);
  f.retry = !permanent;
  if (f.retry)
    armRetry();
}

void MapWidget::noteServerFailure(int layer) {
  m_servers.failure(hostOf(layer), QDateTime::currentMSecsSinceEpoch());
  armRetry();
}

void MapWidget::armRetry() {
  // Wake at the soonest moment a tile that may be retried can be asked for
  // again. A tile already due waits for a paint to ask: it may not be in view.
  const qint64 now = QDateTime::currentMSecsSinceEpoch();
  qint64 next = 0;
  for (auto it = m_failed.cbegin(); it != m_failed.cend(); ++it)
    if (it->retry && it->untilMs > now && (next == 0 || it->untilMs < next))
      next = it->untilMs;
  // A server's wait ends: ask again then, even when no tile's own wait does.
  const qint64 hostNext = m_servers.nextWaitEndMs(now);
  if (hostNext != 0 && (next == 0 || hostNext < next))
    next = hostNext;
  if (next == 0)
    return;
  const int ms = int(next - now) + 20;
  // Move the wake-up sooner, never past one that is already set.
  if (!m_retryTimer->isActive() || m_retryTimer->remainingTime() > ms)
    m_retryTimer->start(ms);
}

PmTilesSource *MapWidget::sourceFor(int layer, int z) {
  // A layer may split its zooms over two archives: one source for each.
  const auto &l = maplayers::layerAt(layer);
  const char *const archiveUrl = maplayers::sourceUrlFor(l, z);
  const int key = layer * 2 + (archiveUrl != l.url ? 1 : 0);
  if (PmTilesSource *s = m_sources.value(key))
    return s;
  ensureArchiveCache();
  const QByteArray agent =
      QStringLiteral("Navigator/%1 (+https://github.com/"
                     "ragnar-vallhala/navigator)")
          .arg(QCoreApplication::applicationVersion().isEmpty()
                   ? QStringLiteral("dev")
                   : QCoreApplication::applicationVersion())
          .toUtf8();
  const QUrl url(l.coverMaxZoom > 0 ? archiveUrlFor(l, z)
                                    : QString::fromUtf8(archiveUrl));
  auto *src =
      new PmTilesSource(std::make_unique<HttpRangeReader>(
                            m_archiveNet, m_archiveCache.get(), url, agent),
                        this);
  connect(src, &PmTilesSource::tileReady, this,
          [this, layer](int z, int x, int y, const QByteArray &b) {
            onArchiveTile(layer, z, x, y, b);
          });
  connect(
      src, &PmTilesSource::tileMissing, this,
      [this, layer](int z, int x, int y) { onArchiveMissing(layer, z, x, y); });
  connect(src, &PmTilesSource::tileFailed, this,
          [this, layer](int z, int x, int y, const QString &why,
                        qint64 retryAfterMs) {
            onArchiveFailed(layer, z, x, y, why, retryAfterMs);
          });
  m_sources.insert(key, src);
  return src;
}

void MapWidget::onArchiveTile(int layer, int z, int x, int y,
                              const QByteArray &bytes) {
  --m_activeArchive;
  const quint64 k = keyOf(layer, z, x, y);
  m_inFlight.remove(k);
  const bool overlay = maplayers::isOverlay(layer);
  QImage img;
  if (img.loadFromData(bytes)) {
    // A hillshade tile (518 x 518) weighs about four base tiles in the cache.
    const int cost = std::max(1, img.width() * img.height() / (256 * 256));
    m_tiles.insert(k, new QPixmap(QPixmap::fromImage(img)), cost);
    m_failed.remove(k);
    m_servers.success(hostOf(layer));
    if (overlay) {
      m_overlayError.clear();
    } else {
      m_failures = 0;
      m_lastError.clear();
    }
  } else {
    // An overlay's trouble is its own line on the map, not "tiles unavailable"
    // for the base map underneath.
    (overlay ? m_overlayError : m_lastError) =
        tr("a map tile could not be decoded");
    if (!overlay)
      ++m_failures;
    noteFailure(k, /*permanent=*/true); // the same bytes would come again
  }
  pump();
  update();
}

void MapWidget::onArchiveMissing(int layer, int z, int x, int y) {
  --m_activeArchive;
  const quint64 k = keyOf(layer, z, x, y);
  m_inFlight.remove(k);
  // Not an error: the archive simply has no tile here (e.g. beyond its zoom).
  m_servers.success(hostOf(layer)); // the server answered
  // A hybrid layer draws this tile from its outside layer from now on.
  if (maplayers::baseLayers()[size_t(layer)].coverMaxZoom > 0 &&
      !maplayers::isOverlay(layer)) {
    if (m_noArchive.size() > 8192)
      m_noArchive.clear();
    m_noArchive.insert(k);
  }
  noteFailure(k, /*permanent=*/true);
  pump();
  update();
}

void MapWidget::onArchiveFailed(int layer, int z, int x, int y,
                                const QString &why, qint64 retryAfterMs) {
  --m_activeArchive;
  const quint64 k = keyOf(layer, z, x, y);
  m_inFlight.remove(k);
  if (maplayers::isOverlay(layer)) {
    m_overlayError = scrub(why);
  } else {
    ++m_failures;
    m_lastError = scrub(why);
  }
  noteFailure(k, /*permanent=*/false); // a dropped connection, a busy server
  // The failure is counted first: Servers::failure() ignores one that arrives
  // while a wait is set. Then the server asked for a wait (429/503
  // Retry-After): it is left alone that long and counts as down meanwhile (the
  // outside layer is drawn), until a probe after the wait is answered.
  noteServerFailure(layer);
  if (retryAfterMs > 0) {
    m_servers.hold(hostOf(layer),
                   QDateTime::currentMSecsSinceEpoch() + retryAfterMs);
    armRetry();
  }
  pump();
  update();
}

void MapWidget::onReply(QNetworkReply *r) {
  r->deleteLater();
  --m_active;
  const quint64 k = r->property("tileKey").toULongLong();
  m_inFlight.remove(k);
  m_replies.remove(k);
  if (r->property("dropped").toBool()) {
    // Scrolled out of view while in flight and cancelled on purpose: not a
    // failure, and a later view that wants it again asks again.
    pump();
    update();
    return;
  }
  const QNetworkReply::NetworkError err = r->error();
  bool ok = err == QNetworkReply::NoError;
  bool undecodable = false;
  QImage img;
  if (ok) {
    ok = img.loadFromData(r->readAll());
    undecodable = !ok;
    // A keyed service answers a bad or missing key with 200 and a JSON body:
    // not a tile, and not to be kept in the HTTP cache.
    if (undecodable && m_net->cache())
      m_net->cache()->remove(r->url());
  }
  if (ok) {
    m_tiles.insert(k, new QPixmap(QPixmap::fromImage(img)));
    m_failed.remove(k);
    m_servers.success(hostOf(int((k >> 48) & 0xff)));
    m_failures = 0;
    m_lastError.clear();
  } else {
    ++m_failures;
    m_lastError = undecodable ? tr("a map tile could not be decoded")
                              : scrub(r->errorString());
    // Not there, forbidden or not an image: asking again will not help. A
    // dropped connection or a busy server will, so those are retried.
    const bool permanent = undecodable ||
                           err == QNetworkReply::ContentNotFoundError ||
                           err == QNetworkReply::ContentGoneError ||
                           err == QNetworkReply::ContentAccessDenied ||
                           err == QNetworkReply::AuthenticationRequiredError;
    noteFailure(k, permanent);
    // A dropped connection or a busy server (not "no such tile", not an image):
    // the server may be in trouble as a whole.
    if (!permanent) {
      const int layer = int((k >> 48) & 0xff);
      // 429 or 503 with a Retry-After: the server says how long to leave it
      // alone, which is the wait (the usual growing one never goes below it).
      const int status =
          r->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
      if (retryafter::honoursRetryAfter(status)) {
        const long long ms =
            retryafter::parseMs(r->rawHeader("Retry-After").toStdString());
        if (ms > 0) {
          m_servers.hold(hostOf(layer),
                         QDateTime::currentMSecsSinceEpoch() + ms);
          armRetry();
        }
      }
      noteServerFailure(layer);
    }
  }
  pump();
  update();
}

// ---------------------------------------------------------------------------
// Painting
// ---------------------------------------------------------------------------

void MapWidget::drawTiles(QPainter &p) {
  // Tiles that scrolled out of view while queued are not worth fetching.
  for (const Tile &t : std::as_const(m_queue))
    m_inFlight.remove(keyOf(t.layer, t.z, t.x, t.y));
  m_queue.clear();
  m_wanted.clear();
  m_usedSources = 0;
  p.fillRect(rect(), palette().window());
  drawLayer(p, m_base);
  if (m_hillshade && m_online) {
    // Terrain shading multiplied over the map: flat ground (a mid-light gray)
    // dims it a little, slopes facing away from the light more, the lit ones
    // not at all.
    p.save();
    p.setCompositionMode(QPainter::CompositionMode_Multiply);
    p.setOpacity(kHillshadeOpacity);
    drawLayer(p, maplayers::overlayLayerIndex(0));
    p.restore();
  }
  // Centre first: what the user looks at fills in before the edges.
  tileorder::nearestFirst(m_queue);
  // Online tiles still in flight for a view that was left (a pan or a zoom)
  // hold the two OSM slots while the tiles now wanted wait: cancel them.
  if (!m_queue.isEmpty()) {
    for (auto it = m_replies.cbegin(); it != m_replies.cend(); ++it) {
      if (m_wanted.contains(it.key()))
        continue;
      QNetworkReply *r = it.value();
      if (r->property("dropped").toBool())
        continue;
      r->setProperty("dropped", true);
      // Not inside a paint: it finishes through onReply, which frees the slot.
      QMetaObject::invokeMethod(r, &QNetworkReply::abort, Qt::QueuedConnection);
    }
  }
  pump();
}

void MapWidget::drawLayer(QPainter &p, int layer) {
  const auto &lay = maplayers::layerAt(layer);
  const bool overlay = maplayers::isOverlay(layer);

  // Past the layer's deepest tiles the deepest ones are drawn scaled up:
  // `tz` is the zoom tiles are read at, a tile is `tsd` px on screen.
  const int tz = std::min(m_zoom, std::min(webmerc::kMaxZoom, lay.maxZoom));
  const int n = webmerc::tileCount(tz);
  const QPointF c = centerWorld();
  const double left = c.x() - width() / 2.0, top = c.y() - height() / 2.0;
  const int ts = webmerc::kTileSize;
  const int tsd = ts << (m_zoom - tz);
  const int x0 = int(std::floor(left / tsd)),
            x1 = int(std::floor((left + width()) / tsd));
  const int y0 = std::max(0, int(std::floor(top / tsd)));
  const int y1 = std::min(n - 1, int(std::floor((top + height()) / tsd)));
  p.setRenderHint(QPainter::SmoothPixmapTransform, tsd != ts);

  QPen grid(QColor(128, 128, 128, 70));
  for (int ty = y0; ty <= y1; ++ty) {
    for (int tx = x0; tx <= x1; ++tx) {
      const int wx = webmerc::wrapTileX(tx, tz);
      const QRectF dst(double(tx) * tsd - left, double(ty) * tsd - top, tsd,
                       tsd);
      // The layer whose tile is drawn here (a hybrid's own, or its outside one).
      const int src = sourceLayer(layer, tz, wx, ty);
      // With the archive host down its tiles come from the outside layer, so
      // nothing would ask it again: when its wait is over, one tile (and only
      // while no archive read is in flight) is asked of it as a probe. An
      // answer, even "no such tile", ends the trouble; a failure waits longer.
      if (!overlay && src != layer && archiveDown(layer) &&
          !archiveReadPending() &&
          !m_servers.waiting(hostOf(layer),
                             QDateTime::currentMSecsSinceEpoch()) &&
          maplayers::sourceLayerFor(layer, tz, wx, ty, !m_esriKey.isEmpty(),
                                    false) == layer)
        request(layer, tz, wx, ty, 0.0);
      const QPixmap *pm = tileFor(src, tz, wx, ty);
      if (pm) {
        if (!overlay)
          m_usedSources |= 1u << src;
        const auto in = maplayers::innerOf(pm->width(), lay.edgePx);
        p.drawPixmap(dst, *pm, QRectF(in.offset, in.offset, in.size, in.size));
        continue;
      }
      request(src, tz, wx, ty,
              tileorder::centreDistance(dst.center().x(), dst.center().y(),
                                        width(), height()));
      // Meanwhile show the blurry parent, if one is cached.
      bool drew = false;
      for (int dz = 1; dz <= 3 && tz - dz >= 0 && !drew; ++dz) {
        const int psrc = sourceLayer(layer, tz - dz, wx >> dz, ty >> dz);
        const QPixmap *par = tileFor(psrc, tz - dz, wx >> dz, ty >> dz);
        if (!par)
          continue;
        if (!overlay)
          m_usedSources |= 1u << psrc;
        const auto in = maplayers::innerOf(par->width(), lay.edgePx);
        const int sub = in.size >> dz;
        const QRectF src(in.offset + (wx & ((1 << dz) - 1)) * sub,
                         in.offset + (ty & ((1 << dz) - 1)) * sub, sub, sub);
        p.drawPixmap(dst, *par, src);
        drew = true;
      }
      if (!drew && !overlay) {
        p.setPen(grid);
        p.drawRect(dst);
      }
    }
  }
}

void MapWidget::drawTrackAndMarkers(QPainter &p) {
  p.setRenderHint(QPainter::Antialiasing, true);

  if (m_track.size() > 1) {
    QPainterPath path;
    for (int i = 0; i < m_track.size(); ++i) {
      const webmerc::PointD w =
          webmerc::lonLatToWorld(m_track[i].x(), m_track[i].y(), m_zoom);
      const QPointF s = worldToScreen({w.x, w.y});
      // A wrap across the antimeridian starts a new sub-path.
      if (i == 0 || std::abs(s.x() - path.currentPosition().x()) > width())
        path.moveTo(s);
      else
        path.lineTo(s);
    }
    QPen tp(QColor(255, 140, 0), 2.5);
    tp.setJoinStyle(Qt::RoundJoin);
    tp.setCapStyle(Qt::RoundCap);
    p.setPen(tp);
    p.setBrush(Qt::NoBrush);
    p.drawPath(path);
  }

  if (m_haveHome) {
    const webmerc::PointD w =
        webmerc::lonLatToWorld(m_homeLon, m_homeLat, m_zoom);
    const QPointF s = worldToScreen({w.x, w.y});
    p.setPen(QPen(Qt::white, 2));
    p.setBrush(QColor(40, 170, 80));
    p.drawEllipse(s, 9, 9);
    p.setPen(Qt::white);
    QFont f = p.font();
    f.setBold(true);
    p.setFont(f);
    p.drawText(QRectF(s.x() - 9, s.y() - 9, 18, 18), Qt::AlignCenter,
               QStringLiteral("H"));
  }

  if (m_haveVehicle) {
    const webmerc::PointD w = webmerc::lonLatToWorld(m_vLon, m_vLat, m_zoom);
    const QPointF s = worldToScreen({w.x, w.y});
    p.save();
    p.translate(s);
    if (m_vHeading >= 0.0)
      p.rotate(m_vHeading); // 0 deg = north = up on screen
    QPainterPath tri;
    if (m_vHeading >= 0.0) {
      tri.moveTo(0, -14);
      tri.lineTo(9, 10);
      tri.lineTo(0, 5);
      tri.lineTo(-9, 10);
      tri.closeSubpath();
    } else {
      tri.addEllipse(QPointF(0, 0), 8, 8); // heading unknown: a dot
    }
    p.setPen(QPen(Qt::white, 2));
    p.setBrush(QColor(0, 150, 255));
    p.drawPath(tri);
    p.restore();
  }
}

void MapWidget::drawOverlay(QPainter &p) {
  p.setRenderHint(QPainter::Antialiasing, false);
  const QFontMetrics fm(p.font());
  const auto label = [&](const QString &t, const QPoint &topLeft, bool alarm) {
    const QRect r =
        fm.boundingRect(t).adjusted(-6, -3, 6, 3).translated(topLeft);
    p.fillRect(r, alarm ? QColor(160, 30, 30, 220) : QColor(0, 0, 0, 150));
    p.setPen(Qt::white);
    p.drawText(r, Qt::AlignCenter, t);
  };

  // Status and the tiles note, stacked below the toolbar row. The toolbar's
  // bottom edge is 6 px margin + 26 px buttons = 32 px, so the first block
  // starts at 38. Each block wraps to the pane width, so a narrow pane (about
  // 300 px) neither runs under the buttons nor clips at the right edge.
  int top = 38;
  const auto block = [&](const QString &t, bool alarm) {
    const int maxW = qMax(40, width() - 16);
    const QRect text =
        fm.boundingRect(QRect(0, 0, maxW - 12, 10000), Qt::TextWordWrap, t);
    const QRect r(8, top, text.width() + 12, text.height() + 6);
    p.fillRect(r, alarm ? QColor(160, 30, 30, 220) : QColor(0, 0, 0, 150));
    p.setPen(Qt::white);
    p.drawText(r.adjusted(6, 3, -6, -3),
               Qt::AlignLeft | Qt::AlignTop | Qt::TextWordWrap, t);
    top = r.bottom() + 5;
  };

  const QString st = m_haveVehicle ? QStringLiteral("%1  %2, %3")
                                         .arg(m_status)
                                         .arg(m_vLat, 0, 'f', 6)
                                         .arg(m_vLon, 0, 'f', 6)
                                   : m_status;
  block(st, !m_haveVehicle);

  QString note;
  if (!m_online)
    note = tr("Online tiles off: grid only");
  else if (m_failures > 0 && m_tiles.isEmpty())
    note = tr("Tiles unavailable: %1").arg(m_lastError);
  if (!note.isEmpty())
    block(note, false);
  if (m_hillshade && m_online && !m_overlayError.isEmpty())
    block(tr("Hillshade unavailable: %1").arg(m_overlayError), false);

  // Scale bar.
  const double mpp = webmerc::metersPerPixel(m_centerLat, m_zoom);
  if (mpp > 0) {
    static const double steps[] = {
        1,    2,    5,     10,    20,    50,     100,    200,    500,    1000,
        2000, 5000, 10000, 20000, 50000, 100000, 200000, 500000, 1000000};
    double len = steps[0];
    for (double s : steps)
      if (s / mpp <= 140)
        len = s;
    const int px = int(len / mpp);
    const QString t = len >= 1000 ? QStringLiteral("%1 km").arg(len / 1000)
                                  : QStringLiteral("%1 m").arg(len);
    const int y = height() - 14;
    p.setPen(QPen(Qt::black, 3));
    p.drawLine(10, y, 10 + px, y);
    p.setPen(QPen(Qt::white, 1));
    p.drawLine(10, y, 10 + px, y);
    label(t, QPoint(10, y - 26), false);
  }

  // Attribution: required wherever a provider's tiles are shown.
  if (m_online || !m_tiles.isEmpty()) {
    const QStringList lines = attributionLines();
    const QString a = lines.join(QLatin1Char('\n'));
    // It stays clear of the scale bar's label at the left (its bar is up to
    // 140 px wide), which a credit with the DEM's line added would cover.
    const int creditW =
        std::max(40, width() - (attributionText().size() > 120 ? 160 : 14));
    // One line for each source drawn, so every provider's credit is on screen
    // without a hover. A line too long for the panel is cut, but keeps the
    // provider's name; the full text is the tooltip over the credit.
    QStringList cut;
    for (const QString &l : lines)
      cut << elideKeeping(font(), l, creditW - 10, creditProviderName(l));
    const QString shown = cut.join(QLatin1Char('\n'));
    m_creditFull = shown == a ? QString() : a;
    const QRect r = fm.boundingRect(QRect(0, 0, creditW, 0), 0, shown)
                        .adjusted(-5, -2, 5, 2);
    const QRect at(width() - r.width() - 2, height() - r.height() - 2,
                   r.width(), r.height());
    p.fillRect(at, QColor(255, 255, 255, 190));
    p.setPen(Qt::black);
    const bool link = creditUrl().isValid();
    QFont f = p.font();
    f.setUnderline(link); // a linked credit reads as clickable
    p.setFont(f);
    p.drawText(at, Qt::AlignCenter, shown);
    m_creditRect = at;
  } else {
    m_creditRect = QRect();
  }
}

void MapWidget::paintEvent(QPaintEvent *) {
  QPainter p(this);
  drawTiles(p);
  drawTrackAndMarkers(p);
  drawOverlay(p);
}

// ---------------------------------------------------------------------------
// Input
// ---------------------------------------------------------------------------

QUrl MapWidget::creditUrl() const {
  // The link of the first credit shown (see attributionText()) that has one.
  const auto &layers = maplayers::baseLayers();
  const quint32 used = m_usedSources ? m_usedSources : (1u << m_base);
  for (size_t i = 0; i < layers.size(); ++i) {
    if (!(used & (1u << i)) || layers[i].attributionUrl[0] == '\0')
      continue;
    const QUrl u(QString::fromLatin1(layers[i].attributionUrl));
    if (u.scheme() == QLatin1String("https"))
      return u;
  }
  return QUrl();
}

bool MapWidget::event(QEvent *e) {
  if (e->type() == QEvent::ToolTip) {
    const auto *he = static_cast<QHelpEvent *>(e);
    // The full credit, when the one drawn was cut short.
    if (!m_creditFull.isEmpty() && m_creditRect.contains(he->pos()))
      QToolTip::showText(he->globalPos(), m_creditFull, this, m_creditRect);
    else
      QToolTip::hideText();
    return true;
  }
  return QWidget::event(e);
}

void MapWidget::mousePressEvent(QMouseEvent *e) {
  if (e->button() == Qt::LeftButton && creditUrl().isValid() &&
      m_creditRect.contains(e->position().toPoint())) {
    m_creditPressed = true; // a click on the credit, not the start of a drag
    return;
  }
  if (e->button() == Qt::LeftButton) {
    m_dragging = true;
    m_dragLast = e->position();
    setCursor(Qt::ClosedHandCursor);
  }
}

void MapWidget::mouseMoveEvent(QMouseEvent *e) {
  if (!m_dragging)
    return;
  const QPointF d = e->position() - m_dragLast;
  m_dragLast = e->position();
  if (d.isNull())
    return;
  if (m_follow)
    setFollow(false); // the user took the map: stop chasing the vehicle
  const QPointF c = centerWorld();
  setCenterWorld(QPointF(c.x() - d.x(), c.y() - d.y()));
  update();
}

void MapWidget::mouseReleaseEvent(QMouseEvent *e) {
  if (e->button() == Qt::LeftButton && m_creditPressed) {
    m_creditPressed = false;
    if (m_creditRect.contains(e->position().toPoint()))
      QDesktopServices::openUrl(creditUrl());
    return;
  }
  if (e->button() == Qt::LeftButton) {
    m_dragging = false;
    unsetCursor();
  }
}

void MapWidget::mouseDoubleClickEvent(QMouseEvent *e) {
  zoomTo(m_zoom + 1, e->position());
}

void MapWidget::wheelEvent(QWheelEvent *e) {
  const int dy = e->angleDelta().y();
  if (dy == 0)
    return;
  zoomTo(m_zoom + (dy > 0 ? 1 : -1), e->position());
  e->accept();
}
