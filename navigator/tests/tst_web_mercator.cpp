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
// Web Mercator maths behind the map panel: known tile positions, round trips,
// wrapping and the scale at latitude.

#include "MapLayers.h"
#include "WebMercator.h"

#include <QtTest>

#include <cmath>

class TstWebMercator : public QObject {
  Q_OBJECT
private slots:
  void originIsTheWorldCentre() {
    const auto w = webmerc::lonLatToWorld(0.0, 0.0, 3);
    QCOMPARE(w.x, webmerc::worldSize(3) / 2);
    QVERIFY(std::abs(w.y - webmerc::worldSize(3) / 2) < 1e-6);
  }

  void knownTileAtZoomTen() {
    // Greenwich Observatory is in tile 511/340 at zoom 10.
    const auto w = webmerc::lonLatToWorld(-0.0015, 51.4779, 10);
    QCOMPARE(int(std::floor(w.x / webmerc::kTileSize)), 511);
    QCOMPARE(int(std::floor(w.y / webmerc::kTileSize)), 340);
  }

  void roundTripKeepsThePosition_data() {
    QTest::addColumn<double>("lon");
    QTest::addColumn<double>("lat");
    QTest::addColumn<int>("zoom");
    QTest::newRow("jammu") << 74.857 << 32.7266 << 16;
    QTest::newRow("south") << -70.5 << -54.8 << 12;
    QTest::newRow("near-date-line") << 179.9 << 10.0 << 8;
    QTest::newRow("zoom-1") << 12.0 << 45.0 << 1;
  }
  void roundTripKeepsThePosition() {
    QFETCH(double, lon);
    QFETCH(double, lat);
    QFETCH(int, zoom);
    const auto w = webmerc::lonLatToWorld(lon, lat, zoom);
    const auto b = webmerc::worldToLonLat(w.x, w.y, zoom);
    QVERIFY(std::abs(b.lonDeg - lon) < 1e-7);
    QVERIFY(std::abs(b.latDeg - lat) < 1e-7);
  }

  void latitudeIsClampedToTheProjection() {
    const auto n = webmerc::lonLatToWorld(0.0, 89.9, 4);
    const auto s = webmerc::lonLatToWorld(0.0, -89.9, 4);
    QVERIFY(n.y >= 0.0 && n.y < 1e-3);
    QVERIFY(std::abs(s.y - webmerc::worldSize(4)) < 1e-3);
  }

  void longitudeWraps() {
    QVERIFY(std::abs(webmerc::wrapLon(190.0) - (-170.0)) < 1e-9);
    QVERIFY(std::abs(webmerc::wrapLon(-190.0) - 170.0) < 1e-9);
    QCOMPARE(webmerc::wrapLon(180.0), -180.0);
    // A world x past the east edge reads back as the same place, wrapped.
    const double size = webmerc::worldSize(5);
    const auto a = webmerc::worldToLonLat(10.0, 100.0, 5);
    const auto b = webmerc::worldToLonLat(10.0 + size, 100.0, 5);
    QVERIFY(std::abs(a.lonDeg - b.lonDeg) < 1e-9);
  }

  void tileIndicesWrapEastWestButNotNorthSouth() {
    QCOMPARE(webmerc::wrapTileX(-1, 3), 7);
    QCOMPARE(webmerc::wrapTileX(8, 3), 0);
    QCOMPARE(webmerc::wrapTileX(3, 3), 3);
    QVERIFY(webmerc::tileYValid(0, 3));
    QVERIFY(webmerc::tileYValid(7, 3));
    QVERIFY(!webmerc::tileYValid(-1, 3));
    QVERIFY(!webmerc::tileYValid(8, 3));
  }

  void scaleShrinksWithLatitudeAndHalvesPerZoom() {
    const double eq = webmerc::metersPerPixel(0.0, 10);
    QVERIFY(std::abs(eq - 152.874) <
            0.01); // the standard zoom-10 equator scale
    QVERIFY(std::abs(webmerc::metersPerPixel(0.0, 11) - eq / 2) < 1e-9);
    QVERIFY(std::abs(webmerc::metersPerPixel(60.0, 10) - eq / 2) < 0.01);
  }

  void offsetMetersIsTrueEastAndNorth() {
    const auto d = webmerc::offsetMeters(0.0, 0.0, 0.001, 0.001);
    QVERIFY(std::abs(d.x - 111.32) < 0.01);
    QVERIFY(std::abs(d.y - 111.32) < 0.01);
    const auto h = webmerc::offsetMeters(60.0, 10.0, 60.0, 10.001);
    QVERIFY(std::abs(h.x - 55.66) < 0.01); // east shrinks by cos(60 deg)
    QVERIFY(std::abs(h.y) < 1e-9);
  }

  // ---- map layers -----------------------------------------------------------
  void theHillshadeOverlayIsAWebpArchiveWithItsDemCredit() {
    const auto &o = maplayers::overlayLayers();
    QCOMPARE(o.size(), size_t(1));
    const auto &h = o[0];
    QCOMPARE(QString(h.id), QString("hillshade"));
    QVERIFY(h.archive && maplayers::archiveUrlValid(h.url));
    QVERIFY(QString(h.url).endsWith(".pmtiles"));
    QCOMPARE(h.maxZoom, 12);
    QCOMPARE(h.edgePx, 3);
    // The licence's credit: the DEM and both rights holders.
    const QString c = h.attribution;
    QVERIFY(c.contains("Copernicus DEM GLO-30"));
    QVERIFY(c.contains("DLR e.V."));
    QVERIFY(c.contains("Airbus Defence and Space GmbH"));
    QVERIFY(c.contains("European Union and ESA"));
  }

  void overlayIndicesFollowTheBaseLayers() {
    const int n = int(maplayers::baseLayers().size());
    QCOMPARE(maplayers::overlayLayerIndex(0), n);
    QVERIFY(!maplayers::isOverlay(0));
    QVERIFY(!maplayers::isOverlay(n - 1));
    QVERIFY(maplayers::isOverlay(n));
    QCOMPARE(QString(maplayers::layerAt(n).id), QString("hillshade"));
    QCOMPARE(QString(maplayers::layerAt(0).id), QString("street-india"));
    QCOMPARE(QString(maplayers::layerAt(-3).id),
             QString("street-india")); // clamped
    // The tile key carries the layer in 8 bits: the overlay must fit.
    QVERIFY(maplayers::overlayLayerIndex(maplayers::overlayLayers().size() - 1) <
            256);
  }

  void aPaddedTileDrawsOnlyItsMiddle() {
    // 512 px of content with 3 px of padding on each side is 518 px.
    const auto in = maplayers::innerOf(518, 3);
    QCOMPARE(in.offset, 3);
    QCOMPARE(in.size, 512);
    // No padding configured: the whole image.
    const auto whole = maplayers::innerOf(256, 0);
    QCOMPARE(whole.offset, 0);
    QCOMPARE(whole.size, 256);
    // An image too small to hold the padding is used whole, not inverted.
    const auto tiny = maplayers::innerOf(5, 3);
    QCOMPARE(tiny.offset, 0);
    QCOMPARE(tiny.size, 5);
  }

  void baseLayersAreCompleteAndValid() {
    const auto &b = maplayers::baseLayers();
    QCOMPARE(int(b.size()), 6);
    QCOMPARE(QString(b[0].id), QString("street-india"));
    QCOMPARE(QString(b[1].id), QString("satellite-india"));
    QCOMPARE(QString(b[2].id), QString("street"));
    QCOMPARE(QString(b[3].id), QString("terrain"));
    QCOMPARE(QString(b[4].id), QString("satellite"));
    QCOMPARE(QString(b[5].id), QString("esri-street"));
    QVERIFY(b[0].archive && b[1].archive); // the two read from an archive
    for (const auto &l : b) {
      QVERIFY2(l.archive ? maplayers::archiveUrlValid(l.url)
                         : maplayers::templateValid(l.url),
               l.id);
      QVERIFY2(QString(l.url).startsWith("https://"), l.id); // never plain http
      QVERIFY2(QString(l.attribution).size() > 10, l.id);    // always credited
      // A tile service goes deep; an archive is as deep as it was rendered.
      QVERIFY2(l.maxZoom >= 15 && l.maxZoom <= webmerc::kMaxZoom, l.id);
    }
  }

  void aLayerMaySplitItsDeepestZoomsIntoASecondArchive() {
    const auto &b = maplayers::baseLayers();
    // Street (India): z0-12 in the first archive, z13 alone in the second.
    const auto &s = b[0];
    QCOMPARE(s.coverMaxZoom, 13);
    QCOMPARE(s.deepFromZoom, 13);
    QVERIFY(maplayers::archiveUrlValid(s.deepUrl));
    QVERIFY(QString(s.deepUrl).startsWith("https://"));
    QVERIFY(QString(s.deepUrl) != QString(s.url));
    QCOMPARE(QString(maplayers::sourceUrlFor(s, 0)), QString(s.url));
    QCOMPARE(QString(maplayers::sourceUrlFor(s, 12)), QString(s.url));
    QCOMPARE(QString(maplayers::sourceUrlFor(s, 13)), QString(s.deepUrl));
    QCOMPARE(QString(maplayers::sourceUrlFor(s, 14)), QString(s.deepUrl));
    // Every layer: a split starts within its own depth, and one without a
    // second archive always reads its own url.
    for (const auto &l : b) {
      if (QString(l.deepUrl).isEmpty()) {
        QCOMPARE(l.deepFromZoom, 0);
        for (int z = 0; z <= 22; ++z)
          QCOMPARE(QString(maplayers::sourceUrlFor(l, z)), QString(l.url));
      } else {
        QVERIFY2(l.deepFromZoom >= 1 && l.deepFromZoom <= l.maxZoom, l.id);
        QVERIFY2(l.archive, l.id);
      }
    }
    // A split whose second url is missing falls back to the first.
    const maplayers::Layer broken{
        "x", "X", "https://a/x.pmtiles", "credit credit", 13, true, "", "", 13};
    QCOMPARE(QString(maplayers::sourceUrlFor(broken, 13)),
             QString("https://a/x.pmtiles"));
  }

  void aCreditLinkIsHttpsAndTheOsmLayersLinkToTheCopyrightPage() {
    for (const auto &l : maplayers::baseLayers()) {
      const QString u = QString(l.attributionUrl);
      QVERIFY2(u.isEmpty() || u.startsWith("https://"), l.id); // never http
    }
    // OpenStreetMap asks for the credit to link to its copyright page.
    const auto &b = maplayers::baseLayers();
    QCOMPARE(QString(b[2].attributionUrl),
             QString("https://www.openstreetmap.org/copyright"));
    QCOMPARE(QString(b[0].attributionUrl), QString(b[2].attributionUrl));
    // The Sentinel-2 cloudless licence (CC BY 4.0) asks for EOX's credit, with
    // its link, as the provider words it.
    QCOMPARE(QString(b[1].attributionUrl), QString("https://s2maps.eu"));
    QVERIFY(QString(b[1].attribution).contains("EOX IT Services GmbH"));
    QVERIFY(QString(b[1].attribution).contains("Copernicus Sentinel data"));
    QVERIFY(QString(b[1].attribution).contains("https://s2maps.eu"));
    QVERIFY(QString(b[1].attribution).contains("2016 & 2017"));
  }

  void theMapMayBeZoomedAFewLevelsPastTheDeepestTiles() {
    QCOMPARE(maplayers::kOverZoom, 3);
    // Every layer's scaled-up zoom is still one the map maths handles.
    for (const auto &l : maplayers::baseLayers())
      QVERIFY2(std::min(l.maxZoom, webmerc::kMaxZoom) + maplayers::kOverZoom <
                   30,
               l.id);
  }

  void unknownLayerIdFallsBackToStreet() {
    QCOMPARE(maplayers::baseIndexOf("street-india"), 0);
    QCOMPARE(maplayers::baseIndexOf("satellite-india"), 1);
    QCOMPARE(maplayers::baseIndexOf("street"), 2);
    QCOMPARE(maplayers::baseIndexOf("terrain"), 3);
    QCOMPARE(maplayers::baseIndexOf("satellite"), 4);
    QCOMPARE(maplayers::baseIndexOf("nonsense"), 0);
    QCOMPARE(maplayers::baseIndexOf(""), 0);
  }

  // ---- hybrid layers ---------------------------------------------------------
  void theHybridLayersNameTheirOutsideLayers() {
    const auto &b = maplayers::baseLayers();
    for (const int i : {0, 1}) {
      QVERIFY2(b[size_t(i)].coverMaxZoom > 0, b[size_t(i)].id);
      QVERIFY(maplayers::findBase(b[size_t(i)].outsideId) >= 0);
      QVERIFY(maplayers::findBase(b[size_t(i)].outsideNoKeyId) >= 0);
      // The hybrid is as deep as what draws outside it.
      QCOMPARE(b[size_t(i)].maxZoom,
               b[size_t(maplayers::findBase(b[size_t(i)].outsideId))].maxZoom);
    }
    QCOMPARE(b[0].coverMaxZoom, 13);
    QCOMPARE(b[1].coverMaxZoom, 12);
    // The helper layers are not offered in the menu; the rest are.
    QVERIFY(b[0].inMenu && b[1].inMenu && b[2].inMenu && b[3].inMenu);
    QVERIFY(!b[4].inMenu && !b[5].inMenu);
  }
  void theEsriLayersHaveAKeyedTemplateWithAKeyPlaceholder() {
    for (const char *id : {"satellite", "esri-street"}) {
      const auto &l = maplayers::baseLayers()[size_t(maplayers::findBase(id))];
      QVERIFY2(maplayers::templateValid(l.keyedUrl), id);
      QVERIFY2(QString(l.keyedUrl).startsWith("https://"), id);
      QVERIFY2(QString(l.keyedUrl).contains("{key}"), id);
      // The keyless url never has one.
      QVERIFY2(!QString(l.url).contains("{key}"), id);
    }
  }
  void indiaTilesAreRecognised() {
    // Jammu (IIT Jammu start) at z15 and the whole country at z0.
    QVERIFY(maplayers::tileMayBeInIndia(0, 0, 0));
    const double lat = 32.8037, lon = 74.8959;
    const int z = 15;
    const double n = double(1 << z);
    const int x = int((lon + 180.0) / 360.0 * n);
    const double r = lat * 3.14159265358979323846 / 180.0;
    const int y =
        int((1.0 - std::asinh(std::tan(r)) / 3.14159265358979323846) / 2.0 * n);
    QVERIFY(maplayers::tileMayBeInIndia(z, x, y));
    // London, New York and Sydney are not.
    const auto tileOf = [](double la, double lo, int zz, int &tx, int &ty) {
      const double nn = double(1 << zz);
      tx = int((lo + 180.0) / 360.0 * nn);
      const double rr = la * 3.14159265358979323846 / 180.0;
      ty = int((1.0 - std::asinh(std::tan(rr)) / 3.14159265358979323846) / 2.0 *
               nn);
    };
    int tx = 0, ty = 0;
    tileOf(51.5, -0.12, 10, tx, ty);
    QVERIFY(!maplayers::tileMayBeInIndia(10, tx, ty));
    tileOf(40.7, -74.0, 10, tx, ty);
    QVERIFY(!maplayers::tileMayBeInIndia(10, tx, ty));
    tileOf(-33.9, 151.2, 10, tx, ty);
    QVERIFY(!maplayers::tileMayBeInIndia(10, tx, ty));
    // Chennai (south) and Guwahati (east) are in.
    tileOf(13.08, 80.27, 10, tx, ty);
    QVERIFY(maplayers::tileMayBeInIndia(10, tx, ty));
    tileOf(26.14, 91.74, 10, tx, ty);
    QVERIFY(maplayers::tileMayBeInIndia(10, tx, ty));
    // A zoom that does not exist is not in India.
    QVERIFY(!maplayers::tileMayBeInIndia(-1, 0, 0));
    QVERIFY(!maplayers::tileMayBeInIndia(31, 0, 0));
  }
  void aHybridDrawsItsArchiveInIndiaAndTheOutsideLayerElsewhere() {
    using maplayers::sourceLayerFor;
    const int street = maplayers::findBase("street-india");
    const int sat = maplayers::findBase("satellite-india");
    const int esriStreet = maplayers::findBase("esri-street");
    const int osm = maplayers::findBase("street");
    const int esriSat = maplayers::findBase("satellite");
    // Jammu z13 tile: ours.
    const int z = 13;
    const double n = double(1 << z);
    const int x = int((74.8959 + 180.0) / 360.0 * n);
    const double r = 32.8037 * 3.14159265358979323846 / 180.0;
    const int y =
        int((1.0 - std::asinh(std::tan(r)) / 3.14159265358979323846) / 2.0 * n);
    QCOMPARE(sourceLayerFor(street, z, x, y, true, false), street);
    QCOMPARE(sourceLayerFor(street, z, x, y, false, false), street);
    // Deeper than the archive: Esri with a key, OpenStreetMap without.
    QCOMPARE(sourceLayerFor(street, 14, x * 2, y * 2, true, false), esriStreet);
    QCOMPARE(sourceLayerFor(street, 14, x * 2, y * 2, false, false), osm);
    // The satellite archive stops at z12: z13 is Esri (keyed or not).
    QCOMPARE(sourceLayerFor(sat, 12, x / 2, y / 2, true, false), sat);
    QCOMPARE(sourceLayerFor(sat, 13, x, y, true, false), esriSat);
    QCOMPARE(sourceLayerFor(sat, 13, x, y, false, false), esriSat);
    // The archive said it has no such tile: outside layer.
    QCOMPARE(sourceLayerFor(street, z, x, y, true, true), esriStreet);
    // Outside India: outside layer at every zoom.
    QCOMPARE(sourceLayerFor(street, 5, 15, 10, true, false),
             esriStreet); // Europe
    QCOMPARE(sourceLayerFor(sat, 5, 15, 10, false, false), esriSat);
    // A plain layer is its own source.
    QCOMPARE(sourceLayerFor(osm, 14, 0, 0, true, true), osm);
    QCOMPARE(
        sourceLayerFor(maplayers::findBase("terrain"), 3, 1, 1, true, true),
        maplayers::findBase("terrain"));
  }

  // The open archive's header box replaces the rough box around India.
  void theArchivesOwnBoxDecidesWhereItIsDrawn() {
    using maplayers::GeoBox;
    using maplayers::sourceLayerFor;
    const int street = maplayers::findBase("street-india");
    const int esriStreet = maplayers::findBase("esri-street");
    const auto tileOf = [](double la, double lo, int zz, int &tx, int &ty) {
      const double n = double(1 << zz);
      const double pi = 3.14159265358979323846;
      tx = int((lo + 180.0) / 360.0 * n);
      ty = int((1.0 - std::asinh(std::tan(la * pi / 180.0)) / pi) / 2.0 * n);
    };
    // Kathmandu z10: inside the rough box.
    int x = 0, y = 0;
    tileOf(27.7, 85.3, 10, x, y);
    QVERIFY(maplayers::tileMayBeInIndia(10, x, y));
    QCOMPARE(sourceLayerFor(street, 10, x, y, true, false), street);
    // An archive that stops at 80 E does not cover it: Esri, with no request.
    const GeoBox west{68.0, 80.0, 6.0, 37.2};
    QCOMPARE(sourceLayerFor(street, 10, x, y, true, false, &west), esriStreet);
    // One that reaches 90 E does.
    const GeoBox wide{68.0, 90.0, 6.0, 37.2};
    QCOMPARE(sourceLayerFor(street, 10, x, y, true, false, &wide), street);
    // A box wider than the rough one is believed too (Dubai, 55 E).
    tileOf(25.2, 55.3, 10, x, y);
    QVERIFY(!maplayers::tileMayBeInIndia(10, x, y));
    const GeoBox gulf{50.0, 98.0, 6.0, 37.2};
    QCOMPARE(sourceLayerFor(street, 10, x, y, true, false, &gulf), street);
    // A tile just across the box edge is out, and the edge tile is in.
    tileOf(20.0, 79.99, 12, x, y);
    QVERIFY(maplayers::tileOverlaps(12, x, y, west));
    tileOf(20.0, 80.5, 12, x, y);
    QVERIFY(!maplayers::tileOverlaps(12, x, y, west));
  }

  void templateNeedsHttpAndAllThreePlaceholders() {
    QVERIFY(maplayers::templateValid("https://t.example/{z}/{x}/{y}.png"));
    QVERIFY(maplayers::templateValid("http://t.example/?x={x}&y={y}&z={z}"));
    QVERIFY(!maplayers::templateValid("ftp://t.example/{z}/{x}/{y}.png"));
    QVERIFY(!maplayers::templateValid("file:///etc/{z}/{x}/{y}"));
    QVERIFY(!maplayers::templateValid("https://t.example/{z}/{x}.png"));
    QVERIFY(!maplayers::templateValid("t.example/{z}/{x}/{y}.png"));
    QVERIFY(!maplayers::templateValid(""));
  }

  void anArchiveUrlIsAPlainHttpUrlWithoutPlaceholders() {
    QVERIFY(maplayers::archiveUrlValid("https://maps.example/a/b.pmtiles"));
    QVERIFY(maplayers::archiveUrlValid("http://127.0.0.1:8080/x.pmtiles"));
    QVERIFY(!maplayers::archiveUrlValid("https://t.example/{z}/{x}/{y}.png"));
    QVERIFY(!maplayers::archiveUrlValid("file:///tmp/x.pmtiles"));
    QVERIFY(!maplayers::archiveUrlValid("ftp://t.example/x.pmtiles"));
    QVERIFY(!maplayers::archiveUrlValid("https://"));
    QVERIFY(!maplayers::archiveUrlValid("https:///x.pmtiles"));
    QVERIFY(!maplayers::archiveUrlValid("maps.example/x.pmtiles"));
    QVERIFY(!maplayers::archiveUrlValid(""));
  }

  void expandPutsEveryPlaceholderInWhateverOrder() {
    QCOMPARE(QString::fromStdString(maplayers::expand(
                 "https://t.example/{z}/{x}/{y}.png", 12, 2345, 1678)),
             QString("https://t.example/12/2345/1678.png"));
    // Esri orders them z/y/x.
    QCOMPARE(QString::fromStdString(
                 maplayers::expand(maplayers::baseLayers()[4].url, 5, 7, 9)),
             QString("https://server.arcgisonline.com/ArcGIS/rest/services/"
                     "World_Imagery/MapServer/tile/5/9/7"));
    // A key carrying braces-free text is untouched; a repeated placeholder is
    // replaced everywhere.
    QCOMPARE(QString::fromStdString(maplayers::expand(
                 "https://t/{z}/{x}/{y}?k=abc&z={z}", 3, 1, 2)),
             QString("https://t/3/1/2?k=abc&z=3"));
  }
};

QTEST_APPLESS_MAIN(TstWebMercator)
#include "tst_web_mercator.moc"
