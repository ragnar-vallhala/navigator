// tst_terrain_detail.cpp - the near-ground detail layer of the terrain material.
//
// No GL: the fade rule and the shader text. The text is checked because a
// leftover "%N" or marker compiles to a shader error only on a machine with a
// GL context (tst_sim_gl_context links it for real).

#include "TerrainDetail.h"
#include "TerrainTextures.h"

#include <QtTest>

using namespace vsim::terrain;

class TstTerrainDetail : public QObject {
  Q_OBJECT
private slots:
  void fadeIsFullNearGoneFarAndFallsMonotonically() {
    QCOMPARE(detailFade(0.0f), 1.0f);
    QCOMPARE(detailFade(kDetailFadeNearM), 1.0f);
    QCOMPARE(detailFade(kDetailFadeFarM), 0.0f);
    QCOMPARE(detailFade(500.0f), 0.0f);
    float prev = 1.0f;
    for (int i = 0; i <= 44; ++i) { // near..far in steps of 0.5 m
      const float d = kDetailFadeNearM + 0.5f * float(i);
      const float f = detailFade(d);
      QVERIFY2(f <= prev + 1e-6f, qPrintable(QString::number(double(d))));
      prev = f;
    }
    // The detail never reaches where the far scale of the base layers takes over.
    QVERIFY(kDetailFadeFarM <= 40.0f);
  }

  void shaderTextHasTheFunctionAndNoLeftovers() {
    const QString g = QString::fromLatin1(terrainMaterialGLSL());
    QVERIFY(g.contains("void tmDetail("));
    QVERIFY(g.contains("tmDetail(p, dx, dy, dist, rockW, dirtW, base, nm);"));
    QVERIFY(!g.contains("@TERRAIN_DETAIL@"));
    QVERIFY2(!g.contains(QRegularExpression("%[0-9]")),
             "an unreplaced %N in the shader");
    // The detail is defined before terrainMaterial() uses it.
    QVERIFY(g.indexOf("void tmDetail(") < g.indexOf("void terrainMaterial("));
    // The numbers made it in: scale and fade are the header's, not a default.
    QVERIFY(g.contains(QString::number(double(kDetailScaleM), 'f', 4)));
  }

  void aWorldTakesThePhotoSetOfItsBiome() {
    using namespace vsim::procgen;
    QCOMPARE(textureSetForPalette(kPalDesert), TextureSet::Desert);
    QCOMPARE(textureSetForPalette(kPalAlpine), TextureSet::Alpine);
    QCOMPARE(textureSetForPalette(kPalForest), TextureSet::Forest);
    for (int pal :
         {int(kPalEndless), int(kPalPasture), int(kPalYard), int(kPalMeadow),
          int(kPalHills), int(kPalFlat), int(kPalRacing)})
      QCOMPARE(textureSetForPalette(pal), TextureSet::Default);
  }

  void everySetHasSixDistinctShippedImagesAndALicenceRow() {
    QFile lic(":/terrain/LICENSES.md");
    QVERIFY2(lic.open(QIODevice::ReadOnly),
             "LICENSES.md is not in the resources");
    const QString licText = QString::fromUtf8(lic.readAll());
    QSet<QString> all;
    for (int i = 0; i < int(TextureSet::Count); ++i) {
      const char *const *f = textureSetFiles(TextureSet(i));
      QSet<QString> mine;
      for (int k = 0; k < 6; ++k) {
        const QString path = QString::fromLatin1(f[k]);
        QImage img(path);
        QVERIFY2(!img.isNull(), qPrintable(path));
        QCOMPARE(img.size(), QSize(1024, 1024));
        mine.insert(path);
        all.insert(path);
        // "<id>_diff_1k.jpg" / "<id>_nor_gl_1k.jpg": the licence names the asset.
        const QString base = QFileInfo(path).fileName();
        const QString id =
            base.left(base.indexOf(k < 3 ? "_diff_1k" : "_nor_gl_1k"));
        QVERIFY2(licText.contains("polyhaven.com/a/" + id), qPrintable(id));
      }
      QCOMPARE(mine.size(), 6);
    }
    QVERIFY(licText.contains("CC0"));
    QCOMPARE(all.size(),
             6 * int(TextureSet::Count)); // no file shared between sets
  }
};

QTEST_MAIN(TstTerrainDetail)
#include "tst_terrain_detail.moc"
