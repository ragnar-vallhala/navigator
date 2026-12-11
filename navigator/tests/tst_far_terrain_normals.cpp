// tst_far_terrain_normals.cpp - the far terrain ring's vertex normals lean away
// from the uphill side (up normal of z = -h is (-dh/dx, -dh/dy, -1)). The ring is
// built on a worker thread; no GL is needed to inspect its vertices.
#include "FarTerrain.h"
#include "procgen/TerrainField.h"

#include <QtTest/QtTest>

#include <chrono>
#include <cmath>
#include <memory>
#include <thread>

class TstFarTerrainNormals : public QObject {
  Q_OBJECT
private slots:
  void ringNormalsLeanDownhill() {
    vsim::procgen::FieldParams fp;
    fp.seed = 11u;
    fp.heightM = 60.0f;
    fp.mountainBias = 1.0f;
    auto field = std::make_shared<const vsim::procgen::TerrainField>(fp);
    vsim::FarTerrain ring;
    ring.setField(field);
    vsim::FarTerrain::Window w;
    w.minCx = w.minCy = 0;
    w.maxCx = w.maxCy = 1;
    w.chunkM = 192.0f;
    bool got = false;
    for (int i = 0; i < 3000 && !got; ++i) {
      got = ring.update(w) && ring.vertexCount() > 0;
      if (!got)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    QVERIFY2(got, "the ring did not build");
    const std::vector<float> &v = ring.vertices();
    int sloped = 0, agree = 0;
    for (std::size_t i = 0; i + 8 < v.size(); i += 9) {
      const float x = v[i], y = v[i + 1];
      // The finest ring (24 m cells) is the band within 48 m of the loaded window
      // [0, 384]^2 (the ring's own difference step is its cell, 24 m).
      const float d = std::max({0.0f - x, x - 384.0f, 0.0f - y, y - 384.0f});
      if (d > 40.0f)
        continue;
      const float e = 24.0f;
      const float gx =
          (field->height(x + e, y) - field->height(x - e, y)) / (2 * e);
      const float gy =
          (field->height(x, y + e) - field->height(x, y - e)) / (2 * e);
      if (std::hypot(gx, gy) < 0.15f)
        continue;
      ++sloped;
      if (v[i + 3] * gx + v[i + 4] * gy < 0.0f)
        ++agree;
    }
    qInfo("far ring: %d sloped vertices, %d lean downhill", sloped, agree);
    QVERIFY2(sloped > 200, "need sloped ring vertices");
    QVERIFY2(agree > 0.95 * sloped, "ring normals lean toward the uphill side");
  }
};

QTEST_MAIN(TstFarTerrainNormals)
#include "tst_far_terrain_normals.moc"
