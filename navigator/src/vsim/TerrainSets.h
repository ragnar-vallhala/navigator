// TerrainSets: which set of ground photos a world uses. Qt-free so the choice can
// be unit tested. The files are Poly Haven CC0 images (resources/terrain/
// LICENSES.md); each set is grass, rock and dirt, diffuse maps then normal maps.
#pragma once

#include "procgen/GroundCover.h"

namespace vsim::terrain {

enum class TextureSet { Default = 0, Desert, Alpine, Forest, Count };

// The photo set of a world from its ground palette (FieldParams::palette).
inline TextureSet textureSetForPalette(int palette) {
  switch (palette) {
  case procgen::kPalDesert:
    return TextureSet::Desert;
  case procgen::kPalAlpine:
    return TextureSet::Alpine;
  case procgen::kPalForest:
    return TextureSet::Forest;
  default:
    return TextureSet::Default;
  }
}

// Six resource paths: grass, rock, dirt diffuse, then grass, rock, dirt normal.
inline const char *const *textureSetFiles(TextureSet s) {
  static const char *const kDefault[6] = {
      ":/terrain/grass_path_2_diff_1k.jpg",
      ":/terrain/rocky_trail_02_diff_1k.jpg",
      ":/terrain/brown_mud_03_diff_1k.jpg",
      ":/terrain/grass_path_2_nor_gl_1k.jpg",
      ":/terrain/rocky_trail_02_nor_gl_1k.jpg",
      ":/terrain/brown_mud_03_nor_gl_1k.jpg"};
  static const char *const kDesert[6] = {
      ":/terrain/gravelly_sand_diff_1k.jpg",
      ":/terrain/sandstone_cracks_diff_1k.jpg",
      ":/terrain/red_dirt_mud_01_diff_1k.jpg",
      ":/terrain/gravelly_sand_nor_gl_1k.jpg",
      ":/terrain/sandstone_cracks_nor_gl_1k.jpg",
      ":/terrain/red_dirt_mud_01_nor_gl_1k.jpg"};
  static const char *const kAlpine[6] = {
      ":/terrain/rock_ground_diff_1k.jpg",
      ":/terrain/gray_rocks_diff_1k.jpg",
      ":/terrain/dirt_aerial_03_diff_1k.jpg",
      ":/terrain/rock_ground_nor_gl_1k.jpg",
      ":/terrain/gray_rocks_nor_gl_1k.jpg",
      ":/terrain/dirt_aerial_03_nor_gl_1k.jpg"};
  static const char *const kForest[6] = {
      ":/terrain/leaves_forest_ground_diff_1k.jpg",
      ":/terrain/mossy_rock_diff_1k.jpg",
      ":/terrain/forest_ground_05_diff_1k.jpg",
      ":/terrain/leaves_forest_ground_nor_gl_1k.jpg",
      ":/terrain/mossy_rock_nor_gl_1k.jpg",
      ":/terrain/forest_ground_05_nor_gl_1k.jpg"};
  switch (s) {
  case TextureSet::Forest:
    return kForest;
  case TextureSet::Desert:
    return kDesert;
  case TextureSet::Alpine:
    return kAlpine;
  default:
    return kDefault;
  }
}

} // namespace vsim::terrain
