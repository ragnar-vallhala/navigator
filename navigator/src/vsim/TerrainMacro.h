// TerrainMacro: the large-scale (50 to 200 m) look of a world's ground. The
// material already breaks the ground up with two slow noises, a brightness swing
// and a warm/cool drift; each ground palette scales them, so a desert reads as
// long sweeping tone bands, a forest as finer dapple, and a racing field or a
// lawn as nearly uniform. Qt-free so the table can be unit tested. {1, 1, 1} is
// the look every world had before this table.
#pragma once

#include "procgen/GroundCover.h"

namespace vsim::terrain {

struct MacroLook {
  float bright = 1.0f; // x the brightness swing
  float drift = 1.0f;  // x the warm/cool hue drift
  float scale = 1.0f;  // x the noise wavelength (bigger = broader bands)
};

inline MacroLook macroLookForPalette(int palette) {
  switch (palette) {
  case procgen::kPalDesert:
    return {0.9f, 1.4f, 1.7f}; // broad dune tone bands, warm/cool drift
  case procgen::kPalForest:
    return {1.1f, 0.6f, 0.6f}; // finer dapple, hue held
  case procgen::kPalAlpine:
    return {0.9f, 0.4f, 1.3f}; // grey rock, little hue drift
  case procgen::kPalYard:
    return {0.6f, 0.5f, 0.7f}; // mown lawn, near uniform
  case procgen::kPalMeadow:
    return {1.2f, 1.3f, 0.9f}; // patchy
  case procgen::kPalHills:
    return {1.0f, 1.0f, 1.4f}; // long slopes
  case procgen::kPalFlat:
    return {0.8f, 0.8f, 1.2f};
  case procgen::kPalRacing:
    return {0.5f, 0.3f, 1.0f}; // clean, even ground
  default:
    return {};
  }
}

} // namespace vsim::terrain
