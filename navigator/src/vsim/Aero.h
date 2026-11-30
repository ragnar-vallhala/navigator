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
#ifndef VSIM_AERO_H
#define VSIM_AERO_H

#include <array>

namespace vsim {

// Body drag area Cd*A per body axis (x forward, y right, z down) [m^2], from the
// prop radius alone: the frame scales with the props. The 5-inch reference is
// 0.012 m^2 flying edgewise; the side is 1.3x and the top 2x (a flat frame seen
// from above). A whoop (rotor radius under 25 mm) has duct walls, 2.5x the bare
// frame. Gives 0.0045 (3in), 0.0245 (7in), 0.050 (10in), 0.0019 (65 mm whoop).
inline std::array<float, 3> bodyCdA(float propRadius) {
  constexpr float kRefRadius = 0.0622f;
  constexpr float kRefCdA = 0.012f;
  constexpr float kWhoopRadius = 0.025f;
  constexpr float kDuctFactor = 2.5f;
  const float r = propRadius > 0.0f ? propRadius : kRefRadius;
  const float s = r / kRefRadius;
  float x = kRefCdA * s * s;
  if (r < kWhoopRadius)
    x *= kDuctFactor;
  return {x, 1.3f * x, 2.0f * x};
}

} // namespace vsim

#endif
