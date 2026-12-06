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

// The order the map panel asks for tiles in: the ones at the centre of the
// view first, so what the pilot looks at fills in before the edges. Pure
// rules, no GUI or network, so they are unit tested without a server (which
// of two requests started together reaches a server first is up to the
// network, so the order itself can only be checked here).

#include <algorithm>
#include <cmath>

namespace tileorder {

// Distance in pixels from the centre of a view of `viewW` x `viewH` pixels to
// the point (`x`, `y`), a tile's centre, in the view's own pixels.
inline double centreDistance(double x, double y, double viewW, double viewH) {
  return std::hypot(x - viewW / 2.0, y - viewH / 2.0);
}

// Sorts the wanted tiles, anything with a `dist` member (the value
// centreDistance gave), nearest the centre first. Tiles at the same distance
// keep the order they were added in.
template <class Container> void nearestFirst(Container &wanted) {
  std::stable_sort(
      wanted.begin(), wanted.end(),
      [](const auto &a, const auto &b) { return a.dist < b.dist; });
}

} // namespace tileorder
