#!/usr/bin/env bash
# Copyright (C) 2026 NAVRobotec Pvt Ltd
# Author: Ragnar Vallhala
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# A release tag must name the version the app carries: the tag's version, with
# a -beta.N style suffix dropped, has to equal project(Navigator VERSION x.y.z)
# in navigator/CMakeLists.txt (the About box and Info.plist show that one).
#
#   check-tag-version.sh VERSION [CMAKELISTS]     VERSION without the leading v
set -euo pipefail
VERSION=${1:?usage: check-tag-version.sh VERSION [CMAKELISTS]}
file=${2:-navigator/CMakeLists.txt}
code=$(sed -nE 's/^project\(Navigator VERSION ([0-9]+\.[0-9]+\.[0-9]+).*/\1/p' "$file" | head -1)
tag_core=${VERSION%%-*}
echo "tag version $VERSION (core $tag_core), in-code version ${code:-?}"
[ -n "$code" ] || { echo "::error::no project(Navigator VERSION x.y.z) in $file"; exit 1; }
[ "$code" = "$tag_core" ] \
  || { echo "::error::tag v$VERSION but $file says $code; set project(Navigator VERSION $tag_core) first"; exit 1; }
