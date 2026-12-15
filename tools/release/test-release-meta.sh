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
# Test for check-tag-version.sh and the whole meta job's tag path, which no
# dispatch run reaches on its own (the version step only runs on a push). It
# runs the meta job's own scripts, taken from release.yml, with the values a
# v0.9.0 tag gives them, under bash -u, so a mistyped variable name there
# fails here and not on the tag.
#
#   test-release-meta.sh [RELEASE_YML]
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
yml=${1:-$here/../../.github/workflows/release.yml}
d=$(mktemp -d); trap 'rm -rf "$d"' EXIT

printf 'cmake_minimum_required(VERSION 3.20)\nproject(Navigator VERSION 0.9.0 LANGUAGES CXX)\n' > "$d/CMakeLists.txt"
"$here/check-tag-version.sh" 0.9.0 "$d/CMakeLists.txt" >/dev/null
"$here/check-tag-version.sh" 0.9.0-beta.1 "$d/CMakeLists.txt" >/dev/null
if "$here/check-tag-version.sh" 0.9.1 "$d/CMakeLists.txt" >/dev/null 2>&1; then
  echo "FAIL: 0.9.1 passed against 0.9.0"; exit 1; fi
if "$here/check-tag-version.sh" 0.9.0 /nonexistent >/dev/null 2>&1; then
  echo "FAIL: missing CMakeLists passed"; exit 1; fi

# The meta job's "v" step, run as a tag push v0.9.0 and as a dispatch.
python3 -I - "$yml" "$d" <<'PY'
import sys, yaml
steps = yaml.safe_load(open(sys.argv[1]))["jobs"]["meta"]["steps"]
open(sys.argv[2] + "/v.sh", "w").write([s for s in steps if s.get("id") == "v"][0]["run"])
open(sys.argv[2] + "/tag.sh", "w").write(
    [s for s in steps if s.get("name") == "Tag matches the in-code version"][0]["run"])
PY
for ev in push dispatch; do
  : > "$d/out"
  env -i PATH="$PATH" GITHUB_OUTPUT="$d/out" EVENT="$ev" REF_NAME=v0.9.0 \
      IN_VERSION=0.9.0 IN_CHANNEL=stable bash -u "$d/v.sh" >/dev/null
  grep -qx 'version=0.9.0' "$d/out" && grep -qx 'channel=stable' "$d/out" \
    || { echo "FAIL: meta step v ($ev) wrote: $(cat "$d/out")"; exit 1; }
done
# The tag-only "Tag matches the in-code version" step, from a tree that has
# the CMakeLists and tools/release, as the job's sparse checkout does.
mkdir -p "$d/tree/navigator"
cp "$d/CMakeLists.txt" "$d/tree/navigator/CMakeLists.txt"
ln -s "$here/.." "$d/tree/tools"
(cd "$d/tree" && env -i PATH="$PATH" VERSION=0.9.0 bash -eu -o pipefail "$d/tag.sh" >/dev/null) \
  || { echo "FAIL: the tag version step failed for v0.9.0"; exit 1; }
echo "release meta path ok"
