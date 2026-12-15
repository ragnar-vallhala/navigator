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
# Check release files against the get.navrobotec.in publish contract: the
# site's puller refuses a release that has any other file name, a name that
# disagrees with the tag, a file over 300 MB or a release over 800 MB, so the
# build catches that before anything is attached.
#
#   check-names.sh VERSION CHANNEL FILE...             each file: name and size
#   check-names.sh --complete VERSION CHANNEL FILE...  also: the whole set is
#       there (three installers, three notices, SHA256SUMS), the total is
#       within the cap, and SHA256SUMS lists exactly the other files
#
# Allowed names (v = VERSION, c = CHANNEL):
#   navigator-v-c-linux-x86_64.AppImage   navigator-v-c-windows-x64-setup.exe
#   navigator-v-c-macos-arm64.dmg         navigator-v-c-THIRD-PARTY-NOTICES-{linux,windows,macos}.md
#   SHA256SUMS
set -euo pipefail

complete=0
if [ "${1:-}" = --complete ]; then complete=1; shift; fi
[ $# -ge 3 ] || { echo "usage: check-names.sh [--complete] VERSION CHANNEL FILE..." >&2; exit 2; }
v=$1 c=$2; shift 2

total=0
for f in "$@"; do
  b=$(basename "$f")
  case "$b" in
    "navigator-$v-$c-linux-x86_64.AppImage" \
    | "navigator-$v-$c-windows-x64-setup.exe" \
    | "navigator-$v-$c-macos-arm64.dmg" \
    | "navigator-$v-$c-THIRD-PARTY-NOTICES-linux.md" \
    | "navigator-$v-$c-THIRD-PARTY-NOTICES-windows.md" \
    | "navigator-$v-$c-THIRD-PARTY-NOTICES-macos.md" \
    | SHA256SUMS) ;;
    *) echo "::error::'$b' is not a name the publish contract allows"; exit 1 ;;
  esac
  [ -f "$f" ] || { echo "::error::$f is not a file"; exit 1; }
  size=$(wc -c < "$f" | tr -d ' ')
  [ "$size" -le 314572800 ] || { echo "::error::$b is over 300 MB"; exit 1; }
  total=$((total + size))
done
echo "$# file(s), $total bytes: names and sizes match the contract"

[ "$complete" -eq 1 ] || exit 0

[ "$total" -le 838860800 ] || { echo "::error::release is over 800 MB"; exit 1; }
names=$(for f in "$@"; do basename "$f"; done)
for want in linux-x86_64.AppImage windows-x64-setup.exe macos-arm64.dmg \
            THIRD-PARTY-NOTICES-linux.md THIRD-PARTY-NOTICES-windows.md \
            THIRD-PARTY-NOTICES-macos.md; do
  printf '%s\n' "$names" | grep -qx "navigator-$v-$c-$want" \
    || { echo "::error::missing navigator-$v-$c-$want"; exit 1; }
done
sums=""
for f in "$@"; do [ "$(basename "$f")" = SHA256SUMS ] && sums=$f; done
[ -n "$sums" ] || { echo "::error::SHA256SUMS is missing"; exit 1; }
listed=$(awk '{print $2}' "$sums" | sed 's/^\*//' | LC_ALL=C sort)
others=$(printf '%s\n' "$names" | grep -vx SHA256SUMS | LC_ALL=C sort)
[ "$listed" = "$others" ] \
  || { echo "::error::SHA256SUMS does not list exactly the attached files"; exit 1; }
echo "complete: all six files and SHA256SUMS agree"
