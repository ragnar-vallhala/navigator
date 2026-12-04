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
# Format the tree, or check it (--check).
#
# The scope is the fiddly part and it is why this is a script rather than a
# command in a comment: CI and a developer must exclude the same things, and
# a bare `git ls-files | xargs clang-format` excludes neither.
#
#   firmware/docs/  the log-analysis journals archive source snapshots that are
#                   EVIDENCE of what a file looked like when it was analysed.
#                   Reformatting them rewrites the record.
#   extern/         vendored; a submodule, so not in this index anyway.
#
# A .clang-format-ignore would be the tidy way to say this, but the pip
# clang-format wheel (22.1.1) silently ignores that file -- verified, including
# in the target's own directory -- so the exclusion lives here.
#
# Version: clang-format-18 (the apt version) is the reference; $CLANG_FORMAT
# overrides. .clang-format must stay readable by it, and this script refuses to
# run (exit 2) if it is not, or if clang-format fails on any file. This
# navigator tree is NOT clean under it today (see the PR that added this
# paragraph for the count), so --check exits 1 until a tree-wide format lands.
#
# Scope can be narrowed with trailing pathspecs:
#   run_clang_format.sh --check firmware sim
# so one component can be gated on its own. With none it takes the whole index,
# which is what the monorepo does and what each repo will do after the split --
# the same script, unchanged, in either shape.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
FMT="${CLANG_FORMAT:-clang-format}"

CHECK=0
if [ "${1:-}" = "--check" ]; then CHECK=1; shift; fi

# Trailing args are pathspecs; none means the whole index.
mapfile -t files < <(git ls-files ':!:extern/' ':!:firmware/docs/' "$@" \
                     | grep -E '\.(c|h|cpp|hpp|cc)$')

if [ ${#files[@]} -eq 0 ]; then
  # A pathspec that matches nothing is a typo, not a clean tree. Saying "0
  # files, all good" would make a mis-scoped gate look green forever.
  echo "run_clang_format.sh: no sources matched${*:+ for: $*}" >&2
  exit 1
fi

# Refuse to run on a config the formatter cannot read. clang-format exits
# non-zero with a message per file in that case, and an earlier version of this
# script only grepped file names out of that output, so an unreadable
# .clang-format made every file look clean.
if ! cfg_err="$("$FMT" --dump-config 2>&1 >/dev/null)"; then
  echo "run_clang_format.sh: $FMT cannot use .clang-format:" >&2
  echo "$cfg_err" >&2
  exit 2
fi

if [ "$CHECK" = 1 ]; then
  # --dry-run -Werror exits 1 with "code should be clang-formatted" when a file
  # needs changes. Anything else that fails (bad config, unreadable file, a
  # crashed clang-format) is an ERROR, not a pass: report it and exit 2.
  check_one() {
    local out rc=0
    out="$("$FMT" --dry-run -Werror "$1" 2>&1)" || rc=$?
    if [ "$rc" -eq 0 ]; then
      return 0
    elif grep -q 'code should be clang-formatted' <<<"$out"; then
      echo "BAD $1"
    else
      echo "ERR $1: $(head -n1 <<<"$out")"
    fi
  }
  export -f check_one
  export FMT
  res="$(mktemp)"
  trap 'rm -f "$res"' EXIT
  printf '%s\0' "${files[@]}" \
    | xargs -0 -P"$(nproc)" -I{} bash -c 'check_one "$1"' _ {} > "$res"
  if grep -q '^ERR ' "$res"; then
    echo "run_clang_format.sh: $FMT failed, so nothing was checked:" >&2
    grep '^ERR ' "$res" | sort -u | head -n 10 >&2
    exit 2
  fi
  if grep -q '^BAD ' "$res"; then
    echo "not formatted ($(grep -c '^BAD ' "$res") files) -- run tools/dev/run_clang_format.sh" >&2
    grep '^BAD ' "$res" | sed 's/^BAD //' | sort >&2
    exit 1
  fi
  echo "clang-format: ${#files[@]} files clean"
else
  printf '%s\n' "${files[@]}" | xargs -P"$(nproc)" -I{} "$FMT" -i {}
  echo "clang-format: formatted ${#files[@]} files"
fi
