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
# --changed BASE checks only the lines changed since BASE (a commit-ish; the
# merge base with it is used), through `git clang-format`: exit 0 when those
# lines are formatted, 1 with a diff when not, 2 when clang-format cannot run.
# This is what a PR gate can ask for while the tree as a whole is not clean:
# files get clean as they are touched. Same scope, same config check.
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
CHANGED=""
case "${1:-}" in
  --check) CHECK=1; shift ;;
  --changed)
    CHANGED="${2:-}"
    [ -n "$CHANGED" ] || { echo "run_clang_format.sh: --changed needs a base commit" >&2; exit 2; }
    shift 2 ;;
esac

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

if [ -n "$CHANGED" ]; then
  # The merge base, so a PR is judged on what it changed and not on what main
  # gained since it branched.
  base="$(git merge-base "$CHANGED" HEAD)" \
    || { echo "run_clang_format.sh: no merge base with $CHANGED" >&2; exit 2; }
  # git-clang-format matching the formatter: clang-format-18 -> git-clang-format-18.
  # Apt ships only the versioned one beside clang-format-18 (the unversioned
  # `git clang-format` needs the metapackage), so asking git for the plain name
  # fails on a CI runner that has just the one package.
  fmt_name="${FMT##*/}"
  gcf="git-clang-format${fmt_name#clang-format}"
  command -v "$gcf" >/dev/null 2>&1 || gcf="git-clang-format"
  command -v "$gcf" >/dev/null 2>&1 \
    || { echo "run_clang_format.sh: no $gcf on PATH (it comes with the clang-format package)" >&2; exit 2; }
  rc=0
  out="$("$gcf" --binary "$FMT" --extensions c,h,cpp,hpp,cc --diff \
           "$base" -- ':!:extern/' ':!:firmware/docs/' "$@" 2>&1)" || rc=$?
  # The diff in the output is the verdict, not the exit code: older
  # git-clang-format releases exit 0 for --diff even when there is a diff, and
  # trusting that would pass an unformatted change. Output first; then 0 is
  # clean; anything else is a failure to run.
  if grep -q '^diff --git' <<<"$out"; then
    echo "changed lines not formatted -- run: $gcf --binary $FMT ${base:0:9}" >&2
    echo "$out" >&2
    exit 1
  elif [ "$rc" -eq 0 ]; then
    echo "clang-format: changed lines since ${base:0:9} are clean"
    exit 0
  fi
  echo "run_clang_format.sh: $gcf failed (exit $rc), so nothing was checked:" >&2
  echo "$out" | head -n 10 >&2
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
