#!/usr/bin/env bash
# Bundle Navigator.app with its Qt frameworks and plugins and make an unsigned
# disk image, on macOS (arm64).
#
#   package-dmg.sh <build-dir> <out-dir> <version> <channel>
#
# <build-dir> is a finished build of the Navigator target (it holds
# Navigator.app and x64/lib, where the Qt Advanced Docking dylib lands).
# QT_PREFIX, when set, is the Qt install prefix whose bin/ has macdeployqt;
# otherwise macdeployqt is taken from PATH.
#
# Writes into <out-dir>:
#   navigator-<version>-<channel>-macos-arm64-preview.dmg
#   navigator-<version>-<channel>-macos-arm64-preview.app.zip
#
# Unsigned and not notarized: Gatekeeper will ask the user to allow it. The
# nav tool and the third-party notices the Linux and Windows packages carry
# are not bundled (neither release script has a macOS mode yet), which is why
# the file names say "preview".
set -euo pipefail

build=${1:?build dir}; out=${2:?out dir}; version=${3:?version}; channel=${4:?channel}

app="$build/Navigator.app"
[ -d "$app" ] || { echo "no $app (build the Navigator target first)" >&2; exit 1; }
macdeployqt=${QT_PREFIX:+$QT_PREFIX/bin/}macdeployqt
command -v "$macdeployqt" >/dev/null || { echo "macdeployqt not found" >&2; exit 1; }

work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
mkdir -p "$out"
cp -R "$app" "$work/"

"$macdeployqt" "$work/Navigator.app" -libpath="$build/x64/lib" -dmg

# The bundle must not point back into the build machine: every library
# reference is a system one or relative to the bundle. (otool prints a header
# line ending in ":" per file and architecture; those are not references.)
bad=0
while IFS= read -r f; do
  while IFS= read -r ref; do
    case "$ref" in
      @rpath/*|@executable_path/*|@loader_path/*|/System/*|/usr/lib/*) ;;
      *) echo "outside reference in $f: $ref" >&2; bad=1 ;;
    esac
  done < <(otool -L "$f" | grep -v ':$' | awk '{print $1}')
done < <(find "$work/Navigator.app" -type f \( -perm -u+x -o -name '*.dylib' \) \
           -exec sh -c 'file -b "$1" | grep -q "Mach-O" && echo "$1"' _ {} \;)
[ "$bad" -eq 0 ] || exit 1

stem="navigator-${version}-${channel}-macos-arm64-preview"
cp "$work/Navigator.dmg" "$out/$stem.dmg"
ditto -c -k --keepParent "$work/Navigator.app" "$out/$stem.app.zip"
ls -l "$out"
