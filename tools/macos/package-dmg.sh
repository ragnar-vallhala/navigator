#!/usr/bin/env bash
# Bundle Navigator.app with its Qt frameworks and plugins and make a disk
# image, on macOS (arm64). Unsigned unless SIGN_IDENTITY is set.
#
#   package-dmg.sh <build-dir> <out-dir> <version> <channel>
#
# <build-dir> is a finished build of the Navigator target (it holds
# Navigator.app and x64/lib, where the Qt Advanced Docking dylib lands).
# QT_PREFIX, when set, is the Qt install prefix whose bin/ has macdeployqt;
# otherwise macdeployqt is taken from PATH.
#
# SITL_MODULE, when set, is the engine module (libvayu_sitl.dylib from the
# vayu SITL SDK). It is copied next to the executable, where SitlModule.cpp
# looks first (Contents/MacOS/libvayu_sitl.dylib), before the reference check
# and the signing, so it is checked and signed like everything else. Without
# it the app is the GCS-only build.
#
# Writes into <out-dir>:
#   navigator-<version>-<channel>-macos-arm64.dmg
#   navigator-<version>-<channel>-macos-arm64.app.zip
#   navigator-<version>-<channel>-THIRD-PARTY-NOTICES-macos.md
#
# Signing, only when SIGN_IDENTITY is set (a Developer ID Application identity,
# name or SHA-1; SIGN_KEYCHAIN, when set, is the keychain that holds it): every
# Mach-O file in the bundle is signed inside-out with the hardened runtime and a
# secure timestamp, then the frameworks, then the app, then the disk image.
# The app needs no entitlements: Qt Widgets/Network/OpenGL/SerialPort, no JIT,
# no WebEngine, no sandbox, and every library it loads is signed here with the
# same identity, so library validation passes (that includes the SITL engine
# module, which is signed here too: no disable-library-validation). Notarizing
# is a separate step (notarytool needs the Apple ID credentials, which this
# script never sees); see the macos job of release.yml.
#
# Without SIGN_IDENTITY the output is unsigned and not notarized: Gatekeeper
# will ask the user to allow it. The nav tool, which the Linux and Windows
# packages carry, is not bundled (the pinned nav release has no macOS build).
set -euo pipefail

build=${1:?build dir}; out=${2:?out dir}; version=${3:?version}; channel=${4:?channel}

app="$build/Navigator.app"
[ -d "$app" ] || { echo "no $app (build the Navigator target first)" >&2; exit 1; }
macdeployqt=${QT_PREFIX:+$QT_PREFIX/bin/}macdeployqt
command -v "$macdeployqt" >/dev/null || { echo "macdeployqt not found" >&2; exit 1; }

work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
mkdir -p "$out"
bundle="$work/root/Navigator.app"
mkdir -p "$work/root"
cp -R "$app" "$work/root/"

"$macdeployqt" "$bundle" -libpath="$build/x64/lib"

if [ -n "${SITL_MODULE:-}" ]; then
  [ -f "$SITL_MODULE" ] || { echo "no SITL module $SITL_MODULE" >&2; exit 1; }
  cp "$SITL_MODULE" "$bundle/Contents/MacOS/libvayu_sitl.dylib"
fi

# Third-party notices and licence texts go inside the bundle (Contents/
# Resources, so the signature seals them) and are written beside the image too.
# NOTICES_STRICT=1 fails the build on a file the notices cannot attribute; a
# SITL bundle also needs ASSIMP_SRC and ASSIMP_VERSION (see make-notices.sh).
repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
VAYU_SDK_DIR="${SITL_MODULE:+$(dirname "$SITL_MODULE")/..}" \
  "$repo/tools/release/make-notices.sh" macos "$bundle/Contents/Resources/licenses" \
  "$bundle/Contents/Resources/THIRD-PARTY-NOTICES.md" "$bundle"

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
done < <(find "$bundle" -type f \( -perm -u+x -o -name '*.dylib' \) \
           -exec sh -c 'file -b "$1" | grep -q "Mach-O" && echo "$1"' _ {} \;)
[ "$bad" -eq 0 ] || exit 1

# Signing happens after the reference check above and before the image is
# made, so the image holds the signed app.
if [ -n "${SIGN_IDENTITY:-}" ]; then
  sign() {
    codesign --force --timestamp --sign "$SIGN_IDENTITY" \
      ${SIGN_KEYCHAIN:+--keychain "$SIGN_KEYCHAIN"} "$@"
  }
  main="$bundle/Contents/MacOS/Navigator"
  # Deepest first, so a container is signed after everything it seals. The
  # main executable and the framework bundles are done below; symlinks are
  # not files here, and a framework's Versions/Current is one.
  while IFS= read -r f; do
    [ "$f" = "$main" ] && continue
    sign --options runtime "$f"
  done < <(find "$bundle" -type f \
             -exec sh -c 'file -b "$1" | grep -q "Mach-O" && echo "$1"' _ {} \; |
           awk -F/ '{print NF, $0}' | sort -rn | cut -d' ' -f2-)
  while IFS= read -r fw; do
    sign --options runtime "$fw"
  done < <(find "$bundle" -type d -name '*.framework' |
           awk -F/ '{print NF, $0}' | sort -rn | cut -d' ' -f2-)
  sign --options runtime "$bundle"
  codesign --verify --deep --strict --verbose=2 "$bundle"
fi

stem="navigator-${version}-${channel}-macos-arm64"
# The image holds Navigator.app at its root, as macdeployqt's own -dmg made it.
hdiutil create -quiet -ov -volname Navigator -srcfolder "$work/root" \
  -format UDZO "$work/Navigator.dmg"
if [ -n "${SIGN_IDENTITY:-}" ]; then
  codesign --force --timestamp --sign "$SIGN_IDENTITY" \
    ${SIGN_KEYCHAIN:+--keychain "$SIGN_KEYCHAIN"} "$work/Navigator.dmg"
  codesign --verify --verbose=2 "$work/Navigator.dmg"
fi
cp "$work/Navigator.dmg" "$out/$stem.dmg"
cp "$bundle/Contents/Resources/THIRD-PARTY-NOTICES.md" \
   "$out/navigator-${version}-${channel}-THIRD-PARTY-NOTICES-macos.md"
ditto -c -k --keepParent "$bundle" "$out/$stem.app.zip"
ls -l "$out"
