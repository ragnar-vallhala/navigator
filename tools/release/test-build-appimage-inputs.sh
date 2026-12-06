#!/usr/bin/env bash
# Checks of build-appimage.sh's inputs, offline: the script stops on a missing
# input before it downloads the packaging tools. A fake curl that fails stands
# in for the network, so nothing is ever downloaded here.
#   tools/release/test-build-appimage-inputs.sh
set -u
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
script="$here/build-appimage.sh"
t=$(mktemp -d); trap 'rm -rf "$t"' EXIT
fail=0
ok()  { echo "ok   $1"; }
bad() { echo "FAIL $1" >&2; fail=1; }

mkdir -p "$t/build" "$t/sdk/lib" "$t/sdk/bin" "$t/out" "$t/nav" "$t/fakebin"
printf '#!/bin/sh\necho "fake curl: no network" >&2\nexit 22\n' > "$t/fakebin/curl"
chmod 755 "$t/fakebin/curl"
printf '#!/bin/sh\n' > "$t/build/Navigator"; chmod 755 "$t/build/Navigator"
: > "$t/sdk/lib/libvayu_sitl.so"
printf '#!/bin/sh\n' > "$t/sdk/bin/vayu_sitl_rtos"; chmod 755 "$t/sdk/bin/vayu_sitl_rtos"

run() { # leaves the log in $t/log; returns the script's status
  BUILD_DIR=$t/build SDK_DIR=$t/sdk VERSION=9.9.9 CHANNEL=beta OUT_DIR=$t/out \
    NAV_DIR=$t/nav TOOLS_DIR=$t/tools PATH="$t/fakebin:$PATH" "$@" \
    bash "$script" >"$t/log" 2>&1
}

# the fetch of the pinned tools is the first thing that follows the checks:
# with everything present the run must get that far (and fail there, offline
# or on a checksum), never stop on an input
run env; rc=$?
if grep -qE "is missing|is not an executable" "$t/log"; then
  bad "complete inputs were refused: $(head -1 "$t/log")"
else
  ok "complete inputs pass the input checks (rc=$rc, went on to the tools)"
fi

rm "$t/sdk/bin/vayu_sitl_rtos"
if run env; then bad "a missing vayu_sitl_rtos was accepted"
elif grep -q "vayu_sitl_rtos is missing or not executable" "$t/log" \
     && ! grep -q "fake curl" "$t/log"; then
  ok "a missing vayu_sitl_rtos stops the build before any download"
else bad "missing vayu_sitl_rtos: wrong message or it went on: $(head -1 "$t/log")"; fi

printf '#!/bin/sh\n' > "$t/sdk/bin/vayu_sitl_rtos"; chmod 644 "$t/sdk/bin/vayu_sitl_rtos"
if run env; then bad "a non-executable vayu_sitl_rtos was accepted"
elif grep -q "vayu_sitl_rtos is missing or not executable" "$t/log"; then
  ok "a vayu_sitl_rtos that is not executable is refused"
else bad "non-executable vayu_sitl_rtos: wrong message: $(head -1 "$t/log")"; fi
chmod 755 "$t/sdk/bin/vayu_sitl_rtos"

rm "$t/sdk/lib/libvayu_sitl.so"
if run env; then bad "a missing libvayu_sitl.so was accepted"
elif grep -q "libvayu_sitl.so is missing" "$t/log"; then
  ok "a missing libvayu_sitl.so is refused"
else bad "missing libvayu_sitl.so: wrong message: $(head -1 "$t/log")"; fi

exit $fail
