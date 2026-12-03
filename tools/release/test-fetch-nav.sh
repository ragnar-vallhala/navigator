#!/usr/bin/env bash
# Checks of fetch-nav.sh's SHA-256 pin, offline: a made-up Windows zip stands
# in for the nav release asset (NAV_LOCAL_DIR + NAV_UNVERIFIED skip the
# network and the release's SHA256SUMS, so only the pin is under test).
#   tools/release/test-fetch-nav.sh
set -u
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
fetch="$here/fetch-nav.sh"
t=$(mktemp -d); trap 'rm -rf "$t"' EXIT
fail=0
ok()  { echo "ok   $1"; }
bad() { echo "FAIL $1" >&2; fail=1; }

python3 -I - "$t" <<'PY'
import sys, zipfile
d = sys.argv[1]
with zipfile.ZipFile(f"{d}/nav-9.9.9-win64.zip", "w") as z:
    z.writestr("nav-9.9.9/bin/nav.exe", "x")
    z.writestr("nav-9.9.9/share/nav/fonts/f.txt", "x")
PY
good=$(sha256sum "$t/nav-9.9.9-win64.zip" | cut -d' ' -f1)
wrong=0000000000000000000000000000000000000000000000000000000000000000
run() { NAV_LOCAL_DIR=$t NAV_UNVERIFIED=1 "$@" "$fetch" windows 9.9.9 "$t/out" >"$t/log" 2>&1; }

run env NAV_SHA256=$good && [ -f "$t/out/bin/nav.exe" ] \
  && ok "the right pin unpacks the asset" || bad "the right pin was refused"

run env NAV_SHA256=$wrong && bad "a wrong pin was accepted" \
  || { grep -q "does not match the SHA-256 pinned" "$t/log" \
       && ok "a wrong pin is refused, with the reason" || bad "wrong pin: no reason given"; }

run env NAV_REQUIRE_PIN=1 && bad "a missing pin was accepted under NAV_REQUIRE_PIN" \
  || { grep -q "NAV_SHA256 is not set" "$t/log" \
       && ok "NAV_REQUIRE_PIN without a pin is refused" || bad "missing pin: no reason given"; }

run env NAV_REQUIRE_PIN=1 NAV_SHA256=$good \
  && ok "NAV_REQUIRE_PIN with the right pin passes" || bad "required pin, right value, refused"

run env && ok "no pin and no requirement: still allowed (local use)" \
        || bad "an unpinned local run was refused"

exit $fail
