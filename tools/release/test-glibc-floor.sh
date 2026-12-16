#!/usr/bin/env bash
# Checks of glibc-floor.sh, offline, with the machine's own binaries.
#   tools/release/test-glibc-floor.sh
set -u
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
tool="$here/glibc-floor.sh"
t=$(mktemp -d); trap 'rm -rf "$t"' EXIT
fail=0
ok()  { echo "ok   $1"; }
bad() { echo "FAIL $1" >&2; fail=1; }

mkdir -p "$t/app/usr/bin" "$t/app/usr/share"
cp "$(command -v ls)" "$t/app/usr/bin/ls"
echo "not an elf" > "$t/app/usr/share/readme.txt"
ln -s ls "$t/app/usr/bin/ls-link"

out=$("$tool" "$t/app" 2>&1); rc=$?
[ $rc -eq 0 ] && ok "reports and exits 0 without ENFORCE" || bad "report exit $rc"
grep -q 'usr/bin/ls`' <<<"$out" && ok "lists the ELF file" || bad "ls not listed: $out"
grep -q 'readme.txt' <<<"$out" && bad "a text file was listed" || ok "skips non-ELF files"
grep -q 'ls-link' <<<"$out" && bad "a symlink was listed" || ok "skips symlinks"

ENFORCE=1 "$tool" "$t/app" 99 >/dev/null 2>&1 && ok "ENFORCE passes under a high floor" || bad "floor 99 failed"
ENFORCE=1 "$tool" "$t/app" 1.0 >/dev/null 2>&1 && bad "ENFORCE passed a too-low floor" || ok "ENFORCE fails above the floor"
"$tool" "$t/app" 1.0 >/dev/null 2>&1 && ok "a floor without ENFORCE only reports" || bad "floor failed without ENFORCE"

printf '\177ELFgarbage' > "$t/app/usr/bin/broken"
out=$("$tool" "$t/app" 2>&1) && grep -q 'Unreadable ELF files: 1' <<<"$out" \
  && ok "an unreadable ELF is reported, not fatal, without ENFORCE" || bad "unreadable handling: $out"
ENFORCE=1 "$tool" "$t/app" 99 >/dev/null 2>&1 && bad "ENFORCE passed an unreadable ELF" || ok "an unreadable ELF is an error with ENFORCE"

s="$t/summary.md"; rm "$t/app/usr/bin/broken"
GITHUB_STEP_SUMMARY="$s" "$tool" "$t/app" >/dev/null 2>&1
grep -q 'glibc floor' "$s" && ok "writes the job summary" || bad "no summary"

"$tool" "$t/nonexistent" >/dev/null 2>&1 && bad "missing directory passed" || ok "a missing directory is an error"
exit $fail
