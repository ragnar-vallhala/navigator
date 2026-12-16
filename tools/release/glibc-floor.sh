#!/usr/bin/env bash
# Report the newest glibc each ELF file under a directory needs, and the
# highest of all: the distro floor the bundle really has. Files built on a
# newer image than the machines that run them fail to load with
# "GLIBC_2.xx not found" (the same class of bug as nav v1.3.0).
#
#   glibc-floor.sh DIR [FLOOR]
#
# Reports only. With ENFORCE=1 it also exits 1 when any file needs a glibc
# newer than FLOOR (a number such as 2.35); without ENFORCE it always exits 0
# so the number can be read before a threshold is chosen. A file whose symbols
# cannot be read (objdump fails) is listed as unreadable and, with ENFORCE=1,
# is an error: an objdump failure must not look like "no requirement". When
# GITHUB_STEP_SUMMARY is set the table goes there too.
set -euo pipefail
dir=${1:?directory to scan}; floor=${2:-}
[ -d "$dir" ] || { echo "$dir is not a directory" >&2; exit 2; }
command -v objdump >/dev/null || { echo "objdump not installed" >&2; exit 2; }

rows=$(mktemp); trap 'rm -f "$rows"' EXIT
unreadable=0
while IFS= read -r f; do
  # ELF only (scripts, data and symlinks are skipped)
  [ "$(head -c4 "$f" | od -An -c | tr -d ' ')" = '177ELF' ] || continue
  if ! out=$(objdump -T "$f" 2>/dev/null); then
    # statically linked or no dynamic symbols: objdump -T fails; say so
    echo "UNREADABLE: $f" >&2; unreadable=$((unreadable+1)); continue
  fi
  max=$(grep -o 'GLIBC_[0-9][0-9.]*' <<<"$out" | sed 's/^GLIBC_//' | sort -Vu | tail -1 || true)
  printf '%s\t%s\n' "${max:--}" "${f#"$dir"/}" >> "$rows"
done < <(find "$dir" -type f | sort)

[ -s "$rows" ] || { echo "no ELF files found under $dir" >&2; exit 2; }
overall=$(cut -f1 "$rows" | grep -v '^-$' | sort -Vu | tail -1 || true)
report() {
  echo "### glibc floor: ${overall:-none} (highest GLIBC symbol version any file needs)"
  echo
  echo "| glibc | file |"
  echo "|---|---|"
  sort -t$'\t' -k1,1Vr -k2 "$rows" | head -15 | awk -F'\t' '{printf "| %s | `%s` |\n", $1, $2}'
  [ "$(wc -l < "$rows")" -le 15 ] || echo "(top 15 of $(wc -l < "$rows") ELF files)"
  [ "$unreadable" -eq 0 ] || echo "Unreadable ELF files: $unreadable (see the log)"
  [ -z "$floor" ] || echo "Floor to compare with: $floor (enforced only with ENFORCE=1)"
}
report
[ -z "${GITHUB_STEP_SUMMARY:-}" ] || report >> "$GITHUB_STEP_SUMMARY"

[ "$unreadable" -eq 0 ] || [ "${ENFORCE:-0}" != 1 ] || exit 1
if [ "${ENFORCE:-0}" = 1 ] && [ -n "$floor" ] && [ -n "$overall" ]; then
  top=$(printf '%s\n%s\n' "$overall" "$floor" | sort -V | tail -1)
  [ "$top" = "$floor" ] || { echo "a file needs glibc $overall, newer than the floor $floor" >&2; exit 1; }
fi
exit 0
