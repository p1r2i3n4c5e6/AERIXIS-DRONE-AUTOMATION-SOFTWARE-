#!/usr/bin/env bash
# Every GCS test, several processes at once (2026-12-24): the same tests as "pytest tests", in well under a minute.
# Files that mostly wait on simulated radios (SLOW) are split, a few tests per process.
#   tools/run_tests.sh [-j N] [file ...]
cd "$(dirname "$0")/.." || exit 2
JOBS=8; [ "${1:-}" = -j ] && { JOBS=$2; shift 2; }
OUT=$(mktemp -d); trap 'rm -rf "$OUT"' EXIT
# Holds the low /dev/pts numbers for the whole run: another GCS with an old test port saved as a drone link grabs whatever gets
# that number, and the simulated radios of the tests fail at random (tests/conftest.py does the same for one process only).
coproc HOLD { exec python3 -c 'import pty, sys; held = [pty.openpty() for _ in range(24)]; print(1, flush=True); sys.stdin.read()'; }
read -r -u "${HOLD[0]}" _
FILES=("$@"); [ ${#FILES[@]} -eq 0 ] && FILES=(tests/test_*.py)
export PYTHONPATH=backend:as2_link OUT
SLOW=' test_multi_link test_radio_resend test_radio_reopen test_radio_clock test_mesh_relay '
UNITS=()
for f in "${FILES[@]}"; do
  n=$(basename "$f" .py)
  if [[ "$SLOW" == *" $n "* ]]; then
    mapfile -t ids < <(python3 -m pytest -q --collect-only -p no:cacheprovider "$f" 2>/dev/null | grep '::')
    for ((i = 0; i < ${#ids[@]}; i += 2)); do UNITS+=("${ids[*]:i:2}"); done
  else UNITS+=("$f"); fi
done
printf '%s\n' "${UNITS[@]}" | xargs -P "$JOBS" -I{} bash -c \
  'n=$(basename "{}" | tr -c "A-Za-z0-9_\n" _); python3 -m pytest -q -p no:cacheprovider --tb=short {} > "$OUT/${n:0:180}.log" 2>&1; echo "$? {}" >> "$OUT/result"'
FAILED=0
while read -r code file; do
  n=$(basename "$file" | tr -c "A-Za-z0-9_\n" _); n=${n:0:180}; line=$(grep -E "passed|failed|error|no tests" "$OUT/$n.log" | tail -1)
  [ "$code" = 0 ] || { FAILED=1; echo "FAIL $file"; grep -E "^(FAILED|ERROR|E  )" "$OUT/$n.log" | head -20; }
  printf '%-46s %s\n' "${n:0:46}" "$line"
done < <(sort -k2 "$OUT/result")
grep -hoE "[0-9]+ (passed|failed|skipped|error)" "$OUT"/*.log | awk '{s[$2]+=$1} END {for (k in s) printf "%s %d  ", k, s[k]; print ""}'
exit $FAILED
