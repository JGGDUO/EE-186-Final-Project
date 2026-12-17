#!/bin/sh
# Host unit tests for the STM32 receiver firmware (Haptic_Drumsticks_STM32/Core/Src/main.c)
# ===================================================================================
#
# Run:      tests/host/run.sh            (from any directory; needs clang or cc, awk, grep)
# Result:   prints one PASS/FAIL line per check group; exit code 0 = everything passed.
# Options:  CC=gcc tests/host/run.sh     use another compiler
#           SANITIZE=0 tests/host/run.sh build without AddressSanitizer/UBSan
#           MAIN_C=/path/copy.c tests/host/run.sh   test another copy of main.c (e.g. a mutation)
#
# The tests run the REAL code from main.c, not copies. Pieces of main.c are wrapped in
# comment markers:
#     /* HOSTTEST:BEGIN <name> */  ...  /* HOSTTEST:END <name> */
# with <name> one of: types defines vars proto haptic strength parser audio diag.
# This script cuts those pieces out (in file order, with #line directives so compiler
# errors point at main.c) into build/extracted.c. test_main.c includes host_stubs.h
# (fake HAL / CMSIS-RTOS2 / FreeRTOS), then extracted.c, then the tests, so the
# file-static functions and variables of main.c are reachable from the tests.
#
# The suite is built and run twice: with DIAG_STATS=0 (normal firmware) and DIAG_STATS=1
# (diagnostic counters and the STAT line). The STAT line keys are checked against the
# example "STAT stm ..." line in TESTING.md section 5.
#
# If you move code in main.c, keep the markers around it (they are plain comments and
# change nothing in the firmware build). Generated files go to tests/host/build/.

set -eu

HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
MAIN_C=${MAIN_C:-"$ROOT/Haptic_Drumsticks_STM32/Core/Src/main.c"}
TESTING_MD="$ROOT/TESTING.md"
OUT="$HERE/build"
CC=${CC:-clang}
SANITIZE=${SANITIZE:-1}
BLOCKS="types defines vars proto haptic strength parser audio diag"

mkdir -p "$OUT"

# 1. Extract the marked blocks from main.c.
awk -v want="$BLOCKS" -v src="$MAIN_C" '
  BEGIN { n = split(want, w, " "); for (i = 1; i <= n; i++) wanted[w[i]] = 1 }
  /\/\* HOSTTEST:BEGIN [a-z_]+ \*\// {
    if (name != "") { printf "main.c:%d: HOSTTEST:BEGIN %s inside %s\n", NR, $3, name > "/dev/stderr"; bad = 1 }
    name = $3
    if (!(name in wanted)) { printf "main.c:%d: unknown HOSTTEST block %s\n", NR, name > "/dev/stderr"; bad = 1 }
    if (name in found) { printf "main.c:%d: HOSTTEST block %s appears twice\n", NR, name > "/dev/stderr"; bad = 1 }
    found[name] = 1
    printf "/* ---- HOSTTEST block: %s ---- */\n#line %d \"%s\"\n", name, NR + 1, src
    next
  }
  /\/\* HOSTTEST:END [a-z_]+ \*\// {
    if ($3 != name) { printf "main.c:%d: HOSTTEST:END %s does not match BEGIN %s\n", NR, $3, name > "/dev/stderr"; bad = 1 }
    name = ""
    next
  }
  name != "" { print }
  END {
    if (name != "") { printf "main.c: HOSTTEST block %s never ends\n", name > "/dev/stderr"; bad = 1 }
    for (k in wanted) if (!(k in found)) { printf "main.c: HOSTTEST block %s not found\n", k > "/dev/stderr"; bad = 1 }
    exit bad
  }
' "$MAIN_C" > "$OUT/extracted.c" || { echo "FAIL: could not extract HOSTTEST blocks from $MAIN_C"; exit 1; }

# 2. The contract STAT line from TESTING.md section 5 (empty if not found: that test then fails).
STAT_LINE=""
if [ -f "$TESTING_MD" ]; then
  STAT_LINE=$(grep -o 'STAT stm [^`]*' "$TESTING_MD" | head -n 1 || true)
fi
printf '#define CONTRACT_STAT_STM "%s"\n' "$STAT_LINE" > "$OUT/contract.h"

# 3. Build and run with DIAG_STATS=0 and DIAG_STATS=1.
CFLAGS="-std=c11 -g -O1 -Wall -Wextra -Werror -Wno-unused-function -I$HERE -I$OUT"
if [ "$SANITIZE" = "1" ]; then
  CFLAGS="$CFLAGS -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer"
fi

status=0
for d in 0 1; do
  exe="$OUT/host_tests_diag$d"
  echo "=== build DIAG_STATS=$d ($CC)"
  # shellcheck disable=SC2086
  if ! $CC $CFLAGS -DDIAG_STATS=$d -o "$exe" "$HERE/test_main.c" -lm; then
    echo "FAIL: build DIAG_STATS=$d"
    status=1
    continue
  fi
  echo "=== run DIAG_STATS=$d"
  if ! "$exe"; then
    status=1
  fi
done

if [ $status -eq 0 ]; then
  echo "ALL HOST TESTS PASSED"
else
  echo "HOST TESTS FAILED"
fi
exit $status
