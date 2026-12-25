#!/bin/sh
# Build and run the NovaFermi Phase 3 host tests (no kernel headers or GPU
# needed).
# Usage: ./tests/run_host_tests.sh [path-to-gcc]
#        WERROR=1 ./tests/run_host_tests.sh   (CI: warnings are errors)
set -e
CC="${1:-gcc}"
DIR="$(cd "$(dirname "$0")" && pwd)"
OUT="${TMPDIR:-/tmp}/test_phase3"
WARN="-Wall -Wextra"
STYLE="-Wstrict-prototypes -Wmissing-prototypes -Wold-style-definition"
[ "${WERROR:-0}" = "1" ] && WARN="$WARN -Werror"

# Compile-check every source file against the host stubs, including files
# not linked into the main test binary (core.c).
for f in "$DIR"/../*.c; do
  "$CC" -std=gnu11 -O0 -g $WARN $STYLE -DNV_FERMI_HOST_TEST \
    -D'current=get_current()' -I"$DIR/kstub" -I"$DIR/.." \
    -fsyntax-only "$f"
done

"$CC" -std=gnu11 -O0 -g $WARN -I"$DIR/kstub" -I"$DIR/.." \
  "$DIR/test_phase3.c" -o "$OUT"
"$OUT"
