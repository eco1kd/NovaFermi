#!/bin/sh
# Build and run the NovaFermi 1.0.2 host tests (no kernel headers or GPU
# needed).
#   Phase 3: VBIOS/DCB/GPIO tables and the bit-banged I2C engine.
#   Phase 4: HAL, PERF/P-state parser, clock/voltage/thermal monitors and
#            the read-only sysfs interface.
# Usage: ./tests/run_host_tests.sh [path-to-gcc]
#        WERROR=1 ./tests/run_host_tests.sh   (CI: warnings are errors)
set -e
CC="${1:-gcc}"
DIR="$(cd "$(dirname "$0")" && pwd)"
OUT="${TMPDIR:-/tmp}/nv_fermi_test"
WARN="-Wall -Wextra"
STYLE="-Wstrict-prototypes -Wmissing-prototypes -Wold-style-definition"
[ "${WERROR:-0}" = "1" ] && WARN="$WARN -Werror"

# Compile-check every source file against the host stubs (including core.c,
# which is not linked into the test binaries).
for f in "$DIR"/../*.c; do
  "$CC" -std=gnu11 -O0 -g $WARN $STYLE -DNV_FERMI_HOST_TEST \
    -D'current=get_current()' -I"$DIR/kstub" -I"$DIR/.." \
    -fsyntax-only "$f"
done

"$CC" -std=gnu11 -O0 -g $WARN -I"$DIR/kstub" -I"$DIR/.." \
  "$DIR/test_phase3.c" -o "${OUT}_phase3"
"${OUT}_phase3"

"$CC" -std=gnu11 -O0 -g $WARN -I"$DIR/kstub" -I"$DIR/.." \
  "$DIR/test_phase4.c" -o "${OUT}_phase4"
"${OUT}_phase4"

if [ -f "$DIR/../gt430_vbios.rom" ]; then
  "$CC" -std=gnu11 -O0 -g $WARN -I"$DIR/kstub" -I"$DIR/.." \
    "$DIR/test_gt430_vbios.c" -o "${OUT}_gt430"
  "${OUT}_gt430" "$DIR/../gt430_vbios.rom"
fi

sh "$DIR/check_docs.sh"
