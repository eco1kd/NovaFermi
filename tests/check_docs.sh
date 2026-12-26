#!/bin/sh
# Verify that README.md documents every sysfs attribute (DEVICE_ATTR_*) and
# every module parameter (module_param_named) exposed by the driver.
set -e
DIR="$(cd "$(dirname "$0")/.." && pwd)"
README="$DIR/README.md"
FAIL=0

for attr in $(sed -n 's/.*DEVICE_ATTR_R[OW](\([a-zA-Z0-9_]*\)).*/\1/p' "$DIR/sysfs.c"); do
  if ! grep -Fq "\`$attr\`" "$README"; then
    echo "MISSING sysfs attribute in README.md: $attr"
    FAIL=1
  fi
done

for param in $(sed -n 's/.*module_param_named(\([a-zA-Z0-9_]*\),.*/\1/p' "$DIR"/*.c); do
  if ! grep -qw "$param" "$README"; then
    echo "MISSING module parameter in README.md: $param"
    FAIL=1
  fi
done

if [ "$FAIL" -ne 0 ]; then
  exit 1
fi
echo "ALL DOC CHECKS PASSED"
