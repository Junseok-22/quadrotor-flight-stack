#!/usr/bin/env bash
# Check a cross-compiled static library is fit for the flight MCU:
#   - no heap (malloc/free/...) and no stdio
#   - no double-precision math: the Cortex-M4F FPU is single precision, so any
#     double op becomes a slow soft-float call (__aeabi_d*) or a double libm call.
# Usage: scripts/check_embedded.sh path/to/lib.a
set -euo pipefail
lib=$1
undef=$(arm-none-eabi-nm -u "$lib" | awk '$1 == "U" {print $2}' | sort -u)
echo "external symbols used by $(basename "$lib"):"
echo "$undef" | sed 's/^/  /'

bad=$(echo "$undef" | grep -E \
  '^(malloc|calloc|realloc|free|_sbrk|_malloc_r|_free_r|printf|sprintf|snprintf|puts|__aeabi_d[a-z0-9]+|__aeabi_[a-z0-9]+2d|sqrt|sin|cos|tan|atan2|asin|acos|pow|exp|log|fabs|fmin|fmax)$' || true)
if [ -n "$bad" ]; then
  echo "FAIL: forbidden symbols:"
  echo "$bad" | sed 's/^/  /'
  exit 1
fi

arm-none-eabi-size -t "$lib" | tail -1 | awk '{printf "OK: no heap, no stdio, single precision only. text %s B, data %s B, bss %s B\n", $1, $2, $3}'
