#!/usr/bin/env bash
# Check cross-compiled code is fit for the flight MCU (Cortex-M4F: single-precision FPU,
# no heap in flight code).
#   Library (.a): it must not use the heap, stdio, or any double-precision routine
#     (__aeabi_d* soft-float, conversions to double, double libm).
#   Firmware (.elf): no heap or newlib stdio may be linked in, and no function of ours may
#     call a double-precision routine. (libgcc keeps several helpers in one object, so their
#     mere presence in the image proves nothing; call sites do.)
#   --allow-float-promotion permits calls to __aeabi_f2d: passing a float to a printf-style
#     function promotes it to double, which is the one conversion a formatter needs.
# Usage: scripts/check_embedded.sh [--allow-float-promotion] file.a|file.elf ...
set -euo pipefail

allow_f2d=0
if [ "${1:-}" = "--allow-float-promotion" ]; then
  allow_f2d=1
  shift
fi

HEAP_STDIO='malloc|calloc|realloc|free|_sbrk|_malloc_r|_free_r|printf|sprintf|snprintf|vprintf|vfprintf|_vfprintf_r|_svfprintf_r|_printf_float|puts|fputs|putchar'
DOUBLE='__aeabi_d[a-z0-9]+|__aeabi_[a-z0-9]+2d|sqrt|sin|cos|tan|atan|atan2|asin|acos|pow|exp|log|log10|fabs|fmin|fmax|floor|ceil|fmod'
status=0

check_lib() {
  local lib=$1 undef bad
  undef=$(arm-none-eabi-nm -u "$lib" | awk '$1 == "U" {print $2}' | sort -u)
  bad=$(echo "$undef" | grep -E "^(${HEAP_STDIO}|${DOUBLE})$" || true)
  if [ -n "$bad" ]; then
    echo "FAIL: $(basename "$lib") uses:"
    echo "$bad" | sed 's/^/  /'
    status=1
    return
  fi
  arm-none-eabi-size -t "$lib" | tail -1 |
    awk -v n="$(basename "$lib")" '{printf "OK: %s: no heap, no stdio, single precision only. text %s B, data %s B, bss %s B\n", n, $1, $2, $3}'
}

check_elf() {
  local elf=$1 linked calls allowed bad
  linked=$(arm-none-eabi-nm "$elf" | awk '{print $NF}' | grep -E "^(${HEAP_STDIO})$" || true)
  if [ -n "$linked" ]; then
    echo "FAIL: $(basename "$elf") links heap/stdio:"
    echo "$linked" | sed 's/^/  /'
    status=1
  fi
  # "caller callee" for every direct call or tail call; callers named __* are libgcc/libc.
  # objdump lines are "addr:<TAB>opcode bytes<TAB>mnemonic<TAB>target <symbol>".
  calls=$(arm-none-eabi-objdump -d "$elf" |
    awk -F'\t' '/^[0-9a-f]+ <[^>]+>:$/ {split($0, h, /[<>]/); fn = h[2]; next}
                $3 ~ /^b(l|lx)?(\.[nw])?$/ && match($4, /<[^>+]+>/) {print fn, substr($4, RSTART + 1, RLENGTH - 2)}' |
    { grep -Ev '^__' || true; } | sort -u)
  allowed='^$'
  [ "$allow_f2d" = 1 ] && allowed='^__aeabi_f2d$'
  bad=$(echo "$calls" | awk -v re="^(${DOUBLE})$" -v ok="$allowed" '$2 ~ re && $2 !~ ok' || true)
  if [ -n "$bad" ]; then
    echo "FAIL: $(basename "$elf"): double-precision calls (caller callee):"
    echo "$bad" | sed 's/^/  /'
    status=1
  fi
  if [ -z "$linked" ] && [ -z "$bad" ]; then
    arm-none-eabi-size "$elf" | tail -1 |
      awk -v n="$(basename "$elf")" -v p="$allow_f2d" '{printf "OK: %s: no heap, no newlib stdio, no double-precision math%s. text %s B, data %s B, bss %s B\n", n, (p ? " (float->double promotion allowed)" : ""), $1, $2, $3}'
  fi
}

for f in "$@"; do
  case "$f" in
    *.elf) check_elf "$f" ;;
    *) check_lib "$f" ;;
  esac
done
exit $status
