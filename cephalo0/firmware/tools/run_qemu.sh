#!/bin/sh
# usage: tools/run_qemu.sh BUILD_DIR   runs every qtest_* and qicount_* image on qemu-system-arm mps2-an386 with a 120 s timeout each, prints the output and a summary
d=${1:-build/qemu-m4}; rc=0
for e in "$d"/qtest_*.elf; do
  printf '== %s\n' "$(basename "$e")"
  out=$(timeout 120 qemu-system-arm -M mps2-an386 -cpu cortex-m4 -nographic -semihosting-config enable=on,target=native -kernel "$e" 2>&1); st=$?
  printf '%s\n' "$out" | tail -n 4; [ $st -ne 0 ] && rc=1
done
for e in "$d"/qicount_*.elf; do
  printf '== %s\n' "$(basename "$e")"
  timeout 120 qemu-system-arm -M mps2-an386 -cpu cortex-m4 -nographic -icount shift=0 -semihosting-config enable=on,target=native -kernel "$e" 2>&1 | grep -E "ICOUNT|FAIL"
done
exit $rc
