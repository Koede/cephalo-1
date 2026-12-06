#!/bin/sh
# clang-tidy over the firmware sources (host configuration) and over the STM32 layer (hal_stm32.c, hw/*.c, startup, main) once per device with its core.  cppcheck is not installed in this environment.
cd "$(dirname "$0")/.." || exit 1
CHECKS='bugprone-*,clang-analyzer-*,cert-*,misc-*,-bugprone-easily-swappable-parameters,-bugprone-reserved-identifier,-cert-dcl37-c,-cert-dcl51-cpp,-misc-no-recursion,-bugprone-narrowing-conversions,-cert-err33-c,-clang-analyzer-security.insecureAPI.DeprecatedOrUnsafeBufferHandling,-misc-include-cleaner,-misc-unused-parameters,-bugprone-assignment-in-if-condition'
clang-tidy -checks="$CHECKS" -warnings-as-errors='' src/*.c -- -std=c11 -DCX_HOST_BUILD=1 -DCX_ROLE_FLIGHT=1 -Iinclude 2>&1 | grep -E "warning:|error:" | sed 's|/home/user/cephalo-1/cephalo0/firmware/||'
for d in "G474 FLIGHT armv7em" "G431 ESC armv7em" "G071 ROTOR armv6m" "G031 SENSOR armv6m"; do
  set -- $d
  clang-tidy -checks="$CHECKS" -warnings-as-errors='' targets/stm32/hal_stm32.c targets/stm32/hw/*.c targets/stm32/startup.c targets/stm32/main_$(echo "$2" | tr 'A-Z' 'a-z').c -- -std=c11 -target "$3-none-eabi" -DCX_DEV_$1=1 -DCX_TARGET_$2=1 -DCX_ROLE_$2=1 \
    $([ "$3" = armv7em ] && echo -DCX_CORTEX_M4=1 || echo -DCX_CORTEX_M0P=1) -Iinclude -Itargets/stm32 2>&1 | grep -E "warning:|error:" | sed 's|/home/user/cephalo-1/cephalo0/firmware/||'
done
