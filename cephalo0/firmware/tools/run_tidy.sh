#!/bin/sh
# clang-tidy over the firmware sources (host configuration).  cppcheck is not installed in this environment.
cd "$(dirname "$0")/.." || exit 1
CHECKS='bugprone-*,clang-analyzer-*,cert-*,misc-*,-bugprone-easily-swappable-parameters,-bugprone-reserved-identifier,-cert-dcl37-c,-cert-dcl51-cpp,-misc-no-recursion,-bugprone-narrowing-conversions,-cert-err33-c,-clang-analyzer-security.insecureAPI.DeprecatedOrUnsafeBufferHandling,-misc-include-cleaner,-misc-unused-parameters,-bugprone-assignment-in-if-condition'
clang-tidy -checks="$CHECKS" -warnings-as-errors='' src/*.c -- -std=c11 -DCX_HOST_BUILD=1 -DCX_ROLE_FLIGHT=1 -Iinclude 2>&1 | grep -E "warning:|error:" | sed 's|/home/user/cephalo-1/cephalo0/firmware/||'
