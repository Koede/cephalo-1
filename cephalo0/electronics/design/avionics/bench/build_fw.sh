#!/bin/bash
# Cross-compile the kernels for a Cortex-M4F (hard float) and link the QEMU benchmark.  Output: out/bench.elf, out/sizes.txt
set -e
cd "$(dirname "$0")"
mkdir -p out
FLAGS="-mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 -O2 -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti -fno-math-errno -fsingle-precision-constant -fstack-usage -Wall -Wextra -Isrc"
for f in controller foc imu_filter; do arm-none-eabi-g++ $FLAGS -std=c++17 -c src/$f.cpp -o out/$f.o; done
arm-none-eabi-gcc ${FLAGS/-fno-rtti/} -c fw/startup.c -o out/startup.o
arm-none-eabi-g++ $FLAGS -std=c++17 -c fw/bench_main.cpp -o out/bench_main.o
arm-none-eabi-gcc $FLAGS -Wl,--gc-sections -T fw/link.ld -specs=nano.specs -nostartfiles out/startup.o out/bench_main.o out/controller.o out/foc.o out/imu_filter.o -lm -lc -lgcc -Wl,-Map=out/bench.map -o out/bench.elf
{
  echo "# size of each kernel object (text = code + constants, data, bss), arm-none-eabi-size, -O2, Cortex-M4F hard float"
  arm-none-eabi-size out/controller.o out/foc.o out/imu_filter.o
  echo "# whole benchmark image including start-up, newlib-nano libm (sinf, cosf, sqrtf) and the benchmark loop"
  arm-none-eabi-size out/bench.elf
} | tee out/sizes.txt
arm-none-eabi-objdump -d -C out/bench.elf > out/bench.dis
echo built
