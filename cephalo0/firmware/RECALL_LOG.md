# RECALL_LOG.md

Every place where Cephalo-0 firmware relies on something I remembered instead of reading it from the repo or a datasheet.
No datasheet, reference manual, SDK header or web page was read in this session. Everything here is [recall].
A recall item is not a fact. Each one has a status:

- CHECKED BY TEST: a test would fail if the recalled value were self-inconsistent. This does NOT prove it matches the real part.
- SELF-ONLY: the test uses a model I wrote from the same memory, so it proves the code agrees with itself and nothing more.
- OPEN: nothing in this folder checks it. It is the first thing to confirm on the bench or in the datasheet.

Paths are relative to `/home/user/cephalo-1/cephalo0/firmware`.

## A. Feetech STS / SCS servo protocol

| # | What I recalled | Where it is used | Risk if wrong | Status | How to confirm |
|---|---|---|---|---|---|
| A1 | Packet: `FF FF ID LEN INSTR PARAMS CHK`, LEN = params + 2, CHK = ~(ID+LEN+INSTR+PARAMS) & 0xFF. The repo interface file also tags its own copy of the packet format [recall]. | `include/cx/cx_feetech.h`, `src/cx_feetech.c` | Every servo command fails. | SELF-ONLY (the test servo simulator parses with the same code; tests/golden.h has an independent Python builder, which shares my memory) | One PING on a real STS3215. |
| A2 | Instruction codes: PING 1, READ 2, WRITE 3, REG_WRITE 4, ACTION 5, SYNC_READ 0x82, SYNC_WRITE 0x83. | `cx_feetech.h` enum `FT_INSTR_*` | Wrong instruction, servo ignores it. | SELF-ONLY | PING and READ on the bench. |
| A3 | Status error bits: voltage 1, angle 2, overheat 4, range 8, checksum 16, overload 32, instruction 64. | `FT_ERR_*` | Fault bits misread. Only logged. | OPEN | Datasheet table. |
| A4 | STS register map: ID 5, MODE 33, TORQUE_EN 40, ACC 41, GOAL_POS 42, GOAL_TIME 44, GOAL_SPEED 46, TORQUE_LIMIT 48, LOCK 55, PRESENT_POS 56, PRESENT_SPEED 58, PRESENT_LOAD 60, PRESENT_VOLT 62, PRESENT_TEMP 63, STATUS 65, MOVING 66, PRESENT_CURRENT 69. | `FT_REG_*`; every servo move and every status read | A shifted register moves the wrong thing. The goal write is 6 bytes from 42. | SELF-ONLY | Read 8 bytes from 56 on a real servo. |
| A5 | STS words are little endian, SCS words are big endian (the SCServo SDK "End" flag). | `ft_model_info.big_endian_words`, `ft_word`, `ft_put_word` | SCS0009 positions swapped. | SELF-ONLY | One SCS0009 read. |
| A6 | Status block sign-magnitude: speed bit 15, load bit 10 (mask 0x3FF). | `src/cx_feetech.c:55-56` | Negative speed/load shown wrong. Load is only used for status. | SELF-ONLY | Move a servo both ways and read. |
| A7 | Position counts: STS 4096 per turn, SCS0009 1024 over about 300 degrees. The repo `rev5/arms_actuators.json` says 4096 for the SCS0009. DISCREPANCY, see the document, section 12. | `ft_model_info.counts_per_rev` | The third arm servo is not driven by this firmware, so no move is wrong today. | OPEN | Datasheet. |
| A8 | Speed unit is steps per second, 0 means maximum. | `src/cx_rotor.c:64` (the big-servo token time) | The token is held for the wrong time. It has a 30 ms floor and a 3 s cap, and a timeout releases a stuck move. | SELF-ONLY | Time one real move. |
| A9 | 1 Mbit/s default bus baud. The repo interface file says 1 Mbit/s for the servo buses and the ring. | `hal_uart_open` calls in rotor and flight | Bus silent. | OPEN | Bench. |

## B. Sensors and radio

| # | What I recalled | Where | Risk if wrong | Status |
|---|---|---|---|---|
| B1 | ICM-42688-P class IMU: SPI read = bit 7 set; WHO_AM_I register 0x75 returns 0x47; burst read from 0x1D gives temperature (2), accel (6), gyro (6), big endian. | `src/cx_sensors.c:5-13`, `src/hal_host.c:102` (the mock) | The IMU does not answer. | SELF-ONLY: the mock is mine. |
| B2 | Scales: 132.48 LSB per degC, 25 degC offset; accel 2048 LSB/g (+-16 g); gyro 16.4 LSB per deg/s (+-2000 dps); taken as the reset defaults. | `cx_sensors.c:11-14`, `hal_host.c:110` | Wrong attitude gains. | OPEN. |
| B3 | NOT DONE, and a real problem: the IMU driver writes no configuration. A real ICM-42688 starts with the gyro and accel off (PWR_MGMT0, ODR, filters). On the real part the flight MCU would read zeros and the self-test frozen-IMU check would fail. | `imu_init` | Flight MCU would refuse to arm. | OPEN: write the init sequence from the datasheet. |
| B4 | BMP388 class barometer: I2C address 0x76, chip id register 0x00 returns 0x50, data at 0x04 (3 bytes pressure, 3 bytes temperature, little endian). Raw counts only: no trim coefficients, no compensation, and the sleep mode is not left. | `cx_sensors.c:20-24` | Baro is not usable as an altitude source. It is logged only. | OPEN. |
| B5 | BQ76952 class BMS monitor: I2C address 0x08, stack voltage register 0x34 (0.01 V), current register 0x3A (0.01 A). Real parts use direct commands with other units and a subcommand interface. | `cx_sensors.c:25-31`, `hal_host.c:133-134` | The battery monitor reads wrong. Landing logic depends on it. | OPEN, high consequence. |
| B6 | NTC divider: 10 k pull-up, 10 k NTC to ground, B = 3380 K, 25 degC reference, 12-bit code. | `src/cx_math.c` `cx_ntc_celsius`, `esc_cfg.ntc_beta` | Winding and FET temperature wrong by several degrees. | CHECKED BY TEST for self-consistency (code to temperature to code, 0 to 150 degC within 0.6 degC). |
| B7 | Radio frame CRSF-like: `0xC8, len, type 0x16, 22 bytes = 16 channels x 11 bits, CRC-8 poly 0xD5`. Channel centre 992, range 820 per unit. The real radio and its protocol are not in the repo. | `cx_sensors.c`, `cx_crc.h` | No radio input. | SELF-ONLY. |
| B8 | Catalogue check values of "123456789": CRC-8 poly 0xD5 = 0xBC, CRC-32 (IEEE) = 0xCBF43926, CRC-16/CCITT-FALSE = 0x29B1. | `tests/test_math.c:24-25`, `tests/golden.h` (`GOLDEN_CRC_CHECK`) | A wrong parameter set would agree with itself. | Catalogue values from memory. |

## C. STM32 registers and device facts (UNTESTED ON SILICON)

| # | What I recalled | Where | Status |
|---|---|---|---|
| C1 | Flash and RAM sizes: G474 512 KB / 96 KB (SRAM1 plus SRAM2 contiguous; the repo kicad description says 128 KB total), G431 128 KB / 32 KB, G071 128 KB / 36 KB. | `targets/stm32/*.ld`, `tools/size_table.py` | OPEN. Fit result has a large margin (all images under 7 percent of flash). |
| C2 | Flash page size 2 KB; double-word programming; last pages hold config (250, 251) and log (254) on the G474. | `cx_hal.h:15`, `cx_sys.h`, `hal_stm32.c:52-70` | OPEN. |
| C3 | Peripheral bases and offsets: GPIO base G4 0x48000000, G0 0x50000000, BSRR 0x18, IDR 0x10; RCC 0x40021000, AHB2ENR 0x4C, IOPENR 0x34; IWDG 0x40003000 (KR 0xCCCC / 0x5555 / 0xAAAA); FLASH 0x40022000 (KEYR 0x08, SR 0x10, CR 0x14, keys 0x45670123 / 0xCDEF89AB); TIM1 0x40012C00 (CCR 0x34-0x3C, BDTR 0x44, MOE bit 15, SR 0x10, BIF bit 7). | `targets/stm32/hal_stm32.c` | OPEN. First thing to check on the bench. |
| C4 | Core clocks: G474 and G431 at 170 MHz, G071 at 64 MHz. | `tools/timing_table.py` only; no clock tree code is written | OPEN. |
| C5 | Interrupt entry stack: 104 bytes on M4F with FPU lazy stacking (26 words), 32 bytes on M0+. | `tools/stack_report.py` | ARM architecture rule from memory. |
| C6 | CPACR at 0xE000ED88 bits 20-23 enable the FPU; SysTick registers 0xE000E010/14/18. | `targets/stm32/startup.c`, `hal_stm32.c`, `tests/icount_main.c` | Exercised by QEMU only. |
| C7 | The ESC current loop on silicon must run from the ADC injected end-of-conversion interrupt. Not written. | `targets/stm32/main_esc.c` comment | OPEN. |

## D. QEMU model facts

| # | What I recalled | Where | Status |
|---|---|---|---|
| D1 | mps2-an386 is a Cortex-M4 board; CMSDK UART0 at 0x40004000 (DATA 0, STATE 4 bit 0 = TX full, CTRL 8, BAUDDIV 0x10). | `tests/cxt_qemu.c` | Works (tests print). |
| D2 | Semihosting exit: SYS_EXIT_EXTENDED (0x20) with reason 0x20026 and an exit code. | `tests/cxt_qemu.c` | Works (ctest style exit codes). |
| D3 | `-icount shift=0` makes one instruction one nanosecond of virtual time, SysTick on this board counts at 25 MHz (one tick = 40 instructions). | `tests/icount_main.c` | Self-check: the loop-overhead run subtracts out; numbers repeat between runs. This is an instruction COUNT, not a cycle count. |
| D4 | Cortex-M0+ code (Thumb-1) runs on the QEMU M4 model, because QEMU has no M0+ board in this build. | `cmake/qemu.cmake`, build/qemu-m0 | Instruction counts for the M0+ build are valid as counts of the M0+ binary. Timing on a real M0+ differs. |

## E. Algorithms from memory

| # | What | Where | Status |
|---|---|---|---|
| E1 | Abramowitz and Stegun 4.4.45 asin polynomial, a minimax atan polynomial on [0,1], a sine table by generator. | `src/cx_math.c` | CHECKED BY TEST against libm: max error sin/cos 1.2e-4, asin 7e-5, atan2 2.0e-4 (`tests/test_math.c`). |
| E2 | CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection) for the ring. The repo interface says "CRC-16/CCITT-FALSE" in words only. | `src/cx_crc.c` | An independent Python implementation in `tools/gen_golden.py` (no shared code) agrees on the 8 golden frames in `tests/golden.h` and on the catalogue check value 0x29B1 of "123456789" (also from memory). Both come from the same memory of the parameters. |
| E3 | Mahony filter with integral bias, Madgwick alternative. Standard published forms. | `src/cx_attitude.c` | CHECKED BY TEST on simulated rotation, bias and vibration. |
| E4 | FOC: Clarke, Park, PI with decoupling and cross-coupling feed-forward, SVPWM by min/max injection, gains kp = L w, ki = R w. | `src/cx_esc.c`, `src/cx_ctrl.c` | CHECKED against the simulated motor of `tests/motor_model.h` (mine). |

## F. Unrelated to code but from memory

| # | What | Where |
|---|---|---|
| F1 | "Motor-off park catch below 4 rad/s (A) and 2 rad/s (B)" is read from the repo (`body_spec.json`), not recalled. | tagged [repo] in `cx_sys.c` |
| F2 | Flight FSM thresholds, ESC torque limits, R and L of the motor, friction, lock patterns and servo ids are tagged [assumed], not recall. They are listed in the document, section 13, because an assumed number is a different kind of risk. | |
