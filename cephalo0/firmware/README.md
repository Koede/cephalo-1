# Cephalo-0 firmware

Firmware (version 0.2.0-sim) for the four microcontrollers of Cephalo-0, one plain C code base that builds for a host computer, for ARM Cortex-M4F and for Cortex-M0+.
It speaks the real wire protocols (RS-485 ring, CAN FD, Feetech serial), runs real control code (field-oriented motor control, attitude filter, flight controller, mode state machine), and is tested against simulated motors, servos and plant.

The full description is in `cephalo0-firmware.md` (section 0 is the v2 summary and ends with the ranked list of untested hardware; sections 1 to 15 are the stage 5 text, with the places v2 superseded marked).
Every number that came from memory or from a public web file is listed in `RECALL_LOG.md`. Every change of a header, a wire format or the stored configuration since 0.1 is in `API_CHANGES.md`.
What the firmware needs from the electronics side is in `hw_interface_changes.json` (it proposes; it does not edit `hw_interface.json`).

**Read this first.** The target images build and link, and the same code passes every test on a QEMU Cortex-M model.
The STM32 hardware layer is now written at register level (clocks, USART with RS-485 driver enable, FDCAN, SPI, I2C, ADC with injected conversions, TIM1 with dead time and break, GPIO, flash, IWDG, interrupt vectors) and is checked against a register-level MODEL of the peripherals that follows ST's own sequences (`tests/regmodel.c`, `tests/test_hw.c`). That proves the sequences, arithmetic and ordering are self-consistent with the public ST files. It does NOT prove silicon: nothing in `targets/stm32/` has run on a chip. Everything there is UNTESTED ON SILICON.

| MCU | Role | Chip | Count | Core |
|---|---|---|---|---|
| Flight | mode state machine, flight controller, attitude, sensors, ring master, steering servos | STM32G474VET6 | 1 | Cortex-M4F |
| ESC | field-oriented control of one rotor motor, CAN FD slave | STM32G431CB | 2 (rotor A and B) | Cortex-M4F |
| Rotor | ring slave, six arm servos on two buses, servo current budget, 12 V eFuse load shedding | STM32G071KB | 2 (one in each rotor) | Cortex-M0+ |
| Sensor board | second IMU, optical flow, range sensor, 1 kHz stream to the flight board on the ring (address 0x31) | STM32G031K8 | 1 | Cortex-M0+ |

## What you need

Used here: gcc 13.3, arm-none-eabi-gcc 13.2.1, cmake 3.28, qemu-system-arm 8.2.2, python 3.13 with matplotlib 3.11, clang-tidy. Four cores.
All commands are run from `/home/user/cephalo-1/cephalo0/firmware`. Times were measured on this 4-core machine from a clean copy of this folder.

## Quick start (host build and all tests, under 10 seconds)

```
cd /home/user/cephalo-1/cephalo0/firmware
cmake -S . -B build/host && cmake --build build/host -j4
ctest --test-dir build/host --output-on-failure        # 16 tests: 10 suites (math proto ctrl esc rotor att fsm flight seq sboard), 4 register-model hardware tests (hw_g474 hw_g431 hw_g071 hw_g031), gen_regs_check, seq_consistency
```

Each suite prints its measured numbers. Run one directly to read them: `build/host/test_esc`.

## Every command

| What | Command | Time | Needs |
|---|---|---|---|
| Host build, shared libraries for the co-simulation | `cmake -S . -B build/host && cmake --build build/host -j4` | 1 s | gcc |
| All tests (the `seq_consistency` test rebuilds a copy of the tree with the rev 6 tables: about 13 s) | `ctest --test-dir build/host --output-on-failure` | 14 s | host build, python3 with numpy, mujoco (optional: the s2_standup import) |
| Tests under AddressSanitizer and UBSan | `cmake -S . -B build/asan -DCX_SANITIZE=ON && cmake --build build/asan -j4 && ctest --test-dir build/asan --output-on-failure` | 2 s | gcc |
| Proof that the sources never call malloc (aborting malloc linked) | `cmake -S . -B build/nomalloc -DCX_NOMALLOC=ON && cmake --build build/nomalloc -j4 && ctest --test-dir build/nomalloc --output-on-failure` | 1 s | gcc |
| Cross images, Cortex-M4F (flight, ESC) | `cmake -S . -B build/m4f -DCMAKE_TOOLCHAIN_FILE=cmake/toolchain-m4f.cmake -DCX_TARGET_BUILD=ON && cmake --build build/m4f -j4` | 1 s | arm-none-eabi-gcc |
| Cross images, Cortex-M0+ (rotor, sensor board) | `cmake -S . -B build/m0plus -DCMAKE_TOOLCHAIN_FILE=cmake/toolchain-m0plus.cmake -DCX_TARGET_BUILD=ON && cmake --build build/m0plus -j4` | 1 s | arm-none-eabi-gcc |
| QEMU test images, firmware compiled for M4F | `cmake -S . -B build/qemu-m4 -DCMAKE_TOOLCHAIN_FILE=cmake/toolchain-m4f.cmake -DCX_QEMU_BUILD=ON && cmake --build build/qemu-m4 -j4` | 5 s | arm-none-eabi-gcc |
| QEMU test images, firmware compiled for M0+ | `cmake -S . -B build/qemu-m0 -DCMAKE_TOOLCHAIN_FILE=cmake/toolchain-m0plus.cmake -DCX_QEMU_BUILD=ON && cmake --build build/qemu-m0 -j4` | 5 s | arm-none-eabi-gcc |
| Run all suites and the instruction counters on QEMU | `tools/run_qemu.sh build/qemu-m4` and `tools/run_qemu.sh build/qemu-m0` | 3 s and 11 s | qemu-system-arm |
| Image size and fit against flash and RAM | `python3 tools/size_table.py` | under 1 s | cross builds |
| Worst-case stack per task, from the compiler call graph | `python3 tools/stack_report.py build/m4f cx_flight flight_task_comm flight_task_imu flight_task_att flight_task_ctrl flight_task_steer flight_task_fsm flight_task_slow flight_init` (ESC: image `cx_esc`, roots `esc_task_fast esc_task_speed esc_task_comm esc_task_telem esc_task_slow esc_init`, same build dir; rotor: `build/m0plus cx_rotor rotor_task_ring rotor_task_fast rotor_task_slow rotor_task_wd rotor_init`) | under 1 s | cross builds |
| Task timing table (instruction counts from QEMU, assumed CPI and clock) | `python3 tools/timing_table.py` | 1 s | both QEMU builds |
| Static analysis: `src/` on the host configuration, then the STM32 layer (`hal_stm32.c`, `hw/*.c`, startup, main) once per device and core | `tools/run_tidy.sh` (prints nothing when clean) | 24 s | clang-tidy |
| State machine and fault matrix pictures and text tables | `python3 tools/fsm_figure.py` writes `figures/fsm_states.png`, `figures/fsm_faults.png`, `figures/fsm_tables.md` | 2 s | gcc, matplotlib |
| Co-simulation demo: boot, self test, arm, deploy arms, spool, lift, hover about 6 s, land, spin down, park | `python3 python/demo_hover.py` writes `figures/cosim_trace.csv` | 41 s | host build |
| Plot of the demo | `python3 tools/trace_figure.py` writes `figures/cosim_hover.png` | 1 s | demo run |
| Co-simulation fault scenarios (determinism, low battery, e-stop, radio loss, ESC silent, slow boot) | `python3 python/test_cosim.py` | about 2 min 45 s | host build |
| Regenerate pin tables from the avionics interface file | `python3 tools/gen_pins.py` | under 1 s | repo |
| Regenerate the sine table | `python3 tools/gen_sintab.py` | under 1 s | none |
| Regenerate the sequence tables (arm sequences, current budget, limits, linkage tables, fault rows) from the plant scripts and the actuator file. `--check` compares with the files on disk; `--physics DIR --actuators FILE --out-dir DIR` regenerates from another revision (rev 6: `--physics ../rev6/phys6 --actuators ../rev6/arms_actuators.json`) | `python3 tools/gen_sequences.py` | 1 s | repo `physics/`, `rev5/` |
| Sequence tables against the plant scripts (swing, spool, park, brake, order of operations, the C conversion functions) and the rev 6 drop-in (copy of the tree, tables regenerated from rev6, build, every host test) | `python3 tests/test_seq_consistency.py` (`--no-dropin` for rev 5 only, 2 s) | 11 s | host build, numpy |
| Fetch the public ST files (CMSIS device headers, HAL and LL sources, pin data) that the register generator reads. Only `vendor/SHA256SUMS` is kept in the repository | `sh tools/fetch_vendor.sh` | 20 s | network access to raw.githubusercontent.com |
| Regenerate the register headers (`targets/stm32/regs/`) and the ST reference constants for the tests (`tests/st_ref_gen.h`). `--check` regenerates in memory, compares, and checks the 154 pin functions of `hw_interface.json` against ST pin data | `python3 tools/gen_regs.py` / `--check` | 1 s | `vendor/` |
| Hardware layer against the register model, one executable per device (`CX_REGMODEL`: the drivers compile unchanged and read and write the model) | `build/host/test_hw_g474` (g431, g071, g031) | 0.1 s each | host build |
| Regenerate protocol golden frames (independent Python implementation) | `python3 tools/gen_golden.py` | under 1 s | none |
| Regenerate the controller v2 vectors (28 cases and 7 stage-angle cases) from `physics/flight2/test_vectors.json` | `python3 tools/gen_vectors.py` | under 1 s | repo `physics/` |

The generators were run again after the last change and left every generated file byte-identical (`gen_pins.py`, `gen_golden.py`, `gen_sintab.py`, `gen_vectors.py`, `gen_sequences.py`, `gen_regs.py`).
The generators read the repo files read-only through relative paths, so run them in place, not from a copy.

## Layout

| Folder | Content |
|---|---|
| `include/cx/` | public headers. `cx_hal.h` is the only hardware interface. `cx_api.h` is the C API of the host shared libraries. |
| `src/` | firmware: protocols (`cx_ring.c`, `cx_feetech.c`, `cx_canproto.c`), control (`cx_esc.c`, `cx_ctrl.c`, `cx_attitude.c`), state machine (`cx_fsm.c`), flight integration (`cx_flight.c`, `cx_seq.c` with the generated `seq_tables_gen.c`, `cx_sensors.c`, `cx_sys.c`), rotor (`cx_rotor.c`), sensor board (`cx_sboard.c`), simulated hardware for host builds (`hal_host.c`), co-simulation API (`cx_api.c`). |
| `targets/stm32/` | `hal_stm32.c` (the `hal_t` implementation), `hw/` (register-level drivers: clock, USART, FDCAN, SPI, I2C, ADC, TIM; `hw_calc.c` is the pure arithmetic), `regs/` (GENERATED register maps, one header per peripheral, a source comment per field), `startup.c` (vector tables), linker scripts, `main` of each image. UNTESTED ON SILICON. |
| `targets/qemu/` | linker script and startup of the QEMU test images. |
| `tests/` | test suites, the simulated motor (`motor_model.h`), the simulated servo (`servo_sim.h`), the register-level peripheral model (`regmodel.c`, `test_hw.c`), the table-versus-plant test (`test_seq_consistency.py`), generated vectors and golden frames, the instruction counter. |
| `cmake/` | host, target and QEMU builds and the two toolchain files. |
| `python/` | `cosim.py` (ctypes harness and stub plant), `demo_hover.py`, `test_cosim.py`. |
| `tools/` | generators, QEMU runner, tidy runner, report scripts. |
| `figures/` | state machine and fault matrix pictures, co-simulation trace and plot. |
| `vendor/` | public ST files fetched by `tools/fetch_vendor.sh` (not committed; `SHA256SUMS` is). |
| `build/` | build outputs of the commands above (ELF and BIN images are in `build/m4f` and `build/m0plus`). Safe to delete. |

## Rules the code follows

Plain C11. No heap, no exceptions, no recursion, no stdlib on the target (the target link has five libc symbols, so a call to malloc or printf is a link error).
Every function that touches hardware takes a `hal_t *`. On the host `hal_t` is a simulated peripheral block. On the target it is empty.
Time is a wrapping 32-bit microsecond counter and every comparison is wrap-safe.
Warnings are errors: `-Wall -Wextra -Wconversion -Wshadow -Werror`.

## Honest limits in one paragraph

Host and QEMU runs prove the logic against models that I wrote (motor, servo, plant, sensors).
They do not prove the chip, the register maps, the timing on silicon, a real servo, a real IMU or a real battery monitor.
The list of what only a bench can show is in `cephalo0-firmware.md`, section 0.9 (ranked) and section 14 (stage 5 text).
