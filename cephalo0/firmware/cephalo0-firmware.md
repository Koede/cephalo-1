# Cephalo-0 firmware

Date: 2026-12-06. Folder: `/home/user/cephalo-1/cephalo0/firmware`. Run commands: `README.md`. Every recalled fact: `RECALL_LOG.md`.

Tags used for every number: [CAD], [calc], [repo file], [datasheet], [web], [recall], [assumed], [sim].
No datasheet was read, so there is no [datasheet] number in this document. [web] numbers (v2) come from public ST files and pages and are listed in `RECALL_LOG.md`.
[sim] means a number measured on a model that I wrote. It is not a measurement of Cephalo-0 hardware.

## 0. Firmware v2 (0.2.0-sim, 2026-12-06)

This section is the current state. Sections 1 to 15 below are the stage 5 text (firmware 0.1); where they disagree with this section, this section wins. The table in 0.8 says which old problem and decision is changed. Provenance tags as before; [web] now exists: public files of ST (CMSIS device headers, HAL and LL sources, pin data) and a few public pages and open-source drivers, listed in `RECALL_LOG.md`. No datasheet or reference manual PDF was read (the documentation hosts were blocked). Every change of a header, a wire format or the stored configuration is in `API_CHANGES.md`; what the firmware needs from the electronics side is in `hw_interface_changes.json`.

### 0.1 What v2 is

| Part | State |
|---|---|
| Controller v2 | float32 C port of `physics/flight2/controller.py` (spec version 2): 28 vectors and 7 stage-angle cases agree (worst speed error 0.00004 rad/s, worst stage angle error 0.00007 rad, tolerance 2e-4). Integral gains are rows of a table (`CTRL_GAINS`: REF 0.25 / 0.1, INTEG 0.5 / 0.2). Per-axis slide masses 695 g (X) and 606 g (Y) over 5.26 kg give kcg 0.13217 / 0.11515, equal to the reference file. The steering output is a centre-of-gravity shift; `ctrl_stage_angles` turns it into the two stage-servo angles |
| Sequences | generated from the plant, not written by hand: `tools/gen_sequences.py` reads `physics/seq.py`, `s3_deploy.py`, `s2_standup.py`, `s7_faults.py`, `plant.py`, `fwtables.py` and `rev5/arms_actuators.json` and writes `seq_tables_gen.[ch]` (four sequences, 19 / 21 / 19 / 19 steps, limits, linkage tables, fault rows). Engine `src/cx_seq.c`: groups of steps run together while the rotor board's current budget allows; every guard and monitor of the tables is exercised (145 checks, stub plant) |
| Current budget | replaces the one-big-servo-at-a-time rule: servos that move together hold their STALL current; the sum per rotor board may not exceed 11,000 mA [calc: ring side 4.8 A / 0.436 A per A = 11.0 A, see `ROTOR_BUDGET_MA`]. Deploy peak in the test: 6.9 A (A) and 5.4 A (B). Deploy 12.0 s against 13.4 s serialised; stand-up 12.1 s at 11 A, 7.5 s at 14 A [sim] |
| Defects | D1 winding NTC flag and pin request; D2 park solenoid held for the whole propeller flight, park lock B servo, `PARK_x` read as inputs; D3 SCS0009 scale behind one constant (default the web value 1024 per 300 deg); D4 ESC-link-lost policy table (KILL default, LAND selectable); D5 ring seq byte, SERVO_TORQUE, cached SERVO_READ (listed in `hw_interface_changes.json`); D6 per-axis slide masses |
| Sensor board | new fourth MCU firmware (STM32G031K8, ring address 0x31): second IMU, optical flow, range sensor, SENSOR_STREAM every millisecond (43 byte payload with a seq byte, 49 byte frame = 49 percent of the 1 Mbit/s link); 53 checks |
| Steering | read-back of one slide servo per 10 ms tick; tracking error above 5 deg for 0.3 s sets `steer_track_bad`; no fault action (decision) |
| CG trim | estimator behind a flag (`cg_trim_on`, off by default): with a 2 mm CG error the idealised stub plant drifts 2.74 m with the reference gains, 1.58 m with the INTEG row, and after the learned trim (1.5 mm, -1.1 mm) the second flight drifts 0.157 m [sim, idealised plant] |
| STM32 hardware layer | register level for clocks, USART with RS-485 driver enable, FDCAN, SPI, I2C, ADC (injected, TIM1 triggered), TIM1 complementary PWM with dead time and break, GPIO, flash, IWDG and the vector tables of the four devices. Register headers are generated from ST's CMSIS headers with a source comment per field (`targets/stm32/regs/`, `tools/gen_regs.py --check`); fields without a public source are left out. UNTESTED ON SILICON |

### 0.2 Lift ramp that v2 uses

The ramp of `controller_spec.md` version 2, not the v1 ramp: `CAL_T` 1 s at rest, then the spool ramps the speed command from `SC_START` 0.12 (200 rpm) to `SC_SPOOL` 0.88 of hover speed over `T_SPOOL` 7 s, then LIFT raises it by `LIFT_RATE` 0.02 per second until the range sensor reads more than `LIFT_DETECT` 0.03 m, then the height command ramps at `Z_RAMP` 0.25 m/s. Arithmetic [calc]: SPOOL to LIFT at 8 s, sc reaches 1.0 six seconds later, lift-off about 14 s and 0.5 m about 16 s after the takeoff command. The co-simulation demo (T_SPOOL shortened to 2.5 s, as `demo_hover.py` says) needs 11.2 s from the end of the spool to 0.5 m because the stub plant's hover speed is 2 percent above the controller's reference (1658 against 1625 rpm for A); with the real 7 s spool that is about 19 s after the takeoff command [calc from sim]. The v1 text (P8 below) said about 18 s.

### 0.3 Sequences against the plant

`tests/test_seq_consistency.py` (ctest `seq_consistency`, 11 s, 206 checks) runs the real functions of `physics/seq.py` (`swing_coordinated`, `swing_multi`, `spool`, `park`) and of `s2_standup.py` (`prepare`, `stand_up`, `sit_down`) against a recording fake of the scenario runner and compares what they command with the table rows: crank goals (counts), crank and winch speeds, winch slack, hold times, arrival tolerance, spool ramp rate, torque limit, tolerance and time-out, park creep and fast speeds, release and cut angles, brake torque and stop level, the order of the operations of `deploy()` and `ret()` (read with ast), and the selector goals. It loads the firmware's own conversion functions from the shared library and compares them with `fwtables.py`. Six deliberately damaged copies of the generator (slack, crank speed, park cut angle, selector goal, over-centre angle, a missing step) each fail it.

A regenerated rev 6 table drops in: `gen_sequences.py --physics rev6/phys6 --actuators rev6/arms_actuators.json` writes a table in which the A propeller swing moves from -60.0 to -63.2 deg and the A leg swing from -134.0 to -134.5 deg (canted exit hinge). The test copies the firmware tree, puts that table in, builds it with warnings as errors, and runs every host test: 14 of 14 pass. Two things had to change to make that possible: the generator takes the leg swing from `fwtables.py` when `s2_standup.py` computes it (rev 6 imports it from `rev6_joints`), and `tests/test_seq.c` derives its final positions from the table constants instead of the rev 5 numbers.

### 0.4 Findings of the new tests

1. `hal_stm32.c` `inst_from_fn` parsed `USARTn` one character off, so every USART open failed (`g_hal_init_fail` bit 2). Nothing before the register model could have shown it. Fixed.
2. The flash was never locked again after an erase or a write. Fixed (relock added; the model checks key, PG and double-programming rules).
3. `SQ_MM_PER_COUNT` was 0.0153 (rounded in `rev5/arms_actuators.json`); the exact value is the spool radius times 2 pi / 4096 = 0.01533981. The rounded value put the winch 6 counts (0.5 deg, 0.09 mm of cord) off at the end of the A leg swing, a third of the 0.2 mm slack. Found by comparing the C function with the plant formula. Fixed.
4. The IMU was never switched on in 0.1 (a real ICM-42688 returns zeros until `PWR_MGMT0` is written). Fixed; SELF-ONLY (the mock keeps a register file).
5. 0.1 wrote to `PARK_x_OUT`, which the interface file lists as inputs. The firmware now drives `EN_SOL` and `EN_LOCKB` and reads the four `PARK_x` inputs.
6. The soft square root returned NaN for infinity. Fixed (19 checks).
7. Under AddressSanitizer and UBSan `cx_seq.c` and the new hardware tests failed `-Wconversion -Werror` (a shift of a promoted `uint8_t`, a dead-time macro result): found by the final regression, fixed.
8. The QEMU test images used the generic start-up file that the device-specific vector table replaced: they have their own `targets/qemu/startup.c` again.

Not a bug but a difference from the plant that the consistency test made visible: `seq.park` approaches the index at 1.0 rad/s, creeps at 0.3 rad/s inside 25 deg, keeps the pin pulled until the rotor is within 8 deg of the index, and cuts the torque 0.15 deg before it. The firmware keeps only the creep speed (0.3 rad/s) and the cut angle (0.15 deg, equal to the plant, checked): the ESC creeps from wherever it is, and the flight board lets the pin go when the PARK step starts. The flight board cannot do better today because `angle14` in the ESC telemetry is the angle per ELECTRICAL turn (14 pole pairs), not the mechanical angle, so it cannot tell "within 8 deg of the index". The table row still carries fast speed and release angle. A mechanical-angle field in the ESC telemetry would close this (decision). The park torque limit is 0.47 N m [assumed] against the plant's cap of 1.0 N m.

### 0.5 Hardware layer and what its tests prove

`tests/regmodel.c` is a register-level model of the peripherals (RCC with clock gates and PLL ordering, flash with 2 KB pages and its programming rules, GPIO, USART with 8-deep FIFOs and overrun, SPI, I2C slaves with register files, ADC for the G4 and G0 with the ADEN quirk, TIM with MOE and break, FDCAN with message RAM, NVIC, SysTick, IWDG). The drivers compile UNCHANGED against it (`CX_REGMODEL` redirects `RD32` and `WR32`); every rule the driver breaks is counted in `cxm.violations`. `tests/test_hw.c` runs on all four devices: G474 1,208, G431 986, G071 953, G031 904 checks, 0 violations, 0 wrong pin configurations. The tests were mutation-checked (damaged drivers fail them) and the PLL, flash-latency, boost-mode, dead-time and message-RAM constants come from ST's own LL and HAL sources. Everything tested is the sequence, the arithmetic and the ordering. Not modelled: SPI, I2C and CAN timing on the wire, electrical behaviour, errata, and the software-loop delays (regulator start-up, the 1 us wait before the last HPRE step: `delay_cycles` does not advance model time). The model is not silicon.

Clock and CAN numbers [calc]: G474 and G431 at 170 MHz from an 8 MHz crystal [assumed] (M 2, N 85, R 2); G071 and G031 at 64 MHz from HSI16. FDCAN kernel clock = PLLQ = 85 MHz: 1 Mbit/s nominal is exact, 4 Mbit/s data cannot be (21 time quanta = 4.0476 Mbit/s, +1.19 percent), 5 Mbit/s is exact; 160 MHz would make 1 and 4 Mbit/s exact. Dead time DTG 85 = 500 ns [assumed]. ESC current samples: IA and IC on ADC1, IB and VBUS on ADC2, injected, triggered by TIM1 TRGO2; the winding NTC (when the board has one) on PB14 = ADC1_IN5.

### 0.6 Regression, 2026-12-06

| Check | Result |
|---|---|
| Host ctest | 16 of 16: ten suites (math 19, proto 300,589, ctrl 147, esc 67, rotor 126, att 13, fsm 1,249, flight 93, seq 145, sboard 53 = 302,501 checks), four hardware-model tests (4,051 checks), `gen_regs_check`, `seq_consistency` (206 checks) |
| AddressSanitizer + UBSan, no recovery | 15 of 15 (the consistency test needs python to load the shared library and is not registered under the sanitizers) |
| Aborting malloc linked | 16 of 16: the sources never allocate |
| QEMU, firmware compiled for Cortex-M4F and for Cortex-M0+ | 10 of 10 suites on each, 302,501 checks each, 0 failed |
| Cross images, `-Wall -Wextra -Wconversion -Wshadow -Werror` | flight 44,076 B flash (8.4 percent), ESC 14,188 B (10.8), rotor 14,664 B (11.2), sensor 14,164 B (21.6, 27.0 percent of its 8 KB RAM); no warnings |
| Worst stack per task | flight 728 B (`flight_task_fsm` through the log dump), ESC 412 B, rotor 376 B, sensor 288 B; with the interrupt frame 832 / 516 / 408 / 320 B. Library helpers (`__aeabi_ldivmod`, the soft float routines) are not in the call-graph numbers |
| clang-tidy | 0 warnings: `src/` on the host configuration, and the STM32 layer once per device and core (all four) |
| Generators | `gen_pins`, `gen_golden`, `gen_sintab`, `gen_vectors`, `gen_sequences`, `gen_regs` leave every generated file byte-identical |
| Co-simulation (`python/test_cosim.py`) | 6 scenarios, 0 failed: determinism, low battery lands, e-stop kills in 3.35 ms, radio loss lands after 0.493 s, ESC A silent kills after 23.4 ms (bound 35 ms), slow boot is not a kill. Demo: hovers about 6 s at 0.97 m and lands |
| Instruction counts (QEMU, host HAL, instructions only) | flight: control task 1,212 per call (14.3 us at CPI 2.0, 170 MHz), whole periodic load 3.9 percent; ESC fast task 485 (5.7 percent of a 10 kHz period); rotor 20.4 percent of the M0+ at 64 MHz; sensor board 17.4 percent (the IMU task, 4,883 instructions per millisecond). Real register access, wait states, interrupt entry and wire time are not in these numbers |

### 0.7 Decisions for Forest (recommended option is built)

| ID | Question | Built as | Alternative |
|---|---|---|---|
| D1 | Which ESC pin carries the winding NTC | flag off; PB14 (ADC1_IN5) requested, PB15 (ADC2_IN15) as the alternative; both free on the G431 per ST pin data | drop winding protection |
| D2 | Park solenoid hold: how long, what current | held continuously from pins-out to park | pull-in pulse and PWM hold: needs the coil data and a timer pin |
| D3 | SCS0009 scale | 1024 over 300 deg (manufacturer documentation found on the web) | 4096 per turn (repo file): `-DCX_SCS0009_RES=0` |
| D4 | ESC link lost in flight | KILL | LAND (`esc_loss_row` 1) |
| D5 | Ring protocol additions into `hw_interface.json` | listed in `hw_interface_changes.json` | drop the seq byte and lose duplicate protection |
| D6 | Slide masses | per-axis 695 / 606 g | |
| D9 | Current budget instead of one big servo at a time | 11.0 A | the old rule is the budget 4.2 A; a higher budget needs the ring rating |
| D10 | Which gain row | REF (the reference file) | INTEG (better on the 2 mm case only) |
| D11 | Brake in HOLD_FAULT, including F2 | brake | coast |
| D12 | Steering read-back error: log only | log only | abort when a slide is stuck |
| D13 | CAN FD data rate and clock | 170 MHz, 4.048 Mbit/s data | 5 Mbit/s exact at 170 MHz, or 160 MHz with 1 and 4 Mbit/s exact |
| D14 | Mechanical angle in the ESC telemetry (park pin release near the index) | not present | add a field |

### 0.8 What changed in the stage 5 problem and decision lists below

P1 (images do not run on a chip): the register-level layer is written and model-tested, still not on silicon. P2 (sensors): the IMU is configured; the barometer raw counts and the BMS register map (B4, B5) are unchanged. P3 and D1: flag and pin request, see 0.7. P4 and D4: policy table. P8: 0.2. P9 and D6: per-axis masses. P10: the sensor board firmware exists; the compute link does not. P11, P12 and D5: seq byte kept, listed for the interface file. P14: the read-back is implemented, with no fault action. D2: held continuously, hold current unknown. D3: web value default. D7 (third arm servo role): it is the selector of the bolts and is driven by the sequences. D8: see 0.2.

### 0.9 Untested hardware / unproven

Only a bench or a real chip can show these. Ranked, highest consequence first.

1. Nothing has run on silicon. The register model checks that the sequences, arithmetic and ordering follow ST's public sources; it is not the chip, and the model's own rules are my reading of those sources.
2. The ESC current loop on a real inverter: the ADC trigger point inside the PWM period and the sample time [assumed], dead time 500 ns [assumed], shunt offsets, encoder alignment (`enc_offset_counts` 0, no alignment routine), real R and L, whether the 500 Hz current-loop bandwidth is right. The AS5047P frame and `angle14` per electrical turn are [recall].
3. FAULT_N and the TIM1 hardware break: real break behaviour, the 10 k pull-down, the polarity (the model proves the firmware's handling of break, not the board).
4. Servo side: homes (crank 2400, winch 300, selector 256 counts), servo ids, lock-bit mapping, the register scaling (speed counts per second, ACC in 100 counts per second squared, torque permille) are [assumed] or [recall]; the SCS0009 scale is a conflict between the repo and the web (D3). The arm tables, the winch follow rate (50 Hz here against 100 Hz in the plant) and the joint-at-stop checks of the plant (not sensed by the firmware) were not tested against the mechanism.
5. The park mechanism: solenoid hold current and heating, the lock servo pulse widths [assumed], `PARK_x` polarity, the missing mechanical-angle telemetry (0.4), coast against brake in the HOLD states, the 0.47 N m park torque.
6. Plant fidelity: the controller, the sequences, the CG trim and the steering were tested only against stub plants (vertical motion, an idealised CG error plant). At a 3 mm CG error the idealised stub is more pessimistic than the full model reported by the physics engineer; the trim result (0.157 m) is not a flight prediction.
7. Sensor board: the vendor start-up tables of the flow sensor (about 60 writes) and the range sensor (about 90) are not in the firmware and the flow sensor's inter-read delays are not in the HAL, so flow and range values mean nothing on a real part; flow axes and constants are [assumed]; the range-ready polarity is [assumed]; the barometer and the battery monitor (B4, B5) are still raw or guessed.
8. Flash: the G474 page size is 2 KB in dual-bank mode and 4 KB in single-bank mode (option byte; ST HAL), double-word programming, the new relock, the config and log page placement, a write during a bus collapse.
9. Clocks: the 8 MHz crystal is [assumed]; HSI16 accuracy on the G0 boards (about 1 percent) against the 1 Mbit/s ring; FDCAN data rate error 1.19 percent at 85 MHz; the regulator start-up and PLL lock waits are software loops that the model does not time.
10. Buses: USART driver-enable timing [assumed] (hardware DE only on the `_DE` pins: flight SENS UART5, sensor board LINK USART1; software DE elsewhere), the ring through the slip rings (reply within 200 us, bit errors), I2C timing equations [recall], the FDCAN transmitter delay compensation rule [assumed], SPI, I2C and CAN are polled and interrupt-free apart from the ESC loop and the USART ring buffers, no DMA is used, the TIM4 encoder mode is unused.
11. Interrupt vectors: the vector table is generated from ST's IRQ list; the slots are not host-tested; the independent watchdog is off by default (`CX_IWDG_START`, set only for the ESC), so a hung firmware is caught only by the external watchdog; BOR and POR are indistinguishable in `hal_reset_cause`.
12. The G031K8 pin 23 is 'PA12 [PA10]': the firmware never writes the SYSCFG remap bits and assumes their reset value (hw_interface_changes.json SB2); the G071 RAM is 36 KB in the linker script and 32 KB in the CMSIS header; LPUART exists only on the G4.
13. Timing: CPI, flash wait states, interrupt latency; the instruction counts exclude register access and wire time.


---

The sections below are the stage 5 text (firmware 0.1). Section 0 supersedes them where they differ (0.8 lists the changes).

## 1. Status in one page

Cephalo-0 has three microcontroller roles. The firmware for all three is written as one plain C11 code base (about 5,200 lines with tests and tools): Flight (STM32G474), ESC (STM32G431, two units), Rotor (STM32G071, two units).
It builds for a host computer, for Cortex-M4F and for Cortex-M0+. It speaks the real wire protocols and runs real control code. It follows the rule: real constraints, real protocols, firmware that would run on the MCU, no script that rotates CAD parts.

What passes:

| Check | Result |
|---|---|
| Host test suites (math, proto, ctrl, esc, rotor, att, fsm, flight) | 8 of 8 pass, 302,159 checks [sim] |
| Same suites under AddressSanitizer and UBSan, no recovery | 8 of 8 pass |
| Same suites with an aborting malloc linked in | 8 of 8 pass: the sources never allocate |
| Same suites compiled for Cortex-M4F and for Cortex-M0+, run on QEMU | 8 of 8 pass on each |
| Cross images with `-Wall -Wextra -Wconversion -Wshadow -Werror -fstack-usage` | flight 21,604 B, ESC 8,004 B, rotor 7,040 B of flash; no warnings |
| clang-tidy (bugprone, cert, clang-analyzer, misc) | 0 warnings after fixes |
| Co-simulation, five MCU instances at real task rates, stub plant | 13 of 13 checks pass; demo hovers about 6 s and lands |

**Biggest problem.** The images do not run on a chip. The STM32 hardware layer is a stub except GPIO, SysTick, watchdog, flash and TIM1 duty/break flags. ADC, USART, FDCAN, SPI, I2C, clock tree and interrupts are not written (`targets/stm32/hal_stm32.c`, UNTESTED ON SILICON). On a real ESC board today the encoder read returns an error flag, so the ESC would latch a fault. Everything that passes, passes against my own simulated peripherals.

Second problem. The sensor drivers are thin and probably wrong for real parts: the IMU is never configured (a real ICM-42688 starts asleep), the barometer returns raw counts, the battery monitor register map is guessed (section 12).

Third. When an ESC link is lost in flight the matrix says KILL, because an ESC that hears no command for 20 ms coasts anyway. That is a fall. There is no good action, only a choice (decision D4).

## 2. What each test level proves

| Level | What runs | Proves | Does not prove |
|---|---|---|---|
| Host suites, gcc 13 at -O0, simulated HAL | the same `src/*.c` as the target | logic, protocol, control against my models | anything about the chip, optimisation, real timing |
| ASAN and UBSAN, no recovery | same | no memory error, no signed overflow, no bad shift on these inputs | other inputs |
| Aborting malloc | same | no allocation on these paths | static proof (the target link gives that) |
| Target link, `-nostdlib` with five libc symbols (`memcpy memmove memset memcmp strlen`) | the three images | a call to malloc, printf or any libc service is a link error | |
| QEMU mps2-an386, firmware compiled for M4F (`-Os`) and for M0+ (`-mcpu=cortex-m0plus`) | same suites, the real compiled code | no host-only assumption (int width, endianness, FPU, alignment); instruction counts | cycles, wait states, real peripherals. QEMU has no M0+ board here, so M0+ code runs on the M4 model |
| Co-simulation (Python ctypes, five instances) | flight, ESC A and B, rotor A and B as shared libraries on real wire frames | the roles work together: CAN, ring, Feetech, kill chain, FSM | the plant is a stub (vertical motion only, section 11) |
| Cross images | build and link | size, stack, warnings | that they run |

Models I wrote and the fidelity of each:

| Model | Fidelity | Where |
|---|---|---|
| ESC motor | permanent-magnet motor in the dq frame, one-tick voltage delay, averaged inverter, aero load kQ w^2, R 0.0425 ohm and L 60 uH [assumed], Ke 0.0525 V s/rad [repo body2/body_spec.json motor]. No dead time, ripple, cogging, saturation. Angle accumulated in double precision. | `tests/motor_model.h` |
| Feetech servo | answers my recalled protocol, slews position at the commanded speed. No load, no backlash, no real timing. | `tests/servo_sim.h`, `python/cosim.py` |
| Wire | byte pipe with a per-byte corruption and drop rate, paced at the baud rate | `tests/sim_wire.h` |
| Sensors | IMU, baro, BMS, flow, range mocks with deterministic dither; the battery is a constant 33 V (no sag) | `src/hal_host.c`, `python/cosim.py` |
| Body | vertical motion only, thrust = kT (wA^2 + wB^2) tuned so hover speeds carry 5.26 kg [calc]. No attitude dynamics, ground effect, drag. | `python/cosim.py` |

## 3. Architecture

### 3.1 Roles and links

```
 radio (UART) ---+
 IMU (SPI)    ---+
 baro, BMS (I2C)-+--> FLIGHT  STM32G474 --- Feetech bus (half duplex) ---> steering servos id 1, 2
 sensor board ---+        |  |  |
 (UART5, firmware         |  |  +-- GPIO: MOTOR_EN_REQ, KILL_REQ, WD_KICK out; ESTOP_OK, ARMSW_OK in
  not written)            |  |       FAULT_N to both ESCs (hardware break)
                CAN FD A  |  |  CAN FD B
              ESC A G431 -+  +- ESC B G431        one bus per ESC, 1 Mbit/s nominal, 4 Mbit/s data [repo hw_interface.json]
                          |  |
                 ring A   |  |  ring B           RS-485 through slip rings, 1 Mbit/s, 8N1
              ROTOR A G071   ROTOR B G071        each: 2 Feetech buses (3 servos each), 4 eFuses, 6 lock inputs
```

| Role | Chip | Core | Instances | Entry point | Main loop on target |
|---|---|---|---|---|---|
| Flight | STM32G474VET6 | M4F | 1 | `flight_init`, `flight_step` | `for (;;) flight_step(&f, 0)` |
| ESC | STM32G431CB | M4F | 2 (node 16 = rotor A, 17 = rotor B) | `esc_init`, `esc_step` | `esc_step(&e, 0)`; the FOC task must move to the ADC interrupt on silicon (not written) |
| Rotor | STM32G071KB | M0+ | 2 (ring address 33 = A, 34 = B) | `rotor_init`, `rotor_step` | `rotor_step(&r, 0)` |

Chip names and roles are from `electronics/design/avionics/hw_interface.json` [repo].

### 3.2 Code rules

Plain C11. No heap, no exceptions, no recursion (clang-tidy `misc-no-recursion` finds none), no stdlib on the target. Caller owns all memory: each role is one struct whose first member is `hal_t hal`.
Every function that touches hardware takes `hal_t *h`. On the host `hal_t` is a full simulated peripheral block (`CX_HOST_BUILD`). On the target it is one dummy byte, and the same function names are register code (`targets/stm32/hal_stm32.c`).
Time is a wrapping 32-bit microsecond counter. All comparisons use `(int32_t)(now - t)`.
Scheduler (`include/cx/cx_sched.h`): a table of tasks with a period; a task that is more than one period late is skipped and counted, not run in a burst. On the host `*_step(dt)` advances simulated time and runs due tasks in table order, so a run is deterministic.
Generated, never typed by hand: pin tables from `hw_interface.json` (`tools/gen_pins.py`), arm hinge and cord tables from the rev 5 CAD scripts (`tools/gen_arm_tables.py`), controller vectors (`tools/gen_vectors.py`), protocol golden frames by an independent Python implementation (`tools/gen_golden.py`).

### 3.3 Tasks per role

| Role | Task | Period | Does |
|---|---|---|---|
| Flight | comm | 250 us | CAN receive (one bus per ESC), ring master poll, arm sequencer sends, sensor board stream, radio |
| | imu | 500 us (2 kHz) | SPI burst read, frozen-sample check |
| | att | 1 ms | attitude filter, watchdog kick (1 kHz) |
| | ctrl | 2 ms (500 Hz) | controller, two CAN command frames |
| | steer | 10 ms (100 Hz) | SYNC_WRITE of two goal positions |
| | fsm | 10 ms | self test, faults, guards, arm sequencer, state entry actions |
| | slow | 20 ms | BMS read and pack voltage filter (time constant 0.2 s), bus voltage, baro read, ring STATUS poll (50 Hz) |
| ESC | foc | 100 us (10 kHz; 20 kHz is a config value) | sample, angle, Clarke/Park, PI, SVPWM |
| | speed | 500 us (2 kHz) | speed estimate and speed PI |
| | comm_rx | 100 us | CAN receive, command watchdog |
| | telem | 2 ms (500 Hz) | telemetry frame |
| | slow | 1 ms | NTC, 12 V rail, derating |
| Rotor | ring | 50 us | ring slave poll, servo bus poll |
| | fast | 100 us | VIN, eFuse faults, load shedding |
| | slow | 1 ms | lock debounce, servo bus scheduling, token release |
| | wd | 10 ms | watchdog, ring-loss policy |

Rates follow `hw_interface.json loop_rates` [repo]. The interface file asks for a 20 kHz ESC current loop with a 10 kHz minimum; the default here is 10 kHz (section 7).

## 4. Mode state machine (flight MCU)

Code: `src/cx_fsm.c` (table `TRANS`). Picture: `figures/fsm_states.png`, drawn by `tools/fsm_figure.py` from the compiled table. Text tables: `figures/fsm_tables.md`.

![state machine](figures/fsm_states.png)

16 states, 20 events, 320 cells. Every cell is a target state, ignored (X_IGN) or refused with a reason (X_REJ). There is no undefined cell. The test walks all 320 (`tests/test_fsm.c`): 73 moves, 174 ignored, 73 refused, 0 undefined.

### 4.1 States

| State | Meaning | Entry action (`enter_state` in `src/cx_flight.c`) |
|---|---|---|
| BOOT | start, self test running (300 ms to 3 s) | all outputs low |
| DISARMED | self test passed, waiting | eFuses off through the ring |
| BALL | ball mode, arms stowed and locked | MOTOR_EN low, eFuses on (mask 0x0F), steering by radio sticks |
| DEPLOY_PROP | arms moving to propeller | build and start both arm sequences, locks released |
| PROP_READY | arms deployed and locked | expected lock pattern = PROP |
| PROP_SPOOL | rotors spooling, controller in its spool phase | controller init, park pins retracted, compute enable high, MOTOR_EN high |
| PROP_FLY | flying | controller in lift and fly |
| PROP_LAND | landing ramp | controller in land mode |
| SPINDOWN | rotors braking to the catch speed | brake command |
| PARK | creeping to the index, pin extends | park pins released, ESC mode park creep |
| STOW_PROP | arms moving back to stowed | arm sequence reversed |
| DEPLOY_LEGS | arms moving to legs | arm sequence to legs |
| LEGS | legs deployed | expected lock pattern = LEGS |
| STOW_LEGS | arms moving back | arm sequence reversed |
| HOLD_FAULT | ground fault, sequences stopped, waiting for ACK or DISARM | sequences aborted |
| KILLED | terminal until power cycle | KILL_REQ high, MOTOR_EN low, log written to flash |

### 4.2 Moves

Every other cell is ignored or refused. This table is generated from the compiled table.

| state | moves (event, then new state) | refused with a reason | ignored |
|---|---|---|---|
| BOOT | CMD_KILL to KILLED; SELFTEST_OK to DISARMED; SELFTEST_FAIL to KILLED; FAULT_LAND to KILLED; FAULT_HOLD to KILLED; FAULT_KILL to KILLED | CMD_ARM; CMD_DISARM; CMD_PROP; CMD_TAKEOFF; CMD_LAND; CMD_STOW; CMD_LEGS | 7 |
| DISARMED | CMD_ARM to BALL; CMD_KILL to KILLED; FAULT_KILL to KILLED | CMD_PROP; CMD_TAKEOFF; CMD_LAND; CMD_STOW; CMD_LEGS | 12 |
| BALL | CMD_DISARM to DISARMED; CMD_PROP to DEPLOY_PROP; CMD_LEGS to DEPLOY_LEGS; CMD_KILL to KILLED; FAULT_LAND to HOLD_FAULT; FAULT_HOLD to HOLD_FAULT; FAULT_KILL to KILLED | CMD_TAKEOFF; CMD_LAND | 11 |
| DEPLOY_PROP | CMD_STOW to STOW_PROP; CMD_KILL to KILLED; STEP_DONE to PROP_READY; FAULT_LAND to HOLD_FAULT; FAULT_HOLD to HOLD_FAULT; FAULT_KILL to KILLED | CMD_DISARM; CMD_TAKEOFF; CMD_LAND; CMD_LEGS | 10 |
| PROP_READY | CMD_TAKEOFF to PROP_SPOOL; CMD_STOW to STOW_PROP; CMD_KILL to KILLED; FAULT_LAND to HOLD_FAULT; FAULT_HOLD to HOLD_FAULT; FAULT_KILL to KILLED | CMD_DISARM; CMD_LEGS | 12 |
| PROP_SPOOL | CMD_LAND to SPINDOWN; CMD_KILL to KILLED; SPOOL_READY to PROP_FLY; FAULT_LAND to SPINDOWN; FAULT_HOLD to SPINDOWN; FAULT_KILL to KILLED | CMD_DISARM; CMD_PROP; CMD_STOW; CMD_LEGS | 10 |
| PROP_FLY | CMD_LAND to PROP_LAND; CMD_KILL to KILLED; FAULT_LAND to PROP_LAND; FAULT_HOLD to PROP_LAND; FAULT_KILL to KILLED | CMD_DISARM; CMD_PROP; CMD_STOW; CMD_LEGS | 11 |
| PROP_LAND | CMD_KILL to KILLED; TOUCHDOWN to SPINDOWN; FAULT_KILL to KILLED | CMD_DISARM; CMD_PROP; CMD_STOW; CMD_LEGS | 13 |
| SPINDOWN | CMD_KILL to KILLED; SPUN_DOWN to PARK; FAULT_KILL to KILLED | CMD_DISARM; CMD_PROP; CMD_TAKEOFF; CMD_STOW; CMD_LEGS | 12 |
| PARK | CMD_KILL to KILLED; PARKED to PROP_READY; FAULT_KILL to KILLED | CMD_DISARM; CMD_PROP; CMD_TAKEOFF; CMD_STOW; CMD_LEGS | 12 |
| STOW_PROP | CMD_KILL to KILLED; STOWED to BALL; FAULT_LAND to HOLD_FAULT; FAULT_HOLD to HOLD_FAULT; FAULT_KILL to KILLED | CMD_DISARM; CMD_PROP; CMD_TAKEOFF; CMD_LAND; CMD_LEGS | 10 |
| DEPLOY_LEGS | CMD_STOW to STOW_LEGS; CMD_KILL to KILLED; STEP_DONE to LEGS; FAULT_LAND to HOLD_FAULT; FAULT_HOLD to HOLD_FAULT; FAULT_KILL to KILLED | CMD_DISARM; CMD_PROP; CMD_TAKEOFF; CMD_LAND | 10 |
| LEGS | CMD_STOW to STOW_LEGS; CMD_KILL to KILLED; FAULT_LAND to HOLD_FAULT; FAULT_HOLD to HOLD_FAULT; FAULT_KILL to KILLED | CMD_DISARM; CMD_PROP; CMD_TAKEOFF; CMD_LAND | 11 |
| STOW_LEGS | CMD_KILL to KILLED; STOWED to BALL; FAULT_LAND to HOLD_FAULT; FAULT_HOLD to HOLD_FAULT; FAULT_KILL to KILLED | CMD_DISARM; CMD_PROP; CMD_TAKEOFF; CMD_LAND; CMD_LEGS | 10 |
| HOLD_FAULT | CMD_DISARM to DISARMED; CMD_KILL to KILLED; FAULT_KILL to KILLED; ACK_FAULT to DISARMED | CMD_ARM; CMD_PROP; CMD_TAKEOFF; CMD_LAND; CMD_STOW; CMD_LEGS | 10 |
| KILLED | none | CMD_ARM; CMD_DISARM; CMD_PROP; CMD_TAKEOFF; CMD_LAND; CMD_STOW; CMD_LEGS | 13 |

Events: commands from the operator (CMD_ARM, DISARM, PROP, TAKEOFF, LAND, STOW, LEGS, KILL), self test (SELFTEST_OK, SELFTEST_FAIL), progress (STEP_DONE when both arm sequences finish, SPOOL_READY, TOUCHDOWN, SPUN_DOWN, PARKED, STOWED), fault actions (FAULT_LAND, FAULT_HOLD, FAULT_KILL from the matrix), and ACK_FAULT.

### 4.3 Guards

A guard blocks a command that the table would allow. The reason is logged. Code: `fsm_guard` in `src/cx_fsm.c`.

| Command | Blocked unless |
|---|---|
| any of ARM, PROP, TAKEOFF, LEGS | e-stop loop closed and arm switch closed (GR_ARMSW) |
| CMD_ARM | self test passed; no latched severe fault; both ESC links and both ring links up; pack at least 28 V (deploy minimum [assumed]) |
| CMD_PROP, CMD_LEGS | no latched fault; tilt at most 10 deg [assumed]; both ring links up; pack at least 28 V [assumed]; stowed lock pattern read back as expected on both rotors |
| CMD_TAKEOFF | no latched fault; both links up; pack at least 30 V [assumed] (the BMS trip kills the ESC logic in 3.2 ms and it never restarts, so a flight must start with the energy to land by about 27 V [repo brief]); tilt at most 10 deg; propeller lock pattern read back; both rotors stopped (the controller's floor calibration needs rotors at rest) |
| CMD_STOW | rotors stopped when leaving PROP_READY; ring links up |
| ACK_FAULT | no severe fault still active |

### 4.4 Invariants tested (`tests/test_fsm.c`, 1,238 checks)

1. Totality: every cell of the 16 x 20 table is a state, X_IGN or X_REJ; an out-of-range state or event is refused, not undefined; every state, event and fault has a name.
2. Reachability: every state is reachable from BOOT, and from every state a path leads to DISARMED or KILLED.
3. KILLED is absorbing (no event leaves it); CMD_KILL and FAULT_KILL reach KILLED from every other state.
4. Motors are never allowed in BOOT, DISARMED, HOLD_FAULT, KILLED. CMD_TAKEOFF only moves out of PROP_READY. CMD_ARM only moves out of DISARMED.
5. Fault matrix: every action is none, land, hold or kill, and every action ends in a defined result. While airborne no fault drops the machine onto a ground state: it stays in the landing chain (PROP_LAND, SPINDOWN) or is killed. A land or hold fault never turns motors on. KILL_LINE and WDG_RESET kill from every state except KILLED. BATT_CRIT in flight lands and never kills. An unknown fault kills.
6. Guards and a scripted walk: each guard reason is hit once (self test, arm switch, battery, link, tilt, lock, not stopped); the walk goes boot, arm, deploy, takeoff, fault in the air to landing, park, stow, legs, fault hold, ack, kill.

## 5. Fault matrix

Code: `FM` strings in `src/cx_fsm.c`; detection in `detect_faults` in `src/cx_flight.c`. Picture: `figures/fsm_faults.png`.

![fault matrix](figures/fsm_faults.png)

Action letters: `-` none, L land, H hold on the ground, K kill. 19 faults times 16 states: none 183, land 24, hold 59, kill 38.

| fault | BOOT | DISARMED | BALL | DEPLOY_PROP | PROP_READY | PROP_SPOOL | PROP_FLY | PROP_LAND | SPINDOWN | PARK | STOW_PROP | DEPLOY_LEGS | LEGS | STOW_LEGS | HOLD_FAULT | KILLED |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| BATT_WARN | - | - | - | - | - | L | L | - | - | - | - | - | - | - | - | - |
| BATT_CRIT | - | - | H | H | H | L | L | - | - | - | H | H | H | H | - | - |
| BMS_ALERT | - | - | H | H | H | L | L | - | - | - | H | H | H | H | - | - |
| ESC_LINK | - | - | - | - | H | K | K | K | - | - | - | - | - | - | - | - |
| ESC_FAULT | - | - | - | - | H | K | K | K | - | - | - | - | - | - | - | - |
| ESC_WINDING | - | - | - | - | H | L | L | - | - | - | - | - | - | - | - | - |
| IMU_FAIL | - | - | H | H | H | L | L | - | - | - | H | H | H | H | - | - |
| TILT | - | - | - | H | H | L | K | K | - | - | - | H | - | - | - | - |
| RING_LINK | - | - | H | H | H | L | L | - | - | - | H | H | H | H | - | - |
| LOCK_MISMATCH | - | - | - | H | H | L | L | L | - | - | H | H | H | H | - | - |
| RADIO_LOSS | - | - | H | H | H | L | L | - | - | - | H | H | H | H | - | - |
| COMPUTE_LOSS | - | - | - | - | - | - | - | - | - | - | - | - | - | - | - | - |
| FC_TEMP | - | - | H | H | H | L | L | - | - | - | H | H | H | H | - | - |
| SERVO_FAULT | - | - | - | H | - | - | - | - | - | - | H | H | H | H | - | - |
| RANGE_LOSS | - | - | - | - | - | L | L | - | - | - | - | - | - | - | - | - |
| FLOW_LOSS | - | - | - | - | - | L | L | - | - | - | - | - | - | - | - | - |
| BARO_FAIL | - | - | - | - | - | - | - | - | - | - | - | - | - | - | - | - |
| KILL_LINE | K | K | K | K | K | K | K | K | K | K | K | K | K | K | K | - |
| WDG_RESET | K | K | K | K | K | K | K | K | K | K | K | K | K | K | K | - |

How each fault is raised (all are level triggered every 10 ms, thresholds are in `cx_cfg` and are [assumed] unless marked):

| Fault | Condition |
|---|---|
| BATT_WARN, BATT_CRIT | filtered pack voltage below 30 V, below 27.5 V. The BMS trip is about 24 V and it kills the ESC logic in 3.2 ms [repo brief], so land by about 27 V |
| BMS_ALERT | BMS alert pin high |
| ESC_LINK | no telemetry from an ESC for 20 ms [repo hw_interface.json esc_can_frames watchdog] while motors are allowed (not in BALL, not in the first 0.5 s) |
| ESC_FAULT | ESC reports overcurrent, under or over voltage, over temperature or encoder fault, or state FAULT |
| ESC_WINDING | ESC winding flag (winding at or above 130 C). ESC derates from 115 C and faults at 150 C [assumed] |
| IMU_FAIL | IMU does not answer, or 200 identical samples (frozen) |
| TILT | tilt above 45 deg (not in BOOT, DISARMED) |
| RING_LINK | 5 consecutive failed ring transactions on either rotor while motors are allowed |
| LOCK_MISMATCH | lock pattern differs from the expected pattern for 300 ms (not while arms move) |
| RADIO_LOSS | no radio frame for 500 ms after the radio was seen |
| COMPUTE_LOSS | not raised: the compute link is not implemented |
| FC_TEMP | IMU temperature flag |
| SERVO_FAULT | rotor reports a servo bus error or an eFuse fault |
| RANGE_LOSS, FLOW_LOSS | sensor board stale for 200 ms, or its validity bit clear, while airborne |
| BARO_FAIL | baro does not answer (logged only: the baro is not used for control) |
| KILL_LINE | e-stop loop or arm switch opens while motors are allowed |
| WDG_RESET | boot after a watchdog reset |

Design choices to read: BATT_CRIT in PROP_LAND does nothing (it is already landing). ESC_LINK in PROP_READY holds because the rotors are stopped. Faults that lead to HOLD never act in the air. SERVO_FAULT is ignored in flight because the arms are locked.

Kill paths and their measured speed [sim]. The hardware path is FAULT_N going low: both ESC bridges are off 0.10 ms after the e-stop opens, with no firmware involved. The firmware path (KILL_REQ) reaches KILLED in 9.95 ms (fault task period 10 ms). With a stuck readback (firmware thinks the loop is closed) the KILL_REQ path takes 10.00 ms. Radio loss in flight gives PROP_LAND 0.500 s after silence.

## 6. Protocol tables

### 6.1 Ring (RS-485, flight to rotor and sensor board)

Layout from `hw_interface.json ring_rs485_frames` [repo]. One thing I added: byte 0 of the payload is a sequence number. It is not in the interface file (decision D5).

| Byte | Field | Value |
|---|---|---|
| 0 | start | 0x7E |
| 1 | addr | 33 rotor A, 34 rotor B, 49 (0x31) sensor board |
| 2 | cmd | request command; a reply has bit 7 set (cmd or 0x80) |
| 3 | len | payload length, at most 64 |
| 4 | payload[0] | seq (added) |
| 5 to 4+len-1 | payload[1..] | arguments (request) or status then data (reply) |
| last 2 | CRC-16/CCITT-FALSE over bytes 1 to the end of the payload, little endian | poly 0x1021, init 0xFFFF, no reflection [recall] |

Golden examples (made by an independent Python implementation, `tests/golden.h`):
`7E 21 01 01 05 9E 91` is STATUS to rotor A with seq 5.
`7E 22 02 07 07 00 04 00 08 E8 03 5A 97` is SERVO_MOVE to rotor B, seq 7, bus 0, servo 4, position 2048 (0x0800), speed 1000.

Rules. The slave caches its last reply and resends it for a repeated seq, so a retry never executes twice. The master retries once after 400 us and declares the link down after 5 failures (`ring_fail_n`). The slave reads one byte at a time so it never drops bytes behind a frame. A reply with the wrong seq is rejected. Parser resynchronises on the next 0x7E after a bad CRC or a gap.

| Cmd | Name | Request args | Reply data | Note |
|---|---|---|---|---|
| 0x01 | STATUS | none | 33-byte block (below) | polled at 50 Hz per rotor [repo] |
| 0x02 | SERVO_MOVE | bus u8, id u8, position u16, speed u16 | none | one big servo at a time per rotor: BUSY if another big servo owns the token |
| 0x03 | SERVO_READ | bus, id, address (must be 56), count (must be 8) | 8 bytes: pos, speed, load, volt, temp | served from the cached state only (deviation: the interface file allows any address; a bus transaction does not fit the 200 us reply budget) |
| 0x04 | EFUSE_ENABLE | mask u8 (bit0 12A, bit1 12B, bit2 6A, bit3 6B) | effective mask | returns SHED while load shedding |
| 0x05 | LOCK_STATE | none | 1 byte, six lock bits | |
| 0x06 | SHED_LOAD | optional mask | effective mask | releases the heavy-servo token |
| 0x07 | RELAY | bus u8, raw Feetech packet | none | commissioning; only PING and READ unless commissioning mode is set |
| 0x08 | SERVO_TORQUE | bus, id, on u8 | none | added: torque enable |
| 0x10 | SENSOR_STREAM | from the sensor board, see 6.4 | none | |

Status codes in the reply: 0 OK, 1 BUSY, 2 BAD_ARG, 3 SHED, 4 BUS_ERR, 5 UNKNOWN_CMD.

STATUS block (33 bytes, `rotor_status_block`):

| Byte | Content |
|---|---|
| 0 | effective eFuse mask |
| 1 | latched eFuse fault mask |
| 2 | lock bits (6) after debounce |
| 3 | flags: 1 shed, 2 heavy servo busy, 4 ring loss, 8 bus A error, 16 bus B error, 32 rebooted |
| 4 to 5 | VIN, u16, 10 mV units |
| 6 to 7 | shed event count, u16 |
| 8 | heavy-servo owner index, 0xFF none |
| 9 to 32 | six servos, 4 bytes each: position u16, load int8 (8 permille per count), temperature (0xFF = no valid read) |

Bus load [calc, no stuffing]: a STATUS poll is 7 request bytes plus 41 reply bytes, 48 bytes at 10 us per byte = 0.48 ms, at 50 Hz = 2.4 percent of each ring.

### 6.2 CAN FD (flight to ESC)

Layout from `hw_interface.json esc_can_frames` [repo]. 11-bit ids, little endian. The interface file marks the layout [assumed], so it is mine to keep.

| Frame | ID | Len | Rate | Fields |
|---|---|---|---|---|
| CMD | 0x100 + node (16 or 17) | 8 | 500 Hz | u8 mode (0 coast, 1 speed, 2 brake, 3 park creep, 4 arm), u8 seq, i16 omega (0.01 rad/s), i16 torque limit (0.001 N m), u16 flags (bit 0 = arm) |
| TELEM | 0x180 + node | 16 | 500 Hz | f32 omega (rad/s), u16 angle (14 bit), i16 iq (0.01 A), u16 vbus (0.01 V), i16 ibus (0.01 A), u8 temperature (C + 40), u8 state, u8 seq echo, u8 fault bits |
| BROADCAST_STOP | 0x080 | 1 | on demand | u8 0xA5: coast now, sent on both buses (software twin of the hardware kill) |

ESC state byte: 0 INIT, 1 WAIT_ARM, 2 RUN, 3 BRAKE, 4 CREEP, 5 PARKED, 6 COAST, 7 FAULT, 8 BREAK_HELD.
ESC fault bits: 1 overcurrent, 2 under voltage, 4 over voltage, 8 over temperature, 16 break, 32 encoder, 64 command timeout, 128 winding.
One CAN bus per ESC: the flight MCU sends to ESC A on FDCAN bus 0 and to ESC B on bus 1, receives each ESC's telemetry on its own bus, and sends the stop frame on both (tested in `tests/test_flight.c` and in the co-simulation). I found the first version sending everything on bus 0, which would have left ESC B deaf on the real board; fixed.
Watchdogs [repo]: ESC coasts after 20 ms without a CMD; flight declares ESC_LINK after 20 ms without TELEM.
Bus load [calc, rough, no bit stuffing]: CMD about 55 us and TELEM about 71 us per 2 ms = about 6.3 percent of each bus.

### 6.3 Feetech serial (servo buses)

Packet `FF FF ID LEN INSTR PARAMS CHK`, LEN = params + 2, CHK = ~(ID + LEN + INSTR + PARAMS) [recall]. STS words little endian, SCS words big endian [recall]. Instruction and register codes are in `include/cx/cx_feetech.h` and `RECALL_LOG.md` section A.
Bus master: half duplex, echo of its own bytes skipped, reply timeout 3 ms [assumed], DE pin timing in the HAL.
Steering: SYNC_WRITE of two goal positions every 10 ms, 24 bytes, 0.24 ms at 1 Mbit/s [repo hw_interface.json steering_servo_bus]. Servo ids 1 (pitch slide) and 2 (roll slide) [assumed ids]. Slide = 40 mm x sin(crank angle), 4096 counts per turn [repo body2/body_spec.json steering]. The request is limited to the mechanical travel of 30 mm (48.59 deg of crank) [repo body2/body_spec.json travel_mm, crank_theta_max_deg]. The radio sticks were mapped to 35 mm, past the limit. I found that while writing this section and fixed it (`steer_pos_counts`, tested).

### 6.4 Sensor board stream (not implemented on the sensor side)

Flight side only: `sens_rx` parses SENSOR_STREAM frames (addr 0x31, cmd 0x10, payload 43 bytes): seq u8, gyro 3 x f32, accel 3 x f32, flow vx vy 2 x f32, flow quality u8, range f32, validity bits u8, sensor time u32 us. One packet per 1 ms [assumed by the interface file]. The firmware of the sensor board (the fourth MCU) is not written.

### 6.5 Radio

CRSF-like frame: `0xC8, len, 0x16, 22 bytes (16 channels x 11 bits), CRC-8 poly 0xD5` [recall]. Parser rejects a flipped bit and skips garbage before a frame (tested). The real radio and its protocol are not in the repo.

### 6.6 Hardware kill chain (flight board GPIO)

From `hw_interface.json kill_and_arm` [repo]. Stage 1 is hardware: FAULT_N low breaks the ESC bridges, with 10 k pull-downs holding the gates if an ESC MCU is in reset. Stage 2: BMS DFETOFF if stage 1 lasts more than 20 ms [assumed]. Sources: watchdog (WD_KICK stops), e-stop loop open, KILL_REQ high, arm switch open. ESC rule: FAULT_N low means break held; the ESC never starts the bridge until FAULT_N is high AND a fresh ARM command arrives (implemented and tested).

### 6.7 Flash layout (flight MCU)

| Page (2 KB each [recall]) | Content |
|---|---|
| 250, 251 | configuration, two copies written alternately, CRC-32; a bad copy falls back to the older one, both bad fall back to the defaults, never garbage |
| 254 | event log: the newest 64 entries, written once on KILLED (RAM is lost when the BMS trips) |

Log entry: t_ms u32, code u16, arg u16. Codes: 1 boot (arg = reset cause), 2 state change (from << 8 or to), 3 fault, 4 command rejected, 5 self test (bit field), 6 command, 7 arm sequence, 8 version.

## 7. ESC firmware (`src/cx_esc.c`)

Field-oriented control of one rotor motor with the encoder, Id = 0.

| Item | Design | Value and tag |
|---|---|---|
| Position | 14 bit per electrical turn, 14 pole pairs, unwrapped by signed difference, index pellet once per mechanical turn | [repo body2/body_spec.json motor, hw_interface.json] |
| Transform | Clarke, Park with the angle at the ADC sample; voltage vector with the angle at the middle of the next PWM period (1.5 sample advance) | [calc] |
| Current loop | PI with decoupling and back-EMF feed-forward, kp = L w, ki = R w | bandwidth 500 Hz = fs/20 at 10 kHz [calc]. See problem P6 |
| Limits | voltage circle (modulation 0.96 [repo]) with conditional integration; torque +3.6 and -3.0 N m [assumed]; current 45 A limit and 55 A software trip [repo hw_interface_power.json firmware_limits_used_in_sim, trip assumed] | |
| PWM | SVPWM by common-mode injection, duty scaled by the measured bus. Duty counts assume a TIM1 period of 4250 (20 kHz centre aligned from 170 MHz); this constant is typed in the code and nothing configures TIM1 yet | [calc], clock [recall] |
| Speed loop | 2 kHz, anti-windup, slew limit 400 rad/s^2 [assumed] | bandwidth 6 Hz [repo power JSON speed_loop_bandwidth_Hz]; inertia A 0.0278, B 0.0243 kg m^2 [repo body2/body_spec.json rotors] |
| Bus voltage | start at 26.4 V or more; derate linearly 1.0 at 27 V to 0.3 at 24 V [repo firmware_limits_used_in_sim]; under-voltage fault below 21 V while running [assumed]; regeneration fade 35 to 38 V, over-voltage fault 42 V [assumed] | |
| Temperature | FET derate from 100 C, fault 130 C; winding derate from 115 C, flag 130 C, fault 150 C [assumed]; NTC B = 3380 K [recall] | |
| Gate-drive rail | window 9.5 to 14 V [repo hw_interface_power ADC_V12 note] | |
| Command watchdog | no CMD for 20 ms: coast | [repo] |
| Break | FAULT_N low = break held, bridge off, fresh ARM needed after the line rises | [repo kill_and_arm] |
| Brake | speed command to zero at 150 rad/s^2, torque limit 3.0 N m | [assumed] |
| Park creep | creep at 0.3 rad/s with torque at most 0.47 N m; cut the torque 0.15 deg before the index; bridge off 20 ms later | catch speeds 4 rad/s (A) and 2 rad/s (B) [repo body2/body_spec.json park] |

ESC states: INIT, WAIT_ARM (bridge off, needs a fresh ARM), COAST (armed, bridge off), RUN, BRAKE, CREEP, PARKED, FAULT (latched, cleared by a coast command 50 ms after the trip once the cause is gone), BREAK_HELD.

Results on the simulated motor (`tests/test_esc.c`, 63 checks) [sim]:

| Test | Result |
|---|---|
| Current step 0 to 20 A | 10-90 percent rise 0.30 ms, peak 20.44 A (2.2 percent over), final 19.98 A, Id below 0.04 A after 4 ms |
| Voltage limit at 21.5 V bus | voltage magnitude reaches 11.9165 V of 11.9165 V allowed, iq 36.7 A of 40 A asked; never exceeds the circle |
| Speed step 0 to 173.68 rad/s (rotor A) | 95 percent at 1.89 s, overshoot 0.0005 percent, current peak 45.05 A (limit 45 A with 5 percent allowance) |
| Brake from hover to 0.5 rad/s | 1.34 s (body2 finds 1.2 s at 50 A; this ESC limits torque to 3.0 N m) |
| Overcurrent | bridge off, state FAULT; cleared only by a coast command after 50 ms |
| Break held | bridge off 1 tick after FAULT_N falls; stays off while held; fresh ARM needed after release |
| Command timeout | coast within 20 ms plus one tick |
| Winding over temperature | flag at 131 C, derate below 0.8, fault at 152 C |
| Encoder jump | fault |
| Park creep from -10 deg | torque cut at -0.140 deg (target -0.15), speed at the cut 0.2998 rad/s, then the rotor coasts to +2.98 deg past the index with friction 0.02 N m [assumed] |

Park finding: with the assumed friction the rotor coasts about 3 deg past the cut angle. The cut lead (`park_cut_deg`) must be set on the bench against real drag; with the wrong lead the pin may meet the notch edge.

## 8. Rotor firmware (`src/cx_rotor.c`, Cortex-M0+, integer only)

| Item | Design | Tag |
|---|---|---|
| Ring slave | address 33 or 34, reply cache for duplicate seq, handlers for the commands in 6.1 | [repo], seq added |
| Servo buses | two Feetech buses, one per arm, 3 servos each: winch STS3215 (2.7 A stall), exit hinge STS3250 (4.2 A), small knuckle servo SCS0009. Big servos sit on the 12 V fuses (12A, 12B), the small ones on the 6 V fuses. Servo ids 1 to 3 [assumed] | [repo rev5/arms_actuators.json] |
| One-big-servo rule | only one servo that draws more than 1 A moves at a time per rotor. A token is granted on SERVO_MOVE for the estimated move time plus 100 ms; other big servos get BUSY. A stuck move releases the token by timeout (500 ms in the test). The rule is enforced here and in the flight sequencer | [repo cephalo0-power.md] |
| Servo model | the third servo (SCS0009) is small and not part of the rule | |
| 12 V eFuse shedding | VIN below 20.0 V: both 12 V fuses off at once (measured 60 us with a 100 us task); VIN above 22.0 V for 100 ms: fuses return one by one, 50 ms apart | thresholds [assumed] |
| eFuse fault | fault input low for 2 ms: fuse latched off and reported | [assumed] |
| Ring-loss policy | no frame for 0.5 s: warning flag; 2 s: 12 V fuses dropped | [assumed] |
| Locks | six lock inputs, debounced, reported in STATUS | polarity configurable [assumed] |
| Reboot flag | set after a watchdog reset | |

Results (`tests/test_rotor.c`, 73 checks) [sim]: a STS3215 move of 402 counts at 2000 counts/s holds the token for 205 ms (ideal 201 ms); a stuck servo releases the token after 502 ms; a repeated seq is answered from the cache and not executed twice; VIN steps 25 V to 18 V: 12 V fuses off after 60 us; VIN back to 25 V: 12A on after 100 ms, 12B on after 150 ms.

## 9. Flight firmware

### 9.1 Attitude (`src/cx_attitude.c`)

Mahony filter with integral gyro bias (Madgwick available). The accelerometer gain is zero in the air (the body accelerates with thrust, so gravity is not observable). Gyro low-pass and two notch filters that track rotor speed (1P vibration). Results [sim]: static roll 11.46 deg (truth 11.46), pitch -5.71 (truth -5.73), bias settles within 0.002 rad/s in 24 s; roll step to 1 rad at 90 deg/s error 0.062 deg (Mahony); vibration 0.3 rad/s at 27.6 Hz gives 0.0017 rad excursion with the notch.

### 9.2 Controller (`src/cx_ctrl.c`)

A port of `flight/controller_spec.md` [repo] (spool, lift, fly, land, landed modes; altitude by observer and PI; slider moment). Checked against 23 version 1 cases from `flight/test_vectors.json` [repo]: worst speed error 0.00004 rad/s, worst slider error 0.0000 m, worst state error 0.00124. Version 2 vectors are not yet available; `tools/gen_vectors.py --in <file> --out tests/vectors_v2.h --tag V2` regenerates when they arrive.
Constants carried over: real spool time 7.0 s, lift ramp 0.02 per second, ramp rate 0.25 m/s, landing ramp 0.30 m/s, hover height 1.0 m [assumed].
Open discrepancy: controller `M_SLIDE` is 0.44 kg [repo flight/controller_spec.md]; `body2/body_spec.json steering` gives slide masses 695 g (X) and 606 g (Y). The moment per millimetre of slide is therefore 1.4 to 1.6 times what the controller assumes (decision D6).

### 9.3 Arm sequencer (`src/cx_armseq.c`)

Hinge-angle steps from the rev 5 linkage tables [repo rev5/arms_actuators.json, rev5 CAD scripts]. For each step one crank move (STS3250) and one cord payout move (STS3215), strictly sequential per rotor (the one-big-servo rule). Crank counts = 2048 + (crank angle) x 4096 / 360; cord counts = 2048 - hinge angle x lever / 0.0153 mm (one count = 0.0153 mm of cord [repo rev5/arms_actuators.json]). Crank angle at the propeller stop is 76.16 deg for A [repo].

| Transition | Rotor A steps | Rotor B steps |
|---|---|---|
| stowed to propeller, propeller to stowed | 24 | 12 (B has no crank in propeller mode) |
| stowed to legs, legs to stowed | 24 | 24 |
| propeller to legs, legs to propeller | 0 (not allowed: go through stowed) | 0 |

Each step waits for the rotor's reply and for the servo position to arrive (STATUS block). A busy reply is retried. A failed step stops the sequence and the flight MCU holds. Legs use the hinge swing of the repo tables, which carry the 12 deg curl with no palm relief (pending with Forest, built as recommended). The third servo of each arm (SCS0009) has no role in the repo and is not driven (decision D7).

### 9.4 Sensors, config, log, self test (`src/cx_sensors.c`, `src/cx_sys.c`)

Firmware version `0.1.0-sim` (`CX_FW_VERSION_*` in `cx_sys.h`) goes into the event log at boot as LOG_VERSION (major in the high byte of the argument). Self test at 300 ms, then retried every 100 ms until 3 s; a board that is slow to start is not a failure. After 3 s a missing required item gives KILLED. Required: IMU, BMS, bus voltage, both ESCs (telemetry in the last 100 ms), both rotors (status), FSM tables, flash. Optional: baro, sensor board, valid config. Result logged as a bit field.
Test: ESC B silent for 1.2 s still reaches DISARMED at 1.21 s (co-simulation scenario 6). With no ESC or rotor at all, the machine stays in BOOT for 3 s then KILLED (`tests/test_flight.c`).

## 10. Timing, stack and size

### 10.1 Timing

Instruction counts are measured on QEMU (`tests/icount_main.c`, `-icount shift=0`, SysTick at 25 MHz, loop overhead subtracted) and are counts of the compiled code against the memory-backed host HAL. Time per call = instructions x CPI / clock. CPI 2.0 is [assumed]. Clocks (170 MHz G474 and G431, 64 MHz G071) are [recall]. Real register access, DMA, interrupt entry and flash wait states are NOT in the numbers. Replace this table with a DWT cycle count on the board. Script: `tools/timing_table.py`.

Flight STM32G474 (M4F), 170 MHz [recall], CPI 2.0 [assumed]:

| Task | Period us | Instructions [sim] | Time per call us | Load percent |
|---|---|---|---|---|
| flight_task_ctrl (fly: controller and 2 CAN frames) | 2000 | 1174 | 13.8 | 0.69 |
| flight_task_fsm (faults and guards) | 10000 | 960 | 11.3 | 0.11 |
| flight_task_att (filter and watchdog) | 1000 | 549 | 6.5 | 0.65 |
| flight_task_imu (SPI read) | 500 | 410 | 4.8 | 0.96 |
| flight_task_comm (idle poll) | 250 | 239 | 2.8 | 1.12 |
| total, five tasks (steer and slow not measured) | | | | 3.5 |
| parts: att_update 538, ctrl_update 569, ring parser 8 bytes 570, fsm_feed + fault action 298 instructions | | | | |

ESC STM32G431 (M4F), 170 MHz [recall], CPI 2.0 [assumed]:

| Task | Period us | Instructions [sim] | Time per call us | Load percent |
|---|---|---|---|---|
| esc_task_fast (FOC, run state) | 100 | 487 | 5.73 | 5.73 |
| esc_task_speed | 500 | 159 | 1.87 | 0.37 |
| esc_task_comm (no frame) | 100 | 44 | 0.52 | 0.52 |
| esc_task_telem | 2000 | 268 | 3.15 | 0.16 |
| esc_task_slow | 1000 | 139 | 1.64 | 0.16 |
| total | | | | 6.9 |

At a 20 kHz loop the FOC task would load 11.5 percent. The 20 kHz path compiles but is not tested.

Rotor STM32G071 (M0+, soft float), 64 MHz [recall], CPI 2.0 [assumed]:

| Task | Period us | Instructions [sim] | Time per call us | Load percent |
|---|---|---|---|---|
| rotor_task_fast (VIN and fuse faults) | 100 | 329 | 10.28 | 10.28 |
| rotor_task_slow (locks, bus scheduling) | 1000 | 264 | 8.25 | 0.83 |
| rotor_task_ring (idle poll) | 50 | 144 | 4.50 | 9.00 |
| rotor_task_wd | 10000 | 34 | 1.06 | 0.01 |
| total | | | | 20.1 |

The rotor idle poll at 50 us is the biggest cost. On silicon the ring UART should use an interrupt or DMA, not a poll.
Why the ESC is on an M4F: the same FOC task compiled for M0+ with software float counts 12,586 instructions per call [sim]. At 10 kHz that is 126 million instructions per second, more than a 64 MHz M0+ can run. The flight code compiled for M0+ takes 12,656 instructions in the attitude task alone.

### 10.2 Stack (worst case per task, from the compiler call graph)

Script: `tools/stack_report.py`. Method: `-fstack-usage` and `-fcallgraph-info=su`. The scheduler calls tasks through function pointers, so main + step + scheduler frames are added by hand. The interrupt entry frame is added on top (104 bytes on M4F with FPU, 32 on M0+ [recall]). No recursion, no dynamic stack objects.

| Image | Worst task path | With interrupt | Reserve in linker script |
|---|---|---|---|
| Flight | 720 B (flight_task_fsm, through the flash log dump with a 544 B page buffer) | 824 B | 4096 B |
| ESC | 384 B (esc_init) | 488 B | 4096 B |
| Rotor | 368 B (rotor_task_slow) | 400 B | 4096 B |

Flight tasks: comm 324, imu 136, att 136, ctrl 264, steer 232, fsm 720, slow 188, init 244 B. The static call graph does not include any interrupt handler body, because none is written.

### 10.3 Image size and fit

Script: `tools/size_table.py`. Flash and RAM limits are [recall] and equal the `LENGTH` values in `targets/stm32/*.ld`. The repo interface file gives the G474 as 512 KB flash and 128 KB RAM [repo hw_interface.json mcus.FC.description]; the linker script uses 96 KB (the contiguous SRAM) to be safe.

| Role | Chip | Flash used B | Flash limit B | Flash percent | RAM data+bss B | RAM limit B | RAM percent | Stack reserve B |
|---|---|---|---|---|---|---|---|---|
| Flight | STM32G474VET6 | 21,604 | 524,288 | 4.1 | 4,716 | 98,304 | 4.8 | 4,096 |
| ESC | STM32G431CB | 8,004 | 131,072 | 6.1 | 508 | 32,768 | 1.6 | 4,096 |
| Rotor | STM32G071KB | 7,040 | 131,072 | 5.4 | 1,112 | 36,864 | 3.0 | 4,096 |

The images contain no vendor HAL, no real peripheral drivers and no clock setup. Expect them to grow when those exist. The margin is large.

## 11. Test results and co-simulation

### 11.1 Host suites

| Suite | Checks | What it covers |
|---|---|---|
| math | 10 | sin, cos, asin, atan2 against libm (max error 1.2e-4, 7e-5, 2.0e-4), CRC check values, NTC |
| proto | 300,589 | ring golden frames; every single-bit flip of a frame is rejected and the next frame still gets through; random fuzz; Feetech golden frames and 400,000 random bytes with 0 false accepts; CAN pack and unpack with limits; a master and a slave across a wire that corrupts 2 percent of bytes |
| ctrl | 74 | 23 version 1 vectors from `flight/test_vectors.json` |
| esc | 63 | section 7 |
| rotor | 73 | section 8 |
| att | 13 | section 9.1 |
| fsm | 1,238 | every cell of both tables, guards, walk |
| flight | 99 | radio, sensors, config and log (corruption fallbacks), arm tables and sequencer, boot, self-test window and frozen IMU, CAN routing per ESC, steering limit |
| total | 302,159 | |

Corrupting-link result [sim]: 1500 SERVO_MOVE requests with 2 percent byte corruption: 1321 acknowledged, 179 failed, 494 retries, 1430 executed, 130 duplicates answered from the cache. The model predicts 88 percent success for one retry (1320 of 1500). Executed never exceeds sent, and every acknowledged request executed. Note the 109 requests that executed but whose reply never arrived: after a failed transaction the master cannot know whether the command ran. Any command sent on the ring must be safe to repeat (all current ones are idempotent).

### 11.2 Co-simulation (`python/cosim.py`, `python/demo_hover.py`, `python/test_cosim.py`)

One shared library per role (`build/host/lib/libcx_flight.so`, `libcx_esc.so`, `libcx_rotor.so`). Same C API in each (`include/cx/cx_api.h`): create with `cx_size()` bytes the caller owns, `cx_init`, `cx_step(dt_us)`, then data-block "HAL callbacks": gpio, adc, uart bytes, can frames, imu, bms, raw ESC samples, telemetry vector, event, log read, set parameter. Python wires five instances through the real frames. Tick 50 us. Deterministic: no random numbers, fixed step order, LCG dither.

C API of each library (`include/cx/cx_api.h`; the Python wrappers are in `python/cosim.py`):

| Function | Use |
|---|---|
| `cx_size()`, `cx_role()` | bytes the caller must provide for one instance; 0 flight, 1 ESC, 2 rotor |
| `cx_init(mem, variant)` | start an instance; variant 0 or 1 = rotor A or B (ESC and rotor), ignored by flight |
| `cx_step(mem, dt_us)`, `cx_time_us(mem)` | advance simulated time and run every due task in table order |
| `cx_gpio_in`, `cx_gpio_out` | set an input pin, read an output pin (pin numbers from `pins_gen.h`) |
| `cx_adc(mem, ch, code)` | set a 12-bit ADC code |
| `cx_uart_tx_pop`, `cx_uart_rx_push` | bytes the firmware sent (paced at the baud rate) and bytes arriving at it |
| `cx_can_tx_pop(mem, bus, ...)`, `cx_can_rx_push(mem, bus, ...)` | CAN frames per bus (flight: bus 0 = ESC A, bus 1 = ESC B) |
| `cx_imu_set`, `cx_bms_set`, `cx_esc_set_raw` | sensor data blocks: IMU, battery monitor, raw ESC samples (currents, bus, encoder, index, error) |
| `cx_pwm_get` | three PWM compare values and the effective output enable after the hardware break |
| `cx_telemetry(mem, out, n)` | state vector of the role (state, speed, currents, faults and so on) |
| `cx_flight_event`, `cx_log_read`, `cx_set_param` | flight only: operator command, event log, demo parameter (spool time, hover height) |
| `cx_aq_final` | final servo count of an arm sequence, used to build the stub plant's lock sensors |

Demo (`python3 python/demo_hover.py`, controller spool time shortened from the real 7.0 s to 2.5 s) [sim]:

| Time s | Event |
|---|---|
| 0.31 | self test passed, DISARMED |
| 1.01 | arm (BALL), deploy command |
| 4.71 | arms deployed (PROP_READY), 3.7 s after the command |
| 5.21 | takeoff command, PROP_SPOOL |
| 8.71 | PROP_FLY, rotors 152 and 167 rad/s |
| 16.4 | first lift (z above 1 cm): the lift ramp raises collective 0.02 per second |
| 18.84 | z = 0.5 m |
| 24.84 | land command at z = 0.976 m; in the last 3 s z is between 0.950 and 1.068 m (height command 1.0 m) |
| 28.37 | touchdown, SPINDOWN |
| 29.61 | spun down to 0.4 and 0.1 rad/s, PARK |
| 43.96 | parked, PROP_READY |

![co-simulation hover](figures/cosim_hover.png)

Reading it: the hover overshoots the 1.0 m command by 6.8 percent and rings about 5 percent for a few seconds in this stub plant. The real spool is 7.0 s, so a real takeoff to 0.5 m would take about 18 s after the command (7 s spool, then the lift ramp). The battery in the stub plant is a constant 33 V, so voltage sag is not tested.

Scenarios in `python/test_cosim.py` (13 checks, about 2 min 45 s alone on 4 cores):

| Scenario | Result [sim] |
|---|---|
| 1 determinism | two full runs give the same trace hash |
| 2 low battery in flight (pack falls to 26.5 V) | PROP_LAND, touchdown at z = 0 |
| 3a e-stop opened in flight | both bridges off 0.10 ms later by hardware only; firmware reaches KILLED in 9.95 ms and asserts KILL_REQ |
| 3b stuck readback (firmware blind) | KILL_REQ path: bridges off after 10.00 ms, KILLED |
| 4 radio loss in flight | still PROP_FLY at 0.3 s of silence; PROP_LAND at 0.500 s; touchdown |
| 5 ESC A goes silent in flight | KILLED after 19.9 ms (20 ms timeout, bound 35 ms) |
| 6 ESC B boots 1.2 s late | still BOOT at 1.2 s, DISARMED at 1.21 s, not KILLED |

What the co-simulation cannot show: attitude and yaw control (no attitude dynamics), steering authority, anything with the real servos (lock sensors are derived from the firmware's own final waypoints, so they test sequencing and guards, not the tables), battery sag, CAN or ring faults on real wires.

### 11.3 Defects found by the tests (all fixed)

These show the tests bite. In the order found:

1. ESC deadlock: FAULT_N low at boot latched the break state forever. Restructured so the line level, the TIM1 break flag and the ARM requirement are separate.
2. Current loop at 1.5 kHz bandwidth (fs/6.7) overshot 90 percent in the simulated motor with the 1.5 sample delay. Set 500 Hz (fs/20); rise 0.30 ms, overshoot 2.2 percent.
3. Measured currents were rotated by the advanced angle: 16 A went into Id at 2060 rpm. Split the sample angle from the voltage angle.
4. The motor model lost angle precision in float32. Accumulation moved to double.
5. The rotor slave dropped bytes that followed a frame. It now reads one byte at a time.
6. Servo simulators popped the shared wire in the rotor test. Added `servos_run`.
7. The Python plant lacked the ESC NTC and 12 V rail (false over-temperature) and IMU dither (false frozen-IMU fault).
8. Flash pages beyond the 32 KB host flash. Page numbers differ by build.
9. Found while writing this document: both ESC command streams went out on CAN bus 0 although the interface has one bus per ESC (fixed, tested); steering sticks mapped past the 30 mm travel (fixed, tested); a one-count asymmetry from truncation in the steering counts (fixed); the self test could kill the vehicle for a board that was 0.3 s slow to start (fixed, tested); the target HAL header claimed ADC and USART were written when they are stubs (header corrected); the flight telemetry timeout was 40 ms against the repo's 20 ms (set to 20 ms, tested at 19.9 ms).

## 12. Problems found and discrepancies, ranked

Ranked by what hurts most first.

| Rank | Problem | Evidence | Consequence | Next step |
|---|---|---|---|---|
| P1 | The target images do not run on a chip. ADC, USART, FDCAN, SPI, I2C, clocks, interrupts are stubs; the ESC current loop is a cooperative task, not an ADC interrupt | `targets/stm32/hal_stm32.c` (91 lines), `g_hal_unimplemented` counter | Nothing is proven on silicon; the ESC reports an encoder error today | write the HAL on the board with the reference manual; ESC loop to the injected-ADC interrupt |
| P2 | The IMU is never configured and is polled at 2 kHz instead of on the data-ready edge the interface file describes; the barometer gives raw counts; the BMS register map is guessed (BQ76952 class parts use direct commands with other units) | `src/cx_sensors.c` | Flight MCU would not arm with a real IMU (frozen or zero data); battery voltage wrong, so the landing threshold wrong | write from the three datasheets |
| P3 | The ESC winding NTC has no MCU pin in `hw_interface.json`. A virtual channel 90 stands in; on the target it returns 0, so the ESC reads 25 C and winding protection is off | `include/cx/cx_hal.h:24`, `src/cx_esc.c` slow task | no winding over-temperature protection until the board gives a pin | decision D1 |
| P4 | ESC link loss in flight has no good action: the matrix says KILL (the ESC coasts after 20 ms anyway) | scenario 5 | loss of one ESC link in flight is a fall | decision D4 |
| P5 | The scheduler is cooperative and the sensor calls block. On a real 100 kHz I2C the two BMS reads take about 1.1 ms [calc: 2 reads x 6 bytes x 9 bits at 100 kHz] inside the 20 ms slow task. That is longer than the 0.5 ms IMU period and about half the 2 ms control period, so control jitter would reach about 1 ms | `flight_task_slow`; on the host the calls take no time, so the tests cannot see it | the 500 Hz controller and 2 kHz IMU read would miss samples every 20 ms | use interrupt or DMA I2C and SPI, or split the reads over several ticks; measure `max_ctrl_gap_us` on the board |
| P6 | Current loop bandwidth is only 500 Hz at 10 kHz because of the 1.5 sample delay. The interface file wants 20 kHz | `esc_cfg.i_bw_hz`; test: 1.5 kHz overshoots 90 percent | slower torque response; speed loop is 6 Hz so the effect is small [calc] | test the 20 kHz option (compiled, untested) with the real inverter |
| P7 | Park cut lead: the rotor coasts about 3 deg past the cut angle with assumed friction 0.02 N m | `tests/test_esc.c` | the park pin may meet the notch edge | commission `park_cut_deg` on the bench |
| P8 | Takeoff is slow: real spool 7 s plus lift ramp 0.02 per second gives about 18 s to 0.5 m | demo trace | long time at full rotor power before lift-off; battery energy use not computed | decision D8 |
| P9 | Controller `M_SLIDE` 0.44 kg against 606 to 695 g in the CAD | repo files above | steering gain 1.4 to 1.6 times higher than designed | decision D6 |
| P10 | Sensor board firmware (fourth MCU), compute link and the sensor-side frame are not written | | COMPUTE_LOSS never raises; range and flow exist only in the co-simulation | next engineer |
| P11 | Ring commands can execute without an acknowledgement reaching the master (109 of 1500 in the corrupting-link test) | `tests/test_proto.c` | any non-idempotent command would be unsafe | keep ring commands idempotent |
| P12 | Interface deviations: seq byte added; SERVO_READ only serves the cached block; SERVO_TORQUE added; flight telemetry timeout now 20 ms as in the repo | section 6 | the interface file and the code must agree | decision D5 |
| P13 | A failed self test is terminal (KILLED, power cycle) | FSM table | a persistent fault at boot needs a power cycle | acceptable; stated |
| P14 | Steering servo read-back (one servo per tick, from the interface file) is not implemented; the BMS is polled at 50 Hz, the interface says 20 Hz | `flight_task_steer`, `flight_task_slow` | the steering position is open loop | add the read-back when the real bus timing is known |

### Decisions pending with Forest (recommended option is built)

| ID | Question | Built as | Alternative |
|---|---|---|---|
| D1 | Which ESC pin carries the winding NTC? `hw_interface.json` has none | virtual channel 90, 25 C when absent. Candidates PB14 or PB15 [recall]; confirm on the board | drop winding protection and rely on the FET NTC |
| D2 | The park solenoid is "pulse only" in the repo, but the pin must stay retracted all flight. The firmware drives the GPIO high from PROP_SPOOL until PARK | continuous drive (thermal risk) | pulse then hold with reduced PWM; needs the solenoid hold current |
| D3 | SCS0009 counts: the repo says 4096 per turn, my recall says 1024 over about 300 deg | not used (the third servo is not driven) | read the datasheet |
| D4 | ESC link lost in flight: KILL or land | KILL (the ESC coasts after 20 ms anyway) | land on the remaining thrust: not possible with one ESC link down |
| D5 | Add the ring seq byte, the SERVO_TORQUE command and the cached SERVO_READ to `hw_interface.json` | code has them | remove seq and lose duplicate protection |
| D6 | Controller `M_SLIDE` 0.44 kg against 0.61 to 0.70 kg in body2; steering as a moving-mass pack is built | controller unchanged until the v2 vectors | change `M_SLIDE` and regenerate vectors |
| D7 | The third arm servo (SCS0009) has no role in the repo | not driven | give it a role (hinge lock or palm) |
| D8 | Takeoff time of 18 s (7 s spool, 0.02 per second lift ramp) | as in the repo controller | faster lift ramp: changes flight behaviour |

Already pending and built as recommended: steering is a moving-mass pack; leg shape is a 12 deg curl with no palm relief (already in rev 5).

## 13. Assumed numbers

Every [assumed] value in the code, so none is mistaken for data.

| Value | Where | Why assumed |
|---|---|---|
| Motor R 0.0425 ohm, L 60 uH | `esc_default_cfg` | repo gives Ke and pole pairs; R and L are placeholders |
| Torque limits +3.6, -3.0 N m | `esc_default_cfg` | from the controller spec section 1, assumed there |
| Current trip 55 A, under-voltage 21 V, over-voltage 42 V, brake fade 35 to 38 V | `esc_default_cfg` | no source |
| FET derate 100 C, fault 130 C; winding 115, 130, 150 C | `esc_default_cfg` | no source |
| Speed slew 400 rad/s^2, brake 150 rad/s^2, park torque 0.47 N m, cut lead 0.15 deg, creep 0.3 rad/s | `esc_default_cfg` | no source |
| Friction 0.02 N m | `tests/test_esc.c` | no source |
| Battery thresholds 30 V warn, 27.5 V critical, takeoff minimum 30 V, deploy minimum 28 V | `cfg_defaults` | the 27 V landing level is from the brief; margins are mine |
| Tilt 10 deg on the ground, 45 deg fault | `cfg_defaults` | no source |
| Radio timeout 500 ms, ring fail count 5, ESC timeout 20 ms | `cfg_defaults` | the 20 ms is [repo]; others mine |
| Rotor VIN shed 20 V, resume 22 V, resume hold 100 ms, stagger 50 ms, ring hold 0.5 s, ring loss 2 s, fuse fault 2 ms | `rotor_default_cfg` | no source |
| Servo ids (steering 1 and 2; rotor servo ids), lock patterns, polarity of locks and fuse pins | `rotor_default_cfg`, `cx_flight.c` | no source |
| Feetech reply timeout 3 ms | `cx_feetech.c` | no source |
| Park pin polarity (extends when the output goes low) | `cx_flight.c` | no source |
| CPI 2.0 for the timing table | `tools/timing_table.py` | no measurement |
| Hover height 1.0 m, ramp rates | `cfg_defaults`, `ctrl_params_flight` | carried from v1 until the v2 vectors exist |
| Servo speed in the stub plant | `python/cosim.py` | no measurement |

## 14. Untested on silicon, ranked

Only a bench or a real chip can show these. Highest consequence first.

1. The whole STM32 hardware layer: clock tree, FDCAN message RAM, USART with DE timing, SPI, I2C, ADC (single and injected), DMA, TIM1 setup (period, dead time, break input), interrupts and the ESC loop as an interrupt. All register offsets in `hal_stm32.c` are [recall].
2. Real ESC current loop: ADC timing against the PWM centre, the 1.5 sample delay, dead time and ripple (none in my model), encoder alignment (`enc_offset_counts` is 0 and no alignment routine is written), shunt zero offset, real R and L. Whether 500 Hz bandwidth is right.
3. FAULT_N hardware break: the real TIM1 break behaviour and the 10 k pull-down on the line.
4. Battery monitor, IMU and baro with real registers (section P2) and the BMS trip at about 24 V. The model has no voltage sag under thrust; the 27.5 V landing threshold on a 0.2 s filtered voltage could trip early in a real hover.
5. Real Feetech servos: protocol timing (3 ms timeout is a guess), register map, speed units, return delay, STS3250 and STS3215 current during moves, the one-big-servo rule against real current.
6. RS-485 ring through the slip rings: bit errors (the power design says 2 bit errors per 2 us open [repo cephalo0-power.md]), reply within 200 us, DE switching.
7. CAN FD: bit timing at 4 Mbit/s, bus load (6 percent by estimate), bus-off recovery.
8. Park: friction, cut lead, pin geometry, solenoid hold.
9. Arm lock pattern and polarity, the servo move times and the arm tables against the real mechanism.
10. Timing: CPI, flash wait states, interrupt latency (the timing table is instruction counts only).
11. Watchdog: IWDG period and the external watchdog timing (the firmware kicks it at 1 kHz). `hal_reset_cause` is a stub that returns 0 on the target, so WDG_RESET and the rotor reboot flag cannot fire on silicon yet.
12. Flash write and erase of the config and log pages, including write during a bus collapse.
13. Flight dynamics: the whole controller was only tested against a vertical stub plant. Attitude and yaw control, steering authority, ground effect, battery sag and the real 7 s spool are untested.
14. Compute link, sensor board, radio protocol: not written or not known.

## 15. Files

| Path | Content |
|---|---|
| `README.md` | run commands for every script |
| `RECALL_LOG.md` | every reliance on recall |
| `cephalo0-firmware.md` | this document |
| `include/cx/` | headers (`cx_hal.h`, `cx_esc.h`, `cx_rotor.h`, `cx_flight.h`, `cx_fsm.h`, `cx_ring.h`, `cx_canproto.h`, `cx_feetech.h`, `cx_ctrl.h`, `cx_attitude.h`, `cx_sensors.h`, `cx_sys.h`, `cx_armseq.h`, `cx_api.h`, generated `pins_gen.h`, `arm_tables_gen.h`, `cx_sintab.h`) |
| `src/` | firmware, 2,072 lines |
| `targets/stm32/` | startup, linker scripts for G474, G431, G071, partial HAL, mains. UNTESTED ON SILICON |
| `tests/` | suites, models, vectors, golden frames, instruction counter, no-allocation stub |
| `cmake/`, `CMakeLists.txt` | host, cross and QEMU builds, two toolchain files |
| `python/` | co-simulation harness, demo, scenarios |
| `tools/` | generators, QEMU and tidy runners, size, stack, timing, figure scripts |
| `figures/` | `fsm_states.png`, `fsm_faults.png`, `fsm_tables.md`, `cosim_hover.png`, `cosim_trace.csv` |
| `build/m4f/cx_flight.elf .bin`, `build/m4f/cx_esc.elf .bin`, `build/m0plus/cx_rotor.elf .bin` | the three images (not runnable on silicon, see P1) |
