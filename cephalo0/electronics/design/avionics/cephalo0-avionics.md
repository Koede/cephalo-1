# Cephalo-0 avionics: design note

Tags on every number: [CAD] body_spec.json, [calc] computed here, [repo] other files in the repo, [datasheet] read from a datasheet (none used), [web] (none used), [recall] from memory and not verified, [assumed] a stated guess, [sim] a result of a sim in this folder, [kicad-lib] read from the KiCad symbol library.
A number with [recall], [assumed] or [web] is not a fact.  It needs a check before it goes into hardware.

## 1. Outcome

The avionics are specified, drawn and simulated as far as software can take them.
There are two KiCad boards (flight, sensor) with ERC 0 errors and KiCad-versus-SPICE consistency, a pin map checked by an independent script, an interface file for the other boards, six circuit sims that all pass, and three C++ kernels that pass their tests on the host and run in QEMU on a Cortex-M4F.
28 pytest tests pass.

The biggest problems found, ranked:

1. **The kill line would have failed unsafe.**  The ESC board in the repo holds FAULT_N up with a 10 k pull-up and an open-drain output.  A dead or unpowered flight board then reads as "run".  The flight board here drives FAULT_N push-pull, and the ESC board must change to a 10 k pull-DOWN and an input-only pin (section 6).  This is a change to a board I do not own.
2. **The sensor board does not fit the CAD volume.**  CAD gives 20 x 20 x 4 mm [CAD].  The mast bore is 24 mm, so a square 20 mm board (diagonal 28.3 mm [calc]) does not go in.  A round 22 mm board fits in area (fill 0.60 [calc]) but the stack is 7.15 mm high [calc], not 4 mm.  The optical-flow sensor alone is 4.4 mm tall [recall, a lens module class; `fitcheck.py` override], so even a one-sided board is 5.4 mm.
3. **The rotor MCU in the repo cannot do its job.**  STM32G031K8 has USART2_TX and LPUART1_TX on one pin (PA2) [kicad-lib], so three UARTs cannot have separate transmit pins.  STM32G071KB in the same package works.  It has zero spare pins.
4. **A bus collapse resets the flight MCU.**  3V3D falls below the 2.7 V reset level [assumed] 0.72 ms after the bus collapses [sim].  The machine reboots disarmed.  This is the designed response, but the flight firmware must not rely on RAM state.
5. **Supply noise at 10 kHz.**  A ferrite bead does nothing at 10 kHz.  A 12 ohm plus 47 uF filter gives 41.6 dB to the IMU supply and 31.4 dB to the ADC supply [sim].  The ADC supply still shows 2.5 mV pk-pk for 50 mV [assumed] of noise at the input, about 3 LSB at 12 bit [calc].
6. **The e-stop is not latched.**  Closing the loop again releases FAULT_N in 13 us [sim] if MOTOR_EN is still high.  The firmware must drop MOTOR_EN when it sees ESTOP_RD fall.
7. **A dead MCU that never boots does not open the pack.**  Its motors stay disabled, but DFETOFF is only raised by the watchdog, and the watchdog is armed by firmware [sim].  This was a choice (section 6).

Nothing here has touched hardware.  Section 12 lists what only a bench test can show.

## 2. What was built

| deliverable | file |
|---|---|
| requirements | `requirements.md` |
| MCU families, pin map and its checker | `mcu_db.py`, `pinalloc.py`, `pinmap.json`, `pinmap_check.py` |
| interface file | `hw_interface.json` (made by `hw_interface.py`) |
| flight board | `boards/flight/` (176 parts, 137 nets) |
| sensor board | `boards/sensor/` (38 parts, 28 nets) |
| fit check | `boards/fit_report.json` |
| sims | `sims/*.py`, results in `sims/out/` |
| firmware kernels | `bench/src/`, results in `bench/out/` |
| tests | `tests/` |

## 3. MCU families and pin map

| board | MCU | package | GPIO used / total | free pins | DMA used / available |
|---|---|---|---|---|---|
| flight | STM32G474VET6 (Cortex-M4F 170 MHz, 512 KB flash, 128 KB RAM [kicad-lib description]) | LQFP100 | 76 / 86 | PA10, PB15, PB9 | 16 / 16 |
| ESC (one per rotor) | STM32G431CB | LQFP48 | 27 / 38 | PA15, PB10, PB14, PB15, PB9 | 4 / 16 |
| rotor | STM32G071KB | QFN32 5 x 5 | 30 / 30 | none | 7 / 7 |
| sensor | STM32G031K8 | QFN32 5 x 5 | 21 / 30 | nine | 4 / 5 |

The four MCUs were chosen from what the KiCad symbol library holds [kicad-lib], so every pin name, pin number and alternate-function list comes from the library and not from memory.
The flight MCU needs two FDCAN (one per ESC), six UART instances (two rings, sensor link, radio, compute, BMS or debug), two to three SPI, I2C for the barometer and BMS, five ADC channels, two PWM outputs on two different timers, and about 12 interrupt lines.
The DMA channel count is [recall] (G4 16, G071 7, G031 5).  The flight MCU has no DMA headroom left.

How the map is made and checked:

- `pinalloc.py` is a backtracking allocator.  It reads the alternate functions from the KiCad symbols, takes the requirements from `hw_interface.py`, and writes `pinmap.json`.
- `pinmap_check.py` does not import the allocator.  It re-reads `pinmap.json` and the library and runs 59 checks: pin exists and its number matches, function is on the pin's list, no pin used twice, no reserved pin used (debug, reset, crystal), one peripheral instance per bus group, one timer channel per signal, no two PWM of different frequency on one timer, EXTI lines distinct, DMA requests fit, ADC channels distinct, ESC phase currents on different ADCs, ESC gates and break on TIM1, and the G031K8 rejection above.  59 PASS, 0 FAIL.
- The schematics are checked against the pin map by `tests/test_boards.py` (pin numbers of every MCU pin in the .kicad_sch).

ESC pin choices that matter: six gate signals and the break input (FAULT_N) on TIM1, phase currents A and B on different ADCs for simultaneous sampling, encoder on SPI3, FDCAN1 for the flight link.

## 4. Interface file and changes for other boards

`hw_interface.json` is the file the other engineers read.  It holds the MCU pin tables, CAN FD frames to the ESCs, ring RS-485 frames, steering servo bus, sensor-board link, I2C and SPI device lists, analog scaling, boot modes, loop rates and the kill and arm rules.
All 77 rows of the power-board interface (`hw_interface_power.json` [repo]) are covered: 77 of 77.

Changes the other boards must make (also in `meta.changes_for_other_boards`):

| board | change | why |
|---|---|---|
| ESC | replace the RS-485 transceiver U10 by a CAN FD transceiver; CMD_TX and CMD_RX become FDCAN1_TX and FDCAN1_RX; delete CMD_DE; J5 pins 1 and 2 become CAN_H and CAN_L | the flight MCU has FDCAN, and one CAN pair serves both ESCs of one side without a DE line |
| ESC | FAULT_N goes to the MCU twice: a GPIO (input only) and TIM1 break (active low); the 10 k pull-up becomes a 10 k pull-DOWN; the ESC never drives the line | a dead flight board must read as "stop" (finding 1) |
| ESC | MCU pin map from `pinmap.json`; the old stub symbol has 27 named pins in a different order | the old stub is not a real MCU |
| rotor | STM32G071KB instead of G031K8; USART3 for servo bus B | finding 3 |
| power | two ring-feed switches (eFuse class) from VBUS to brush carriers A and B, with EN_RING_A, EN_RING_B, FLT_RING_A, FLT_RING_B on a second 6-pin connector | today J6 has no pin for them, and the rotor boards need an enable from the avionics [repo power findings] |
| body (CAD) | sensor board volume: round 22 mm diameter, about 8 mm high (see section 5) | finding 2 |

## 5. Boards

### Flight board

`boards/flight/circuit.py` defines the circuit.  `build.py` writes the KiCad 7 schematic (A0 sheet, 800 px wide PNG), a PDF, a BOM, a KiCad netlist, and a SPICE deck of the board alone.
It holds: the 5 V input with reverse-polarity and TVS protection, a 3.3 V LDO and the analog 3.3 V filter, the STM32G474 with decoupling and an 8 MHz crystal (12 pF load capacitors; the crystal and its load are [assumed], not chosen), two CAN FD transceivers with ESD, three RS-485 transceivers (rings A and B, sensor link) with 120 ohm termination and fail-safe bias, the servo-bus tri-state buffer, IMU 1, barometer, the five analog front ends (input current, 12 V, 5 V, pack voltage, temperatures), the kill chain, load switches for compute, camera and the sensor board, buzzer, and test points.

| check | result |
|---|---|
| ERC (own checker, see section 8) | 0 errors, 0 warnings |
| KiCad netlist versus SPICE netlist | consistent: 597 pins and 137 nets compared |
| layout problems (wires, labels, overlaps) | 0 |
| area | 2963 of 4400 mm2 usable on two faces, fill 0.67 [calc] |
| stack height | 7.1 mm against 8.0 mm [CAD z 84 to 92]: fits (part heights are a [recall] table in `fitcheck.py`, so the margin of 0.9 mm is soft) |

The 220 uF hold-up capacitor on the 5 V rail was first an aluminium can 6.3 x 5.8 mm.  That made the stack 10.1 mm.  It is now a case-D polymer tantalum, 7.3 x 4.3 x 2.8 mm [recall].
Connectors are left out of the height test.  They would be wire pads or low-profile parts.

### Sensor board

Round, 22 mm diameter, 1.0 mm board, 0402 and 0603 passives.  Parts: link connector and 5 V protection, 3.3 V LDO, STM32G031K8, IMU 2 (SPI), time-of-flight sensor (I2C), optical-flow sensor (SPI), RS-485 transceiver with ESD and 120 ohm termination, SWD header, test points.
ERC 0 errors.  Consistent: 124 pins and 28 nets compared.

| check | result |
|---|---|
| area | 401 of 669 mm2 usable, fill 0.60 [calc] |
| stack height | 7.15 mm (top 1.75, board 1.0, bottom 4.4; heights [recall]) against 4.0 mm [CAD]: does NOT fit |

Change needed: the CAD volume `flow_tof_board` (COM z -141 [CAD], 20 x 20 x 4 mm at z -143 to -139) becomes a cylinder of 22 mm diameter and about 8 mm height.  Even with every part on one face the stack is 1.0 + 4.4 = 5.4 mm [calc], so 4 mm cannot be met with this flow sensor.
Neither direction is free in the CAD.  Growing up to z -135 meets brush_carrier_A (COM z -136.5 [CAD]) and drum_sleeve_A (COM z -136 [CAD]).  Growing down to z -147 meets pole_disc_A (COM z -145 [CAD]) and the lock nose of A (COM z -145.5 [CAD]).  The body engineer must find the 8 mm or choose a lower flow sensor.
The flow sensor optics need a view of the floor, so the bottom face is the sensor face.

A SPICE deck of the sensor board exists (`sensor_board_only.cir`).  No sim uses it yet.  S-A3 models the sensor link with the flight-end parts from the flight circuit and a 120 ohm far end, not with the sensor-board netlist.

### BOM

`boards/flight/bom.csv` has 121 lines for 176 parts.  `boards/sensor/bom.csv` has 35 lines for 38 parts.
Every line has a spec the real part must meet, a SPICE model name, and "MPN verified: no".
29 flight lines and 7 sensor lines carry a "Candidate MPN" (for example STM32G474VET6, MAX3485, TCAN1042, TPD4E05U06, 74LVC1G-series gates, MAX6369, ICM-42688-P, BMP388, VL53L1X, PMW3901MB-TXQT).  Each one is tagged [recall].  None was checked against a datasheet or a stock list.  They name a family to look at, not a chosen part.
The other lines (resistors, capacitors, connectors, test points, crystal, buzzer) have a value and a spec but no candidate MPN.
The MCU symbols and pin numbers come from the KiCad library [kicad-lib].  Stock, price and package height of every part are unchecked.

## 6. Kill chain and arming

Design (flight board, real gates in the netlist, behavioural models in SPICE):

1. External watchdog WDOG_TIM (10 ms class [assumed]) fed by the MCU at 1 kHz.  Its window opens after the first kick, so boot does not trip it.
2. A watchdog fail is the watchdog output NOR-ed with WD_ARM_N (the firmware arms the watchdog).  It is OR-ed with the firmware KILL_REQ.  The result sets a latch (OR plus AND with a power-on-reset signal).  Only a power cycle clears it.
3. Arm gate: ESTOP_OK AND ARMSW_OK AND MOTOR_EN AND NOT latched gives KILL_STATE.
4. KILL_STATE drives FAULT_N of both ESCs through a push-pull gate.  The ESC side has a 10 k pull-down.  FAULT_N high means run.  FAULT_N is also the TIM1 break input of each ESC, which holds all six gates low.
5. The latch also drives BMS DFETOFF through an RC delay (100 k and 220 n, time constant 22 ms [calc]), so a short glitch does not open the pack.

Sim S-A4 (section 7) checks each path.  It uses the real flight netlist.  The MCU is a stub: its pins are driven by a pulse source that the sim script sets, not by firmware.

Things the design does not do, on purpose or by limit:

- A dead MCU that never boots keeps FAULT_N low and does not open the pack.  If it should, the watchdog would have to be armed by hardware.  That costs a false trip at every boot.
- The e-stop is not latched in hardware.  The firmware drops MOTOR_EN on ESTOP_RD.
- Loss of the flight 3.3 V is a fault for the motors (FAULT_N low in 56 us [sim]) but not for the pack.
- The 20 ms between stage 1 and stage 2 is [assumed], carried over from the repo power findings.

## 7. Circuit sims

All six pass: 47 criteria in total.  Each script writes a JSON and a PNG into `sims/out/`.  Each sim reads the circuit from `boards/*/circuit.py`, the same file that makes the KiCad schematic.  Pass criteria that contain [assumed] numbers were set by me, not by a datasheet.

| sim | question | result | plot |
|---|---|---|---|
| S-A1 `s_a1_power` | Do the rails come up in order, does 3V3D survive a bus sag, what happens in a collapse? | Order 12 V, 5 V, LDO, 3V3D.  3V3D peak 3.28 V, one clean rise, 3.28 V steady [sim].  2.8 A servo move: 5 V moves 0.7 mV, 3V3D moves nothing visible.  Sag to 14.5 V for 20 ms: 12 V stays above 11.98 V, 3V3D stays up.  Collapse to 8 V: 3V3D below 2.7 V after 0.72 ms, below the gate minimum after 1.04 ms, back up 1.1 ms after the bus returns.  FAULT_N never goes high [sim] | `sims/out/s_a1_power.png` |
| S-A2 `s_a2_adc` | Do the analog front ends meet 12-bit accuracy, and how fast do they see a collapse? | Worst static charge-sharing error 0.34 LSB (pack voltage, after the divider change to 47 k / 4k7; it was 0.59 LSB with the first divider).  Pack channel settles to 1.5 LSB in 3.8 ms, the others in 0.6 to 1.4 ms.  Collapse is seen at the ADC pin in 0.59 ms, worst case 1.6 ms with a 1 kHz scan.  20 kHz ripple at the current sense: 7.8 mV at the pin, but it aliases to 9.5 LSB in a 1 kHz scan, so the firmware must oversample [sim] | `sims/out/s_a2_adc.png` |
| S-A3 `s_a3_buses` | Do the ring link, sensor link and steering servo bus work at 1 Mbit/s with the board's own termination and bias? | Ring link: 0 errors, eye 2.0 V, idle differential 319 mV (above 200 mV).  A 2 us brush bounce gives 2 bit errors, so the protocol needs CRC and retry.  Sensor link: 0 errors, eye 2.06 V, also with injected 20 kHz inverter noise; idle 236 mV.  Servo bus: far-end high 3.30 V, low 0.016 V, rise 9.9 ns, 0 errors [sim] | `sims/out/s_a3_buses.png` |
| S-A4 `s_a4_kill` | Does the hardware alone disable the motors and open the pack when the MCU hangs, and is it safe at power-up? | Power-up with the MCU in reset: FAULT_N low, DFETOFF low.  E-stop open to FAULT_N low: 52 us.  Closing to release: 13 us.  MCU hang: FAULT_N low after 9.5 ms, DFETOFF high after 25 ms.  Kill stays latched after the MCU "recovers".  KILL_REQ: DFETOFF high in 15.7 ms.  Flight 3.3 V lost: FAULT_N low in 56 us, pack stays closed [sim] | `sims/out/s_a4_kill.png` |
| S-A5 `s_a5_imu_noise` | How much 10 kHz ESC PWM noise on the shared supply reaches the IMU supply? | 41.6 dB at the IMU supply (3V3S), 31.4 dB at the ADC supply (3V3A), 0.9 dB at 3V3D, at 10 kHz.  50 mV pk-pk noise in leaves 0.88 mV at the IMU supply and 2.46 mV at the ADC supply.  The 10 kHz line at the IMU supply is 266 uV [sim] | `sims/out/s_a5_imu_noise.png` |
| `s_imu_mount` | Can a soft mount alone clean the IMU? | A 20 Hz, damping 0.3 mount gives transmissibility 0.13 at 100 Hz and 0.028 at 430 Hz, sag 0.62 mm.  It does not remove the 1P line (28 Hz: 1.02).  A firmware notch is required.  Phase lag at 8 Hz: 2.4 degrees [calc] | `sims/out/s_imu_mount.png` |

What changed because of the sims:

- S-A5 first gave 10 dB at 10 kHz for 4.7 ohm plus 10 uF plus ferrite.  Now the analog 3.3 V is 12 ohm plus 47 uF, and the criterion is met.  The ferrite stays as a DC resistance of 0.1 ohm in the model.
- S-A2 made the pack-voltage divider 47 k over 4k7 (ratio 0.0909 [calc]).
- S-A4 found the open-drain FAULT_N hole (finding 1).
- S-A1 showed the 12 V rail rejects the 14.5 V sag fully, so the power board is not the weak point.  The hold-up in a true collapse is 0.7 ms [sim], too short to do anything but reset.

ESD was not simulated, for lack of time.  The flight and sensor netlists contain generic TVS diode models (`D_TVS5` in `lib/models/avionics.lib`, [assumed] clamp parameters) and ESD array symbols, but no 8 kV pulse was run and there is no vendor ESD model.  The arrays are in the BOM by class and candidate MPN only.

## 8. Fidelity of every model

| model | what it is | what it misses |
|---|---|---|
| own ERC (`lib/erc.py`) | rules re-implemented from KiCad 8 names on the connectivity that kicad-cli 7.0.11 computed; pin conflict matrix from [recall] | kicad-cli 7.0.11 has no ERC.  Off-grid, hierarchy, bus, unit rules are not checked.  Not the real KiCad ERC |
| KiCad versus SPICE consistency | same pins on same nets in both netlists | does not prove that either is right |
| averaged buck (BUCKIC_AVG, repo) | DC and slow response | no switching ripple.  Line rejection through the power board is ideal and not predicted |
| LDO | behavioural | no dropout shape, no real PSRR curve |
| gates, watchdog (`lib/models/avionics.lib`) | behavioural, 74LVC-class levels [recall] | no real delays, thresholds or supply-collapse behaviour; the gate minimum supply 1.65 V is [recall] |
| WDOG_TIM | 10 ms timeout and window [assumed] | not a model of any real supervisor part |
| ADC_SAR (repo) | sampling capacitor 5 pF, switch 1 kohm [assumed] | not from the STM32G4 datasheet |
| RS-485 transceiver and UART node | behavioural, no hysteresis, no input threshold spread | no EMC test |
| cable | lossless 60 ohm LC ladder, 5.3 ns per metre [assumed] | no loss, no crosstalk with the phase leads |
| slip ring | RC 30 mohm, 10 mohm rms noise, no wear [repo S7 pattern] | brush bounce shape and duration [assumed] |
| injected noise | 0.5 V common mode, 50 mV differential, 20 ns edges at 20 kHz; 50 mV at 10 kHz on the supply | all [assumed], not measured |
| IMU mount | 1 degree-of-freedom spring and damper | not the real foam |
| MCU in the sims | pulse sources that act as the pins | the firmware binary does not drive the circuit |
| firmware kernels on host | the same C++ as in the cross-build, compiled with g++ | host float behaviour, not Cortex-M4F |
| QEMU | exact instruction count of the compiled Cortex-M4 code, 1 instruction = 1 ns by `-icount shift=0`, calibrated with a 2-instruction loop (2.00 per iteration) | QEMU has no pipeline, no flash wait states, no bus contention.  Cycles are the count times a static cycles-per-instruction table from [recall] of the Cortex-M4 manual, shown as low, table and high |
| fit check (`fitcheck.py`) | footprint bounding boxes from the KiCad library, connectors as a pad row, area fill from the sum of boxes | not a placement.  Not a routed board.  Heights of real packages can differ by 0.1 to 0.3 mm |

## 9. Compute budget

Kernels: `bench/src/controller.cpp` (port of `flight/controller.py`), `foc.cpp` (10 kHz supervisory current loop with SVPWM), `imu_filter.cpp` (gyro chain with notch, Madgwick, complementary).  Plain C++17, float32, no heap, no exceptions, no RTTI.
Cross-compiled with arm-none-eabi-gcc `-O2 -mcpu=cortex-m4 -mfloat-abi=hard -mfpu=fpv4-sp-d16`.

Tests on the host (`host_test`, 32 PASS lines, 0 FAIL):

- 23 of 23 vectors from `flight/test_vectors.json` [repo] reproduce (largest rotor speed error 4.9e-6, state error 5.5e-8).  The vectors need `az_max` 3.0; the flight value is 1.8 (hand-off).
- FOC current step: 10 to 90 % rise in 0.25 ms, overshoot 0.1 %, |id| after 3 ms under 0.03 A, final iq 25.0 A.  SVPWM line voltage error 0.008 V.  Over-current and under-voltage cuts work.
- Gyro notch: gain 0.995 at 5 Hz, 0.0000 at 28 Hz and 56 Hz, 0.917 at 100 Hz.
- Madgwick: roll 0.1999 rad after 20 s against 0.2000, gyro bias 0.02 rad/s.  Complementary: 0.2200 rad, so it carries a 0.02 rad error from the same bias.  The complementary filter needs a bias estimate or a smaller gain if it is used.

Size (arm-none-eabi-size, `-O2`):

| object | text bytes |
|---|---|
| controller | 2644 |
| foc | 2428 |
| imu_filter | 1876 |
| whole benchmark image with start-up, newlib-nano libm and the loop | 13772 |

That is 6.9 KB of kernel code against 512 KB flash on the flight MCU and 128 KB on the ESC MCU [kicad-lib description for the G474; ESC flash size is [recall]].

Cycles and load at 170 MHz [assumed clock, G4 maximum from the library description]:

| kernel | instructions per call [sim] | cycles low / table / high [calc] | time at 170 MHz (table) |
|---|---|---|---|
| controller fly | 547 | 732 / 1019 / 1222 | 6.0 us |
| FOC step | 265 | 324 / 437 / 524 | 2.6 us |
| gyro chain, 3 axes | 158 | 176 / 310 / 372 | 1.8 us |
| Madgwick update | 127 | 217 / 323 / 387 | 1.9 us |
| complementary update | 86 | 150 / 226 / 271 | 1.3 us |

| load | low | table | high |
|---|---|---|---|
| flight MCU: 1 kHz gyro chain and Madgwick, 500 Hz controller and notch update | 0.9 % | 1.2 % | 1.3 % |
| ESC MCU: FOC at 10 kHz | 3.4 % | 4.0 % | 4.6 % |
| ESC MCU: FOC at 20 kHz | 6.8 % | 8.1 % | 9.1 % |

The load includes allowances of 600 cycles per 1 kHz tick and 250 cycles per FOC tick for interrupt entry, DMA and drivers.  Those are [assumed].
The load is low because these kernels are small.  What is not counted: the real ADC, encoder and CAN driver code, CAN frame handling at 20 frames per ms, RS-485 CRC, the radio parser, logging, the bootloader.
Even at five times the table figure the flight MCU is under 10 %.  The ESC at 20 kHz has the least margin, and its real driver cost is the unknown.

## 10. Hand-offs to other engineers

- Controller: `az_max` must be 1.8 m/s2 in flight (climb limit at the 2060 rpm limit [repo power findings]).  The vectors use 3.0.
- Landing voltage: land at about 27 V.  The BMS under-voltage trip belongs below 26 V and is a BMS setting.
- Serialisation: only one servo above 1 A moves at a time.  The flight firmware sequences moves.
- VBUS divider 47 k over 4k7, ratio 0.0909 [calc].  The firmware scale constant is in `hw_interface.json` `analog_scaling_flight`.
- IMU: soft mount (20 Hz, damping 0.3 starting point) plus a firmware notch at 28 Hz and 56 Hz (1P and 2P).  The mount alone does not remove 1P.
- ADC: oversample (hardware oversampler, 16 samples) on the current channel, or the 20 kHz ripple aliases to 9.5 LSB.
- FDCAN pins: do not use BOOT0 or PB8 for FDCAN_RX.
- Reboot: after a bus collapse the flight MCU resets and boots disarmed.  Keep nothing in RAM that must survive.
- E-stop: firmware drops MOTOR_EN when ESTOP_RD falls.
- Link CRC: ring and sensor links need CRC-16 and retry (2 bit errors with a 2 us bounce).

## 11. Decisions for Forest

| id | question | recommendation (built here) |
|---|---|---|
| D1 | Move the ESC command link from RS-485 to CAN FD? | Yes.  The G474 has three FDCAN.  The ESC board change is in section 4 |
| D2 | Rotor MCU STM32G071KB instead of G031K8? | Yes.  The G031K8 cannot hold three UARTs on separate pins.  Same package.  No spare pins left |
| D3 | Add ring-feed switches and enables to the power board? | Yes.  The rotor boards need an enable from the avionics, and J6 has no pin for it |
| D4 | Change the sensor board to round 22 mm, about 8 mm high? | Yes.  The 20 mm square cannot enter the 24 mm bore.  Needs a body CAD change: both ends of the 8 mm run into carrier A parts, so the body engineer must find the room or pick a lower flow sensor |
| D5 | Kill chain: FAULT_N push-pull from the flight board, 10 k pull-down on the ESC, latched watchdog, pack opens 20 ms after stage 1? | Yes.  Costs an ESC board change.  The alternative leaves a dead flight board reading as "run" |
| D6 | Flight MCU STM32G474 in LQFP100? | Yes.  76 of 86 GPIO used, DMA full.  A bigger part (LQFP128 class) would not fit the 50 mm board with the rest |

## 12. Untested hardware and unproven, ranked

1. **No firmware in the loop.**  The circuit sims drive the MCU pins with pulse sources.  The kernels run on the host and in QEMU, but the same binary has not driven the real netlist.  The kill chain has not been tested with firmware that really hangs.
2. **Kill chain on real parts.**  The gates and the watchdog are behavioural.  Real delays, thresholds, start-up states of 74LVC-class gates at 0 to 1.65 V supply [recall], and the watchdog part (not chosen) can all change the power-up and collapse results.  The first power-up of a real board must be done with the motors disconnected.
3. **FAULT_N through the ESC.**  The ESC board change (pull-down, input-only, break pin) is not made.  A mis-wired board brings back finding 1.
4. **Fit.**  The flight board fits by an area and height heuristic only.  No placement, no routing, no thermal, no connector choice.  The sensor board does not fit the CAD volume until the body changes.
5. **Part numbers.**  The candidate MPNs are [recall] and none is verified.  Package heights, ratings and availability are open for every part.
6. **Supply ripple and noise.**  The buck is averaged, so switching ripple through the power board is not predicted.  The 50 mV at 10 kHz is [assumed].  The IMU's real power-supply rejection is not known, so the 40 dB and 1 mV targets are [assumed].  The ADC supply noise of 2.5 mV is about 3 LSB.
7. **Bus collapse hold-up.**  0.72 ms is from a behavioural model with assumed loads (150 mA on 3V3D, 1.4 A on 5 V).  The brown-out level 2.7 V is [assumed].
8. **Ring and sensor links.**  Cable loss, crosstalk with the 50 A phase leads at 20 kHz, brush bounce shape and duration, and real slip-ring noise are all [assumed].  The 2 us bounce gave 2 errors, so retry is needed.
9. **Cycles.**  Counts are exact for QEMU and the compiled code.  Cycle figures use a [recall] table.  No flash wait states, no bus contention, no real driver code.  The ESC at 20 kHz has the least margin.
10. **Vibration.**  The mount is a 1 degree-of-freedom calculation, not a test on foam.  The notch frequency depends on the real rotor speed range.
11. **ESD.**  Not simulated.  The protection arrays are in the BOM by class.
12. **Own ERC.**  Not the real KiCad ERC.  Run the KiCad 8 ERC when it is available.
13. **EMC, thermal, mass.**  Not done.  The flight board mass (12 g [CAD]) was not rebuilt from the BOM.
14. **Complementary filter.**  Carries a 0.02 rad error from a 0.02 rad/s gyro bias.  Use Madgwick or add a bias estimate.
15. **Clock tree.**  The 8 MHz crystal and its 12 pF loads are [assumed].  PLL settings for 170 MHz, CAN FD bit timing at 5 Mbit/s and the baud error at 1 Mbit/s were not computed.

## 13. Checks that were run

| check | result |
|---|---|
| `pinmap_check.py` | 59 PASS, 0 FAIL |
| `hw_interface.py` coverage of the power interface | 77 of 77 |
| flight board ERC | 0 errors, 0 warnings |
| sensor board ERC | 0 errors, 0 warnings |
| KiCad versus SPICE | flight 597 pins and 137 nets, sensor 124 pins and 28 nets: consistent |
| fit check | flight fits (7.1 of 8.0 mm); sensor area fits, height does not (7.15 of 4.0 mm) |
| sims | 6 of 6 pass, 47 criteria |
| host tests | 32 PASS, 0 FAIL, including 23 of 23 controller vectors |
| cross-compile | builds with no warnings that stop the build; sizes in section 9 |
| QEMU calibration | 2.00 instructions per iteration of a 2-instruction loop |
| pytest | 28 passed, 0 failed |

I looked at the sensor schematic PNG (four sections, one cosmetic overlap: the labels of test points TP3 and TP4 run together) and at the kill-chain plot (FAULT_N and DFETOFF follow the described order).
