# Cephalo-0 electronics: part candidates (no final choice made)

Status: shortlist for Forest and the mechanical/system engineers. Nothing here is selected. The circuit models in `lib/models`
are generic: they carry the electrical class of each part (voltage, current, Rds(on), gain), not a vendor model.

## How to read the tags

| Tag | Meaning |
| --- | --- |
| `[datasheet <url>]` | I opened the datasheet and read the number. **No number in this file has this tag.** The session had no network route to vendor sites (WebFetch failed with "host not resolved" for ti.com, st.com, bosch-sensortec.com, infineon.com, farnell.com, sparkfun.com, and one battery-store mirror). |
| `[web-search <url>]` | The number was stated in the text a web search returned about that vendor or distributor page. I did not open the document. Better than memory, still unverified. |
| `[recall]` | From my memory. Treat as a lead to check, not a fact. A part number tagged `[recall]` may be wrong or obsolete. |

Rule followed: no part number was made up. Where I was not sure a number exists, the line says "class only".
Every candidate needs its datasheet read before it goes on a BOM. The BOM written by `examples/run_example.py` has the column
"MPN verified" set to "no (generic part)" for every row for the same reason.

## System numbers the candidates are measured against

These come from the models and the rotor study, not from the parts.

| Item | Value | Source |
| --- | --- | --- |
| Pack | 6S Li-ion, 25.2 V full, about 22 V nominal sag target | [assumed] 6S per the task text |
| Phase current per rotor, stall/limit | 30 A | [assumed] task text ("30 A / 6S") |
| Hover torque and speed per rotor | 1.42 N m at 1378 rpm | [repo] `coax_bands_out.txt` as used in `examples/rotor_drive_circuit.py` |
| Motor constants used in the sims | KE 0.064 V s/rad (phase peak), R 0.03 ohm, L 60 uH, 7 pole pairs | [assumed] placeholder, no motor chosen |
| PWM | 20 kHz centre-aligned, 100 ns dead time | [assumed] |

## 1. MCU (needs 2 or more complementary PWM channels with dead time for rotor commutation; two rotors need 2 x 3 phases)

| Candidate | Why it is on the list | What to check | Tags |
| --- | --- | --- | --- |
| **ST STM32G474** (family: RE, CE, VE, MB, MC ...) | Cortex-M4 at up to 170 MHz. Advanced motor-control timers with dead-time generation and emergency stop. Enough timer resources for two three-phase drives plus a servo UART. | The exact number of advanced timers depends on the variant. The search text contradicted itself between variants (one page showed none, which looks like a table artifact). Read the ordering table. Check ADC channel count for 2 shunts + 2 bus + 6 back-EMF. | 170 MHz core, advanced timers with dead time: `[web-search https://www.st.com/en/microcontrollers-microprocessors/stm32g474re.html]`. "Three 16-bit 8-channel advanced timers" on the xB/xC/xE page: `[web-search https://www.st.com/en/microcontrollers-microprocessors/stm32g474mb.html]`. FDCAN, 5 ADCs, 4 comparators: `[recall]` |
| **ST STM32G431** | Same core and peripherals family, smaller and cheaper; fewer pins. One drive per MCU would fit. | Timer count (I recall TIM1 and TIM8 are both present, so two drives may fit) and pin count. | `[recall]` for everything on this row |
| **TI TMS320F280049C** (C2000) | ePWM modules with hardware dead band and trip zones, built for motor control. Heavier toolchain. | Toolchain licence and cost, board area, whether its 100 MHz clock is enough for a 20 kHz 2-rotor loop. | `[recall]` for everything on this row |

## 2. IMU

| Candidate | Why | What to check | Tags |
| --- | --- | --- | --- |
| **TDK InvenSense ICM-42688-P** | Low-noise 6-axis, SPI, 2 kB FIFO, external clock input. | Vibration rectification near two rotors; datasheet noise figures at the chosen bandwidth. | Gyro noise 2.8 mdps/rtHz, accel noise 70 ug/rtHz, 2.5 x 3 mm LGA-14, -40 to +85 C, I3C/I2C/SPI, 2 kB FIFO, datasheet DS-000347 v1.8 (2023-07-27): `[web-search https://invensense.tdk.com/products/icm-42688-p/]` and `[web-search https://invensense.tdk.com/?p=9240]` |
| **Bosch BMI270** | Common 6-axis part, SPI, low power. | Gyro noise and vibration behaviour. | `[recall]` |
| **ST LSM6DSO** | 6-axis, SPI/I2C, machine-learning core not needed. | Gyro noise at the used ODR. | `[recall]` |

## 3. Barometer

| Candidate | Why | What to check | Tags |
| --- | --- | --- | --- |
| **Bosch BMP390** | Digital, I2C/SPI, good relative accuracy for altitude hold. | Prop-wash pressure error (needs a foam cover and a vent away from the rotors). The Bosch flyer says its data is preliminary. | Relative accuracy typ. +-0.03 hPa (700 to 1100 hPa, 25 to 40 C), absolute +-0.50 hPa (300 to 1100 hPa, 0 to 65 C), datasheet BST-BMP390-DS002: `[web-search https://www.bosch-sensortec.com/media/boschsensortec/downloads/product_flyer/bst-bmp390-fl000.pdf]` |
| **TE MS5611** | Widely used altimeter part. | Resolution vs BMP390, supply and interface. | `[recall]` |
| **Infineon DPS310** | Digital, I2C/SPI, small. | Lifecycle status (check before use). | `[recall]` |

## 4. Current and voltage sensing

| Candidate | Role | What to check | Tags |
| --- | --- | --- | --- |
| **TI INA240** (A1 to A4) | Low-side or phase shunt amplifier with enhanced PWM rejection. The board model `CSA` (gain 20, 300 kHz) stands for gain A1. | Settling time after a PWM edge versus the ADC sample point; this is exactly what the co-simulation can test once the real amplifier model exists. | Gains 20/50/100/200 V/V, common mode -4 to 80 V, max offset 25 uV, CMRR 132 dB DC and 93 dB at 50 kHz, max Iq 2.4 mA, TSSOP-8 and SOIC-8, -40 to +125 C, datasheet SBOS662C: `[web-search https://www.ti.com/product/INA240/datasheet]`. Bandwidth and settling time: not found in the search text, read the datasheet. |
| **TI INA181** | Cheaper bidirectional shunt amplifier. | Whether its PWM rejection is good enough for low-side shunts at 20 kHz. | `[recall]` |
| **TI INA228** | Pack-level monitor: bus voltage, current, charge, over an I2C bus. | Maximum bus voltage (I recall 85 V), shunt size for 30 A, accuracy. | `[recall]` |
| Bus and phase voltage | Resistor dividers into the MCU ADC (as in the board: 100k/13k for the bus, 75k/10k for back-EMF). | 0.1 % resistors if the bus voltage is used for torque calibration. | class only |
| Shunt resistor | 1 mohm, 3 W, 4-terminal, 1 % or better (BOM row RSH1). | Self heating at 30 A (0.9 W), thermal EMF. | class only, no part number claimed |

## 5. Power MOSFETs and gate drivers (30 A, 6S)

Class needed (from BOM rows Q3..Q8): N-channel, Vds >= 60 V, Rds(on) <= 3 mohm at 10 V gate, Qg <= 80 nC, 60 A.

| Candidate | Role | What to check | Tags |
| --- | --- | --- | --- |
| **TI CSD19532Q5B** | 100 V N-MOSFET, the FET used on TI's DRV8353RS evaluation module. | Rds(on) and Qg against the class above (I recall about 4.9 mohm, which would miss the 3 mohm target). A 100 V rating is more than a 6S bus needs. | Used on the DRV8353RS-EVM (15 A, 3-phase): `[web-search https://www.ti.com/product/DRV8353]`. Rds(on) value: `[recall]` |
| **Infineon BSC014N06NS** | 60 V N-MOSFET in a small power package. | Part number and package must be checked; Rds(on) near 1.4 mohm is my recollection. | `[recall]` |
| **TI DRV8353RS** | Smart 3-phase gate driver, SPI, adjustable slew and dead time, optional integrated buck and current-shunt amplifiers. Replaces three discrete drivers plus bootstrap parts in the model. | The board model uses three discrete half-bridge drivers (`HBDRV`). Using this part means a new model. TI notes a newer part (DRV8363) exists. | 9 to 100 V, gate-drive peak source 50 mA to 1 A and sink 100 mA to 2 A, 350 mA buck, integrated triple current-shunt amplifiers, -40 to 125 C, datasheet SLVSDY6A (June 2019): `[web-search https://www.ti.com/product/DRV8353]` |
| **TI DRV8323RS** | Same idea at a lower voltage rating. | Maximum supply voltage (I recall 60 V) against a 6S pack with spikes. | `[recall]` |
| **TI UCC27211** | Discrete half-bridge driver, as the board model assumes. | Bootstrap diode, dead time set by the MCU (100 ns in the model). | `[recall]` |

## 6. Buck regulator for the servo rail (input up to 25.2 V, output about 7 to 12 V, current to be set by the servo count)

The rail voltage and current are not fixed yet: they depend on which bus servo is used (a mechanical decision). The library model
`BUCK_SYNC`/`BUCK_AVG` is validated for steady state and ripple only, not for any of these parts.

| Candidate | Why | What to check | Tags |
| --- | --- | --- | --- |
| **TI TPS54560B** | 60 V input buck, around 5 A. | Output current margin and thermal pad area. | `[recall]` |
| **Analog Devices LT8640S** | Low-EMI synchronous buck, higher current. | Cost, EMI near the IMU and barometer. | `[recall]` |
| **TI LMR33630** | 36 V input, 3 A, small. | 3 A may be too small for many servos at stall. | `[recall]` |

## 7. Slip rings (about 8 to 12 circuits)

The ring current rating is a real constraint. A 30 A pole needs many parallel 2 A rings. See open problem 2 in README.md.

| Candidate | Why | What to check | Tags |
| --- | --- | --- | --- |
| **SenRing SNM022A-12** | 22 mm body, 12 circuits at 2 A, capsule type. | Contact resistance, noise on the UART bus (the model `SLIPRING12` has 30 mohm per brush as a placeholder), life at the rotor speed. | Body diameter 22.00 mm, length 26 mm, 12 circuits x 2 A: `[web-search https://cdn.sparkfun.com/datasheets/Robotics/SNM022A-12 updated.pdf]` |
| **Moflon MC260 (capsule series)** | Capsule line, 22 mm class, 2 A signal rings, up to 12 circuits for the MC260. | I found no datasheet confirming a 12-circuit 2 A MC260 variant; ask Moflon. | `[web-search https://moflon.com/pdf/mc_catalog.pdf]` |
| **Moflon MT12012 (through-bore)** | 12 rings, variants that mix 10 A power rings with 2 A signal rings. 117 mm long. | Length and through-bore fit; whether 10 A rings can be paralleled for 30 A. | `[web-search https://www.moflon.com/mt120.html]` |

## 8. Position sensing (rotor commutation and joint encoders)

| Candidate | Role | What to check | Tags |
| --- | --- | --- | --- |
| **ams OSRAM / Infineon AS5047P** | 14-bit absolute magnetic encoder, SPI, ABI and UVW outputs, 14-pin TSSOP. UVW output can feed six-step commutation. | Lifecycle: the German ams OSRAM page said "discontinued" while Octopart said "production". The datasheet is now on the Infineon site. Magnet and air gap. | 14-bit, SPI, ABI and UVW, up to 28 krpm, TSSOP-14: `[web-search https://www.infineon.com/row/public/documents/24/49/infineon-as5047p-datasheet-en.pdf]` and `[web-search https://ams-osram.com/as5047p]` |
| **MPS MA730** | 14-bit magnetic angle sensor, SPI. | Part number to be confirmed (could be MA702 or MA730 family). | `[recall]` |
| **TI DRV5013** | Digital Hall latch, three of them give the Hall code for six-step. | Switching point, placement 30 electrical degrees from the flat tops (see `cosim/firmware.py`, `HALL_PLACEMENT_DEG`). | `[recall]` |

## 9. Cells and packs (2S to 6S, 10C or more)

| Candidate | Why | What to check | Tags |
| --- | --- | --- | --- |
| **Molicel INR21700-P42A** | High-drain 21700 cell. 6S1P gives 4.2 Ah, so 30 A is about 7C of the pack. | The 45 A "continuous" figure is temperature limited and its test conditions are unclear. A forum bench test argued about 30 A continuous to an 80 C cell skin. Cell resistance sets the sag (pack model R0 in the sims is per cell, 12 mohm, [assumed]). | 4200 mAh, 45 A continuous, datasheet "INR21700P42A V4 80092": `[web-search https://www.rcscomponents.kiev.ua/datasheets/INR21700P42A-V4-80092.pdf]`. The 30 A bench opinion: `[web-search https://www.e-cigarette-forum.com/threads/bench-test-results-molicel-p42a-2022-dated-45a-4000mah-21700.979123]` (informal, not a manufacturer figure) |
| **Molicel INR18650-P28A** | Smaller high-drain cell. | Capacity, rated current. | `[recall]` |
| **6S LiPo hobby pack, 10C or more** | Lighter for a given current. Class only. | Weight, connector (XT60 class), balance lead, cell count versus 6S bus design. | class only, no manufacturer or part number claimed |

## Not found or not done

- No datasheet was opened (no network route to vendor sites). All real numbers need a datasheet check.
- No candidate was simulated with a vendor SPICE model. The library models are generic.
- Fuses, connectors, ESD parts, crystals, and the servo bus transceiver were not surveyed.
- Costs and stock were not checked.
