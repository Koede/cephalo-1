# Verified bill of materials, Pointer Half-Gauntlet (R2)

Frame as in the CAD (mm, g, N, N·m). Tags: (calc), (looked up: S#, sources at the end), (guess).
**Limit of this check:** pololu.com, adafruit.com, digikey, ti.com and similar hosts were blocked by the session proxy. Every "looked up" value is from a search summary of the named page, not a page load. Re-check price and stock live. Full data: `bom_verified.json`.

## Findings that change the design
1. **Shaft:** item 997 has a 3 mm D shaft, 9 to 10 mm long, not a 10 mm D shaft (looked up: S1, S3). The CAD stub is 4 mm long.
2. **Boost board:** Pololu U3V16F6 switch limit is 1.6 A, so at 3.7 V in it gives about 0.84 A at 6 V (calc, 85 % guess). It cannot run the 1.1 A motor. Adafruit PowerBoost 500 is 5.2 V (looked up: S24). Candidate: Pololu U3V40F6, 15.2 x 15.2 x 5.6 mm, 1.5 g (looked up: S24); its current limit is not verified (guess).
3. **Driver:** the DRV8871 needs 6.5 V or more (looked up: S22), above a 6 V rail. Use the DRV8833 (2.7 to 10.8 V, 1.2 A per channel, current limit off by default, looked up: S21).
4. **Hex fit:** 3/16 in hex tube, 4.76 mm across flats (calc), wall 0.36 mm (guess, copied from the round tube 8129) gives 4.04 mm inside, against a 4.00 mm rod: 0.02 mm per side (calc). Bench-fit before printing. The K&S hex part number is unverified (looked up: S12).
5. **1/4 in bit:** shank is 6.35 mm across flats, 7.33 mm across corners (looked up: S13; calc), so it cannot enter the 4.76 mm tube.
6. **Charging:** the BT2.0 cell charges to 4.35 V (looked up: S4); the MCP73831 board ends at 4.2 V (looked up: S25) and the DW01A protection cuts at 4.25 V (looked up: S26). Use HV-rated parts; set charge at 0.3 A or less (guess).
7. **Pads:** the 8 kPa and 16 kPa limits have no source (see claims).

## Part checks
| Part | Real data | Sold? |
|---|---|---|
| Pololu 997, 150:1 HP 6V | 10 x 12 x 25 to 26 mm body, 9.5 g, 6 V, 210 rpm at 100 mA, stall 2.4 kg·cm = 0.235 N·m (calc) at 1.6 A extrapolated, $23.95 (S1, S3). Two M1.6 holes, max screw depth 1.3 mm, spacing not verified (S3). | Yes, 110 in stock (S1) |
| BETAFPV BT2.0 300 mAh 1S | 67.3 x 11.8 x 6.1 mm, 8.28 g, 30C/60C (9 A cont, calc), BT2.0 1.0 mm connector, HV 4.35 V (S4). Price not retrieved. | BETAFPV yes; Amain says discontinued |
| 2.2 g servo | HobbyKing 2.2 g single chip digital: 16 x 8.2 x 16.5 mm, 2.5 to 4.8 V, 0.095 kg·cm at 3.7 V = 0.93 N at a 10 mm arm (calc) (S6). No maker datasheet found. Alt: Emax ES9251 II 18.0 x 7.9 x 16.8 mm, 2.5 to 3.6 g, 0.27 kgf·cm, 4.5 to 6 V (S7). | Listed |
| FSR | FSR 400: active Ø5.08 mm (5.1 to 5.6 by revision), 0.30 mm thick. FSR 402: Ø12.7 mm, 0.53 mm thick, 56 mm long (S5). | Yes |
| Pogo | Mill-Max 0906: 2 A cont / 3 A peak family (6 to 6.5 A on some sheets), 1.067 mm plunger, 1.499 mm body, travel 1.397 mm max, 0.711 mm mid; 0906-3 is 5.51 mm, 0906-1 is 6.25 mm tall (S8). Harwin P70: 1 to 11 A by variant (S9). Pins are single parts; 2.54 mm is a board choice. | Yes |
| Laser | Picotronic DI650-1-3(5x12): Ø5 x 12 mm, 650 nm, 1 mW, class 2, 2.7 to 3.3 V, 10 to 35 mA, 100 mm lead (S10). Alt (8x21): Ø8 x 21 mm. Class 2 = 1 mW, 400 to 700 nm, 0.25 s blink (S11). | Yes |
| Battery tester | BETAFPV 1S voltage tester exists (specs not retrieved). Custom: 27k/100k divider into the XIAO ADC gives 3.3 V at 4.2 V (calc from S27 ratio), plus spring probes. Pulsed-load tests need INA219-class sensing. No dedicated IC needed. | Yes |
| 3/16 hex tube | K&S 3/16 x 12 in hex at one retailer; 8165 unconfirmed; round 8129 has 0.014 in wall (S12). McMaster 260 brass hex tube, 0.014 in wall, 3/16 size not seen. | Unverified |
| Hex rod, H4 bit | McMaster 4 mm hex bit, 1/4 in shank, 2 in long (S13). 1/4 in hex: 6.35 mm AF, min 6.312 mm (ASME B18.3 table). | Yes |
| Dyneema | Liros DC 35 SK75, Ø0.38 mm, 35 daN = 350 N (S14). | Yes |
| Inserts | Ruthex M3: OD 4.6, L 5.7, hole 4.0, wall 1.6 (S15). Generic M2: hole 3.2, OD 3.5; M2.5: 3.7, 4.0 (S15). Ruthex M2/M2.5 not verified. McMaster installed L: M2.5 5.56, M3 6.35 mm. | Yes |
| Bearings | 693ZZ 3 x 8 x 4; MR63ZZ 3 x 6 x 2.5 (2.0 in Misumi); MR84ZZ 4 x 8 x 3 (2.0 in Misumi) (S16). | Yes |
| Springs | Compression: McMaster 302 SS 3 mm OD, 0.3 mm wire, 30 mm; Century 75226SCS 3 mm OD, 0.51 mm wire (S17). No torsion spring verified: use a printed flexure or a custom spring. | Partly |
| TPU 95A | Bambu 95A HF: 27.3 MPa XY, 22.3 MPa Z (Z/XY 0.82, calc), over 650 %; std 95A: 29.6 / 23.2 MPa (0.78, calc), over 700 % (S18). | Yes |
| PETG | PolyLite V5.4: 50.8 XY, 42.8 Z MPa (0.84, calc). V5.2: 31.9 and 13.4 MPa (0.42, calc), Z elongation 1.3 % (S19). Sheets disagree: design on 13.4 MPa until coupons are tested. | Yes |
| XIAO | nRF52840 21 x 17.5 mm (S20), about 4 g (Farnell, S20), thickness 3.5 mm unverified. ESP32-C3 21 x 17.8 mm (S20), mass not found. | Yes |
| DRV8833 | Pololu carrier 12.7 x 20.3 mm, 1.0 g (S21). | Yes |
| INA219 | Adafruit 904: 25.6 x 20.4 x 4.7 mm, 1.9 g, 26 V, 3.2 A max (S23). | Yes |
| Charger | Adafruit 4410: 24 x 19 x 7.2 mm, 3 g (S25). | Yes |

## Earlier claims
| Claim | Verdict | Why |
|---|---|---|
| 20 kg·mm gearbox limit, item 997 | **Pass** | Pololu: 20 kg·mm = 0.196 N·m (calc), 25 for 380:1 and 1000:1 (S2, S3). Stall 0.235 N·m exceeds it by 20 % (calc). |
| 2.1 A (7 C) on the cell | **Pass, arithmetic** | 6 V x 1.1 A / 0.85 / 3.7 V = 2.10 A = 7.0 C (calc); 0.85 is a guess; 2.28 A at 3.4 V (calc). 30 C is 9 A (S4). |
| 1.1 A cap gives 0.157 N·m | **Pass** | kt 0.157 N·m/A, (1.1 - 0.1) x kt = 0.157 (calc from S1). Linear model gives 70 rpm there, not the study's 115 rpm (calc). |
| Pogo 2 A | **Pass, source open** | Mill-Max class 2 A cont, 3 A peak (S8). The CCP source could not be found. Use two pins in parallel above 2 A. |
| 202 kPa fingertip | **Fail, marginal** | 30 N / 148 mm² = 202.7 kPa (calc). Finger discomfort about 188 kPa, pain about 496 kPa, palm rule 200 kPa (S28). Over discomfort, far under pain. |
| 8 kPa continuous | **Fail, no source** | Capillary closing 32 mmHg = 4.27 kPa (calc, S28); 8 kPa is 1.9 x that. A 4.3 kPa limit needs 3230 mm² for 13.9 N (calc) vs 1512 mm² now. |
| 16 kPa burst | **Fail, no source** | Pain band 10 to 18 kPa in a suit review (S28); 16 kPa is inside it. No dorsal-hand algometer value found. |

## Final table: size, mass, source, CAD envelope to reserve (x, y, z in mm)
| Part | Real L x W x H | Mass | Source | Reserve in CAD |
|---|---|---|---|---|
| Pololu 997 | 25.5 x 12 x 10 + shaft 9 to 10 | 9.5 g | S1 | 36 x 12 x 10; CAD has 25 x 12 x 10 |
| BT2.0 cell | 67.3 x 11.8 x 6.1 | 8.28 g | S4 | 68 x 12.5 x 6.6 (guess margin); CAD 67 x 12 x 6.1 |
| 2.2 g servo | 16 x 8.2 x 16.5 | 2.2 g | S6 | 16.5 x 8.5 x 17; lockout servo 16 x 8 x 8.2 matches nothing |
| FSR 400 | Ø5.1 active, 0.30 thick | not found | S5 | CAD 0.6 x 9 x 9 fits FSR 400 only |
| Mill-Max 0906 x 6 | body Ø1.5, 5.5 to 6.3 tall, 2.54 pitch | not found | S8 | 14.3 x 1.6 x 6.3; CAD 13.7 x 1.0 x 0.8 too small |
| DI650-1-3(5x12) | 12 x Ø5 | not found | S10 | 12.5 x 5.4 x 5.4; CAD 32 x 5 x 5 |
| Tester probes | not verified | not found | S27 | keep CAD 44 x 16 x 13.7 body |
| Hex tube 3/16 | 43 x 5.50 corners x 4.76 AF | 2.0 g (calc) | S12 | CAD 43 x 5.5 x 4.8 matches |
| Hex rod 4 mm | 14 x 4.62 corners x 4.0 | 1.5 g (calc) | S13 | CAD 14 x 4.6 x 4.0; fit risk |
| 1/4 in H4 bit | 25 to 28 x 7.33 corners | not found | S13 | socket Ø7.6 |
| XIAO nRF52840 | 21 x 17.5 x 3.5 (guess) | 4 g | S20 | 21.5 x 18 x 4; CAD 18 x 18 x 3.5 |
| DRV8833 carrier | 20.3 x 12.7 x 3 (guess) | 1.0 g | S21 | 21 x 13 x 3; CAD 15 x 12 x 2.5 |
| U3V40F6 boost | 15.2 x 15.2 x 5.6 | 1.5 g | S24 | 16 x 16 x 6; CAD 15 x 13 x 5.5 |
| INA219 board | 25.6 x 20.4 x 4.7 | 1.9 g | S23 | 26 x 21 x 5; not in CAD |
| Charger 4410 | 24 x 19 x 7.2 | 3 g | S25 | off finger |
| Protection 5 A | 35 x 8 x 2.2 | not found | S26 | 35 x 8 x 2.5 |
| M3 insert | OD 4.6 x 5.7 | not found | S15 | boss Ø7.6 (calc: 4.0 + 2 x 1.6 wall, plus margin) |
| 693ZZ / MR63 / MR84 | 3x8x4 / 3x6x2.5 / 4x8x3 | not found | S16 | use the wider width |

## Sources
S1 Pololu 997 https://www.pololu.com/product/997 · S2 https://www.pololu.com/category/60/micro-metal-gearmotors · S3 https://www.pololu.com/file/0J1487/pololu-micro-metal-gearmotors.pdf · S4 https://betafpv.com/products/bt2-0-300mah-1s-30c-battery-8pcs · S5 https://www.interlinkelectronics.com/fsr-402 , /fsr-400 · S6 https://hobbyking.com/2-2g-single-chip-digital-servo.html · S7 https://servodatabase.com/servo/emax/es9251 · S8 https://www.mouser.com/new/mill-max/millmax_0900_0906/ · S9 https://farnell.com/datasheets/4396193.pdf · S10 https://media.picotronic.de/datasheets/DI650-1-3(5x12).pdf · S11 https://www.seibersdorf-laboratories.at/fileadmin/user_upload/docs/le/las/publ/whitepaper_iec-60825-1.pdf · S12 https://industrialmetalsupply.com/hobby-metals-ks274 · S13 https://www.mcmaster.com/product/7397A44/ · S14 https://www.liros.com/catalog/en/dc-35-p3399/ · S15 https://www.3djake.com/ruthex/threaded-insert-m3-100-pieces · S16 https://aimsindustrial.com.au/products/ezo-ball-bearing-metal-shields-mr-series · S17 https://www.centuryspring.com/shop/75226scs · S18 https://eu.store.bambulab.com/en/products/tpu-95a-hf · S19 https://polymaker.com/wp-content/uploads/lana-downloads/PolyLite_PETG_TDS_EN_V5.4.pdf · S20 https://shop.pimoroni.com/products/seeed-xiao-ble-nrf52840-supports-arduino-micropython-bluetooth5-0-with-onboard-antenna · S21 https://www.pololu.com/product/2130 · S22 https://www.adafruit.com/products/3190 · S23 https://www.adafruit.com/products/904 · S24 https://www.pololu.com/product/4013 , /4942 · S25 https://www.adafruit.com/products/4410 · S26 https://docs.soldered.com/battery-protection/hardware/ · S27 https://betafpv.com/products/whoop-lipo-battery-voltage-checker · S28 https://mdpi.com/2313-7673/10/8/519 , https://arxiv.org/pdf/2105.10588 , https://www.ccjm.org/content/68/8/704.full.pdf
