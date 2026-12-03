# Cephalo-2 desk arm: power, hold-up and wiring (2026-11-19)

Scope: one arm on the desk stand, 12 V servo bus. Parts are bought parts with a source. Calculations: `calc.py` (results in `calc_out.json`). BOM: `bom.json` (made by `make_bom.py`).
(est.) = estimate or not confirmed from a datasheet. Nothing here is measured.

## 1. What the datasheets say (and where they differ from the project's numbers)

| Item | Project value | Found | Source |
|---|---|---|---|
| Servo connector | "Molex 5264 class, 3 A" | Molex Mini-SPOX 2.50 mm (housing 5264, terminal 5263): **3.0 A per contact with 22 AWG, 250 V, 5 mOhm max at the crimp, 30 mating cycles**, -40..105 C. The 3 A figure is confirmed. | Molex sheet 987651-8703 (mouser.lt/pdfdocs/987651-8703.pdf) |
| Servo lead | 24 AWG assumed | Feetech / Waveshare / AIFITLAB list the cable as "5264-3P, 15 cm" and give **no wire gauge**. Not confirmed. Both 22 and 26 AWG are run below. | aifitlab.com, waveshare.com |
| STS3215 12 V | stall 2.7 A | 2.7 A locked rotor, **6-12.6 V** operating range | waveshare.com ST3215 page |
| STS3250 | stall 3.0-3.6 A (est.) | **4.2 A at 12 V**, no-load 0.28 A, 6-12 V, connector 5264-3P, 74.5 g | openelab.io STS3250-C001 listing (reseller copy of the Feetech sheet; the Feetech PDF itself was not read) |
| All eight stalled | ~22 A | 2 x 4.2 + 6 x 2.7 = **24.6 A** | arithmetic |

Two consequences:
- One stalled STS3250 (4.2 A) is above the 3 A rating of its own connector. It must be fed through both of its ports.
- Both servo types are specified down to 6 V, so a 7 V hold-up floor is inside the datasheet range. The servo's own low-voltage protection setting is not known (bench item).

Mismatch to flag: the task counts 2 x STS3250 + 6 x STS3215. `arm_desk.py` has 1 x STS3250 (j0) + 7 x STS3215, and the hand adds 2 more STS3215 behind the bayonet connector (Pololu #2811 switch, 2 A continuous). The layout below is sized for the task's count with the STS3250s at j0 and j1; it also covers the `arm_desk.py` count. The two hand servos are not in the 9.2 A figure and their 5.4 A stall is above that 2 A switch.

## 2. Feed layout

**Data:** the 3-wire daisy chain stays as it is (adapter -> j0 -> j1 ... -> j7), one half-duplex TTL line, GND continuous in the chain. **Power:** a separate 18 AWG trunk pair runs up the arm and is spliced into the chain at six points, so no connector carries more than about one servo's current.

```
 12 V 15 A brick --XT60-- F1 15 A -- SW (Pololu 2815) --+-- D1 ideal diode -->--+---------------- BUS 12 V --XT60--> arm trunk (18 AWG pair)
                                                         |                       |
                                             SENSE_SUPPLY (33k/10k -> QT Py A0)  +-- C1 1000 uF 25 V
                                             + 1k dummy load                     +-- R1 10 Ohm 25 W --+   (charge, 1.2 A max)
                                                                                 |                    |
                                                                                 +--<-- D2 ideal diode -- F2 20 A --+-- BANK+  5 x 60 F in series
                                                                                 |                                  |   (470 Ohm across each cell)
                                                                                 +-- adapter power terminal (thin lead)   +-- SENSE_BANK (33k/10k -> QT Py A1)
                                                                                                                    +-- S2 toggle -- R2 10 Ohm 25 W -- GND (bleed)
 PC --USB-C--> Waveshare Bus Servo Adapter (A) --data + GND only--> j0   (V+ wire of this one lead is cut; power arrives through P0)
 PC --USB-C--> QT Py RP2040 (power-fail flag, bank voltage)

 Arm (s = distance from the root, joints 56 mm apart):
   trunk ===P0=====Pa=====P1==========P2==========P3==========P4      + C2 1000 uF at P4
            |     / \    / \         / \         / \          |
 adapter ~~[j0]~~~~~[j1]~~~~~[j2]~~[j3]~~[j4]~~[j5]~~[j6]~~[j7]      ~~ = 3-wire chain lead (data, V+, GND)
           3250     3250     3215  3215  3215  3215  3215  3215
```

| Injection | Where | Feeds directly |
|---|---|---|
| P0 | Y-splice in the adapter -> j0 lead, near j0 | j0 (first port) |
| Pa | splice in the j0-j1 lead | j0 (second port), j1 (first port) |
| P1 | splice in the j1-j2 lead | j1 (second port), j2 |
| P2 | splice in the j3-j4 lead | j3, j4 |
| P3 | splice in the j5-j6 lead | j5, j6 |
| P4 | pigtail into j7's free port (power only, data pin left open) | j7 |

- Each splice joins the lead's V+ and GND to the trunk (solder, heat-shrink); the data wire passes straight through. V+ is not cut anywhere in the arm, so every servo has two paths.
- Each STS3250 has an injection point on both ports. Each STS3215 has one direct injection and one path through a neighbour.
- Trunk: 18 AWG silicone, one XT60 at the bay so the arm can be unplugged. Bay to root 0.2 m, arm 0.47 m plus 30 % slack for the joints.
- Bulk capacitance: 1000 uF 25 V at the bay distribution and 1000 uF at P4 (tip bay). The supercapacitor bank is behind D2 and only helps when the bus dips below the bank voltage.
- The adapter board carries no arm current (its current rating is not stated). Its power terminal gets a thin lead from the bus only so its servo port sees the bus voltage.

### Currents and voltage drop (`calc.py`, resistor network, V+ and return both counted, contact 10 mOhm est.)

| Case | Worst connector contact | Largest drop at a servo | Trunk root |
|---|---|---|---|
| Single daisy chain, demo peak 9.2 A (22 AWG lead) | **9.2 A** (3.1 x rating) | 1.41 V at j7 | - |
| Single daisy chain, all stalled | 24.6 A | 5.7 V (the tip servos brown out) | - |
| Six-point feed, demo peak 9.2 A, root-heavy split (est. split) | 2.2 A | 0.19-0.22 V | 9.2 A |
| Six-point feed, 9.2 A all in the tip half | 2.6-2.7 A | 0.32-0.35 V | 9.2 A |
| Six-point feed, j0 or j1 stalled alone (4.2 A) | 2.2 A | 0.11-0.14 V | 4.2 A |
| Six-point feed, all eight stalled (24.6 A) | 3.2-3.4 A (j2 port, fault case only) | 0.59-0.63 V | 24.6 A |
| Five-point feed without Pa, j0 stalled alone | 3.2 A (over) | 0.13-0.17 V | 4.2 A |

Ranges are 22 AWG to 26 AWG servo lead. The five-point layout is why Pa exists.

- **Connector heating:** I^2 R per contact at 2.7 A is 73 mW (10 mOhm) to 146 mW (20 mOhm); at 3 A 90-180 mW. In a single chain the root contact would dissipate 0.85-1.7 W at 9.2 A.
- **Trunk:** 18 AWG chassis wiring carries the 4.5 A mean and 9.2 A peak easily; drop along the whole trunk at 9.2 A is 0.3 V worst (all load at the tip). The 24.6 A case is a fault held to the 15 A fuse and supply limit. 16 AWG would cut the drop by 37 % and is the upgrade if the measured drop is larger.
- **Data line:** ground shift between adapter and any servo is half the drop above, under 0.2 V in normal use (0.3 V all stalled), well inside TTL margins. In the single chain it was about 0.7 V at the demo peak. Keep the chain order for IDs; keep the data wire away from the trunk splices; 1 Mbps over about 1 m of chain is normal for these servos (bench: count packet errors while a servo stalls).
- **Half duplex:** the Waveshare adapter does the TX/RX direction switching on the board (USB mode: jumper on B; UART mode from a microcontroller: jumper on A, wired RX-RX, TX-TX). The Feetech FE-URT-1 is the equivalent; it was not selected because its size and current path were not confirmed.

## 3. Hold-up

### Choice: 5 x Eaton HV1840-2R7606-R (60 F, 2.7 V) in series

| | Value | Basis |
|---|---|---|
| Bank | 12 F nominal (10.8 F at -10 %), 13.5 V rated, used at 12.0 V = 2.40 V per cell | datasheet + arithmetic |
| ESR | 5 x 18 mOhm = 90 mOhm, plus about 12 mOhm for D2, fuse and wiring (est.) | Eaton DC ESR |
| Stored at 12 V | 864 J nominal | 0.5 C V^2 |
| Usable 12 V -> 7 V | 570 J nominal, 513 J at -10 % C | |
| Usable down to 7 V at the terminals while drawing 9.2 A | 437 J at -10 % C = 2.2 x the 201 J worst fold | ESR droop 0.94 V at 9.2 A |
| Cell current | 3.7-6.4 A during the fold against 5.7 A continuous / 38.9 A for 1 s | Eaton |
| Short-circuit current of the bank | about 133 A, hence fuse F2 | 12 V / 90 mOhm |
| Size, mass | 5 cans of dia 18 x 42 mm, 68 g; packed 3 + 2: about 54 x 50 x 36 mm with leads | Eaton |

Discharge run at constant power (201 J in 5.5 s = 36.5 W; and 1.5 x = 301.5 J):

| Bank state | Energy | Bank at the end | Bus at the end | Bus if the 9.2 A peak falls at the very end |
|---|---|---|---|---|
| 10.8 F, 90 mOhm (new, low tolerance) | 201 J | 10.28 V | 9.90 V | 9.34 V |
| 10.8 F, 90 mOhm | 301.5 J | 9.22 V | 8.57 V | 8.28 V |
| End of life, 7.6 F, 180 mOhm | 201 J | 9.33 V | 8.50 V | 7.56 V |
| End of life | 301.5 J | 7.16 V | 5.10 V | fails the 7 V floor |
| The earlier 6.4 F estimate with the same ESR | 301.5 J | 6.50 V | 5.48 V | fails: 6.4 F is 1.5 x only with zero ESR |

So the selected bank holds the 1.5 x case with the bus at 8.3 V or more when new, and the plain worst case (201 J) even at end of life. The lost energy in the ESR is 6-17 J.

**Not covered by the fold simulation:** servo torque and speed fall with bus voltage. At 8.3-9.9 V the servos have about 70-80 % of their 12 V stall torque. The 201 J / 5.5 s / 9.2 A figures come from a 12 V simulation; the fold should be re-run with torque scaled to the falling bus.

### Circuit functions
- **No back-feed:** D1 (Pololu #5389 ideal diode, 25 A, < 1.5 mOhm) between supply and bus. When the supply drops, the bank cannot feed the brick or the switch. D2 (same part) lets the bank feed the bus and stops the bus charging the bank except through R1. Pololu describes #5389 as an ideal diode that blocks reverse current; it does not document OR-ing two sources with two of these boards (their dedicated OR-ing pair, #5398, is only 6 A per channel). Bench item.
- **Charge limiting:** R1 = 10 Ohm, 25 W from the bus to the bank. Peak 1.2 A and 14.4 W, time constant 120 s, the resistor takes 864 J per full charge. The bank reaches 11.5 V after about 6.4 min. The controller must keep the arm in Z-park until SENSE_BANK reads 11.5 V or more.
- **Peak shaving:** when the arm pulls the bus below the bank voltage (supply in current limit, e.g. several servos stalled) the bank supplies the difference through D2.
- **Power-fail detection:** SENSE_SUPPLY is taken before D1 (33k / 10k divider into the QT Py ADC, 12.6 V -> 2.93 V) with a 1 kOhm dummy load so the node falls when the supply goes away. Rule: supply below 11.0 V for 5 ms -> start the fold. Backup without extra hardware: the servos report their own input voltage; the bus steps down by the ESR droop the moment the bank takes over.
- **Bleed:** S2 connects R2 (10 Ohm 25 W) across the bank: 1.2 A / 14.4 W at first, time constant 120 s, below 1 V after 5 min. The 470 Ohm balancing resistors also drain the bank on their own with a time constant of about 7.8 h. Label the bay: the bank stays live after the supply is switched off.
- **Balancing:** 470 Ohm 1 % across each cell (5.1 mA, about 46 x the 110 uA leakage). This is slow passive balancing. At first charge the cell voltages follow 1/C: one cell 10 % low in capacitance sits at 2.61 V (inside 2.7 V); the bank tolerates one cell up to 14 % below the other four. The full -10/+30 % tolerance stacked the wrong way would give 3.18 V on one cell, so the first charge must be done at reduced voltage with the cell voltages measured (bench list). If the spread is too wide, add a sixth cell (2.0 V per cell, 10 F, 108 mm long: does not fit the bay) or an active balancer.
- **Fuses:** F1 15 A at the supply, F2 20 A between the bank and D2.
- **Inrush:** at switch-on the supply sees only C1 + C2 (2 mF) and the servos' input capacitors; the bank charges through R1 at 1.2 A at most. Plugging the arm XT60 with the bus live sparks on 1 mF; plug the arm before switching on.

### Alternative: small 3S LiPo behind an ideal diode

| | Supercapacitor bank (selected) | 3S LiPo 850 mAh 75C (Tattu, 60 x 30 x 23 mm, 80 g, $20.49) |
|---|---|---|
| Energy | 437-570 J usable | about 34 kJ (9.44 Wh): 100 folds |
| Bus during the fold | falls to 8.3-9.9 V, torque falls with it | stays near 11-12 V, full torque |
| Volume | about 97 cm^3 + two 25 W resistors outside the bay | 41 cm^3 |
| Cost | about $45 cells and diodes + $47 resistors | $20 + balance charger + low-voltage cut-off (not selected, about $30-50 est.) |
| Ready after switch-on | 6.4 min | at once |
| Charging | automatic through R1 | off the stand on a balance charger, or a 3S charger module added; floats at 12.0 V = 4.0 V per cell if left connected through a diode pair |
| Failure modes | a cell over 2.7 V if badly mismatched; live after switch-off until bled | fire risk if shorted, over-discharged or left on float; idle servo drain kills the pack without a cut-off; ages in months to years |
| Unattended on a desk | fine | not recommended |

Honest reading: the battery is smaller, cheaper in cells, and electrically better (flat bus). The supercapacitors win only on safety, zero upkeep and cycle life. For a stand that sits powered on a desk the bank is the recommendation; if the falling bus turns out to spoil the fold, or the first-charge cell spread is bad, switch to the LiPo with a cut-off and charge it off the stand. On the flying robot the 6S pack is the hold-up and none of this is carried.

## 4. Supply, switch, connectors, controller

- **Supply:** mean 4.5 A, peak 9.2 A, plus 1.2 A bank charging = 10.4 A peak. Selected: Mean Well GST220A12-R7B, 12 V 15 A 180 W desktop brick (1.44 x the peak). Its 4-pin DIN plug is cut off and replaced by an XT60. All eight servos stalled (24.6 A) is above the supply: the bus then sags onto the bank, which covers the excess for a few seconds; a longer stall blows F1 or trips the brick, and that looks like a power failure (the arm folds). The brick's overload behaviour (hiccup or constant current) was not read from the datasheet.
- **First power-on:** use an adjustable bench supply with a current limit (12.0 V, 3 A, then 10 A) in place of the brick. Not in the BOM.
- **Set 12.0 V, not 12.6 V:** 12.6 V is the top of the STS3215 range and leaves nothing for regeneration.
- **Switch:** Pololu #2815 MOSFET slide switch before D1 (8.6 mOhm: 0.17 W at 4.5 A, 0.73 W at 9.2 A). Pololu rates it 6 A at a 55 C rise, so the 4.5 A mean is inside it and the 9.2 A peaks are short. Switching it off is the power-fail test.
- **Connectors:** XT60 (seller rating 65 A continuous) at the supply, the bay inlet and the arm trunk. One connector type; XT30 was not used because its rating could not be read from a datasheet.
- **Bus interface:** Waveshare Bus Servo Adapter (A), USB-C to the PC. QT Py RP2040 on a second USB port reports the power-fail flag and the bank voltage; alternatively the QT Py is the bus master through the adapter's UART header and runs the fold by itself.
- **PC dependence:** the fold needs the controller alive. A laptop or a PC on its own supply is; a desktop on the same mains strip is not. For that case the QT Py must be the bus master and be powered from the bus through a 5 V regulator (not selected).

## 5. Bay fit (60 x 90 x 40 mm)

| Part | Size (mm) | In the bay |
|---|---|---|
| 5 supercapacitors, packed 3 + 2 | 54 x 50 (with leads) x 36 | yes |
| Bus servo adapter | 42 x 33 x ~12 (height est.), on edge beside the cells | yes; the USB-C plug needs an opening in the bay wall |
| 2 ideal diodes | 11 x 17.8 x 2.8 each | yes |
| QT Py RP2040 | 21.8 x 17.8 x 5.8 | yes |
| C1 1000 uF | dia 10 x 20 (confirm) | yes |
| Balancing resistors, dividers | on the cell leads | yes |
| 2 x 10 Ohm 25 W resistors | 27 x 27.4 x 14.3 each, up to 14 W for minutes | **no**: bolt them to the cast-iron ballast plate |
| 2 fuse holders, switch, XT60s | in-line | **no**: in the supply lead / on the bay wall |
| Supply brick | 210 x 85 x 46 | **no**: on the desk |

The five cells in one row would be exactly 90 mm and do not fit; 3 + 2 stacked leaves a 36 x 60 x 40 mm slot for the boards. Fit is on paper only (about 97 cm^3 of cells in a 216 cm^3 bay); wiring volume and the adapter's height are not confirmed.

## 6. Optional and separate: the hand rotor (6S, up to 55 A)

- Power needed: 22.2-25.2 V x 55 A = 1.2-1.4 kW. A mains supply for that is a 24 V 1.5 kW unit (Mean Well RSP-1500-24 class, about 63 A; rating, size and price not confirmed here), larger and dearer than everything else on the stand, and it must never share the 12 V bus.
- **Recommendation: do not power the rotor on the stand in the first build.** The simulation allows thrust only standing tall unless the base is clamped, the fingers are the blades, and the phase leads do not go through the bayonet pins.
- If it is run later: use the project's 6S 5000 mAh pack with a 60 A fuse and the 60 A ESC limited to 55 A, base clamped, arm standing tall, guard in place, ESC ground tied to the 12 V ground at one point.

## 7. To measure on the bench

1. Stall current of one STS3215 and one STS3250 at 12.0 V (and at 9 V and 7 V).
2. The bus voltage at which each servo type stops holding, resets or reports a voltage error; read and set the servo's minimum-voltage register.
3. Wire gauge of the Feetech 5264 lead (strip one) and the mated contact resistance (4-wire, at 2 A).
4. Voltage drop from the bay to j7 at a known current; temperature of the tap contacts after 60 s at 2.7 A.
5. First bank charge from a bench supply at 10 V: all five cell voltages; then at 12.0 V. No cell above 2.6 V.
6. Bank capacitance and ESR: discharge at a constant 5 A, log the voltage step and slope.
7. The two #5389 boards as an OR pair: no reverse current into the supply, no chatter when the supply and the bank are within 0.1 V.
8. Power-fail detection delay: time from switch-off to the QT Py flag, and the bus dip at takeover.
9. The fold itself from the worst pose (reach + yaw) on the bank: energy, time, lowest bus voltage; repeat three times in a row.
10. Bank charge time to 11.5 V and R1 temperature; bleed time and R2 temperature.
11. Packet error count on the data line with one servo stalled.
12. Brick behaviour at 15 A and above (hiccup or current limit).

## 8. Estimates and unconfirmed figures

- STS3250 stall 4.2 A: reseller listing, not the Feetech PDF.
- Servo lead gauge: unknown. Contact resistance in the network: 10 mOhm assumed (Molex gives 5 mOhm max at the crimp only).
- Split of the 9.2 A between the servos: assumed.
- D2 / fuse / wiring resistance 12 mOhm: assumed. End-of-life bank (-30 % C, 2 x ESR): assumed convention.
- Adapter height and current rating; 1000 uF capacitor case size and impedance; fuse holder size; XT60 size: not read.
- RH025 free-air power rating: not read (25 W is the heat-sunk rating).
- Prices marked (est.) in the BOM: Eaton cells (DigiKey price not shown in the fetched page), wire, servo cable pack, fuses and holders, toggle switch, small resistors. The capacitor price was read on digikey.ca (currency not stated).
- Mean Well overload behaviour; everything about the 6S mains supply.
- The 201 J / 5.5 s / 9.2 A hold-up requirement and the 4.5 A mean are simulation outputs at a constant 12 V.

## 9. BOM

| Part | Part number | Source | Key rating | Size | Unit $ | Qty | In bay |
|---|---|---|---|---|---|---|---|
| 18 AWG silicone stranded wire, red + black (arm trunk, bay wiring) | generic 18 AWG silicone, 3 m each colour | https://www.amazon.com/s?k=18+awg+silicone+wire+red+black | 20.95 mOhm/m (AWG table); maker's current rating not confirmed | OD ~2.3 mm (confirm at order) | 8.00 (est.) | 1 | no |
| 5264-3P servo cable, 300 mm, 6 pcs (cut into tap pigtails / Y leads) | Waveshare SR-Cable-5264-3PIN (300 mm) | https://www.waveshare.com/sr-cable-5264-3pin.htm | connector Molex 5264 class: 3.0 A per contact with 22 AWG, 250 V, 30 mating cycles (Molex Mini-SPOX sheet 987651-8703); wire gauge of the cable NOT stated by any seller | 300 mm | 4.00 (est.) | 2 | no |
| Bulk capacitor 1000 uF 25 V low impedance (bay distribution + arm tip tap) | Panasonic EEU-FR1E102B | https://www.digikey.ca/en/products/detail/panasonic-electronic-components/EEU-FR1E102/2433558 | 1000 uF, 25 V, 10000 h at 105 C (DigiKey); impedance/ripple not read | 10 x 20 mm (series case size, confirm at order) | 2.20 | 2 | 1 of 2 |
| XT60 connector pair (supply out, bay in, arm trunk disconnect) | SparkFun PRT-10474 | https://www.sparkfun.com/xt60-connectors-male-female-pair.html | seller: up to 65 A continuous; in stock | 16 x 8 x 16 mm each half (confirm) | 2.50 | 3 | no |
| Supercapacitor 60 F 2.7 V (5 in series = 12 F, 13.5 V) | Eaton HV1840-2R7606-R | https://www.digikey.com/en/products/detail/eaton-electronics-division/HV1840-2R7606-R/3878070 | 60 F -10/+30 %, 2.7 V, ESR 18 mOhm, 5.7 A continuous (15 C rise), 38.9 A peak 1 s, leakage 110 uA, -40..65 C (Eaton / DigiKey) | dia 18 x 42 mm, 13.6 g, leads 7.5 mm | 5.50 (est.) | 5 | yes |
| Balancing resistor 470 Ohm 1 % 0.25 W (one across each cell) | generic metal film, e.g. Yageo MFR-25FBF52-470R | https://www.digikey.com/en/products/filter/through-hole-resistors/53 | 5.1 mA at 2.4 V, 12 mW (calculated) | 2.4 x 6.3 mm | 0.10 (est.) | 5 | yes |
| Ideal diode 4-60 V 25 A (D1 supply -> bus, D2 bank -> bus) | Pololu #5389 | https://www.pololu.com/product/5389 | 4-60 V (3.2 V after start), 25 A continuous, < 1.5 mOhm, blocks reverse current (Pololu) | 11.0 x 17.8 x 2.8 mm, 0.7 g | 8.49 | 2 | yes |
| Power resistor 10 Ohm 25 W chassis mount (1 charge limiter, 1 bleed) | Vishay Dale RH02510R00FE02 | https://www.digikey.com/en/products/detail/vishay-dale/RH02510R00FE02/13996234 | 10 Ohm 1 %, 25 W on a heat sink (free-air rating not read); 199 in stock | 27.0 x 27.4 x 14.3 mm | 23.39 | 2 | no (bolt to the ballast plate) |
| Bleed switch SPST toggle, >= 2 A at 12 V DC | generic mini toggle (confirm rating at order) | https://www.adafruit.com/category/155 | must carry 1.2 A DC | ~13 x 8 x 10 mm body | 2.00 (est.) | 1 | no |
| In-line ATO fuse holder, 30 A max / 22 A continuous, 12 AWG (supply + bank) | Littelfuse 0FHA0002ZXJ | https://littelfuse.com/products/fuse-blocks-fuseholders-and-fuse-accessories/automotive-and-commercial-vehicle-fuse-holders/ato-fha.aspx | 30 A max, 22 A continuous, 32 V (Littelfuse) | ~66 x 20 x 12 mm (confirm) | 4.00 (est.) | 2 | no |
| ATO blade fuse 15 A (supply) and 20 A (bank) | Littelfuse 0287015.PXCN / 0287020.PXCN | https://www.digikey.com/en/products/filter/automotive-fuses/141 | 32 V blade fuses | 19 x 5 x 19 mm | 0.60 (est.) | 2 | no |
| 12 V 15 A desktop supply, 180 W | Mean Well GST220A12-R7B | https://www.bravoelectro.com/gst220a12-r7b.html | 12 V, 15 A, 180 W, 4-pin DIN output (cut off and fit XT60); in stock; overload behaviour not read | 210 x 85 x 46 mm | 72.40 | 1 | no |
| Main switch: MOSFET slide switch with reverse protection | Pololu #2815 | https://www.pololu.com/product/2815 | 4.5-40 V, 8.6 mOhm max at 10 V, 6 A at 55 C rise / ~16 A at 150 C, 90 A max (Pololu) | 20.3 x 25.4 x 4.1 mm, 2.7 g | 8.49 | 1 | no |
| Bus servo adapter, USB-C / UART to Feetech half-duplex TTL | Waveshare Bus Servo Adapter (A), SKU 25514 | https://www.waveshare.com/product/bus-servo-adapter-a.htm | 9-12.6 V input, up to 253 servos, USB / UART by jumper; board current limit NOT stated | 42 x 33 mm, 16 g, height not stated (~12 mm est.) | 4.99 | 1 | yes |
| Power-fail / bank-voltage monitor MCU | Adafruit QT Py RP2040 (#4900) | https://www.adafruit.com/product/4900 | 4 x 12-bit ADC, 3.3 V logic; in stock | 21.8 x 17.8 x 5.8 mm | 9.95 | 1 | yes |
| Divider resistors 33k + 10k (x2), 1k dummy load, heat-shrink, perfboard | generic | https://www.adafruit.com/category/466 | 12.6 V -> 2.93 V at the ADC (calculated) | - | 5.00 (est.) | 1 | yes |

**Total: $231.69** ($171.49 at prices read from the seller pages, $60.20 estimated). The servos are not included.
