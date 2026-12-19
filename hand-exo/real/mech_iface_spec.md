# Pointer Half-Gauntlet: real attachment, module interface, wrap (R3b, part 1)

Frame as the CAD: mm, g, N, N·m; x along the index finger from the MCP axis, y toward the thumb, z up, right hand. FT = fingertip x (CAD 94; the real-hand set gives 83.8 for a male 50th percentile), so cup-related parts are given as FT plus an offset. Tags: (calc), (guess), (looked up: S#) with name and URL in Sources. Scripts and printed output: `calc/`. Part geometry P1 to P20: `mech_iface_parts.md`. Electronics, laser and tester modules, safety tests: `mech_iface_elec.md`. Nothing here was FEA'd or bench-tested.

## 0. What changed from the mock, and why
- **Pogo pins cannot sit in the seat floor.** Under the channel floor (z 12.5) there is 2.9 mm of solid above the finger cavity (z 9.6, calc from the CAD); a Mill-Max 0906-3 pin is 5.51 mm long (looked up: S1). The six pins go **axial in a rear stop block** and press on pads on the module's rear face. No pin wipes across a neighbour's pad.
- **One 2.2 g servo cannot close three petals** (section 2). New wrap: one radial petal, a fixed ulnar wall, a floating volar floor on the FSR.
- **The study's dead-man rocker is rated 0.1 A at 28 V** (looked up: S5) against 1.1 to 1.6 A in the motor. Two Omron D2F microswitches (2 A, 30 V DC, looked up: S6) sit under one rocker arm.
- **Strap and pads changed:** palm strap 50 mm, near pad row 84 x 26 mm, first-build motor cap 0.135 N·m (calc, `calc/plate_calc.out.txt`).
- **Pod moved back** 5 mm so the wrist can extend 57 degrees before plate meets pod (calc).

## 1. Module lock and contacts (`calc/lock_calc.py`, `calc/clearance_calc.py`)
Modules go on **from the front, sliding rearward**, and leave forward. Every module has one **datum block** (x 10 to 32, y ±13.2, rear face x 10.0) and one **rail**: the CAD dovetail (3 mm deep, flank 26.6 degrees from vertical, 0.15 mm side gap) from x 10.4 to FT+2.

| Function | Part | Numbers |
|---|---|---|
| Rear stop | P1: wall face x 9.6, z 15.5 to 21, y ±10.6, on a 3 mm tail of the spine (x 3 to 9, z 12.5 to 15.5) | 90 N overload on 77 mm²: 1.2 MPa (calc) vs 13.4 MPa PETG Z design (looked up: bom S19). Tail clears the CAD knuckle by 0.8 mm at 20 degrees of extension (calc) |
| Detent, anti-rattle | 2 M3x0.5 ball plungers in the datum block, vertical, y ±9.4, x 24.0, ball 1.5 mm, onto 2 grooves in the spine lands (x 23.9, depth 0.35, flanks 35 degrees) | 1.5 N initial, 3.0 N final (looked up: S2); stroke 0.8 (guess). Vertical load, both, 4.9 N (calc). It lifts the module 0.4 mm into the undercut, which sets z |
| Front stop and release | P2: stainless key 2 x 4 x 14.4 along y at x FT+2.5 to FT+4.5, z 12 to 16, tip to y -0.8, cammed ulnar 7 mm by a vertical Ø4 button at y -11; spring 2 N (guess) | key bearing 5.6 MPa at 40 N on a conservative 7.2 mm² (calc), 12.5 MPa at 90 N, so **proof load 40 N**. Button top z 17.2 vs collar underside z 18.0 |
| Retention | undercut stops lift, gate stops forward, P1 stops rearward | without the gate, detent plus dovetail friction is 2.4 times the pogo eject force (calc) |

**Release force** (gate pressed, pull forward): mean 5.1 N, p5 1.9, p95 8.6; 83 % inside 3 to 10 N. Insertion push 12.8 N mean, p95 16. Monte Carlo over plunger force ±15 %, protrusion ±0.08, groove ±0.05, friction 0.15 to 0.4 (all guess). The low tail is closed by setting each plunger to a measured 4 to 8 N pull at assembly.

**Stack, module rear face to stop face** (nominal 0.40): block to groove ±0.10, face to plunger bore ±0.10, groove position ±0.05, equilibrium shift ±0.05 (guess). Worst case ±0.30, RSS 0.16. Pogo compression 0.4 to 1.3 mm of a 1.40 mm stroke (looked up: S1).

**Pogo block** (P1, P3): six Mill-Max 0906-3 (5.51 mm, 2 A, 25 g initial, 60 g at 0.71 mm, looked up: S1), pitch 2.54 along y at z 18.6, free tip 1.40 beyond the face (guess). Pads 2.0 x 2.4 mm on a 1.0 mm FR4 board, recessed so **GND makes 0.15 mm before the signals and 0.30 mm before the motor pins** (design). Eject force 3.9 N.

| Pin (y) | Signal | Current | Drop (45 mΩ per pin) |
|---|---|---|---|
| P5 (-6.35) | M+ | 1.1 A cap, 1.35 chop, 1.6 stall | 50, 61, 72 mV; 68 to 80 % of 2 A |
| P1 (-3.81) | GND | 0.10 A | 5 mV |
| P2 (-1.27) | 3V3 | 0.10 A | 5 mV |
| P3 (+1.27) | ID, 1-wire, 1 k series | under 5 mA | none |
| P4 (+3.81) | DET (10 k to GND in the module, 100 k pull-up in the seat); the tester drives it as analog | under 1 mA | none |
| P6 (+6.35) | M- | as M+ | as M+ |

The 40 mΩ per pin is a 0906-1 value (looked up: S1); 5 mΩ for the pad is a guess. **Creepage:** pad edge gap 0.54 mm against 0.1 mm for uncoated external conductors at 0 to 15 V (looked up: S3), 5.4 times. Tip margin 0.47 mm against ±0.35 mm of stack (calc). M± are open (driver disconnected by the rocker) whenever the rocker is released, so no module is plugged in under power.

## 2. Wrap mechanism (`calc/wrap_calc.py`)
One servo (0.095 kg·cm at 3.7 V = 0.0093 N·m, looked up: S7; no maker sheet) could not drive two petals through any crank or ring I tried, and a drive ring would not fit the 2 mm gap to the middle finger. **Design: one moving radial TPU petal (14 x 10 x 1.8) presses the finger on a fixed ulnar TPU wall.**
- **Linkage (P6, P7):** servo shaft at y 17.7, z -8, shaft along x, horn r 8 up at mid travel, rod 7, petal pin at z 0 on a boss 6 mm above the petal root. Horn sweep 24 degrees gives 3.4 mm stroke (1.5 open gap plus 1.9 petal flex). At stall the pad force is **1.15 N** (calc, rod efficiency 0.8 guess): the servo itself caps the squeeze inside 0.8 to 1.6 N.
- **Setting:** petal 0.53 N/mm (TPU modulus 26 MPa, guess), tissue 0.70 N/mm (calc, hand_data). Command 1.0 N. For one wearer (width ±0.3 mm, horn ±2 degrees, spring ±15 %, guess) 85 % of closings land in 0.8 to 1.6 N; p5 0.70, p95 1.15. Pad pressure 7.1 kPa on 140 mm²: under the 8 kPa project limit (no source), over 4.3 kPa capillary (guess), so squeeze is for use time only.
- **FSR (P8):** FSR 400, active Ø5.08 (looked up: S11), under a floating 11 x 13 volar plate on a Ø4 puck, at x FT-9.5, y 0. Overload stop 0.3 mm. 2 x AWG30 to a 10 k divider on 3.3 V. Trigger 3 N (guess). The 30 N push goes through the end wall, so the FSR never sees it.
- **Release with power dead, three paths:** (1) the petal springs open and back-drives the horn (0.0078 N·m; servo friction unknown); (2) a red **pull pin** frees the rod; (3) at 1.0 N the grip is only 0.8 to 1.6 N of skin friction (coefficient 0.4 to 0.8, guess), so the finger can be withdrawn. Bench-test (1); if it fails, (2) is primary.

## 3. Dorsal plate attachment (`calc/plate_calc.py`)
- **Twist load path:** bit, module, splint, hinge pin (force line y 17.3), plate. At the 0.157 N·m cap: 9.1 N at the hinge, 11.6 N on the near pad row, 2.5 N reversing on the far row (calc). Twist goes both ways, so the strap must hold the plate down against 11.6 N.
- **Pads (P9):** near row one EVA pad 84 x 26 (x -92 to -8, y -10 to +16) minus two 14 x 14 reliefs, 1792 mm²: **6.5 kPa at 0.157 and 5.8 at 0.135 N·m** (calc). 8 kPa needs 1450 mm², 4.3 kPa needs 2700. Far row two 30 x 24 as in the CAD. EVA 4 mm, grade not chosen.
- **Off the bones (guess; trace Forest's hand):** reliefs under the third metacarpal base near (x -86, y -22), the radial wrist bone near x -100, and a bridge over the index head at x -8 to 0; a 16 x 14 notch at the rear ulnar edge.
- **Palm strap (P10):** 50 mm hook-and-loop, 40 mm overlap, tension 12 N set by an elastic tell-tale. Hoop pressure 12 N over (33.7 mm x 50 mm) = 7.1 kPa on a 212 mm hand circumference (calc, hand_data guess). Hook-and-loop shear near 12 psi = 83 kPa (looked up: S8), so 40 x 40 mm holds 132 N, 11 times the load. No buckle: D-ring and strap, one-handed (guess).
- **Thumb saddle (P11):** a wedge in the first web, point proximal. It reacts yaw: a 3 N side load at the tip is 0.34 N·m, or 31 kPa on a 240 mm² patch (calc). **Limit tip side load to about 1.5 N** until tested. Open.
- **Axial push** (30 N) goes bit, peg, shuttle and pawl, splint, end wall, fingertip. The plate does not carry it.
- **Wrist strap (P12):** 25 mm hook-and-loop through two pod ears; holds the pod only. Plate and pod are joined only by the harness, 24 mm apart.

## 4. Parts list
P1 rear stop and pogo block, P2 front gate and release, P3 module datum block and pad board, P4 spine detent lands, P5 cup frame and ulnar wall, P6 radial petal, P7 servo mount, crank, rod, pull pin, P8 floating FSR floor, P9 plate pads, P10 palm strap, P11 thumb saddle wedge, P12 wrist strap and pod ears, P13 wrist pod and lid, P14 rocker ring with two D2F, P15 harness and hinge drum, P16 laser module, P17 tester module, P18 driver module body, P19 seat pogo carrier board, P20 module ID boards.

## 5. Numbers I could not fix
Mill-Max free tip protrusion, hole and tail details; plunger stroke; TPU modulus; EVA grade; servo true torque, efficiency, back-drive friction; skin friction and every friction coefficient; strap tension tell-tale; hand circumference, wrist axis and bone positions; real-hand cup and finger sizes (cup assumes FT 94, a 15 x 10.5 mm tip); where the 8 kPa limit comes from; hinge extension stop (22 degrees assumed). Electronics and safety open items are in `mech_iface_elec.md`.

## Sources
S1 Mill-Max 0906 per-part sheets, https://www.mill-max.com/products/datasheet/0906-2-15-20-75-14-11-0 and https://www.mouser.com/catalog/specsheets/Mill-Max_0906-1-15-20-72-14-11-0.pdf (values from search summaries; the host was unreachable) · S2 TE-CO 69301X01 M3 plunger, https://www.zoro.com/te-co-plunger-ss-2364inl-m3x05-standard-pk5-69301x01/i/G3362829/ · S3 IPC-2221 spacing as reproduced at https://resources.altium.com/p/using-an-ipc-2221-calculator-for-high-voltage-design (table not opened) · S5 NKK M2025, https://www.datasheets.com/nkk-switches/m2025tjg01-fc-1b · S6 Omron D2F, https://shop.cpu.com.tw/upload/2012/03/d2f-series-en.pdf (catalog table via search) · S7 HobbyKing 2.2 g servo, https://hobbyking.com/2-2g-single-chip-digital-servo.html · S8 VELCRO sell sheets, https://www.trivantage.com/itemfiles/pdfs/tds/VELCRO_Velstick_Specifications.pdf (12 psi class from a search summary, sheet not pinned) · S11 Interlink FSR 400 series, https://www.digikey.de/de/datasheets/interlink-electronics/interlink-electronics-datasheet_fsr · "bom S#" = `bom_verified.md`; "hand_data" = `hand_data.md`.
