# Hands for the modular connector: fiddlehead, screw picker, suction; tip pad, boards and 12 V switching (draft CAD v1, 2026-11-12)

Ask (Forest): after the connector (`hand-connector.md`), "do the other stuff now": the open items that do not need a print. Covered here: the two circuit boards as fab files, the tip-bay pad, the 12 V switching, and the three hands on the shared base.
Status: **draft CAD, fit-checked on the true solids (no overlaps). Nothing printed, no forces simulated, grasping and pick-up not simulated.** Not yet in `cephalo4.py`, `states4.py` or `cephalo1-design-state.md`.
Code: `claude/code/hands.py` (**single source of truth** for the hands and the tip pad), `hands_checks.py` (→ `hands_checks.json`), `hands_render.py`, `handmount_pcb.py` (boards; → `handmount_pcb/`, `handmount_pcb.json`). Needs `handmount.py`, `handmount_render.py`, `geom.py`, `render.py`; the board read-back needs `pip install gerbonara cairosvg`.
Outputs: `hands_cad.png`, `handmount_pcb.png`, `cephalo1_screw_picker.mp4` (1280×720, kinematic), `hands_stl/` (7 parts, print orientation), `handmount_pcb.zip` (Gerber + drill).
Pipeline: `python3 hands.py` → `python3 hands_checks.py` → `python3 hands_render.py` (sheet) and `still <t> | chunk <i> <n> | join <n>` (clip); `python3 handmount_pcb.py`.

## Shared hand plate
Every hand starts with the same 5 mm plate under the hand base: 4 × M3 × 8 countersunk screws (ISO 10642) up into the base's M3 inserts (Ø23 circle), and a 5 × 3 mm wire channel in its top face from the centre bore to the −y edge, so the wires leave sideways and nothing hangs into the mechanism. Frame as in `handmount.py`: +x toward the arm tip, hands hang toward −z, base underside at z −9.7.

## 1. Fiddlehead hand (the winch moves into the hand)
| Item | Value |
|---|---|
| Winch | Feetech STS3215 lying across the arm (shaft along y) in a clamp cradle beside the connector axis (−y side), shaft at x −16, z −27.35; Ø16 spool on the horn, on the centre line |
| Cradle | walls on three sides + a screwed cap (2 × M3 × 8 countersunk into M3 inserts in the end walls) + two front lips. It clamps the case, so it does not depend on the servo's hole pattern. **Measure the case and horn first** (45.2 × 35 × 24.7 mm assumed) |
| Tentacle | unchanged `fh4` tentacle (`fiddlehead-hand.md`); its root block (22 × 28 × 17 mm) sits in a fork behind the winch on 2 × M3 × 40 bolts + nyloc nuts through the root's own cross holes |
| Cable | leaves the spool bottom straight into the tentacle's inner-corner channel (z −35.35), no redirect pulley |
| Printed | carrier 39.4 g, servo cap 6.1 g, spool 2.3 g (solid PETG) |
| Hand mass | 143.8 g (est.: 55 g servo, 35 g tentacle, 6 g hardware); 157 g with base, O-ring and pad board |
| Size | x −266 (straight tentacle) … +23, y −43 … +21, lowest point 53 mm below the tip-bay floor |
| ID resistor | 10 kΩ |

**What this changes in `fiddlehead-hand.md`:** the tip-bay winch and the 2 × M3 root mount are gone from the arm; the hand grows from ≈ 98 g to ≈ 157 g, plus ≈ 27 g on the arm (socket 9.3 g, tip pad 13.0 g, pin board, pins, screws, switch). The tentacle now hangs 20 mm lower and its handle point is 57 mm behind and 55 mm below the connector seat.

**Connector load with this hand** (campaign loads applied at the handle point: 12 N + 1.0 N·m pitch + 0.3 N·m roll, plus hand, handle and scoop weight): 19 N pull, 1.74 N·m bending, 0.99 N·m about the axis. That is above the 1.0 N·m bending the connector was sized for; recomputed factors: lip bending 5.0, lug shear 4.9, latch tooth 3.4. Still hand formulas only.

## 2. Screw picker (magnet)
Why a magnet and not tweezers: a screw lying on the floor is picked up in any orientation with a few mm of aiming error. **Limit: steel screws only.** Stainless (A2) and brass need a jaw hand (not designed).

| Item | Value |
|---|---|
| Magnet | N52 cylinder Ø4 × 10 mm glued into a printed Ø4.1 plunger, in a Ø8 nose 35 mm long with a Ø4.4 bore. Magnet flush with the nose end to pick |
| Release | TowerPro SG92R micro servo (Adafruit #169: 23 × 11 × 29 mm, 9 g, 2.5 kg·cm) pulls the plunger back 8 mm (horn radius 10 mm, 47° swing) through a 25.5 mm pushrod of the Ø1 mm music wire; the nose rim strips the screw off. Servo force at the horn 24.5 N against a magnet pull of 2-4 N (est.) |
| Power and signal | 5 V from an MPM3610 buck (Adafruit #4739, 6-21 V in, 1.2 A) on the hand's 12 V; servo PWM on the AUX line. The DATA line is unused |
| Mount | servo held by its own two ear screws into printed posts |
| Printed | body 11.4 g, plunger 0.2 g |
| Hand mass | 25.5 g (est.); 39 g with base |
| Size | nose tip 85.8 mm below the tip-bay floor; x −21.5 … +16, y −27.5 … +16 |
| ID resistor | 22 kΩ |

Fits checked with the magnet out, half back and fully back. No power is needed while carrying.

## 3. Suction hand
| Item | Value |
|---|---|
| Pump | Adafruit #4699 (ZR370-02PM): 4.5 V, about 0.5 A, 2.5 L/min, −55 kPa; inlet nipple 4.3 mm OD. **Body size assumed Ø27 × 62 mm (not on the product page): measure it.** It lies across two cradle blocks and is held by two zip ties |
| Switch | Adafruit MOSFET driver #5648 (AO3406, low side, 3-30 V, 1.5 A continuous, 25.4 × 17.7 × 7.2 mm) driven by AUX; 5 V from an MPM3610 buck #4739 |
| Cup | 10 mm bellows cup with an M5 thread in an M5 heat-set insert (hole Ø6.4 × 7) at the end of a Ø11 printed stem with a Ø3 bore; 3 mm ID silicone tube (Adafruit #4661) from the stem nipple to the pump inlet |
| Release | pump off; add a Ø0.3 mm bleed hole in the stem (drill after printing) |
| Lift | 2.8 N theoretical at −55 kPa on an 8 mm effective diameter; about 100 g usable (est.) on smooth, flat, non-porous surfaces |
| Printed | body 24.7 g |
| Hand mass | 83.7 g (est.); 97 g with base |
| Size | cup face 80.6 mm below the tip-bay floor; x ±31, y −40.5 … +19 |
| ID resistor | 47 kΩ |

## 4. Tip pad
Printed saddle, 70 × 32 × 8 mm, 13.0 g: flat face with 4 M3 heat-set inserts (hole Ø4.0 × 5.0, 0.77 mm of floor left) for the socket screws, a cradle of radius 16 mm on top for the Ø32 tip bay (3 mm thick at the centre), and a Ø19.2 hole over the pin board (the board's 0.9 mm rim is clamped, its wire pads are inside the hole). It prints flat face down with no supports.
Until the tip-bay shell is drawn it is a bench part: two 9 mm grooves at x ±29 take hose clamps or zip ties around any 32 mm tube (a 1¼ in dowel is 31.75 mm). In the robot it should become part of the tip-bay shell.

## 5. Circuit boards (`handmount_pcb.zip`)
Both are round 2-layer boards, 1.6 mm, written as Gerber (RS-274X) + Excellon drill files by `handmount_pcb.py` from the dimensions in `handmount.py`, then read back with an independent library (gerbonara) and drawn (`handmount_pcb.png`).

| Board | Content | Checks |
|---|---|---|
| Pad board, Ø14 mm, ENIG | top: centre dot Ø2.4 mm (DATA) + rings at r 2.3 / 3.6 / 4.9 / 6.2 mm, 0.8 mm wide (ID, AUX, GND, 12 V), solder mask open over them. Bottom: five Ø1.6 mm wire pads on a 2.6 mm radius inside the wire bore; vias 0.3 mm (signals) and 2 × 0.4 mm (GND, 12 V) | copper gap ≥ 0.50 mm top, 0.44 mm bottom; copper to edge 0.40 mm; smallest annular ring 0.20 mm; every ring via sits outside the 60° arc its pin wipes; the centre via's edge is 0.65 mm off the pin's contact point |
| Pin board, Ø21 mm | five Ø0.55 mm plated holes for the Mill-Max pins (pad Ø1.5), five Ø1.0 mm wire holes at r 8.3 mm (pad Ø1.9), radial tracks 1.0 mm (power) and 0.3 mm (signal) on the arm side | copper gap ≥ 0.80 mm; copper to edge 1.25 mm; annular ring 0.45 mm |

The 0.20 mm annular ring on the power vias and the 0.40 mm copper-to-edge are inside common fab limits but not generous; order with a fab's standard 2-layer rules and ENIG for the pad board. No DRC from a PCB tool has been run on these files.
Changed in the connector since v1 of `hand-connector.md`: centre dot Ø1.8 → 2.4 mm (room for its via), pin-board wire holes moved to r 8.3 mm.

## 6. 12 V switching and hand ID (arm side, in the tip bay)
The spring pins are bare under the arm when no hand is on, so 12 V is off until a hand is recognised.

| Part | Role |
|---|---|
| Pololu #2811 Mini MOSFET Slide Switch, SV (4.5-32 V, about 2 A continuous in still air, 7.2 A max, reverse-voltage protection) | high-side switch for the 12 V pin. Its slide stays OFF; the tip XIAO drives the ON pin (on above about 1 V, 3.3 V logic is fine) |
| Radial PTC fuse, 2 A hold / 4 A trip, ≥ 16 V (Bourns MF-R200 class, to be picked) | in series, in case a metal chip bridges the two outer rings |
| 10 kΩ pull-up from ID to 3.3 V + the hand's ID resistor to GND | hand ID on an ADC pin: no hand 3.30 V, suction (47 kΩ) 2.72 V, picker (22 kΩ) 2.27 V, fiddlehead (10 kΩ) 1.65 V; accept ± 0.15 V |
| 220 Ω in series with AUX | protects the GPIO |

Sequence: ID valid for 50 ms → ON high → the hand powers up; ID lost → ON low in the same loop. DATA is a tap of the arm's STS bus, so the fiddlehead's STS3215 needs its own bus ID. The STS3215 can draw 2.7 A at stall (Feetech figure); the firmware torque limit of 1.0 N·m keeps it near 1 A (est.), inside the switch's continuous rating.
Not drawn as a board: three bought parts and three resistors on wires in the tip bay.

## Checks (`hands_checks.py`)
- Every printed part is a single watertight body; all three hands and the tip pad: **no overlaps** between any two parts, the hand base, the socket and the tip pad (picker in three plunger positions). Allowed by construction: cable in its channel, bolts in the root's holes, pushrod ends in their eyes, cup thread in its insert.
- Weight moment of each hand about the connector axis: fiddlehead 0.05 N·m, picker 0.002 N·m, suction 0.007 N·m.
- Bought-part envelopes are boxes and cylinders at catalogue or assumed sizes; marked above where assumed.

## Not done / open (ranked)
1. **Print and bench** (waiting for Forest): connector pair first, then the picker (smallest hand).
2. **Fold into the robot model:** hand masses and the lower tentacle position in `cephalo4.py`, clearances of each hand in stand / walk / take-off / landing (`states4.py`), the stowed fiddlehead coil now 20 mm lower, picker and suction reach to the floor from the stand pose (nose tip is 86 mm below the tip-bay floor).
3. **Measure before printing the hand parts:** STS3215 case and horn, SG92R ear spacing (27.7 mm assumed), pump body, buck and switch board sizes.
4. Picker: magnet pull on real screws through the 0.2 mm bore clearance, whether small screws (M2) tip into the Ø4.4 bore, aiming with the tip camera.
5. Suction: real lift, leak-down time with the bleed hole, pump noise and its 0.5 A on the 1.2 A buck.
6. Jaw (tweezer) hand for non-magnetic screws.
7. Firmware: ID read, 12 V gating, AUX as servo PWM or on/off depending on the hand.
8. Run the board files through a fab's online DRC before ordering.

## Sources for bought-part data
- Adafruit #4699 vacuum pump: https://www.adafruit.com/product/4699
- Adafruit #169 SG92R micro servo: https://www.adafruit.com/product/169
- Adafruit #4739 MPM3610 5 V buck (data from a reseller page): https://core-electronics.com.au/mpm3610-5v-buck-converter-breakout-21v-in-5v-out-at-1-2a.html
- Adafruit #5648 MOSFET driver (data from a reseller page): https://core-electronics.com.au/adafruit-mosfet-driver-for-motors-solenoids-leds-etc-stemma-jst-ph-2mm.html
- Pololu #2811 Mini MOSFET Slide Switch, SV: https://www.pololu.com/product/2811
