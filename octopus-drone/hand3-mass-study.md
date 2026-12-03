# hand3 mass-reduction study (2026-11-19)

Design study only: no CAD, no simulation, no hardware. Figure: `hand3_mass_study.png`. Numbers: `hand3_mass_study.py` → `hand3_mass_study.json`.
"est." marks my own estimate; everything else is from a project document or a maker's page (sources at the end).

**Result in one paragraph.** The hand can lose about 55 g with medium risk (396 → 341 g) and its centre of mass can come in 13 mm, which takes the worst arm servo from 2.46 to about 2.21 × rated. A high-risk servo change gets to about 274 g and 1.96 ×. **No hand mass brings the arm inside its rating:** the given load line puts the arm at 0.95 × rated with no hand at all, so the arm side has to change too.

## Requirements carried through
| Requirement | Value | Source |
|---|---|---|
| Fingers are the rotor blades, three joints each | fixed | task |
| Thrust | ≥ 20 N per hand at full throttle, ESC limit 55 A, 6S (lowest bus 22.1 V) | `hand3-final.md` |
| Rotor torque at the low estimate | 0.62 N·m at 12,472 rpm (814 W shaft), 54.4 A today | `hand3_thrust_cad.json` |
| Grasp | pull-off 12-18 N on Ø20-38; today 12.3 / 17.6 / 17.9 N, hold at 0.7 × rated = 24.2 N per finger | `hand3-final.md`, `hand3_hubc.json` |
| Ring force | needed per finger 54.9 N (base) and 49.9 N (curl) = today's 103.7 / 105.3 N stall ÷ margins 1.89 / 2.11; keep ≥ 1.25 | `hand3_hubc.json`, `hand3-final.md` |
| Strength | every section ≥ 1.25 at 14,260 rpm; PA12 is at 1.25 now, metal ≥ 1.9 | `hand3-final.md`, `hand3-build-kit.md` |
| Mount | bayonet coupler rev B.7: 12 V, GND, servo data, return, hand ID; three 4 mm bullets | `coupler-revB.md` |
| Parts | printed (resin, CF resin, ordered PA12 / metal) or stock | task |

## 1. Mass budget of the current hand
**Which hand:** the 396.4 g / 58.6 mm figure is **hub C2 on the split arm collar** (`hand3-final.md`, `hand3-build-kit.md`, 2026-11-15). It is not hub E on the bayonet coupler (rev B.7, 2026-11-19), and not hub v3.

| Item | g | Source |
|---|---|---|
| Motor BrotherHobby SE 2816 810KV, with its 25 cm 18 AWG leads | 98.5 | maker page |
| 2 × Feetech STS3215 | 110.0 | `hand3_hubc.json`, 55 g each |
| 4 root grips, AlSi10Mg | 11.84 | `hand3_cad_parts.json`, 2.96 each |
| 12 phalanges, PA12 | 21.24 | same, 2.27 + 1.79 + 1.25 per finger |
| 12 pads, TPU | 1.84 | same |
| Hub plates lower + upper, AlSi10Mg | 29.52 | same, 16.50 + 13.02 |
| 4 lag tubes, 5 × 1 stainless | 4.44 | same, 1.11 each |
| 4 spring boxes (trays, lids), PA12 | 3.76 | same, 0.94 per finger |
| Spring hardware: 12 posts, 12 hooks, 16 O-rings, 4 × M2 × 12 | 2.9 | est. from BOM sizes |
| Heel (2.44) + M5 prop nut | 5.0 | hub C list in `hand3-hub-rethink.md` |
| Cage + two pull rings, CF resin | 22.0 | hub C list |
| 8 TPU links + cords | 6.0 | hub C list |
| 8 × M2 × 8 trim screws + nuts | 2.8 | est. |
| Frame, CF resin | 26.0 | est. (hub C 23 g; hub E on the coupler 27.7 g) |
| Arm collar, CF resin | 11.3 | `hand3-build-kit.md` |
| Mount and motor screws, 3 inserts, Ø3 × 40 pin | 10.8 | est. |
| 4 yoke halves, CF resin | 7.0 | hub C list |
| 8 carbon rods Ø3 × 80.5 | 7.3 | est. (volume × 1.6 g/cm³) |
| Tie ring, CF resin | 2.4 | est. (annulus r 36.3-40.3 × 2 mm) |
| 7 MR63ZZ idlers + 3 × 6 axles | 3.7 | est. (0.2 + 0.33 g each) |
| 2 spools | 1.0 | est. |
| Wiring, Hall switch, magnet | 8.0 | hub C list |
| **Sum of items** | **397.3** | |
| Not reconciled | −0.9 | |
| **Documented total** | **396.4** | |

By group: motor 98.5, servos 110.0, rotor 80.5, rings and links 30.8, drive 21.4, frame and mount 48.1, wiring 8.0.

**What could not be reconciled**
- **The itemised table behind 396.4 g is not in any file I could read.** It is printed by the project copy of `hand3_hubc.py`, which is not in the Project list, and the repo copy has the mass table removed. So 292.4 g of the table is from CAD, maker data or the build kit, 48 g is from the older hub C list (374 g hand), and 56.9 g is my estimate (frame, screws, and what hub C2 added: four more and longer rods, tie ring, idlers, spring and trim hardware). The sum lands 0.9 g high.
- **Knuckle pins and bushings look uncounted.** 16 dowels 3 × 8, 8 dowels 2 × 6 and 24 brass bushings are about 11.5 g (est.). The "fingers 35 g" line equals the printed parts alone, and the other hub C lines are used up by rods, spools and screws. If so, the real hand is nearer 408 g.
- **The coupler version is not 396.4 g.** Swapping the collar set for the B.7 hand base, bullets, lead rail and 14 AWG leads gives about 398 g (est.), and the hand sits 9.9 mm further out (`cephalo2-baseline.md`).
- **Centre of mass:** my item heights give 56.3 mm; all heights were shifted 2.25 mm to match 58.6 mm.
- **ESC:** the build kit puts a 60 A ESC in the body; `coupler-revB.md` B.6 says "tip-bay ESC (45 A)". 45 A is under the 55 A limit the thrust result needs. Neither is in the hand mass.

## 2. Options
Arm-load column: change in the worst servo's share of rated torque for that option alone (formula in section 3).

| # | Option | Mass | COM | Arm load | Stock part and datasheet mass | Cost | Risk |
|---|---|---|---|---|---|---|---|
| O1 | Carbon **tube** rods 3 × 2 instead of solid Ø3 | −4.0 g (est.) | +0.2 mm | −0.014 | pultruded carbon tube 3 OD × 2 ID, hobby / kite shops; mass est. | bending stress +25 % (stiffness 80 % of solid) | low |
| O2 | Cut the motor's 25 cm leads to 20 mm stubs (B.7 already needs it) | −7.9 g (est.) | −0.3 mm | −0.031 | none | none | none |
| O3 | Skeleton frame in CF resin | −7.5 g (est.) | +0.6 mm | −0.026 | none | rod sockets and motor column lose stiffness; re-check | low-medium |
| O4 | Pocketed AlSi10Mg hub plates | −6.5 g (est.) | −0.7 mm | −0.027 | none (ordered print) | metal margin ≥ 1.9 → about 1.4 (est.); re-run the proof-speed check | medium |
| O5 | Curl ring as flange + four posts, windows in the cage | −6.0 g (est.) | −0.3 mm | −0.024 | none | flange bending and the keyed sliding fit to re-check | medium |
| O6 | Motor **BrotherHobby Avenger 3110 730KV** | −22.5 g | −1.0 mm | −0.089 | 76 g with 25 cm leads, Ø36.7 × 40.2, 106 mΩ, 19 × 19 M3 | same torque at about 49 A (est.) instead of 54.4 A; needs 22.3 V at full throttle, so about 21.1 N at the 22.1 V sag (est.) | medium: maker tested it only to 38.7 A / 968 W; Ø36.7 leaves 1.15 mm to the cage, so the cage and rings grow about 1.3 mm |
| O14 | Shorter stack: servos side by side with the motor on a column between them | −1.5 g (est.) | **−11.6 mm** | −0.050 | none | blade plane 96 → about 79.5 mm; block corners reach r 48 (r 40.8 today), thrust about −0.1 N (est.); all drive cords re-routed | medium |
| O7 | Servos 2 × **Dynamixel XC330-T288-T** with a 2:1 tackle on each yoke | −67 g (est.; servos −64) | −0.9 mm | −0.257 | 23 g, 20 × 34 × 26, 1.00 N·m stall at 12.0 V, 6.5-12.0 V, multi-turn | stall margin 1.44 / 1.58 on a 3.5 mm spool (est.); closing 1.2 s; about US$90 each (est.) | **high:** the tested hold needs 22-26 % of stall continuously; 12 V is the servo's maximum; second protocol on the servo bus |
| O8 | One **Feetech STS3250** + balance beam to both rings | −39 g (est.) | −14.5 mm | −0.199 | 74.5 g, same case as STS3215, 4.90 N·m stall, 1.57 N·m rated | forces pass (stall margin about 2.0, hold 25 N per finger on a 3.2 mm spool, est.) | **not selectable yet:** a beam pulls both rings together, the setting that failed the shovel test and Ø28 / Ø38; the empty-hand interlock is lost |

**Ruled out**
| Option | Why |
|---|---|
| T-Motor 2810 KV900 (65 g) | KV too high: 55 A gives 0.57 N·m, about 19.6 N (est.), under 20 N. Maker limit 38 A / 481 W. |
| iFlight XING2 2809 800KV (61.4 g) | 127 mΩ and a 25.6 A / 610 W peak rating; the rotor needs about 54 A. |
| One STS3215 + differential | hold 16.7 N per finger (est.) against the tested 24.2 N; Ø20 pull-off would fall under 12 N. |
| 2 × Feetech STS3032 (20 g) | 6 V servo on a 12 V coupler; with a 4:1 tackle hold is 21.6 N per finger (est.), under the tested value. |
| Titanium hub plates or grips | 4.43 against 2.68 g/cm³; these parts are sized by wall thickness and bearing area, so titanium is heavier. Scalmalloy would save about 9 g but is a specialist order. |
| Thinner or hollow fingers | PA12 sections sit at exactly 1.25 at proof speed; the 19-20 % section sets the thrust. At most 3 g. |
| Move the ESC to the arm | already outside the hand: 0 g. |
| Servos on the arm side of the coupler | the ring drive would have to cross the bayonet mechanically, which ends plug-on swapping; a servo block folded back beside the tip bay blocks the collar that is turned by hand. |

## 3. Packages
**Arm-load formula.** The given line, share = 2.46 − (396.4 − m) / 100 × 0.38, splits into an arm part of 0.954 and a hand part of 0.0038 per gram at the present lever of 0.385 m. The joint is 0.385 − 0.0586 = 0.3264 m from the spigot face, so with the centre of mass c (m) from the spigot:

**share = 0.954 + 0.0038 × m × (0.3264 + c) / 0.385**

10 g of hand is worth 0.038; 10 mm of centre of mass is worth 0.039 at 396 g.

| | Now | Conservative | Balanced | Aggressive |
|---|---|---|---|---|
| Options | none | O1 O2 O3 | + O4 O5 O6 O14 | + O7 |
| Mass | 396.4 g | 377 g | 341 g | 274 g |
| Centre of mass from the spigot | 58.6 mm | 59.0 mm | 45.7 mm | 44.7 mm |
| **Worst arm servo / rated** | **2.46** | **2.39** | **2.21** | **1.96** |
| Same, by the given line alone (COM unchanged) | 2.46 | 2.39 | 2.25 | 2.00 |
| Thrust, low estimate | 21.5 N at 54.4 A | unchanged | 21.1-21.5 N at about 49 A (est.) | as balanced |
| Grasp | 12.3 / 17.6 / 17.9 N | unchanged | unchanged | must be re-run |
| Strength | PA12 ≥ 1.25, metal ≥ 1.9 | unchanged | hub plates about 1.4 (est.) | as balanced |
| New bought parts | | carbon tube 3 × 2 | Avenger 3110 730KV | 2 × XC330-T288-T, 4 more idlers |

All package masses and centres of mass are estimates.

## Recommendation
1. **Do the conservative set now** (−19 g, no test is affected).
2. **Build towards balanced**, in this order: shorter stack (O14) and motor (O6) first, since they carry most of the gain, then the hub plates and rings. Before committing to the motor: a bench run at 49 A for the length of a flight leg, and the cage clearance for its leads.
3. **Keep aggressive as a bench experiment only.** One XC330 on one ring answers the heat and bus questions.
4. **Raise the arm side separately.** Even an impossible 0 g hand leaves the worst servo at 0.95 × rated, and balanced leaves it at 2.2 ×.

Hub v3 (decided 2026-11-19: travelling roots, one ring pulled by both servos, parking station with an SG92R and an N20 gearmotor) adds parts and is not costed here.

## Estimates in this study
- Budget lines marked est.: frame 26 g, rods 7.3 g, tie ring 2.4 g, idlers 3.7 g, spools 1.0 g, mount screws 10.8 g, spring hardware 2.9 g, trim screws 2.8 g; knuckle pins and bushings 11.5 g; coupler-version total 398 g.
- Every item height, hence every centre-of-mass figure other than 58.6 mm.
- Every option's grams except O6 (maker masses) and the servo masses in O7 / O8.
- Motor currents, voltage need and thrust for O6; lead mass per metre (18 AWG about 11.4 g/m).
- Servo force margins, hold forces and closing times for O7, O8 and the ruled-out servo options (efficiency 0.58 from `hand3_hubc.py`, tackle 0.95).
- Hub-plate margin after pocketing; thrust loss of the wider block; XC330 price.
- The arm-load numbers rest on the given linear line and one lever length (0.385 m).

## Sources
- Project: `claude/hand3-final.md`, `hand3-build-kit.md`, `hand3-design-study.md`, `hand3-drum-mount.md`, `code/hand3e/hand3_kit_e.py`, `code/hand3_design.py`.
- Repo Koede/cephalo-1, `cephalo2/`: `hand3-hub-rethink.md`, `hand3-revD.md`, `coupler-revB.md`, `hubE_leads.json`, `cephalo2-baseline.md`, `hand3e/hand3_hubc.py`, `hand3_hubc.json`, `hand3_cad_parts.json`, `hand3_thrust_cad.json`.
- SE 2816 810KV: https://rcdrone.top/products/src-170-brotherhobby-se-2816-810kv-motor-cw
- Avenger 3110 730KV: https://rcdrone.top/products/src-162-brotherhobby-avenger-3110-730kv-900kv-motor-cw
- T-Motor 2810 KV900: https://uav-en.tmotor.com/2026/Motor_0126/1334.html
- iFlight XING2 2809: https://shop.iflight.com/XING2-2809-FPV-Motor-Unibell-Pro1673
- Dynamixel XC330-T288-T: https://emanual.robotis.com/docs/en/dxl/x/xc330-t288/
- Feetech STS3250: https://openelab.io/products/feetech-sts3250-c001-ttl-servo
- Not looked up (masses estimated): MR63ZZ bearing, carbon tube 3 × 2, stock availability and prices.
