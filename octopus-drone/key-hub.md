# Key hub: per-finger curl and finger spread from one pusher and the motor as a wrist (draft CAD v2, 2026-11-12)

Ask (Forest): more than gripping: "complex dexterity, like the ability to make the peace sign". Chosen: a selector that uses the wrist (one pusher sets one finger at a time, a latch holds it) plus spread control. Then: "keep improving this design, minimizing unnecessary geometries, efficiency and rounding corners".
Status: **draft CAD, fit-checked. Not built, not simulated dynamically.** It replaces the two cord half-rings and two forks of `hand-prop.md`; blades, scales, pads, saddle and stand are unchanged.
Code: `claude/code/keyhub.py` (**single source of truth**, imports `handprop.py`), `keyhub_checks.py`, `keyhub_render.py`. STLs: `keyhub_stl/` (8 new or changed parts). Render: `keyhub_cad.png`.

## How it works
Nothing powered rides on the rotor. Under the hub hangs a **cage** of six toothed posts around the motor bell, turning with the rotor. Each post carries a sliding **key**:

| Key | Post | Cord | Positions |
|---|---|---|---|
| T0-T3 (tendon keys, one part × 4) | under each blade's lag pin (az 45/135/225/315) | that finger's grip tendon, stopper knot in a cone under the key | 15 teeth at 2.0 mm (0-28 mm pull) |
| SA (spread, pair A) | az 0 | one cord to each of blades 0 and 3, wrapped round the grip eye at r 4.3, clamped by M2 screws | flat / V / hand (1.84 mm per tooth = 24.5° of swing) |
| SB (spread, pair B) | az 180 | same, blades 1 and 2 | flat / hand (2.48 mm) |

- **Latch:** three teeth in the key window mesh with the rack when the key sits toward −azimuth. The load faces are hooked 10°, so cord tension pulls the teeth into mesh. Unmeshing needs the key shifted 1.4 mm (3.4° of rotor turn).
- **Pusher:** one stationary **shoe** at az 0 on two Ø3 guide rods. Parked it sits 1.0 mm above the key fins, which sweep under it in flight. Its notch drops over the fin of whichever key the motor has turned under it.
- **Setting a key:** motor turns the key under the shoe → shoe drops onto the fin and pushes 0.4 mm (unloads the hook) → motor turns the cage back 3.4° (teeth unmesh; the shoe holds the key) → shoe moves the key to the wanted tooth → motor turns forward 3.4° → shoe lifts off; cord tension seats the hook.
- **Spread:** the blades swing toward the hand position only when a spread key is pulled (a light spring returns them to the flight position). The cord holds the blade against swinging back, the stop post against swinging further.
- **Spin direction:** counter-clockwise seen from above. Spin-up then pushes the keys into mesh. A clockwise rotor needs a mirrored cage and keys.
- **Assembly:** keys slide onto the posts from below, then the **hoop** (a plain ring) slips over the post ends and is kept by two cross pins of the 1 mm knuckle wire. The hoop carries the posts' centrifugal load.

## v2 cleanup (what changed from v1 and why)
| Change | Effect |
|---|---|
| Lower hub plate and cage are **one print** (`cage`); core and the eight lag stop posts moved to the upper plate, which prints upside down | one part fewer; 4 cage screws, 4 screw bosses and their bridges gone; tendon posts hang straight under the lag-pin lobes |
| Two plain posts that only held hoop screws removed; hoop is a plain ring on two wire cross pins | 8 posts → 6; 2 screws gone |
| Flange cut to two arcs (±56° about the spread posts) | no material where there is no post |
| Tendon key: **one symmetric part** for all four fingers, stopper knot in a cone instead of a clamp screw | 2 key variants → 1; 4 screws gone; nothing hangs under the key, so the cage is 2 mm shorter (42.5 mm) |
| Keys, shoe: vertical edges rounded (r 0.8-1.2), key outer face follows the r 27.4 circle, fin top chamfered; shoe slimmed | shoe 2.3 → 1.7 g |
| Move planner `keyhub.plan()` | key moves ordered for least wrist travel, spread before curl |

Screws in the hub: 14 → 4 (the spread-cord clamps, kept because the last tooth must match the blade's stop post). Printed part types in the hub: 11 → 9. Rotating mass of hub plates + cage + hoop + keys: 22.8 → 18.5 g (CAD volumes at 1.2 g/cm³).

## Poses (keys latched, shoe parked)
| Pose | Keys | Checked |
|---|---|---|
| hand | SA 2, SB 1 | solids clear; wrist free to turn |
| peace | SA 1 (V, fingers 41° apart), SB 1, T1 = T2 = tooth 7 | solids clear (finger to finger 6.1 mm) |
| point | SA 2, SB 1, T1 = T2 = T3 = tooth 7 | solids clear |

Curl in free air is a **kinematic estimate**: equal joint springs, each knuckle turns in proportion to its tendon height (4.4 mm at the root, 2.6 mm at the tip) until its 36° stop; 14 mm of pull gives 28° at the root knuckle to 17° at the tip. All four fingers at tooth 7 with nothing in the hand overlap each other: an empty fist stops on contact earlier.

**Planned moves** (`plan()`, assumed speeds: wrist 180°/s, shoe 40 mm/s, both est.):
| From → to | Key moves | Wrist travel | Shoe travel | Time (est.) |
|---|---|---|---|---|
| flight → hand | 2 | 194° | 26 mm | 1.7 s |
| flight → peace | 4 | 342° | 93 mm | 4.2 s |
| peace → point | 2 | 59° | 49 mm | 1.6 s |
| flight → full grasp (all four tendons to tooth 12) | 6 | 536° | 246 mm | 9.1 s |

A full grasp is slow because fingers close one at a time. That is the price of one pusher.

## Checks on the true solids (`keyhub_checks.py`, v2)
- All 8 new parts are single watertight bodies.
- **Flight** (keys home, shoe parked, rotor turned every 5°): keys to shoe 0.60 mm, cage to shoe 2.0 mm, blades to shoe 3.8 mm.
- **Fits:** key to motor bell 0.8-1.0 mm, key to neighbouring key 0.77 mm, hoop on post ends 0.15 mm, shoe on rods 0.10 mm, tendons to cage 1.6 mm, spread cord in its plate hole 0.19 mm, grip in the hub slot 0.10 mm.
- **Blade swing:** stop posts touch (0.0), blade root to lower plate 1.0 mm.
- **Key travel**, every tooth of every key: meshed 0.04 mm (measured 0.05 mm below the seat), sliding unmeshed 0.16 mm to the post and 0.37 mm to other keys, teeth passing while the wrist turns 0.15 mm, lowest key to hoop 0.95 mm.
- **Shoe on a key** (top and bottom of travel, meshed and unmeshed): shoe to cage 2.7 mm, to hoop 2.8 mm.
- **Wrist turning with keys latched down** (all three poses, every 7.5°): rotating to stationary ≥ 0.60 mm.

## Loads and masses (est. unless noted)
- Tooth bearing: 3 teeth × 0.78 × 3.2 mm = 7.5 mm². 80 N tendon → 11 MPa. Spread worst case (0.7 N·m on one blade → 163 N per cord, 326 N on the key) → 43 MPa: too high for PETG, marginal for PA-CF; the 0.7 N·m is a rough upper figure.
- Tendon stopper knot in its cone: about 3.4 mm² of seat, 24 MPa at 80 N. Needs a pull test.
- Masses (CAD volumes at 1.2 g/cm³): cage with lower plate 7.6 g, upper plate with core 5.3 g, hoop 1.8 g, tendon key 0.53 g, spread key 0.86 g, shoe 1.7 g. Keys sit in equal opposite pairs.
- Grasp bench with the blade swing latched (`LAG_HOLD` in `scaleblade.py`), three round handles placed exactly: **12/18** (11/18 with the old spring-only swing; closing pair A before pair B also 12/18). Roll is still the failing load on every handle (turns 10-28°).

## Hardware
4 × M2 × 5 pan head (spread-cord clamps), 2 × Ø1 × 14 music wire (hoop pins), 2 × M2 × 12 self-tapping (saddle into the upper plate), 2 × Ø3 × 80 rods, 4 spread cords (0.8 mm Dyneema) + 4 tendons. Print: cage plate-down (tooth load faces up), upper plate upside down, hoop flat, keys upright; PA-CF or PETG for the bench. The 2 mm rack teeth want a 0.25 mm nozzle or resin (not test-printed).

## Not done / open (ranked)
1. **Wrist control.** A drone motor and ESC cannot hold an angle. Needs a magnetic angle sensor under the motor (AS5600 class) and a controller that can position to about ±1° at standstill. Not selected, not checked.
2. **Print test of one rack post + one key** (teeth, hook seating, release under load, knot seat).
3. **Tension after latching.** The shoe sets a tooth, not a force: backing off to the nearest 2 mm tooth changes the cord tension by an unknown amount (depends on finger and pad stiffness). Measure on the one-finger print.
4. **Shoe servo and its mount** on the arm tip: 80 N push over 32 mm; not designed (the shoe has a clevis for a push rod).
5. Blade return spring to the flight position (est. 0.02 N·m/rad), not designed.
6. Motor standoff: the cage hangs 42.5 mm below the bell top, so the motor needs a column at least 22 mm tall and under 17 mm radius below it. The bench stand has it; the robot arm tip does not yet.
7. Keys rattling at home in flight: held by the hook, cord preload and centrifugal friction only (no detent). Not analysed.
8. No tolerance study: several running gaps are 0.15-0.2 mm.
9. Possible simplification, untested: with the wrist held softly, pushing a meshed key down should ratchet over the 45° tooth backs, so setting would need no unmesh step (release still would).
10. Not in this step: base and tip tendons per finger (hook / pinch), finger twist.
