# hand3 final (hub C2): every test passes (2026-11-15)

Forest asked: "make recommended changes until every test passes: flight, torque, space spacing, everything". This is the result. **Current standard hand.** Design code: `claude/code/hand3e/` (single source of truth for this version; the older `claude/code/hand3_*.py` files are rev C / rev D). Tests: `claude/code/tests/`. Build kit: `claude/hand3-build-kit.md`. Everything is a simulation or estimate: no hardware, no spin test.

## What the hand is
- Rev D rotor: 9 in, four fingers × three phalanges, pitch 16°. Finger cord levers are 6 / 4 / 3 mm at K1 / K2 / K3, set in `hand3_design.LEVER`.
- **Hub C2 drive.**
  - Base ring: spread plus K1. Curl ring: K2 plus K3.
  - Each ring is pulled by one STS3215 on the 12 V arm bus, through a two-groove spool and MR63 idlers to two yoke halves. Each half rides on two Ø3 carbon rods, and a printed tie ring clamps the rod tops.
  - The servos are stacked under the motor. The stack is 4 mm longer than hub C (`STACK_DZ = 4`), so the blade plane is at z 96 mm. The frame is one body with a bridge.
- **Cords.**
  - Base cord: up the lag tube, out a Ø1 side hole and round the outside of the tube. This gives a constant 2.8 mm spread arm from 0° to 47°. The tubes are handed L/R.
  - Curl cord: exits on the lag axis.
  - Each cord has a TPU series link and an M2 trim screw and nut (0.4 mm per turn). The rings are keyed to the cage.
- **Return springs, flush:** saddles in each knuckle's centre gap, Dyneema return cords through the existing channels, and an O-ring spring box per finger above the hub, held by an M2 × 12 screw into the upper plate.

  | Knuckle | O-ring | Preload |
  |---|---|---|
  | K1 | 3 × 2 NBR | 0.020 N·m |
  | K2 | 3 × 2 silicone | 0.004 N·m |
  | K3 | 3.5 × 1.5 NBR | 0.016 N·m |
  | Lag | 5.5 × 0.8 silicone | 0.0054 N·m |

  The springs add 0 mm² of frontal area.
- **Strength:** `LUG[0]` 4.6 (was 3.6) and `BARREL[1]` 7.6 (was 7.0). Every PA12 section is now ≥ 1.25 at proof speed.
- **Root-grip rim relief:** 0.2 mm, so the grip clears the lower hub plate at 47° of spread.
- **V30 heel saddle** (for the shovel). Two 30° flanks across the grip axis; lips at the old foot height. Below the spring-box lids the heel keeps the old Ø16 post.
- **Grip settings: hub C as built.** Ring order base then curl, hold 0.7 × rated. "Both rings together" and K3 0.03 were tested and rejected: they fail the shovel test, and on the stiff-friction bench they fail Ø28 / Ø38.
- **Firmware interlock for an empty-hand fist:** curl ≤ 1.79 mm while base > 7.02 mm (K1 > 45.1°), and the reverse.
- **ESC current limit 55 A.** At the high estimate the rotor would otherwise draw 60 A.
- **Mass and size:** 396.4 g, COM 58.6 mm from the spigot. Envelope Ø81.6; frame block 49.2 × 36 mm.

## Test results
| Test | Script | Result |
|---|---|---|
| Geometry + loads | `tests/hand3_tests.py <folder> --grasp 55,60,50` | **9 / 9 PASS** |
| Thrust | `tests/thrust_test.py <folder> --body-r 40.8` | **PASS** |
| Grasp bench | `tests/grasp_test.py hubc impratio=1000 ext=0.02,0.004,0.016 --robust` | **PASS** |
| Shovel in flight | `tests/shovel_test.py` (V30 heel + grip points l53) | **PASS** |
| Flight, day mission | `tests/flight_test.py`, `tests/flight_boundary.py` | **PASS, 15 / 15** |

**Geometry and loads (9 groups):**
- Parts are all one body.
- Fold and spread are clean.
- Flight gap is 0.79 mm (0.50 mm inside the motor itself).
- Stack margin 1.14 mm.
- Every PA12 section ≥ 1.25.
- Force margins 1.89 (base) and 2.11 (curl).
- Return-spring torque at full fold is 27 / 15 / 32 % of rated.
- Knuckle frontal area is −4.2 % against rev D.

**Thrust** (measured knuckle drag, hub C2 body r 41):

| Estimate | Thrust | q/T |
|---|---|---|
| Low | 21.48 N (+7.4 % over 20 N), 54.4 A | 0.0290 |
| High | 24.76 N, current-limited at 55.2 A | 0.0256 |

**Grasp bench** (stiff friction, robust over offset, skew and friction 0.6):
- Pull-off 12.3 / 17.6 / 17.9 N on Ø20 / 28 / 38.
- Lever on Ø28: 0.46 N·m.

**Shovel in flight** (six dig cycles):
- Slip 3.0 / 2.8 mm (impratio 10 / 1000). Limit 12 mm; it was 11.6–12.0 mm before the heel and grip-point change.
- Arm 2 j5 thermal 1.10 (was 1.55). Worst servo on the robot 1.33.
- Position error 3.6–3.9 cm against a 4 cm limit: the thinnest margin left.
- Grip points: upper (0.0994, 0.2335, −0.2265) m, lower (0.2105, −0.1273, −0.3255) m, clocking 45°.

**Flight** (robot 12.32 kg, 5 perturbed runs per level, all 15 runs pass):

| Level | Fly legs (of hand ceiling) | Hover | Time at the ceiling (limit 0.5 s) |
|---|---|---|---|
| Low | ≤ 0.79 | 0.56–0.61 | ≤ 0.23 s |
| Mid | ≤ 0.73 | 0.52–0.57 | ≤ 0.10 s |
| High | ≤ 0.68 | 0.49–0.53 | ≤ 0.07 s |

- Tilt in the air ≤ 3.3°, lowest bus voltage 22.1 V, hand ESC ≤ 0.93 of rating.
- The 400 g / 59 mm margin case also passes all 15 runs.

## Things found on the way (fixed or recorded)
- **`sim4.py` pod-mass bug:** the per-arm pod masses were fixed at import, before `body4h` adds the XL pod mass, so the hand-mass replacement missed. Fixed in the test copies; the diff is in `tests/shovel_restore.diff`.
- **`poses4.json`:** the documented runs need `CEPH_SENSES=0 python3 poses4.py`.
- **Flight controller, second mode:** the allocator's yaw row could drive two leaning props to 0 N. Fix: yaw gives way when a prop would pass 0.9 of its ceiling (`tests/body4h_yawyield.diff`). It is inert in normal flight, and none of the passing runs needed it.
- **Grasp bench friction creep:** the shipped contact model (impratio 10) lets the bar turn 0.7–3.3 °/s with no load, which makes the pull-off depend on the ramp rate. Use impratio 1000. The earlier "Ø38 weak" result was this artefact.
- **Thrust:** the 0.965 knuckle-drag shortcut was 0.4–0.5 N pessimistic. The old Ø102 drum body under the rotor cost another 0.9 N.
- **`hand3_params.py`** (project copy) still reads rev D mass. The test scripts override mass, COM and blade plane.
- **Reserve:** blade B (chord 24.2 → 19.8 mm, pitch 15°) gives +4.9 % thrust but +9 % finger pull. Not needed.

## Open items
- **Measure:** the STS3215 spline OD (the spools come in three bores), the servo output position along y, the motor can length, the arm tube.
- **Hall parking sensor:** not placed in CAD. The tie ring is 10–15 mm from the magnet path, which may be too far for a US5881. Check on the bench, or use a bigger magnet or a DRV5053.
- **Rotor parking accuracy:** with the rotor parked 5° off, the shovel creep sits at its limit. Park within ±5° or align the arm to the measured rotor angle.
- **Project copies:** the project `body4h` and `quad4r` don't yet have the yaw-yield and shovel changes (the diffs are in `tests/`).
- **Old docs:** the drum-mount doc, the earlier kits and `hand3_pack2.py` are superseded by this version.
