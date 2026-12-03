# Hand-prop: four scale-blade fingers on a 10 in rotor (draft CAD, 2026-11-12)

Ask (Forest): one organ (the propeller blades are the fingers), organic, grips any shovel, finger-like dexterity, and real CAD that can be printed, not a diagram. Longer blades were chosen so the fingers reach around a handle with a real motor in the middle.
**Update (same day):** the two half-rings and forks described below are superseded by the key hub in `key-hub.md` (six latching keys, one pusher, motor as wrist: per-finger curl and finger spread). Blades, scales, pads, upper plate, saddle and stand are unchanged.
Status: **draft.** The CAD is real (30 watertight solids, fit-checked). The grasp is **not yet proven**: the true-solid check found two faults in the simulation, and with those fixed the hand still holds the handle but passes only 11-12 of 18 nominal tests. Only the single-finger kit is recommended for printing now.
Code: `claude/code/handprop.py` (**single source of truth for the CAD**), `handprop_checks.py` (fits and motions), `handprop_pose.py` (CAD solids in the simulated grasp), `handprop_render.py`, `scaleblade.py` (shared dimensions `P`, flight loads, MuJoCo handle bench), `sb_scan.py`, `sb_snap.py`. STLs: `handprop_stl/`. Render: `handprop_cad.png`.

## What it is
| Item | Value |
|---|---|
| Rotor | 4 blades, 10 in (r 127 mm), untwisted, 12° pitch set at the root grip, chord 18 → 12 mm |
| Motor | 2807 class (body Ø34 × 20.5, M5 shaft 15 mm, 4 × M3 on a 19 mm circle). **A 10 in 4-blade prop needs a lower Kv than the usual 1300 (about 800-900 Kv, or a 2810). Not selected yet** |
| Blade root | vertical lag pin: Ø4 × 0.5 mm stainless tube at r 20 mm, through a two-plate hub (folding-prop pivot). Stopped, light springs swing the blades to lie two against two: pair A −49° / +49° (toed in 4°), pair B +33° / −33° (toed out 12°) |
| Finger | root grip + 10 printed scales (9.5 mm pitch) + 10 TPU pads. Knuckles: Ø1.0 mm music-wire pins 6.4-11.2 mm long, seated in grooves between scales; each knuckle curls 36° toward the pad side |
| Ligaments | two 1.5 mm Dyneema cords through every scale beside the knuckle pins, knotted in the root grip and the tip scale. They carry the spinning load; the scales are only in compression |
| Back stop | a 0.6 mm tongue from each scale under the next one: the blade cannot bend backward |
| Flight lock | pads put each scale's mass in front of its knuckle pin, so centrifugal force presses every knuckle shut: ×1.7 (root knuckle) to ×9.9 (tip) against the thrust moment, same at any rpm (est. thrust distribution) |
| Grip tendon | one 0.5-0.8 mm Dyneema cord per finger through a tunnel in each pad (1.2 mm below the pad top), down through the lag tube to a cord half-ring under the hub |
| Pull | two rotating half-rings (pair A, pair B) sit on short Ø2 pins under the hub. Two stationary forks on Ø3 guide rods push them down up to 30 mm (the grasps used 22-27 mm). Nothing electrical on the rotor |
| Palm | saddle: two rails (r 2 mm, 14 mm apart, 32 mm long) above the shaft nut; the handle seats between them |
| Dexterity | pair A and pair B are pulled separately (two servos): close one pair first, hook with one pair, or pinch between the pairs |

## Checks on the true solids (`handprop_checks.py`)
- All 30 parts are single watertight bodies.
- **Flight spin** (rotating against stationary, every 6°): rings to forks 0.79 mm, hub to forks 1.8 mm, blades to guide-rod tops 3.9 mm.
- **Fits:** grip eye in the hub slot 0.1 mm per side, grip on the lag tube 0.07 mm, ring on its locating pins 0.12 mm, fork on its rods 0.10 mm, ring to motor bell 1.0 mm, saddle to nut 1.0 mm.
- **Lag swing** 0 → hand position: no collisions; each grip lug stops on its two posts (0.0 mm at both ends); blade to neighbouring blade ≥ 2.5 mm.
- **Curl:** every knuckle 0 → 36°: neighbouring scales and pads close exactly at the stop, no overlap.
- **Pull stroke** 0 → 30 mm: ring to motor 1.0 mm, ring to stand 0.7 mm, forks clear.
- Not a real pose: all ten knuckles at their stops is a 360° roll that runs into the hub.

## Loads at 26.5 N, proof speed 13,000 rpm (CAD masses, C_T 0.15 est.)
Blade 7.4 g (10 scales + pads), grip 0.85 g. Root knuckle: 1011 N through the knuckle pin seat (78 MPa on an 11.2 × 1 mm seat: PA-CF only) and 506 N per ligament cord (use ≥ 150 kgf line; knots halve strength). Lag pin 1052 N: tube 96 MPa in double shear, printed eye bearing 55 MPa (aluminium grips and hub for flight). Hub + saddle + rings + forks 31 g printed.

## Grasp simulation (`scaleblade.py`, MuJoCo)
Six handle types (round Ø28/32/38, oval 38 × 28 both ways, D-grip Ø28), 0.4 kg; loads 12 N down / up / sideways, 6 N along the shaft, 0.3 N·m roll, 1.0 N·m pitch; pass = < 10 mm and < 10°. Cords pulled to 80 N per finger, then held by position.

| Model | Result |
|---|---|
| 8 in blades, real motor geometry | every handle dropped: the fingers do not reach around |
| 10 in, first model (cord posts, fingers pass through each other) | placed exactly: 35/36. With ±15° and ±6 mm placement errors: 254/324. No drops; worst slip in the force cases 8.5 mm; roll passes only 25/54 |
| **10 in, corrected model** (finger-to-finger contact, cord in the pads) | three round handles placed exactly: **11/18 at 80 N, 12/18 at 100 N**. No drops, slip ≤ 8 mm; the misses are the sideways push and roll (handle turns 11-33°). Full campaign not rerun |
| same, blade swing latched (`LAG_HOLD`, as the key hub's spread cords do) | **12/18 at 80 N**; with pair A closed 0.4 s before pair B also 12/18. Roll still fails on every handle (10-28°) |

**What the solid check (`handprop_pose.py`) caught:**
1. The first cord guides were posts standing 2-4 mm above the grip face. On the real solids they hit the handle before the pads (26 mm³ overlap). The cord now runs inside soft pads that are the highest surface.
2. The simulated fingers passed through each other under the handle (80-130 mm³ overlap). With contact switched on, a finger that is blocked by its neighbour rolls up on itself instead of wrapping.

**Known limits of the corrected model:** cord friction on the handle is not modelled; pads are rigid boxes; the handle holder is soft (62 N/m) so the hand can pull the handle into the saddle.

## What to print now, and what not yet
- **Print now: one finger.** `handprop_grip`, `handprop_scale01..10` (PA-CF or PETG for the bench, back face down, 0.12 mm layers), `handprop_pad01..10` (TPU 95A, on their side). Add 10 knuckle pins cut from Ø1.0 mm music wire (lengths 11.2, 10.7, 10.1, 9.6, 9.1, 8.5, 8.0, 7.5, 6.9, 6.4 mm), two 1.5 mm Dyneema ligaments, one tendon. Hold the grip on a 4 mm rod and pull the tendon by hand. It shows whether the chain curls base-first, straightens on release, stops backward, and how much pull it needs.
- **Optional bench hand:** `handprop_hub_lower`, `hub_upper`, `saddle`, `ring_A/B`, `fork_A/B`, `stand`, `motor_dummy` + 4 × Ø4 × 0.5 stainless tube 11 mm, 4 × Ø2 × 13 dowels, 4 × Ø3 × 80 rods, M5 × 45 bolt + nut, 2 × M2 × 12 self-tapping screws. These fit together (checked), but the grasp they produce is not proven.
- **Not designed yet:** the two pull servos and their mount on the arm tip, lag return springs, ring retention in flight (magnets, est.), rotor parking at a known angle, TPU belly band (joint return spring, est. 0.08 N·m/rad).

## Open items (ranked)
1. Make the corrected grasp pass: pair sequencing (A first, then B), toe angles so the fingers interleave, then the full campaign with placement errors.
2. One-finger bench test (above).
3. Motor and Kv for a 10 in 4-blade prop; thrust of thick untwisted blades is unknown (est. only).
4. Neighbouring 10 in discs in the flight pose are about 20 mm apart (hubs 275 mm apart): re-check poses and `states4.py`.
5. Pull servos: 320-400 N total cord pull over 27 mm is about 1.1-1.8 N·m per pair at an 11 mm horn: STS3215 class, +110 g per hand (est.).
6. Spin test behind a shield; aluminium hub and grips for flight.
7. **Correction to `snap-digit-clawprop.md`:** the "×2.3 knuckle lock" there left out that the distal phalanx's mass sits about 1 mm behind the tape hinge (about 2.9° against the 2° precone), so that lock figure is overstated and needs recalculating.
