# Claw-to-claw docking clasp: XL claws, two hands, on the real arms (2026-11-14, v8)

Ask (Forest): sync the two drones' rotational frames by having them extend their octopus hands and grab each other's, to lock each other rotationally. Later: no added bar, no tentacles ("No more of this snap"), "the claws are incomplete", then "optimize, rethink if needed, refactor the hands first".
Status: **locks in still air, in 0.5 and 1.5 N rms turbulence, and now also with the claw-props at 80 % thrust (v4 fell). The arms between body and wrist are still force-limited positioners, not simulated joints.** Approach phase of the Scabbard dock (`scabbard-dock.md`). The hand itself: `xl-claw.md`.
Code: `claude/code/claw5.py` (sim), `refan.py` + `refan2.py` + `refan3.py` (flying-arm layout → `refan_pose.json`), `claw_pose.py` (clasp arm), `xlclaw.py` (claw), `claw5_video.py`. Video: `cephalo1_claw_clasp_dock_v5.mp4` (1920×1080, the 1.5 N case).
Earlier versions, numbers not used below: v1 `clasp4.py` (spring), v2 `grab4.py` (tentacle on an added bar), v3 `hook4.py` (tentacle on tentacle), v4 `claw4.py` (two claw clasps, 6 props per drone).

## v8 (latest): optimised (`claw6.py` defaults)
Arms soft through the clasp, stiffer again in the reel-in; seat check waits up to 1 s with a harder push; a missed clasp, seat or lock opens, backs off and retries (up to 2); shorter timeline. **1.5 N rms gusts: 8 / 8 lock (was 4 / 6); 0.5 N: 6 / 6, lock 7.5 s (was 9.4 s); connect 13 / 13 in 16.7-18.7 s.** Details: `connect-midair.md` (v4).

## v7: the hands are the arms' own claw-props on their real 8-servo arms (`claw6.py`)
Forest: "the real fans connecting, not the added tubes". The positioner + stub link is gone: arms 0 and 4 of each drone are simulated joint by joint (STS3250 + 7 × STS3215 position servos at stall-torque limits), with the pod and XL claw-prop on the spigot; the arm firmware's IK turns the tip-camera correction into joint targets. Once clasped the hand arms go soft (P 15 %, torque 40 %), and the hands close in 0.35 s. Results and the 13-start connect run: `connect-midair.md` (v3). Renders now use the Snap-Digit CAD (`xlclaw_cad.py`).

## v6: two hands again, on the v5 claws and timeline
Forest: "to frame lock, you can grab with more than one hand". One clasp is a pivot (the clasped rotors turn freely), so v5 held the relative yaw with B's flight controller. v6 clasps with arms 0 and 4 of both drones (0.72 m apart) on the v5 XL claws and fast timeline; the wrists also correct the axial gap before closing (`CLAW_N=2 claw5.py`).
Result: seated twist 0.001° (v5: 0.05-0.44°), reel-in offset 0.1-7 mm (v5: 3-23 mm), locks in still air, 0.5 and 1.5 N rms and at 85-90 % thrust; **falls at 80 % thrust** (6 props per drone, 79 % of ceiling in hover). Needs ≥ 28 N per claw-prop for the same reserve as v5. Numbers and the 26-run connect comparison: `connect-midair.md`. v5 below stays the fallback.

## What changed against v4, and why
| | v4 | v5 | Why |
|---|---|---|---|
| Clasps | 2 (arms 0 and 4 of both drones) | **1** (arm 0 of both) | each clasp stops one prop per drone |
| Props per drone during the dock | 6 (79 % of ceiling in hover) | **7, re-fanned (70 %)** | v4 had no margin: at 80 % thrust it fell |
| Flying arms | docked pose | **moved toward the stopped prop** (below) | with the arms left in place, one stopped prop costs as much as two |
| Claw | 6 in claw × 1.25, flat plates | **XL claw-prop** (`xl-claw.md`): F90 motor, 2-ply tape, 55 N slider | |
| Rotor index | assumed held at 60° | **rotors free while the claws close: they index themselves** | any starting angle clasps (bench) |
| Twist | held 8° until the clasp, the claws untwisted it | **B's flight controller takes it out first** (prop lean, ~1.4 s); the claws hold it | with one clasp, B turning about the clasp point was not reliable |
| Approach | fixed times | **stand off with the claws open 115 mm apart, close in only when the hubs line up** (≤ 8 mm, 0.05 s) | in turbulence the open claws jammed when they met off centre |
| Line-up | arms steer | arms steer (moving drone B instead drifted in a circle) | |
| Blades | extend 108 mm after seating | **pre-extend 33 mm during the reel-in** | |
| Start to lock | 13.1 s | **9.8-10.1 s** | |

## The re-fan (`refan*.py`)
One stopped prop at arm 0: with the other arms in the docked pose the opposite prop must idle to keep the moments balanced, so 7 props carry what 6 carry (the bounded allocation confirms it: 20.9 N each).
- **Search:** each flying arm picks one of 15 IK solutions (hub radius 0.30-0.46 m × arm yaw +5/+15/+25°), checked against pairwise clearance tables (same drone and other drone, at 200, 134 and 68 mm plate gap) and the closed claws (a 65 mm ball). Score: the highest per-prop thrust a bounded allocation needs for hover, COM recomputed.
- Tried first: a mirror-symmetric layout (18.0 N) put arm 4 of both drones on the same azimuth, where they collide. Radius only (keeping the docked interleave): 20.0 N.
- **Result:** 18.5 N (A) and 18.4 N (B) per prop, against 17.95 N for 7 perfectly even props and 20.9 N for 6. Servo load to hold the arms ≤ 0.40 × stall.
| Arm | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|
| A: hub radius (m) / yaw (°) | 0.38 / 5 | 0.38 / 5 | 0.34 / 15 | 0.30 / 25 | 0.30 / 25 | 0.38 / 25 | 0.38 / 25 |
| B | 0.38 / 5 | 0.38 / 5 | 0.30 / 5 | 0.30 / 15 | 0.30 / 25 | 0.38 / 25 | 0.38 / 15 |
Smallest gaps (worst over the reel-in): A's discs 39 mm apart, B's 38; arm to own disc 51 mm; claws to a disc 31 mm; arms to the other drone's discs 50 mm; arm to body 18 mm.

## Results (`claw5.py`, drone B starts 25 mm off, 8° twisted, rotor 25° off index)
| Case | Hubs at line-up | Off centre / twist when seated | Result | Clasp to lock | Peak thrust | Slip in the clasp |
|---|---|---|---|---|---|---|
| base (still air) | 1.6 mm | 0.16 mm / 0.05° | locks at 10.1 s | 6.9 s | 80 % | 0.5 mm |
| rough (0.5 N rms) | 2.0 mm | 0.49 mm / 0.23° | locks at 9.8 s | 6.9 s | 82 % | 0.4 mm |
| **rough3 (1.5 N rms)** | 6.6 mm | 0.44 mm / 0.44° | **locks at 9.8 s** | 6.9 s | 86 % | 0.9 mm |
| **pess (claw-props at 80 %)** | 1.6 mm | 0.16 mm / 0.05° | **locks at 10.1 s** | 6.9 s | 100 % briefly in the reel-in (hover 87 %) | 0.5 mm |
| pess, flying arms left in the docked pose | — | — | **falls** (props saturated from 0.4 s) | — | 100 % | — |
| rough3, claws never close (control) | 7.0 mm | 22 mm / 0.2° | misses the cones: aborts | — | 80 % | — |
| v4 for comparison (rough3) | — | 0.17 mm / 0.01° | locks at 13.1 s | 10.1 s | 91 % | 0.3 mm |

- In 1.5 N gusts the clasp is what keeps the drones centred during the reel-in: 22 mm off without it, 0.44 mm with it.
- Arm forces: up to 8.5 N combined in the 1.5 N case (6 N cap per axis; the arm can give ~10 N per direction at 0.6 × stall).
- The twist test changed meaning: in v4 the claws removed 8° of twist; in v5 the flight controller removes it before the clasp and the clasp holds it (max 3.6° during the clasp in 1.5 N gusts, trimmed to 0.4°).

## What is and is not modelled
- **Physical:** the two XL claws (6 two-phalanx fingers, root springs, tape knuckles with the snap curve, tendons, sliders, servo force limits, free rotors with friction, F90 motor bodies) and their contacts; hub pads.
- **Still simple:** each arm is a force-limited Cartesian positioner for its wrist (800 N/m, 6 N per axis, orientation fixed), wrist weight as an internal force pair; the 7 flying arms are rigid in their re-fanned pose (moving them there from the docked pose is not simulated); line-up measured from the sim (real robot: tip camera); cones as a spring law, lock as a stiff joint; no wake interaction, no battery model.

## Open items (ranked)
1. **Arm joints in the loop** (`body4.py`): the clasp arm under 6-10 N, and the 7 arms moving into the re-fan (about 1 s, est.).
2. The re-fan with props running: arms 1 and 7 move their hubs toward the stopped prop while spinning; check rotor-to-arm clearance during the move.
3. XL claw CAD and the thrust bench (`xl-claw.md`).
4. Missed clasp handling: open, back off to the stand-off, retry.
5. Undocking.

## Run it
`python3 refan.py A`, `python3 refan.py B` (IK grids, 3 min each) → `python3 refan2.py` → `python3 refan3.py` → `python3 claw5.py base|rough|rough3|pess` (30 s each; `GRAB_OFF=1` control, `REFAN=0` docked-pose arms, `CLAW_N=2 FAST=0` the v4 set-up) → `python3 claw5_video.py chunk <i> <n> rough3`, `join <n>`.
