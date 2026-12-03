# Flex flight, batch 2: odd modes, the BLADE and the PANCAKE (2026-11-12)

Ask (Forest): "Try many many more odd modes. Maybe one where they go super flat by placing all tentacles perpendicular to the ground and they go in sideways."
Reading taken: "super flat" was built both ways. **BLADE**: every tentacle folded into one vertical slab, flown edge-on through a slit. **PANCAKE**: flat and low, flown through a letterbox slot. Continues `uneven-flight-modes.md` (batch 1); same robot (rev 4 + XL claw-props + 2 packs, 11.56 kg), same checks.

Code: `claude/code/flexodd4.py` (general hub solver, blade optimiser, the 9 poses, size/clearance/hover table), `flexoddsim4.py` (flight script, dynamic modes, obstacle check), `flexodd_blade.json` (optimised blade pose), plus small additions to `flex4.py`, `flexsim4.py`, `flex_video.py` (listed at the end).
Outputs: `cephalo1_flex_odd_modes.mp4` (1920×1080, 87 s), `cephalo1_flex_odd_modes.png` (gallery).

## How to run
1. Workspace as for batch 1 (`uneven-flight-modes.md`), with `flexodd_blade.json` restored.
2. `python3 flexodd4.py modes` (1 min: builds `flexodd_poses.npz`, prints the table, writes `flexodd_modes.json`). `python3 flexodd4.py blade` re-optimises the blade (14 min on 2 cores).
3. `python3 flexoddsim4.py` (4 min) → `flexsim_odd.npz/.json`; `python3 flex_checks.py flexsim_odd.npz`; `python3 flexoddsim4.py check` (letterbox and slit clearances).
4. `python3 flex_video.py chunk odd <i> 10` per core, `python3 flex_video.py join1 odd 10 cephalo1_flex_odd_modes.mp4`, `python3 flex_video.py gallery2`.
- Any script that imports `body4` must set `CEPH_PROP=xl` and `CEPH_PACKS=2` first (flex4 does it, but only if it is imported before body4). The first sim run here imported body4 first, flew on the 6 in props and 1 pack, and crashed.

## 1. The nine new static shapes
Size = bounding box of the whole robot (arms with their radii, spinning discs, body). All pass the clearance requirements (arms 10 mm, body 10 mm, discs 15 mm) and the hover test; hover thrust with the EDF at its 37.9 N ceiling.

| Mode | What it is | Size (m) | Hover thrust per rotor | Roll/pitch authority | Tightest static clearance |
|---|---|---|---|---|---|
| PANCAKE | all hubs at r 440, z 120 mm: nothing above the dome or below the fan duct | 1.00 × 1.00 × **0.25** | 9.4 N | 19.0 N m | body 23 mm |
| BLADE | all 8 arms in one vertical slab (optimised) | 1.00 × **0.45** × 0.55 | 7.6-10.2 N | 8.0 | body 18, disc-arm 26, disc-disc 35 |
| QUAD STACK | arms pair up (hub azimuths ±22.5°) into 4 overlapping two-rotor stacks, like an X8 | 0.76 × 0.76 × 0.55 | 8.2-10.7 N | 17.6 | body 19 |
| PINWHEEL | every arm swept 26° sideways | 0.91 × 0.91 × 0.46 | 9.4 N | 21.4 | body 23 |
| FOUNTAIN | all thrust axes splayed 20° outward (6 % lift lost) | 0.85 × 0.85 × 0.45 | 10.0 N | 18.2 | body 22 |
| SIDECAR | rotors pushed to one side as far as each arm reaches (six by 100 mm, two by 73 mm; rotor centroid 93 mm off the body axis), body hangs off-centre | 0.83 × 0.85 × 0.40 | 7.8-11.0 N | 19.2 | body 22, disc-disc 27 |
| TREE | four tiers of opposite pairs, r 190 / 270 / 350 / 420 at z 470 / 370 / 250 / 120 | 0.97 × 0.84 × 0.57 | 7.2-10.4 N | 17.4 | body 19 |
| PRINGLE | saddle: arms 0 + 4 high, 2 + 6 low | 0.90 × 0.91 × 0.60 | 7.4-11.6 N | 19.4 | body 15 |
| CLIFF | arms 0-3 high, arms 4-7 low | 0.92 × 0.83 × 0.59 | 8.2-12.9 N | 16.2 | body 16, disc-disc 37 |

- For comparison, the usual flight pose (TULIP) is 0.91 × 0.91 × 0.46 m.
- **Every one of the nine still hovers with margin after any single rotor loss (8 of 8, re-posed) and after losing the EDF** (static test of batch 1: busiest rotor ≤ 85 %, ≥ 3 N m left). Multi-rotor failures were not mapped for this batch, and no failure was flown in these shapes.
- QUAD STACK: the pairs could not be made truly coaxial (the lower disc would cut the upper arm). Hubs sit 100 mm apart in plan; 36 % of each lower disc is in an upper rotor's wake (30 % thrust loss on that area, est.).

## 2. BLADE: how flat can it go?
- The thickness is not set by the rotors but by the four arms whose roots point across the slab (arms 1, 2, 5, 6): each leaves the body sideways for 106 mm before its first yaw joint, and the root yaw is limited to ±30°. The body itself is 250 mm wide.
- Pose found by CMA-ES over the hub positions of 4 arms (the other 4 are their images under a half turn, so the pose is balanced by construction). Cost: slab thickness, with penalties for clearances, hover utilisation and roll authority below 4.5 N m. 360 evaluations per slab direction.
- Result: **445 mm thick** with the slab through azimuth 0° (between arms 7 and 0); 468 mm with the slab through arm 0. TULIP is 910 mm wide and NARROW 610 mm.
- Rotors in a line have no roll authority about that line, so the optimiser staggers the hubs 26-106 mm either side of the centre plane. Authority is 8.0 N m (TULIP: 22).
- 18 % of the lowest discs sit in a higher rotor's wake.
- A thinner blade needs hardware: more root yaw travel (j1 beyond ±30°) or a yaw joint closer to the body.

## 3. Flown in the full-robot sim (`flexoddsim4.py`, 87 s, hover at 1.0 m)
PANCAKE → letterbox → PINWHEEL → TWIST → QUAD STACK → FOUNTAIN → SIDECAR → TREE → PRINGLE with a 360° PIROUETTE → CLIFF → FLAP → JELLYFISH → BLADE → slit → TULIP.

Four **dynamic modes**: TWIST (all arms sweep ±24° left and right together, 3 s period), PIROUETTE (360° turn in 6 s while holding the PRINGLE), FLAP (two wings of four arms beat ±130 mm, 3 s period), JELLYFISH (all rotors pulse ±140 mm together).

| Segment | Position error mean / max | Altitude error | Tilt | Rotor thrust range | Worst servo | Notes |
|---|---|---|---|---|---|---|
| PANCAKE + letterbox pass (2.6 m in 7 s) | 0.4 / 0.8 cm | 1.5 cm | 0.5° | 8.4-11.7 N | 0.34 | **55 mm** to the beams (slot 0.38 m high, robot 0.25 m) |
| PINWHEEL | 0.5 / 0.7 | 1.6 | 0.1° | 3.9-16.8 | **0.91** (in the morph from PANCAKE) | heading off by up to 5.9° |
| TWIST | 0.5 / 0.8 | 1.2 | 0.2° | 3.0-16.9 | 0.42 | heading swings up to 18.7° against the arms |
| QUAD STACK | 0.3 / 0.6 | **6.6** | 0.6° | 2.1-19.4 | 0.61 | heading 6.6° |
| FOUNTAIN | 1.4 / 3.1 | 5.9 | 2.1° | **0-28.0, never settles** | 0.50 | flies, but not under good control (finding 6) |
| SIDECAR | 2.6 / 5.3 | 1.1 | 2.5° | 0.3-19.9 | 0.49 | |
| TREE | 2.2 / 3.3 | 1.3 | 0.3° | 5.5-14.6 | 0.30 | |
| PRINGLE + PIROUETTE | 0.8 / 1.2 | 1.3 | 0.2° | 5.3-15.0 | 0.40 | heading lags the turn by up to 15° |
| CLIFF | 0.8 / 1.7 | 1.3 | 0.8° | 6.7-15.4 | 0.39 | |
| FLAP | 0.7 / 1.1 | 1.8 | 0.2° | 9.1-10.9 | 0.35 | |
| JELLYFISH | 0.7 / 1.3 | 2.2 | 0.1° | 8.8-11.2 | 0.36 | |
| BLADE + slit pass (2.6 m in 8 s) | 0.7 / 1.6 | 2.2 | 0.4° | 5.0-16.9 | 0.37 | **75 mm** to each wall (slit 0.60 m, robot 0.445 m) |

- **Clearances over every frame**: arms ≥ 78 mm, arm-body ≥ 15 mm, disc-arm ≥ 23 mm, disc-body ≥ 142 mm, disc-disc ≥ 18 mm. Beams and walls are drawn and checked, not a contact model.
- Clutch slip ≤ 0.3°. Battery: 41 % of 2 × 5000 mAh in 87 s (165-180 A).

## 4. Findings
1. **Morphs between bent-arm poses must hold the thrust axes.** Blending joint angles between two poses with bent yaw joints tilts every thrust axis on the way, all in the same rotational sense: about 10 N m of yaw torque against 6 N m of yaw authority. The first PANCAKE run spun 180° in 3 s. `Morph.axes()` now gives the steering a straight path from the start axis to the end axis, and the tentacle steering corrects the joints to it (`Flex.hold_axis`, on for this batch).
2. **Symmetric targets use the planar solver.** The general solver picked a chiral PANCAKE (yaw joints at 26 / −49 / −17 / −10°) with slightly better clearance; planar poses morph cleanly and carry about the same thrust.
3. **BLADE needs a quiet body**: lean limit 4° and the breathing wave at 30 %. At 8° lean and full breathing two discs came within 5 mm of each other.
4. **PINWHEEL morphs must not be staggered** around the body: neighbours unsweeping 60 ms apart brought two discs to 11 mm.
5. Swinging all arms the same way turns the body the other way (TWIST: 18.7°). The yaw loop cannot fully hold it; a feed-forward on arm angular momentum would, as the COM feed-forward does for height.
6. **FOUNTAIN is not under good control.** Static hover needs 10 N on every rotor, but in flight the thrust split kept swinging for the whole hold (for example 28 / 1 / 2 / 15 / 27 / 0 / 5 / 7 N at one instant), with 2° of tilt and 6 cm of height error. Cause not tracked down; suspects are the mixer and the position loop working against each other when every thrust axis already leans 20°, and the altitude loop not knowing the vertical share of the splayed thrust. The QUAD STACK morph bounces the height by 6.6 cm as well.

## 5. Code changes outside the new files
- `flex4.py`: `pose_q()` and `recover_specs()` accept explicit joint-angle arrays as mode specs.
- `flexsim4.py`: `Morph.axes()`, `Flex.hold_axis` (default off, so the batch 1 flights are unchanged) and `Flex.breath`.
- `flex_video.py`: scene `odd` (beams, wall panels, two fixed cameras, an orbit that stays clear of the wall), `gallery2`, `join1`.

## Assumptions
As batch 1: XL claw-prop thrust, masses, pack resistance, wake loss and the 0.75 × stall arm limit are estimates; no gusts, no ground or wall effect (rotors 75 mm from a wall, or 55 mm under a beam, will feel it); no downwash on lower arms.

## Next
- Thinner blade: study j1 travel beyond ±30° or a second root yaw joint; re-run the optimiser longer and with the slab direction free.
- Fix FOUNTAIN (tilted-axis hover control) and the QUAD STACK height bounce; yaw feed-forward for arm swings.
- Failure map (2 and 3 rotors out) for the nine new modes, and BLADE with a rotor out inside the slit.
- More shapes not tried yet: body tilted while the rotors stay level, two clusters of four (dumbbell), arms reaching down to carry something while flat.
