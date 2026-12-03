# Fiddlehead tentacle: an organic wrapping hand for the working arms (2026-11-11)

Ask (Forest): the claw-prop grasps "look terrible"; it should work for any shovel; something organic and malleable, complex if that is what it takes.
Code: `claude/code/fiddlehead.py` (**single source of truth**: geometry + MuJoCo shovel-handle bench), `fh_place.py` (placement search), `fiddle_cad.py` (printable segments, kinematics, STL export), `fiddle_viz.py`, `fiddle_video.py`, `fh_side.py`, `fh_snap.py`, `mjviz.py` (renders the sim's own geometry). Video: `cephalo1_fiddlehead_hand.mp4` (1280×720). STLs: `fiddlehead_stl/` (20 segments, all watertight).

## Why a tentacle and not a better claw
- Anything soft or powered cannot ride on a blade at ~24k rpm (`snap-digit-clawprop.md`), and the 6 in three-finger claw failed the shovel handles (best 8/72, `shovel_bench.py`).
- An octopus does not grip handles with its arm tip. It wraps the arm around them. So each working arm (2 + 6 in the two-hand chores; 1, 3, 5, 7 in quad mode) gets a separate soft-acting tentacle mounted on the tip bay, beside the claw-prop. It wraps backward, under the arm, so it never comes near the prop disc.
- Inspiration: cable-driven logarithmic-spiral tentacles ("SpiRobs"), printed and driven by one cable.

## Design (adopted configuration `fh4`)
| Item | Value |
|---|---|
| Body | 20 printed PETG wedge segments; each is 0.926 × the one before (taper 0.22 base → tip), so the curled tentacle is a log spiral |
| Size | 230 mm long; base segment 22 × 17 × 28 mm (l × h × depth along the handle), tip 4.9 × 3.7 × 6.2 mm |
| Joints | 1.2 mm TPU 95A backbone strip along the outer edge = flexure hinges; wedge gaps close at 36° per joint (684° total) |
| Opening preload | 2 mm shock cord on 4 mm standoffs along the back: the same threshold (0.035 N·m, est.) at every joint |
| Cable | 1.0 mm Dyneema through the inner wedge corners (PTFE liner in the 6 biggest segments), knotted in the tip |
| Winch | Feetech STS3215 (12 V, the arm servo) + Ø16 spool in the tip bay: 100 N cable tension at 0.8 N·m (rated 0.98). Firmware torque limit 1.0 N·m, because the stall torque (2.94 N·m) would put ~370 N on the cable |
| Grip skin | 1 mm TPU/silicone pads in the inner-face grooves (μ 0.9 assumed) |
| Mount | root block bolts (2 × M3) under the tip bay; the tentacle runs back along the underside of the last link |
| Stowed (flight) | rolled up under the tip bay like a fern fiddlehead (cable at low tension) |
| Mass (est.) | segments ~46 g solid PETG (~25-30 g at normal infill) + backbone, cord, cable ~7 g + STS3215 55 g + spool/cradle 8 g ≈ **98 g per hand arm**: +196 g for two hands (robot 10.15 → ~10.35 kg), +392 g for the four quad-mode hands |

**Key behaviours found in simulation:**
1. **Cable exits at the wedge corners.** With the cable guides near each hinge, the moment arm reversed after ~9° of bend. On a real wedge segment the holes sit at the inner corners, so the arm stays positive until the gap closes.
2. **Base-first bend propagation.** With stiffness falling toward the tip, the tip curls first and the tentacle rolls up like a carpet: it bumps the handle from the side and never gets under it. A uniform preload torque at every joint reverses that. The thick base has the longest cable lever, so it bends first, and the bend travels toward the tip. The tentacle sweeps around and under the handle, and the thin tip finishes the wrap. This is how octopus arms wrap.
3. **The handle becomes the spiral's core.** It must sit close to the base (25 mm out, under the second segment). Out at mid-length, the coil forms beside it.
4. **Tension is what holds.** At 30 N the loop sags open under a 12 N pull. At 50 N it holds forces but twists 16-24° under torque. 100 N with 28 mm-deep segments passes. A helical (tilted-hinge) wrap did not help.

## Shovel-handle campaign (`python3 fiddlehead.py fh4`, MuJoCo)
Handles (est. dimensions): round Ø28 / 32 / 38 mm, oval 38 × 28 mm (both ways up), D-grip crossbar Ø28 × 110 mm; 0.4 kg handle section; handle friction 0.4. Placement errors −6 / 0 / +6 mm across the handle. Load cases, applied one at a time after the holder lets go: 12 N down, 12 N up, 12 N sideways, 6 N along the shaft, 0.3 N·m roll, 1.0 N·m pitch. Pass = < 10 mm and < 10°.

| Handle | Result (3 placements × 6 loads) | Curl |
|---|---|---|
| Round Ø28 | 18/18 | 536° |
| Round Ø32 | 18/18 | 509° |
| Round Ø38 | 18/18 | 474° |
| Oval 28 wide × 38 tall | 18/18 | 490° |
| D-grip Ø28 | 18/18 | 536° |
| Oval 38 wide × 28 tall | 15/18: the 1.0 N·m pitch turns it 12-14° (moves 2 mm); everything else passes | 503-516° |
| **Total** | **105/108** (claw-prop alone: 8/72) | |
Worst passing case: 2.4 mm, 9.9°.

- **Placement sensitivity:** the result depends on where the handle sits along the tentacle. 25 mm works for every handle (`fh_place.py`: 18/18 for five handles, 15/18 for the flat oval). For the flat oval, 22 or 28 mm collapses to 0-5/18. The hand needs its tip camera or sensor to place the handle within ±6 mm of 25 mm from the tentacle root.
- The 1 N·m pitch is the strictest case, and two-handed use does not need it from one hand (`snap-digit-clawprop.md`, shovel section). Each hand passing it alone is margin.
- Model limits (honest labels): segments are boxes with capsule pads; hinges are ideal pins with linear stiffness plus a preload (the real TPU flexure and shock cord are estimates); the cable is frictionless (real friction lowers the tip tension, so measure it); handle friction 0.4, pads 0.9 (est.); the unfurl in the video is kinematic.

## Open items
1. **Bench test one tentacle** (print, string, STS3215 winch): curl order (base-first), real cable tension at the tip with friction, wrap and hold on a 32 mm dowel with a 1.2 kg hanging load.
2. **Flight effect of the stowed coil:** it sits in the claw-prop wake of each hand arm. Est. 3-5 % thrust loss on those two props. Measure it, or move the stow alongside the link.
3. Clearance of the stowed coil in the stand, walk, take-off and landing poses (`states4.py` does not know about it yet). Add it to `cephalo4.py` masses and re-run `sim4.py` (convention: a design change needs the full-robot check).
4. Re-run the shovel chore (`chores4.py`) with the tentacle wrap replacing the spring-tie grasp model.
5. Suction-cup skin (octopus suckers, passive silicone cups) on the inner face for smooth or flat objects.
