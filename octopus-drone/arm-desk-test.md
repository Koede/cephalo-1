# Cephalo-2 single arm on a desk stand: gravity, power cut, collisions (2026-11-19)

Ask (Forest): show one tentacle; test its movement with real mechanical continuity, against gravity and collisions; give it a base so it stands on the desk on the base (not on the hand); assure what gravity does when it is powered off, and the standing modes.
Code: `claude/code/arm_desk.py` (model, poses, all checks; `python3 arm_desk.py`, ~70 s). Viewer: artifact "Cephalo-2 arm desk test" (replay of the run with servo loads, current, base tilt, contacts, and the results table). Everything is simulation; nothing is measured.

## Model
- One rev 4 arm from `cephalo4.py` (8 single-pivot joints p-y-p-y-p-y-p-y at 56 mm, STS3250 root + 7 x STS3215, clutch masses, limits), + bayonet socket 25 g (est.) + hand3 final 396.4 g, COM 58.6 mm, rotor disc r 114.3 mm with the fingers out (worst case for collisions).
- One kinematic chain in MuJoCo: each link is carried only by its hinge to the previous link. Servo = position loop clipped at stall, reflected rotor inertia 0.012 / 0.02 kg m2 (est.).
- The arm stands UP: wall face 60 mm above the desk, j0 at 110 mm, hand on top (rotor centre 644 mm up when straight).
- Collision shells: the project's arm envelope (r 27 -> 20 mm capsules), hand body r 40.8, rotor disc, base, desk. Clearances are primitive-to-primitive distances (math, no mesh booleans).
- Not modelled: the detent clutches (joints are rigid; "clutch x" below says how far over the slip torque the rigid model went), finger folding, cable drag, servo heating.
- **Back-drive friction of an unpowered STS servo is unknown.** Three cases: 0.05 / 0.15 / 0.40 N m at the joint. Measure it.

## Proposed desk base (test stand, not CAD yet)
260 x 260 x 8 mm printed plate with a r 34 pedestal, + two 2.5 lb cast-iron weight plates (2 x 1.134 kg) over the pedestal. Whole stand 3.85 kg; moving arm + hand 1.10 kg.
Static tip factor in the flat reach (overhang COM vs plate edge): 260 mm + 2.27 kg = 1.52 (margin 45 mm). 260 mm + 1.13 kg = 1.07, 220 mm + 2.27 kg = 1.29, no ballast = tips (0.62). In every dynamic run (moves, power-cut falls) the base tilted <= 1.7 deg and slid <= 2.5 mm (desk friction 0.5).
Alternative with no ballast: clamp the plate to the desk edge.

## Standing modes, powered (static gravity torque, worst joint)
| Mode | joints (deg) | / rated | / stall | hold | self / desk gap mm |
|---|---|---|---|---|---|
| Stand tall | all 0 | 0.00 | 0.00 | all day | 24.7 / 93.8 |
| Balanced S | j0 -20, j2 45, j4 -25 | 0.41 | 0.14 | all day | 22.1 / 93.2 |
| Z-park (on its stops) | j0 -59, j2 100, j4 -100, j6 100 | 0.48 | 0.16 | all day (needs no power) | 13.7 / 88.9 |
| Lean 20 | j0 20 | 0.84 | 0.28 | all day (limit) | 24.7 / 93.2 |
| Question mark | -40, -40, 90, 80 | 0.86 | 0.29 | all day | 18.5 / 91.4 |
| Look down at desk | 5, 30, 60, 85 | 1.31 | 0.44 | minutes | 23.3 / 93.7 |
| Cobra (hand level) | -30, 60, 30, 30 | 1.87 | 0.62 | seconds | 20.2 / 92.4 |
| Side lean (yaw joints) | j1 30, j3 60, j5 -60 | 1.94 | 0.65 | seconds | 21.7 / 93.8 |
| Reach + yaw +-30 | 45, +-30, 45 | 2.29 | 0.76 | seconds | 20.9 / 41.2 |
| Reach flat out | j0 45, j2 45 | 2.46 (j2) | 0.82 | seconds | 22.1 / 74.9 |
"Hold" is a rule of thumb from rated torque, not a thermal model.
**Finding: with the 396 g hand, a straight arm can only be held within ~20 deg of vertical continuously.** Held flat out it needs 2.41 N m at j2 (stall 2.94) and 3.2 N m at j0 (STS3250 stall 4.9, rated 1.63). On the robot the hand's thrust or the ground carries this; on the desk nothing does.
Powered run of all modes (59 s): no contact anywhere, peak 0.96 x stall (j0, moving into the reach), rms over the run 1.47 x rated on j2 and 1.11 on j0 (too much reach time for continuous use), arm bus peak 9.4 A / mean 4.5 A (est.).
Random joint sets inside the servo limits (20,000): 78.7 % collision-free; 15.6 % rotor into the desk, 10.6 % into the base, 5.7 % self (rotor vs link 1 mostly). The servo limits alone do not keep the hand off the desk: firmware needs the clearance check.

## Power cut
| Cut in | What happens (low / mid / high friction) |
|---|---|
| Z-park, on the stops | nothing moves, 0.0 deg, in all three cases. Every pitch joint is pushed into its shell stop by gravity (0.17-0.53 N m on the stops) |
| Z-park, 5 deg short of the stops | drops 5 deg onto the stops, hand 20 mm, hand stays up; rigid-stop gear spike 0.64-1.57 x the assumed limit, so drive fully onto the stops before cutting |
| Stand tall, exactly vertical | stays. But it only holds within 0.75 / 2.25 / 6.25 deg of vertical |
| Stand tall, 3 deg off | low and mid: falls over, hand hits the desk at 3.2 m/s, gear load 2.6-2.8 x the assumed strip limit in the rigid model (8.7-9 x clutch slip, so the clutches would slip first); high: sags 7 deg and holds |
| Reach flat out | rotor edge lands on the desk at ~1.1 m/s (56 mm drop); gear 0.5-0.9 x limit |
| Lean 20 / balanced S / cobra / side lean | falls, hand on the desk at 2.0-3.2 m/s, gear 2.0-3.3 x limit (rigid model) |
After the reach cut, power back on: the arm stands back up from the desk (peak 1.0 x stall on j2 for a moment).

## What this means
- **Power-off-safe standing pose exists: Z-park.** Arm folded in a Z above the base, hand 459 mm up, held by its own joint stops with no power and no friction needed. Rule: fold into Z-park before switching off.
- **Any other pose falls when power is lost,** and the hand hits the desk. An unplanned cut is not covered by the park rule.
- Stop loads in Z-park and the stop impact need a look in the shell CAD (printed stops, +-100 deg).

## Open
1. Measure STS3215 / STS3250 back-drive torque with the power off.
2. Unplanned power loss: options not yet studied (hold-up capacitor + automatic fold to Z-park, a rest cradle on the base, a soft mat).
3. Clutches in this model; servo thermal model; fingers folded.
4. Base CAD (after a design study), and whether the j0 limits (-59 / +55, set by the mantle) should be wider on the stand.
