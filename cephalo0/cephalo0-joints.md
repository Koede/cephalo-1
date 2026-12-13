# Cephalo-0 real joints, 2026-12-05

Forest, 2026-12-05: "Can you make the joints real?" and "This is not cephalo-3, it will be cephalo-0." The sphere robot drawn
in `../cephalo3/` is Cephalo-0 from here on. The old folder and the merged PR keep their names.

Until now every joint was a line between two rigid slices of the shell. This folder replaces that with hardware that could be
built: pinned hinges with barrels, sockets, bushings, dowel pins, a back stop and palm relief, fitted to every joint that moves.
The body, slots, rotors and segment slices are the ones in `../cephalo3/cephalo3_mockup.py`; nothing there was edited.

| File | What it does | Output |
|---|---|---|
| `cephalo0_joints.py` | Builds the hardware-fitted segments, pins and bushes, and re-poses the arms about the real pin axes | `cephalo0_joints.json`, STLs in `cephalo0_stl/` |
| `cephalo0_checks.py` | 112 checks on the solids: pieces, fits, joint range, every mode, flush ball, deployment, rotors | `cephalo0_checks.json`, `cephalo0_checks_out.txt` |
| `cephalo0_render.py` | The pictures below | `cephalo0_*.png` |

Run from this folder (needs `bash ../cephalo2/setup_env.sh` once): `python3 cephalo0_joints.py`, `python3 cephalo0_checks.py` (about 90 s),
`python3 cephalo0_render.py`.

## The result

![The three modes with real hinges](cephalo0_modes.png)

Every joint that moves has hardware. All 112 checks pass, none is open. The one place the ball is not flush is the
root hinge of the two band-mounted legs (arms 1 and 3): two small ears stand 3.9 mm proud, as Forest chose on 2026-12-05
(next section but one).

## The knuckle

Every free joint between two segments is a knuckle, the Cephalo-2 hand3 finger knuckle scaled to an 80 mm wide arm
(`../cephalo2/hand3e/hand3_design.py`: barrel and fork, two dowel stubs per knuckle, back stop, palm relief).

![Knuckle sections](cephalo0_knuckle_sections.png)

- Barrel and socket in bands across the width: a centre barrel and cheek barrels on the upstream segment (orange), lug
  barrels on the downstream segment (teal), 0.3 mm running clearance. The barrels are 8 mm radius and are cut out of the skin,
  so the ball stays flush and the hinge shows only as a comb of 0.3 mm lines.
- Two Ø4 dowel pins (hardened steel, press fit in the upstream barrels), two Ø6 x 4 x 8 brass bushes (the lugs turn on them).
- Palm-side relief 18 degrees each side, as before, now with its apex on the pin axis.
- Back stop: a pad on the downstream segment rides in an arc groove cut in each pinned cheek barrel. The groove ends are the
  stops: the joint cannot go past straight by more than 2 degrees (hand3 preload), and not past 38 degrees of curl (the palm relief closes at 36 on the thick segments). The checks
  measure this on the solids: free from -14 to +36 degrees, and overlap one degree past the stop.
- The pin axis is 4.5 mm under the skin.

![Knuckle taken apart](cephalo0_knuckle_exploded.png)

### Why the pins only run across the middle 46 mm

The arm is 80 mm wide but the sphere's skin falls away by y squared over 2R across it: 1.8 mm at 23 mm out, 5.4 mm at the edge.
A straight pin buried 4.5 mm under the skin in the middle would come out through the skin before the edge. So only the first
three bands (centre, lug, cheek, out to 23 mm) carry pins and bushes. The outer two bands are barrel and socket only: they keep
the skin continuous and are guided by the pinned bands. (Check: all pins and bushes lie inside the sphere.)

## The swing hinges

The joint where an arm leaves its slot is the same barrel and socket with a bigger barrel and no back stop.

![Leg swing hinge](cephalo0_swing_sections.png)

| Joint | Swing needed | Barrel | Pin | First contact |
|---|---|---|---|---|
| propeller exit, arm A joint 2 | 60 deg | 10 mm radius | Ø4 | 133 deg |
| propeller exit, arm B joint 1 | 84 deg | 10 mm radius | Ø4 | 133 deg |
| leg exit, arm A joint 3 (the cap's arm) | 157 deg | 15 mm radius | Ø3 | 160.5 deg, 3.5 deg margin |
| leg exit, arm B joint 0 (the band's arm, proud root hinge) | 156 deg | ear 3 mm radius, pin on the skin line | Ø3 | none: swings clear |

Why the barrel has to be so big: a real pin cannot sit on the skin. It sits 3.5 to 4.5 mm below it, and when the downstream
segment swings, the 3.5 mm of skin above the pin swings into the upstream segment. A 157 degree swing needs the upstream
segment to keep that skin for 15 mm past the pin. At 169 degrees (a root at 78 degrees) no barrel fits in the arm.

## The proud root hinge (arms 1 and 3)

![Proud root hinge, sections](cephalo0_root_hinge_sections.png)

The two legs carried by the band leave their slot at the band's own root, 66 degrees, 1 degree above the cap-band seam. A
flush hinge there needs 15 mm of barrel behind the pin and the band has 2.6 mm, so the swing cut into the cap (713 mm3 in
leg mode). Forest chose the pin hinge at the skin line (decision card, 2026-12-05): the pin sits on the skin and the hinge
ears stand outside the ball, where nothing is in the way of the swing.

- The ears are on the band: a centre ear and two cheek ears (3 mm radius, Ø3 dowel pins, 0.3 mm running clearance, brass
  bushes in the root segment's lugs). They stand 3.9 mm off the sphere, only across the pinned 46 mm of the arm; the
  rest of the root stays flush.
- Arm B keeps no segment in the slot in leg mode, so the whole 7-segment arm turns about this pin, 156 degrees, to a leg
  leaving at 84 degrees below the horizontal (the line model had 85). That angle puts all four feet at the same height:
  arm B's feet land 223 mm from the axis, arm A's 213 mm.
- Checks: zero overlap of the root segment with the body in ball, propeller and leg mode and through every deployment sweep,
  0.3 mm running clearance to the band, ear height 3.9 mm (limit 2.5 to 6), ball flush everywhere else.

![Proud root hinge from outside](cephalo0_root_hinge.png)

## What the real joints change in the numbers

The old model rotated segments about points on the skin. Rotating about pin axes under the skin moves the chain slightly:

| | line model | real hinges |
|---|---|---|
| propeller diameter | 748 mm | 727 mm |
| leg ground clearance | 109 mm | 105 mm |
| feet circle radius | 221 mm | 213 mm (arms 0, 2) and 223 mm (arms 1, 3) |
| tip angle | 31.2 deg | 31.2 deg |
| seams (polar angle) | 64.6 and 79.0 deg | 63.8 and 86.6 deg |

The second seam moves up because the lug barrels of the band's arms reach into the shell under the blade. The rotor study
numbers (`../cephalo3/rotor/`) were not rerun; the diameter is 3 % smaller, so thrust is about 6 % lower at the same speed.

## Loads and the cord

Pin loads use the blade root pull from `../cephalo3/rotor/coax_bands_out.txt` (3.82 kg, 1596 N arm A, 1333 N arm B), falling
linearly with radius for a uniform blade, two pins in double shear. Worst case is the leg-exit swing hinge in propeller mode:
1485 N, Ø3 pins, 53 MPa shear, 31 MPa on the bush. Worst knuckle: 27 MPa shear. Hardened dowels and brass bushes are far inside
their limits. The tables are in `cephalo0_joints.json`.

For the cord that curls the knuckles: lever arm from the pin axis to the palm face is 10 to 17 mm, so a full 36 degree fold
takes 6 to 11 mm of cord at each knuckle, 66 mm if all nine fold at once. The cord path and servo are still not drawn.

## Not drawn yet

1. Joints that never move (arm A joints 0 and 1, the root segments that stay in the slot) are drawn plain, bolted in practice. The locks (the leg-exit hinge must be
   locked in ball and propeller mode, the propeller-exit hinge in leg mode) and the park locks are not drawn.
2. The cord path through the segments and the servo stroke.
3. Pin retention (staking), thread-free pins and the exact printed tolerances: clearances here are 0.3 mm.
4. The faired lens section of the arm, as before.

Items 1 to 3 are the next job (Forest, 2026-12-05: "build it so it can actually work and motor control itself"), together with the drives,
the controller and the firmware.
