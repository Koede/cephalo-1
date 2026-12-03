# Cephalo-3 concept mockup, 2026-12-03

Status: a concept mockup of Forest's hand sketch "Cephalo-3 mockup" of 2026-12-03 (`cephalo3_sketch.jpg`). Only one
thing is decided (below). Every dimension is a placeholder, read off the sketch where the sketch shows it. No hinge
hardware, drive, hub, battery or electronics is drawn.

Source files, all in this folder:

| File | What it does | Output |
|---|---|---|
| `cephalo3_mockup.py` | Builds the solids and the numbers; parameters in `P` | `cephalo3_mockup.json`, per-part STLs in `cephalo3_stl/` (`--assemblies` adds one STL per mode) |
| `cephalo3_checks.py` | Overlap, flushness, deployment sweeps, leg contact, joint range, note against JSON; exit 1 on a fail | `cephalo3_checks.json` |
| `cephalo3_render.py` | Pictures, with `../cephalo2/render.py` (needs numba and pillow >= 10.1: `bash cephalo2/setup_env.sh`) | `cephalo3_modes.png`, `cephalo3_sketch_compare.png` |

Frame: origin at the sphere centre, +z up, arm k in the vertical plane at azimuth 360 k / n_arms, arm 0 on +x (the
front, where the eye is). Along an arm, angles are polar angles from the bottom pole. Distances in mm.

![The three modes](cephalo3_modes.png)

## Decided so far

- 2026-12-03, Forest: in propeller mode "whole arm spins". The arm itself is the rotor blade; there is no separate
  rotor at the tip. The model does not draw how the arm is spun yet. Four layouts are compared in
  `cephalo3-rotor-study.md`; the least far from working is the whole ball spinning with its arms, and it waits on
  Forest's answers there.

## What the sketch shows, as read here

The comparison sheet puts each drawing beside the model seen from the same side:

![Sketch against model](cephalo3_sketch_compare.png)

- A ball with one eye. Three arms are visible from the front, two of them on the limbs, so four arms at 90° is the
  reading. Each arm lies flush in a slot along a meridian.
- The arms are rooted low. All four drawings show a square slot end 35° to 48° from the top with a plain cap above it,
  and the arms running down towards the bottom of the ball. In the propeller and leg views the slot above the arm is
  empty. The first mockup had this upside down (rooted at the top); this version roots each arm on a ring 30° above
  the bottom pole and stops the tip 30° short of the top.
- Propeller mode: the upper part of the arm swings out of its slot a little below the equator (polar 98° to 109° from
  the top in the drawing) and stands out level. The four root segments below it stay in the slot. The drawn tip is
  2.25 R from the axis; the model's is 2.24 R.
- Leg mode: the arms swing out low and curve out and down. The standing inset shows three legs, the ball about one
  radius off the ground and the feet about 1.3 R out.
- The eye sits in the front arm's slot, a little above the equator. In ball mode the ball view shows no eye, so the
  arm covers it; in propeller and leg mode the slot above the arm is open and the eye looks out through it.
- Tick marks give 8 to 10 segments per arm. The arm is drawn thinner towards its tip.

## What the model assumes

| Item | Value | Where it comes from |
|---|---|---|
| Sphere diameter | 300 mm | placeholder |
| Arms | 4 at 90° | the front views (three visible, two on the limbs) |
| Arm root | ring 30° above the bottom pole, radius 75 mm | the propeller and leg views (the four drawings spread from 16° to 56°) |
| Segments | 10, each covering 12° of slot (31.4 mm chord); arm 314 mm long | the tick marks; tip 30° from the top (drawings: 35° to 48°) |
| Arm section | 40 mm wide; 25 mm thick at the root, 13 mm at the tip | width placeholder; the thinning is drawn |
| Segment shape | a slice of the spherical shell, so the stowed arm is the sphere's surface | flush in ball mode |
| Hinges | on the outer skin at each segment boundary, axis normal to the arm's plane | the simplest joint that makes all three poses |
| Propeller pose | root 4 segments stowed, upper 6 level | the propeller view |
| Leg pose | root 2 segments stowed, then 40° below level, curving 10° more per joint | chosen to match the inset |
| Eye | 27 × 50 mm upright oval on the slot floor of arm 0, 13° above the equator, 0.5 mm proud of the floor | the inset and the propeller view |

## What the model says

All values come from `cephalo3_mockup.json` and `cephalo3_checks.json`.

| Result | Value |
|---|---|
| Every check | passes: no part overlaps another in any mode, the stowed arms are flush with the sphere, the body is one piece with no slot bridged over, and both deployments clear the body in each of three joint orders |
| Propeller | blade 188 mm long, from 147 mm to 335 mm from the axis; 671 mm across; blade 11 to 32 mm below the equator |
| Leg mode | ball 165 mm off the ground (1.1 R); feet on a circle of 195 mm (1.3 R), 276 mm between neighbours |
| Leg stability | tips over at 24° of lean, centre of mass taken at the sphere centre |
| Joint range | a joint can close only to the stowed curl (+12°). Opening needed: 72° at the propeller exit joint, 88° at the leg exit joint; the others 22° |
| Slots | 19 % of the surface, 7 % of the ball's volume; 26.5 mm deep at the root, 14.5 mm at the tip |
| Room inside | a clear sphere of radius 122 mm (7.5 L) under every slot with a 2 mm wall; the whole cavity is 12.5 L |

The leg exit joint and the propeller exit joint are different joints (the third and the fifth), so with every joint
able to open about 90° one arm does both poses. The two root segments never move in leg or propeller mode; whether the
root joint needs a motor at all depends on the rotor layout.

Rooting the arms low is what makes leg mode work. With the arms rooted at the top, as in the first mockup, the ball
could stand at most 38 mm off the ground. Rooted low, the whole arm is free below the ball and the inset's standing
height is reached with room to spare.

## Not in the model

- How the arm is spun in propeller mode (see Decided so far), and any hub, bearing or drive.
- Hinge hardware and joint drives. The hinge is drawn as the line between segments.
- Battery, electronics, the eye's camera and its window through the arm.
- Masses.

## Open questions for Forest

1. In propeller mode the sketch keeps the four root segments in the slot. Does "whole arm spins" mean those root
   segments come out too, or does the part of the ball they sit in turn with them?
2. Is there one eye, or one in every slot? The inset draws a small oval inside each side slot as well.
3. Is the tapered outline around the eye in the inset the empty slot, or a separate panel or door?
4. The ball view draws the arms as wide lenses, up to a fifth of the ball's width; the inset draws the legs as narrow
   strips. Which is the arm?
5. The small standing figure has shorter legs and slots than the large views. Which proportions do you intend?
6. How large is the ball, and what has to fit inside it?
