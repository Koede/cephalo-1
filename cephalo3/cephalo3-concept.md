# Cephalo-3 concept mockup, 2026-12-03

Status: a concept mockup of Forest's hand sketch "Cephalo-3 mockup" of 2026-12-03 (`cephalo3_sketch.jpg`). Two things
are decided (below). Every dimension is a placeholder, read off the sketch where the sketch shows it. No hinge
hardware, bearing, drive, battery or electronics is drawn.

Source files, all in this folder:

| File | What it does | Output |
|---|---|---|
| `cephalo3_mockup.py` | Builds the solids and the numbers; parameters in `P` | `cephalo3_mockup.json`, per-part STLs in `cephalo3_stl/` (`--assemblies` adds one STL per mode) |
| `cephalo3_checks.py` | Overlaps, flushness, rotor sweeps, deployment sweeps, leg contact, joint range, note against JSON; exit 1 on a fail | `cephalo3_checks.json` |
| `cephalo3_render.py` | Pictures, with `../cephalo2/render.py` (needs numba and pillow >= 10.1: `bash cephalo2/setup_env.sh`) | `cephalo3_modes.png`, `cephalo3_sketch_compare.png` |
| `rotor/coax_bands.py` | Speeds, power and loads of the two counter-rotating rotors | `rotor/coax_bands_out.txt` |
| `cephalo3-rotor-study.md`, `rotor/rotor_study.py` | The four rotor layouts compared before Forest chose | `rotor/*_out.txt` |

Frame: origin at the sphere centre, +z up, arm k in the vertical plane at azimuth 360 k / n_arms, arm 0 on +x (the
front, where the eye is). Along an arm, angles are polar angles from the bottom pole. Distances in mm.

![The three modes](cephalo3_modes.png)

## Decided so far

- 2026-12-03, Forest: in propeller mode "whole arm spins". The arm itself is the rotor blade; there is no separate
  rotor at the tip.
- 2026-12-03, Forest (decision card): in propeller mode the body stays still. The eye does not spin and there are no
  push propellers on the arms. So the arms ride on parts of the ball that turn against each other.
- 2026-12-04, Forest ("make the best choice"), settled by Claude on the open questions:
  - About 3 minutes of hover is fine for a first version.
  - The arm is the wide lens of the ball view, not the narrow strip. It is now 80 mm wide in the model (a flat plate;
    the faired section is not drawn).
  - One eye, on the fixed upper body (the model already has it there).
  - The ball stays 300 mm. The rotor sizing closes at that size and the cavity (12.0 L) holds the pack and drives.

## How propeller mode works in the model

The ball is split by two conical seams into three parts:

| Part | Turns | Carries |
|---|---|---|
| Bottom cap (blue), below 65° | rotor A, one way | arms 0 and 2: two root segments stay in the slot, the other eight stand out level from 54° as the blade |
| Band (green), 65° to 79° | rotor B, the other way | arms 1 and 3: rooted on the band at 66°, one root segment stays in the slot, the other six stand out level from 78° |
| Upper body (grey), above 79° | fixed | the eye, and a central mast that both rotors turn on |

The two rotors are 57 mm apart in height and 748 mm across. Each seam sits just above the highest point of the
blades below it, and the fixed body is cut clear of the ring each rotor sweeps, so the rotors turn without touching
anything that does not turn with them (checked). To fold back to a ball, each rotor stops with its slots lined up with
the fixed body's and the blades swing back in.

Arms 1 and 3 start higher, so they are shorter: 7 segments against 10. In leg mode every arm leaves its slot at the
same height (66°), so all four legs are the same and the feet sit level.

The rotor numbers (`rotor/coax_bands_out.txt`) take the blade as the faired lens the rotor study calls for (80 mm chord,
18° fixed pitch), which is now the width the model draws. At the bottom-up mass of 3.8 kg the two rotors turn at about
1390 and 1550 rpm with equal torque, so nothing is left to turn the body. That needs about 630 W at the rotor shafts and
about 880 W from the pack, which is about 3.3 minutes of hover on a 60 Wh pack. Each blade root pulls 1.3 to 1.8 kN.
The section polar, figure of merit and drive efficiency behind these are assumed.

## Joints

2026-12-04, Forest: "Improve existing joints. Make it so the legs use the existing Cephalo-2 fingers", and on the
decision card, finger joints on every leg segment. What is drawn:

- Every joint between two segments is a knuckle of the Cephalo-2 hand3 finger (`../cephalo2/hand3e/hand3_design.py`).
  A cord on the palm side (the inner face of the arm) curls it; the hand3 finger has no back-drive, only a back stop and
  an elastic return cord, so a knuckle only curls from straight and stops at the straight line (stop 2°, as the
  finger's 2° preload cone). The arm winch, line and clutches that already drive the Cephalo-2 fingers are untouched
  by this and would drive these.
- The palm side of each segment end is relieved by 18° so a knuckle can curl 48° (stowed curl 12° plus 2 × 18°). The
  hand3 finger folds 90°, 90° and 85°; these segments are 31 mm slices of a 300 mm ball, and deeper relief would
  leave too little of the inner face. Checked: all ten joints at 48° at once do not make neighbouring segments touch,
  and 50° does.
- The leg is a finger: a straight lower leg that every knuckle curls 6° outward, so it flares like a toe, instead of the
  earlier leg that bent the opposite way at every joint (a finger cannot do that). The swing joint where the arm leaves its
  slot is the only joint that opens far; it is not a finger knuckle and is the same hinge as the propeller exit.
- Not done: the cord routing through these segments and its servo stroke. The hand3 finger itself is a 22 to 18 mm
  airfoil; the arm is 80 mm wide.

## What the sketch shows, as read here

The comparison sheet puts each drawing beside the model seen from the same side:

![Sketch against model](cephalo3_sketch_compare.png)

- A ball with one eye. Three arms are visible from the front, two of them on the limbs, so four arms at 90° is the
  reading. Each arm lies flush in a slot along a meridian.
- The arms are rooted low. All four drawings show a square slot end 35° to 48° from the top with a plain cap above it,
  and the arms running down towards the bottom of the ball. In the propeller and leg views the slot above the arm is
  empty.
- Propeller mode: the upper part of the arm swings out of its slot a little below the equator (polar 98° to 109° from
  the top in the drawing) and stands out level, with root segments still in the slot below it. Rotor B leaves at 102°
  from the top, as drawn; rotor A leaves lower, at 126°, so that the two rotors can turn past each other.
- Leg mode: the arms swing out low and curve out and down. The standing inset shows three legs, the ball about one
  radius off the ground and the feet about 1.3 R out.
- The eye sits in the front arm's slot, a little above the equator. In ball mode the ball view shows no eye, so the
  arm covers it; in propeller and leg mode the slot above the arm is open and the eye looks out through it.
- Tick marks give 8 to 10 segments per arm. The arm is drawn thinner towards its tip.

## What the model assumes

| Item | Value | Where it comes from |
|---|---|---|
| Sphere diameter | 300 mm | placeholder |
| Arms | 4 at 90°: two on each rotor | the front views (three visible, two on the limbs) |
| Arm roots | arms 0 and 2 at 30° above the bottom pole; arms 1 and 3 at 66° | the propeller and leg views (the drawings spread from 16° to 56°); the band needs the second ring |
| Segments | 12° of slot each (31.4 mm chord); arms 0 and 2 have 10 (314 mm), arms 1 and 3 have 7 | the tick marks; every tip stops 30° from the top (drawings: 35° to 48°) |
| Arm section | 80 mm wide (the wide lens of the ball view, drawn as a flat plate); 25 mm thick at the root, 13 mm at the tip | the ball view; the thinning is drawn |
| Segment shape | a slice of the spherical shell, so the stowed arm is the sphere's surface | flush in ball mode |
| Hinges | on the outer skin at each segment boundary, axis normal to the arm's plane | the simplest joint that makes all three poses |
| Leg pose | every arm leaves its slot at 66° and points 85° below level (nearly straight down), then every knuckle curls 6° outward and up | chosen for the best tip-over angle with the ball at least 100 mm up; knuckles can only curl, as the Cephalo-2 fingers do |
| Eye | 27 × 50 mm upright oval on the slot floor of arm 0, 13° above the equator, 0.5 mm proud of the floor | the inset and the propeller view |

## What the model says

All values come from `cephalo3_mockup.json` and `cephalo3_checks.json`.

| Result | Value |
|---|---|
| Every check | passes: no part overlaps another in any mode, the stowed arms are flush with the sphere, each body part is one piece with no slot bridged over, each rotor's swept ring clears the fixed body and the other rotor, and every arm unfolds clear of the body in each of three joint orders |
| Propeller | rotor A 121 mm to 374 mm from the axis, rotor B 147 mm to 337 mm; 748 mm across; rotors 57 mm apart in height |
| Leg mode | ball 109 mm off the ground (0.7 R); feet on a circle of 221 mm (1.5 R) |
| Leg stability | tips over at 31° of lean, centre of mass taken at the sphere centre |
| Joints | every joint is a finger knuckle (see Joints below); 48° of curl at most, stop at the straight line; the exit joint opens 48° (rotor A), 72° (rotor B) or 145° and 151° in leg mode |
| Slots | 31 % of the surface, 11 % of the ball's volume; 26.5 mm deep at the root, 14.5 mm at the tip |
| Room inside | a clear sphere of radius 122 mm (7.5 L) under every slot with a 2 mm wall; the whole cavity is 12.0 L. A 40 mm core is kept for the mast |

Arms 0 and 2 are 314 mm long; arms 1 and 3 are 220 mm. Splitting the ball cost leg height:
the shorter arms cannot reach further down, so the ball stands 109 mm up where the one-piece ball stood 165 mm.

## Not in the model

- The blade section. The rotor study shows a flat strip cannot fly; the 80 mm plate still needs a faired lens section
  with 12° to 18° of fixed pitch from a canted exit hinge.
- Bearings, drives, the power and signal path into each turning part, and the locks that park the rotors.
- Hinge hardware and joint drives. The hinge is drawn as the line between segments.
- Battery, electronics, the eye's camera and its window through the arm.
- Masses (the rotor script has a bottom-up estimate).
- Steering. None of the rotor layouts has shown pitch and roll control in moving air (see the rotor study).

## Open

1. The arm is an 80 mm flat plate; the faired lens section is not drawn.
2. The cord routing and servo stroke for the finger joints are not worked out.
3. Hover time, eye count and ball size were settled by Claude on 2026-12-04 (see Decided so far); say if you want any changed.
