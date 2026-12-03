# Cephalo-3 concept, first pass (2026-12-03)

Status: a mockup of Forest's hand sketch "Cephalo-3 mockup" of 2026-12-03. Nothing here is decided. Every dimension
is a placeholder picked to match the proportions of the sketch, and no drive, servo, winch or battery is drawn.

![The three modes](cephalo3_modes.png)

## What the sketch shows, as read here

- A spherical body with one eye on its side.
- Segmented arms that lie in slots running from the top of the sphere to the bottom, flush with the surface.
- Ball mode: all arms stowed, so the robot is a plain sphere that can roll.
- Propeller mode: an arm leaves its slot about halfway down and points straight out sideways. The arm below it on the
  sketch is still stowed.
- Leg mode: the arms leave their slots on the lower half and curl out and down. The small inset shows the ball
  standing on three or four curved legs with the eye facing forward.

## What the mockup assumes

| Item | Value | Where it comes from |
|---|---|---|
| Sphere diameter | 300 mm | placeholder |
| Arms | 4, at 90° spacing | the sketch shows three slots on the visible side and three or four legs |
| Arm root | on a hub ring 18° from the top pole | arms that start at the pole itself overlap each other |
| Segments per arm | 8, each 46.9 mm long and covering 18° of the slot | the sketch shows 7 to 9 tick marks per arm |
| Arm section | 40 mm wide, 22 mm thick | placeholder |
| Where the arm leaves the slot | the equator: 4 segments stay stowed, 4 come free | the propeller and leg views of the sketch |
| Bending | each arm bends in its own vertical plane only, one hinge axis per joint | the simplest arm that makes all three poses |
| Eye | 44 mm disc, 18° above the equator, halfway between two arms | the sketch |

`python3 cephalo3_mockup.py` writes `cephalo3_mockup.json` and one STL per mode in `cephalo3_stl/`.
`python3 cephalo3_render.py` writes the pictures. Change the numbers in `P` at the top of `cephalo3_mockup.py` to try
other proportions.

## What the mockup already says

| Result | Value |
|---|---|
| Arm length | 375 mm, of which 188 mm comes free |
| Propeller mode span, tip to tip | 675 mm |
| Leg mode stance width, foot to foot | 450 mm |
| Leg mode ground clearance under the sphere | 18 mm in the pose drawn, 38 mm at most |
| Share of the sphere surface taken by slots | 21 % |
| Slot depth | 22 mm, 15 % of the radius |
| Stowed arms | no overlap with each other or with the shell |

The leg clearance is the first real constraint. A leg that leaves its slot at the equator has to drop one sphere radius
before it reaches the bottom of the ball. The slots as drawn stop 18° short of the bottom pole, as they stop 18° short of the top, so they hold 72° of arm below
the equator, which is 1.26 radii of leg. So the ball stands at most a quarter of a radius off the ground however large
it is made, and only with the legs hanging straight down. Slots that ran all the way to the bottom pole would still give
only 0.57 radii. The legs on the sketch splay outward, which uses up most of that. Ways out, none
chosen: let the arms leave the slot higher up (more free length, but the leg then also has further to drop), telescope
or unfold the last segment, or accept a low stance.

## Open questions for Forest

1. How does propeller mode make thrust? The arm could be a rotor blade (then something has to spin: the whole ball, or
   a ring that carries the arm roots), or it could carry a small rotor at its tip the way the Cephalo-2 hands do, or
   it could be a paddle for water. The mockup only draws the arm level.
2. How many arms? Four is drawn. Three stands just as well and leaves more room in the sphere; more arms give a rotor
   more blades.
3. How large is the sphere, and what has to fit inside it (battery, eye, arm drives)?
4. Should the arms bend in one plane only, as drawn, or in any direction like the Cephalo-1 and Cephalo-2 arms?
5. What carries over from Cephalo-2? The rev 4 arm with its winch, line and clutches is 478 mm long and is not built to
   lie in a curved slot. If Cephalo-3 arms end in hands, the winch, line and clutches that drive the fingers stay.
6. Does it roll under its own power in ball mode (for example by shifting a weight inside), or is ball mode for
   stowing and being thrown or dropped?
