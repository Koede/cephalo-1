# Cephalo-3 rotor study: how the whole arm can spin as the blade, 2026-12-03

Status: a comparison of four layouts, done after Forest said that in propeller mode "whole arm spins". Nothing here is
decided in this study. Forest has since chosen "body stays still"; the layout drawn for it is in the last section.

How it was done: four layouts were each worked out by one engineer and recomputed by an independent checker who tried
to refute it. A final pass recomputed every disputed number on one basis, on the mockup now in `cephalo3_mockup.py`
(arms rooted 30° above the bottom pole, upper six segments level from 147 mm to 335 mm). That final pass is
`rotor/rotor_study.py` and `rotor/rotor_extras.py`; their printed output is beside them. Masses of servos, motors,
bearings and packs come from the repo; section polars, figure of merit, drive efficiency and structure masses are
assumed and marked as such in the scripts.

## Result

**No layout closes yet.** The least far from it is the one where the whole ball spins with its arms, pushed round by a
small propeller on each arm tip. It is also the only one that keeps the sketch: one-piece ball, four arms, root segments
in the slot, the upper arm level from a little below the equator, long legs.

| Layout | What spins | Fits the sketch | Mass (one basis) | Hover, electrical | Hover time | Verdict |
|---|---|---|---|---|---|---|
| Whole ball spins | everything, eye included, about 23 rev/s | best | 2.8 kg | 1.0 to 1.2 kW | about 2 min (48 Wh) | marginal |
| Two counter-rotating equator rings | two bands at the equator, 3 short arms each; body and eye still | middling: 6 arms, short legs | 3.6 kg | 0.9 kW | about 3 min (60 Wh) | lift closes, steering does not |
| Two counter-rotating pole caps | top and bottom caps, 2 full arms each | poor: arms on the top cap, 5-piece ball | 5.1 kg | 1.0 kW | about 5 min (111 Wh) | marginal, does not package |
| One rotor on a top hub | top hub; body should stay still | worst | 3.4 kg | n/a | n/a | does not close: nothing cancels the torque |

Whole ball on the mockup, at 2.84 kg: 1395 rpm, tip speed 49 m/s, about 410 W shaft power, 2.8 N m of drive torque
from four tip propellers of about 2.2 N each, 1.3 kN of pull at each blade root.

## What holds whichever layout is chosen

- **The arm as drawn cannot be a blade.** All hinges flap; none twists, so the blade has no pitch, and a 40 mm box is a
  bluff body (1.3 to 18 kW to hover). The flying part of the arm needs a faired lens section about 60 to 90 mm wide and
  15 mm thick, and 12° to 18° of fixed pitch from a canted exit hinge. Thrust is then set by rpm only.
- **Keep the blade under about 90 mm wide.** With the arms rooted low, the sphere face becomes the underside of the
  level blade, and a wider lens is cambered the wrong way.
- **Torque has to go somewhere.** A single rotor on a 300 mm ball needs 1.4 to 4.3 N m. Vanes, side fans or an inner
  flywheel cannot react it. The only options are a second rotor turning the other way, or thrust made out on the arms.
- **Centrifugal pull dominates the blade.** 0.4 to 3 kN at the blade root against 5 to 12 N of lift, so the chain flies
  straight (coning under 0.5°), but every blade joint needs a through pin in lugs, not a servo output shaft. The servos
  in the blade see 200 to 930 g.
- **Steering is unsolved in every layout.** None has cyclic pitch. Flaps or a moving battery run out of authority
  between about 0.3 and 4 m/s of air movement, so still indoor air only, until a simulation says otherwise.
- **About 2 to 5 minutes of hover** in every layout at realistic mass. A 1.5 kg version with servo-jointed arms is not
  reachable.
- **It cannot take off or land standing on its legs,** since the legs are the blades. Take-off is from the belly.

## What would have to change in the mockup (whole ball spins)

Upper six segments become an 80 mm to 60 mm lens, 15 mm thick; the propeller exit joint is canted 18.4° (giving 18°
pitch); the upper slots become wider and slanted; a small propeller and motor on each tip; trailing-edge flaps on the
last two segments; a cross tie between opposite blade roots; a free-turning foot at the bottom pole. Not drawn yet,
pending Forest's answers.

## Not known

Section polars of a segmented lens blade at a Reynolds number of 1e5 to 3e5; tip propeller efficiency at 35 to 47 m/s
forward speed and its 1.5 to 2.5 N m gyroscopic couple; whether a free-spinning fixed-pitch ball is stable in hover; a
flap actuator that works at 17 to 23 Hz; whether the arm servos survive the centrifugal load.

## Questions for Forest

1. May the whole ball spin with the arms in propeller mode, eye included? If not, the body has to split into
   counter-rotating parts.
2. May a small propeller sit on each arm tip just to push the arm round? The arm still makes all the lift.
3. Is about 2 minutes of hover in still indoor air enough for a first version?
4. Is the arm the wide lens of your ball view (it can fly) or the narrow strip of the standing figure (it cannot)?

## Decided after this study: the body stays still

2026-12-03, Forest (decision card): in propeller mode the body stays still, so the eye does not spin and there are no
push propellers on the arms. That rules out the layouts where the whole ball spins. The mockup now draws two rotors
that turn against each other: the bottom cap carries arms 0 and 2 (rotor A), a band above it carries arms 1 and 3
(rotor B), and the upper body with the eye stays still on a central mast. See `cephalo3-concept.md`.

`rotor/coax_bands.py` sizes this layout from the mockup's geometry. It takes the blade as the 80 mm faired lens with
18° fixed pitch, lets rotor B's wake reach rotor A contracted to between 0.5 and 1.0 of its area, and trims the two
speeds so that the thrusts carry the weight and the two torques are equal. Output: `rotor/coax_bands_out.txt`.

| Mass | rpm A / B | Shaft | From the pack | Hover on 60 Wh | Root pull A / B |
|---|---|---|---|---|---|
| 2.5 kg | 1123 / 1253 | 335 W | 465 W | 6.2 min | 1.06 / 0.89 kN |
| 3.82 kg (bottom-up estimate) | 1388 / 1549 | 633 W | 878 W | 3.3 min | 1.62 / 1.35 kN |
| 4.0 kg | 1420 / 1585 | 678 W | 941 W | 3.1 min | 1.70 / 1.42 kN |

Rows at a wake area ratio of 0.7; from 0.5 to 1.0 the power does not change and the speeds move by up to 9 %. Tip
speeds stay near 55 m/s. Rotor A carries about 42 % of the thrust because it works in rotor B's wake.

What this changes from the findings above: the spinning-ball layouts' problem of a rotating eye is gone, and equal
torques leave nothing to turn the body. What it does not change: the blade still has to become a lens with fixed
pitch, hover is still about 3 minutes, take-off is still from the belly, and steering in moving air is still open.
