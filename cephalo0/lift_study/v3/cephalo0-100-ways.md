> **SUPERSEDED 2026-12-18 by `cephalo0-100-ways-inside.md`.** The best fit below (C001) fails the stricter buried-layer stow check; the current best fit is C002 (5 segments 80x90x36 per arm, 8.19 kg, 4.1 min, about $1,780 guessed).

# Cephalo-0: 100 ways each for legs, spin, roll, and all three together (corrected, v3.5)

Study only. Nothing in the existing Cephalo-0 files was changed and no CAD was built. Every number below comes from my own hand-built model (code in this folder), not from a bench test. **This replaces the first version of this write-up and the numbers I posted earlier (360 mm ball, 7.0 kg, 4.9 min): drawing the design exposed five holes in my model, listed at the bottom, and I fixed them all.**

## Result

**Best fit: C001, a 360 mm ball with three stacked rotor sections, six arms of four wide stubby segments, a motor at every joint, long blades (0.45 to 0.56 m radius).**

Pictures: `render/best_three_poses.png` (ball, fly, walk), plus `render/best_ball.png`, `render/best_ball_side.png`, `render/best_fly_top.png` and `render/best_walk_side.png`. Rough drawings, not CAD.

| | Current Cephalo-0 (rev6.1) | Best fit C001 |
|---|---|---|
| Ball diameter | 300 mm | 360 mm |
| Mass | about 5.3 kg | 8.0 kg |
| Rotors / blades | 2 rotors, 2 blades each | 3 rotors, 2 blades each (6 arms) |
| Arm | 10 or 7 segments | 4 segments, each 100 mm long, 110 mm wide, 36 mm thick, folded in half to stow |
| Blade radius | 0.33 m | 0.45 / 0.52 / 0.56 m (cap, lower band, upper band) |
| Battery | 60 Wh | 120 Wh |
| Hover time (model) | 2.7 to 3.1 min, maybe 1.5 | 5.4 min (4.9 with 30% worse blade drag, 4.3 with 20% less battery) |
| Thrust margin | n/a | 1.68 |
| Walks | stands, cannot step | steps at about 10 mm/s, 86 mm stability margin |
| Rolls | not designed | one line: flight motors turn the band like a wheel, about 9.5 degrees of slope |
| Parts cost (guessed prices) | n/a | about $1,880 |

**It does not survive a 15% heavier robot.** With +15% mass the hip servo is over its holding limit (2.64 N m needed against 2.45 N m allowed). Nothing I found passes mass +15%, blade drag +30% and battery -20% all at once, so there is no stress-proof design in what I searched. The hip servo is the weak link and a stronger hip would be the first fix.

How the cycle works in C001:
1. **Ball.** Each arm lies in its own meridian slot, folded in half (two layers of two segments), and the outer layer's curved faces ARE the sphere surface, so the ball is smooth and can roll (see `render/best_ball.png`, `best_ball_side.png`). Roots sit at latitude -70 degrees (bottom cap rotor), -45 degrees (lower band) and -20 degrees (upper band); all six arms stow upward, at azimuths 0/180, 60/240 and 120/300 degrees. A stricter stow check (strips must not overlap each other in azimuth at any latitude) was added after Forest pointed out my first ball drawing, with blocks sticking out, could not roll; 89 of the 100 ranked designs still pass it, C001 included. Segments must be printed with a curved outer face; flat ones would leave bumps up to about 8 mm.
2. **Fly.** Arms swing out flat and are the blades, pitched 20 degrees by a small servo at each root. The three sections counter-spin on the fixed mast; the fixed upper body with the eye stays still. Each rotor has its own T6007-class outrunner on a belt and its own small battery (no slip ring), locked by a printed Hirth-style face lock.
3. **Walk.** Sections lock, arms come down as legs. Each rotor's legs use only the segments they need: cap and lower-band legs use two, upper-band legs use three, the rest fold up. Hip is a STS3250-class servo, the knee is a tiny SCS0009-class servo.
4. **Ball again.** Arms fold back up and clasp. Rolling uses the flight motors as a wheel on the band with the mast horizontal (one line only, not refined).

## How it narrowed

![funnel](fig_funnel.png)

- **100 leg, 100 spin and 100 roll options** (appendix), each tested by swapping into the best body. Legs: 0 of 100 pass as catalogued (the winner's leg is option L039 with the knee servo changed after tests showed the knee marginal); spin: 1 of 100; roll: 52 of 100.
  ![swap tests](fig_swap.png)
- **26,000 random whole bodies: zero pass.** Then searches (about 1.5 million model evaluations in all) found **381 distinct designs that pass every gate** on the final model.
- **100 of those** were ranked (TOPSIS over hover under stress, thrust margin, walking, stability, cost, motor count, hinge margin, mass, rolling and stress survival). Weights nudged ±30%, 2,000 times: C001 comes first every time.
- Counts passing each stress case among the 100: battery -20%: 97, drag +30%: 46, mass +15%: 1, all three: 0.
  ![100 designs](fig_100_designs.png)

**Independent check.** A separately written hover solver gives 830 W total shaft power for C001 against 887 W in the main model (6% apart), with rotor speeds within about 6%. Both use the same guessed blade drag. My model on the current rev6.1 gives about 1830 rpm and 2.62 N m per rotor against your repo's 1744 rpm and 2.74 N m.

## What the search showed

- Everything passing shares: 360 mm ball (nothing passes at 300 mm), three stacked rotors, belt drive from T6007-class motors, a battery in each rotor, servo pitch, steel-yoke hinges (3 kN class, my guess), 100 to 120 Wh.
- **Your rule that each segment is wider than long seems to cost a lot.** Before my last model fixes, a design with segments about as wide as long (80 by 80 mm) was 7.2 kg and survived every stress case; with the rule, the best is 8.0 kg and fails the heavier-robot case. I did not re-run the square-segment version after the fixes, so this is a hint, not a result.
- A stronger knee than the tiny SCS0009 was not needed; a stronger hip is.

## Rough parts list (all prices guessed from memory; vendor sites were blocked)

| Part | Qty | Rough cost |
|---|---|---|
| 4-segment printed arm with 4 hobby servos (STS3250 hip, SCS0009 on others) | 6 | about $65 each |
| T6007-class outrunner, belt, Hirth lock, small battery, driver | 3 | about $258 each |
| Blade-pitch micro servos | 6 | $10 each |
| Sliding-battery steering | 1 | $30 |
| 120 Wh main pack | 1 | $170 |
| Rolling band-wheel mod, controller, wiring, misc | | about $330 |
| **Total** | | **about $1,880** |

Only bought parts plus FDM prints.

## What I do not know

1. **Blade drag is a guess**, and hover time scales with it. Next step is one blade pair on a thrust stand.
2. **Three stacked rotor sections is more than your sketch** (cap plus band). It also needs unequal loads to balance yaw, which I did not model.
3. **Stowing is checked only on the sphere surface** (strips flush, no overlap). I did not check the second fold layer against the mast, locks and electronics inside, or the root hinge knuckles.
4. **Walking is quasi-static.** Hip torque has only 6% margin; knee torque counts on straight lower legs.
5. **Rolling is the least tested line**, and a printed hinge rating is guessed.
6. **The 100 designs are the ones my search found**, clustered around one layout.

## Five model holes found while drawing (all fixed)

1. First draft placed the arms at invented heights; checking real stowing in meridian slots showed the roots must be at -70, -45 and -20 degrees, and the arms must fold in half.
2. All rotors were given the same blade radius; the real radius depends on the root height (the cap rotor is smallest and spins fastest).
3. Double-folded arms ignored the second layer in the shell thickness.
4. The motor speed limit was checked on the wrong rotor (the fastest one is the cap rotor).
5. Legs on the lower sections need different stance lengths; I had assumed all roots at the equator. An earlier flat +40 mm battery-slide stability bonus was also replaced with the real few-millimetre shift.

## Decisions for you

- Is a 360 mm ball with three rotor sections acceptable? (At 300 mm nothing passes.)
- Is 8 kg and 120 Wh acceptable?
- Keep the "wider than long" rule exactly? Relaxing it may help, but I have not re-tested that on the final model.
- Is about $1,900 in parts (my guess) in budget?
- OK to build one blade-pair thrust stand next?

## Files

- Appendix with all 400 option rows: `cephalo0-100-ways-appendix.md`
- Figures: `fig_funnel.png`, `fig_100_designs.png`, `fig_swap.png`; renders in `render/`
- Code: `bem.py`, `model.py`, `stow.py`, `catalogs.py`, `optimize*.py`, `select100.py`, `score.py`, `swap_tests.py`, `indep_check.py`, `render/draw_best.py`
- Raw: `best_fit.json`, `scored100.json`, `swap_tests.json`, `opt_pass*.json`
