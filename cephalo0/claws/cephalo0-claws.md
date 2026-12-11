# Cephalo-0 claw tetrapod (no flight): study note

Forest's sketch (`/mnt/project-files/cephalo0/legs_up/forest_sketch_wedge_tetrapod.jpg`) plus his words: "It's usually a sphere, and then it has like orange peel eighths that can pop out like claws and be a tetrapod." Forest then said "no flight". The fixed upper half stays a dome; the lower half is four wedges, each one eighth of the sphere (a 90 degree lune, curved face outward, pole down, flat quarter-disc top). Each wedge hangs on a two-link leg that leaves the dome rim going out and slightly down, bends at an elbow, and drops the claw to the floor.

Everything below is CAD and hand calculation. Nothing was built, printed, simulated in MuJoCo or measured. Provenance tags: [CAD] solids in manifold3d, [calc] hand or script arithmetic, [repo] a number from this repo's files, [assumed] a planning number.

## Outcome

**It works on paper, with changes.** The eighths open and close without touching each other or the dome, the stance stands and is stable enough, and the robot gets lighter. What is not solved: how the claw is kept pole-down across the whole leg swing, how the joints hold the stance without burning the battery, and how it walks (one leg lifted needs a weight shift).

An independent skeptic rebuilt the geometry and the mass and battery sums from scratch. The solids geometry, the stance kinematics and the mass table reproduced. Four claims in the first drafts were overstated and are corrected here.

## What holds up

1. **Pop-out is collision free on the solids.** An eighth of the ball is the octant x>=0, y>=0, z<=0, so any move with outward and downward components overlaps nothing, at any distance: 0.0 mm3 against the dome and the other three eighths, tested out to 150 mm, for slide-then-drop, drop-then-slide, diagonal and the leg's own path. A pure translation is enough, so a parallelogram works and a rotating claw is not needed. Controls with the wrong sign overlap by 17 660 mm3 per mm (up) and 12 414 mm3 per mm (inward) [CAD]. Reproduced by the skeptic with different code.
2. **Design point.** Upper link 90 mm at 15 deg below horizontal, lower link 50 mm at 80 deg, attached 15 mm outboard of the spine [assumed]. Stance: feet 231 mm from the axis, dome base 223 mm above the floor, claw top 73 mm below the dome base, overall width 761 mm [CAD/calc]. Shoulder travel 153.7 deg, elbow travel only 32.9 deg. Eight servos (two per leg).
3. **Wedge geometry.** One eighth: 1 766 520 mm3 [CAD] against 1 767 146 mm3 from (4/3)pi R^3/8; curved face 35 336 mm2; flat quarter disc 17 670 mm2. Solid PETG would weigh 2.24 kg each, so claws are hollow shells: 217 g closed at 2 mm wall, 175 g with the top open [assumed 1.27 g/cm3].
4. **The pole is not a needle.** One millimetre above it the eighth is already a 90 deg sector 17 mm in radius. Contact is the corner where the curved face is tangent to the floor: 1.6 to 2.2 mm wide on bare PETG, 5 to 7 mm with a rubber pad [calc, moduli assumed]. A real foot needs a solid tip block and a rubber or TPU cap.
5. **Mass.** Today 5.421 kg [repo]. Claw layout: 2.58 / 3.91 / 5.11 kg low / planned / high, i.e. 52 / 28 / 6 percent lighter [calc from 284 listed parts]. About 3.6 kg of today's parts go away (rotors, arms, drive motors, ESCs, slip rings, park hardware, mast). All added rows are assumed.
6. **Simpler than Cephalo-0 as it stands.** No rotor coupling, blade pitch, slip rings, park mechanism or flight ballast; no ESC heat problem; pack current falls from 46 to 61 A in hover to 5 to 16 A [repo, calc].

## What does not hold up as first stated (skeptic corrections)

- **"Zero collision" for the legs** holds only for a 14 x 24 mm link envelope [assumed] after cutting a 28 mm deep groove in each eighth (34 457 mm3) and a 10.6 mm slot in the dome (5 815 mm3) per leg. An STS3215 body at the elbow in the closed ball sits almost entirely inside the eighth's solid (38 895 of 39 075 mm3), so the claw must be the open-top hollow shell. The shoulder servo at the rim is not modelled.
- **"Servos cope"** was vertical load only. Shoulder torque at 4 kg is 0.94 N m standing and 1.32 N m at stand-up; with a horizontal foot force of 0.4 of the load [friction assumed] it is 1.22 N m, which is 1.25 times the STS3215 continuous figure (stall/3 = 0.98 N m, a repo convention, not a datasheet value). At 3 kg the STS3215 is fine, at 4 kg marginal, at 5 kg over. The STS3250 (4.9 N m stall [repo]) is comfortable. Elbow torque is small (0.09 N m at 4 kg).
- **The parallelogram that keeps the claw pole-down** was given a bar force of 13 N. That number is wrong: a dome-fixed parallelogram offset stays at best 13 deg from its toggle across the 191 to 345 deg shoulder sweep, so with a 14 mm offset the bar forces are about 58 N, and 235 N sideways. A second bar set, a belt, or a wrist servo per leg (12 servos) is needed and is not drawn. This is the weakest part of the mechanism.
- **Tip angle** is 36.2 deg at 4 kg only for a dome centre of gravity 45 mm above its base [assumed]; it runs 40.5 to 31.9 deg for 0 to 100 mm. Rev 6.1's stance is 41.4 deg. Note: the repo has no 42 deg limit; 42.0 (rev 5) and 41.4 (rev 6.1) are achieved values. The "limit" wording in my earlier legs-up reply was wrong.
- **Battery minutes** from the mass study (26 min standing, 22 min walking at 1 N m on 12 servos) describe a different robot from the geometry design (8 servos, computed torques). On the geometry torques at 4 kg: about 81 W and 59 min standing if servo current follows the repo's linear law, or 32 W and 150 min if servos only lose copper heat; at 80 percent usable 47 and 119 min [calc, not measured]. Today's toggle-held legs stand 4.3 h on about 19 W [repo]. The servo power law is the biggest open number; one bench measurement of an STS3215 holding a lever decides it.
- **The design point is rank 73 of 396** in the sweep and the only one tested on solids; the lower, flatter variants (44.7 deg) are not tested on solids.
- **Unverifiable:** statements about the sketch's scale (long legs, claws drawn about 2.5 times narrower than a true R150 eighth) have no script behind them. Closed-ball centre of gravity is plus or minus 15 mm (the method misses today's repo value by 12 mm).

## Walking

With one leg lifted the centre of gravity sits exactly on the edge of the other three feet (margin 0.0 mm) [calc]. A margin of 20 mm needs a 20 mm centre-of-gravity shift, which means tilting the dome about 5 deg by changing leg lengths (planar legs cannot move a foot sideways), or giving each leg a hip yaw axis (not designed). Today's four-leg Cephalo-0 has the same degeneracy, so this is not new. No gait exists.

## Questions for Forest

1. Must the closed ball roll and right itself on its own? If yes, the 324 g moving-mass stage and a low centre of gravity stay.
2. How long must it stand and walk on one charge, and may the joints lock mechanically? Holding by servo torque is about 0.8 to 2 h on this pack at 4 kg (47 and 119 min at 80 percent usable, depending on the servo power law); a mechanical lock brings it near 4 h.
3. Is the lower, flatter arch (upper link slightly up, short stub, tip angle about 45 deg) acceptable instead of the sketch's tall lower link?
4. Does the sketch mean long legs and narrow claws, or true eighths of the 300 mm ball?
5. Does this layout replace Cephalo-0 (PR #12 rev 6.1, body3, firmware), or sit next to it?

## Untested hardware / unproven

- Everything: no print, no MuJoCo run, no servo measured. Numbers are CAD solids and hand calculation.
- The claw-orientation mechanism (double parallelogram or belts) is not drawn in CAD; pin play and claw stiffness unchecked.
- Servo fit in the dome rim (STS3215 45.2 x 24.7 x 35 mm [repo]), wiring across three joints on the single-wire 1 Mbit/s servo bus, backdrive and breakaway torque of the servos.
- Servo holding current and heating (two power laws differ 2.5 times); stall/3 as continuous rating.
- No closed-ball latch for the eighths and no pop-out drive; mass is a placeholder (+220 g if a separate drive per claw).
- The 2 mm hollow PETG claw is not stress checked (pole corner, tip block, attach block); friction and contact moduli assumed.
- Static torques only: no dynamic stand-up, drops or shocks; polar stand-up path overshoots the final dome height by 54 mm.
- Closed-ball centre of gravity; pack (531 g, 79.92 Wh, 40 mohm resistance, all assumed in the repo); servo-bus supply reuse of the rotor boards.

## Files

| Path | What |
|---|---|
| `geom/g1_wedge.py` ... `g4_stability.py`, `g3_sweep.py`, `geom_lib.py`, `leg_model.py`, `g5_figs.py` | geometry, pop-out, leg model, stability scripts |
| `geom/results/*.json`, `g3_sweep_all.csv` | numbers behind every table above |
| `geom/figures/fig1_standing_side_view.png`, `fig2_top_view_support.png`, `fig3_popout_frames.png` | standing side view, top view with support polygon, pop-out frames |
| `mass/scripts/*.py`, `mass/results/*.json`, `mass/figures/claws_mass_runtime.png` | mass table, battery time, closed-ball centre of gravity (the runtime figure is for 12 servos at 1 N m, see corrections) |
| `check/c1..c4_*.py/json` | the skeptic's independent re-computation |

Run from `claws/geom` with `PYTHONDONTWRITEBYTECODE=1`; needs `manifold3d`, `numpy`, `scipy`, `matplotlib`. The rev 6.1 repo files are read only.
