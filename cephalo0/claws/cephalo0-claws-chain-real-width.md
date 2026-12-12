# Cephalo-3 claw leg, redone with the real chain width

*CAD (manifold3d) and hand calculation only. Nothing is built or tested. Code and results: `leg_cad3/`. Two independent skeptic rounds checked it; what they found is applied below and listed at the end.*

## Outcome

**The real-width chain fits in CAD, but the leg is not yet a design that works.** With the chain drawn at 8.61 mm over the pin ends ([web], one vendor) the two stages no longer overlap, nothing leaves the R150 ball when closed, and after the relief cuts there are zero collisions at 41 named plus 12 held-out poses (the skeptic re-ran 360 more, all zero). It fits only because the wrist pin moved 9 mm further out from the claw spine (a_c 20 to 29 mm) and the whole stack moved across the leg so chain 2 sits on the claw's own symmetry plane. That costs stance width, needs a bigger dome cut, and tolerates a chain up to about 9.3 mm wide only (another vendor lists 10.0 mm).

Three things that were claimed as working do not hold, and several parts are missing:

1. **The wrist dowels fail in PETG by calculation.** The three 2 mm dowels are overhung 1.7 mm from the claw wall in a hole only 4 mm deep (the wedge wall caps the depth). Peak pressure at the hole mouth is 35 to 69 MPa against the 19 MPa PETG allowable the project uses (safety factor 0.3 to 0.5; the 44 MPa upper figure gives 0.6 to 1.2). The earlier "safety factor 2.6 to 3.9" averaged the pressure and ignored the overturning. Needs a metal insert in the claw wall, a flange that touches the wall, or dowels placed where the wall is thicker.
2. **The tensioner spring does not fit or guide as drawn.** Stroke and deflection numbers reproduce, but the spring (0.40 mm wire, 2.8 mm inside diameter, 22 mm free) cannot sit over the drawn 3 x 3 mm plunger stems, the guide block is 7 mm tall against a spring that runs 8.7 to 18 mm (it would buckle), and the design sits within 0.1 to 1.8 percent of its own 8 N minimum tension.
3. **Torques were slightly overstated at the shoulder and understated at the wrist.** The claw weight was left out (a 0.0 factor in the code). Corrected, shoulder is 1.08 N m = 1.10x the 0.98 N m repo "continuous" (was 1.29x), wrist 0.91 N m (was 0.83).

## Numbers at the final geometry (wrist pin 29 mm from the spine, chain 8.61 mm)

| | leg_cad2 (3.2 mm chain, wrong) | leg_cad3 (8.61 mm chain) |
|---|---|---|
| Foot radius at standing | 206 mm | **197.2 mm** [CAD] (design point was 231) |
| Dome base height | 215 mm | 215.4 mm |
| Overall width | about 700 mm | 694 mm corner to corner, 579 mm across x or y |
| Tip angle at 4 kg, whole-robot CG +45 mm [assumed] | 33.5 deg | **32.5 deg** [calc]; 0.8 deg per 10 mm of CG height, 1.1 deg per 50 g of claw |
| Chain layers overlapping | 303 to 848 mm3 | none at t = 0, 0.5, 1 |
| Dome swept volume per leg (relief) | 666 mm3 | **1041 mm3** |
| Own-claw groove per leg | 225 mm3 | 49 mm3 |
| Neighbour-claw windows (each) | 46 mm3 | 2.5 mm3 |
| Dome skin notch per leg | 71 mm3 | 166 mm3 |
| Chain-drive hardware per leg | 74 g | 82 g (329 g for four legs) |

Closed ball, raw overlaps per leg before relief: dome 590 mm3, own claw 35, neighbour claws 2.5, other legs 0, outside R150 0. Shoulder travel 126.0 deg, elbow 33.3 deg; both stages 1:1 so the claw only translates (rotation 0 by construction, checked).

The 1041 mm3 is the volume the leg sweeps out of the dome, not a slot volume. As four separate patches it is 542 mm2 of the 2 mm floor plate plus a 29 x 4 x 9 mm notch in the rim that stays open when the ball is closed (needs a cover). Cut as one rectangle (125 x 29 mm per leg) the dome stays in one piece with the floor plate 31 percent smaller, but the shoulder servo pocket and the slot overlap so no floor ledge is left under the servo. Dome stiffness is not analysed.

## The stack across the leg (t, mm)

Servo body -42.1..-7.1, link 1 -6.6..-1.6, horn -1.6..1.4, link 2 1.4..4.4, chain 2 4.7..13.3, chain 1 13.6..22.2, lug 22.2..26.2, gaps 0.3. Sprocket teeth 2.8 mm [recall] sit inside the 3.18 mm inner-plate width. Sweep over chain width, a_c and stack shift (`x2_sweep.json`): at 8.61 mm only a_c 29 with the stack shifted +9 clears the flat lune walls (a_c 28: 42 mm3 own-claw overlap; a_c 30: 28 mm3 groove, foot radius 196 mm). The wall margin at a_c 29 is 0.66 mm along t, which is **0.47 mm measured normal to the wall**. At standing, the chain-2 strand and its bulge touch the +t wall top (about 1.5 mm in t); the 49 mm3 own-claw groove is that notch. At only the lower-bound chain width 6.22 mm the dome swept volume would be 869 mm3 and the groove 18 mm3.

## Parts, with the corrected numbers

**Wrist joint.** Sprocket W with a 10 mm flange (aluminium, [assumed]) drives the claw through three 2 mm steel dowels on a 7 mm circle at 270/30/150 deg; the pin carries only the chain pull. Loads at 4 kg, mu 0.4, with the claw moment (`x10_corrections.json`; x6 was computed at a_c 28 without it): wrist moment 0.91 N m (four legs) / 1.18 N m (three legs); chain tangential 98 / 128 N; pull on the pin 138 / 168 N; dowel force 43 / 56 N each if three share, 65 / 85 N if two carry; dowel shear 14 to 27 MPa; steel bending 94 to 183 MPa; link-2 bore bearing 10.9 / 13.3 MPa (no bush in the CAD); chain tension 98 to 128 N against a 623 N working load [web via earlier note]. The pressure problem is above. The ring of claw material around each hole is 1.00 / 0.91 / 0.96, but the 150 deg hole has only 0.77 mm of wall between it and the outer face. The pin bore is open to the outside at both ends (no retention).

**Tensioners (one per stage, pad on a plunger).** Loaded state: one strand tight, all slack on the other, so the pad stroke is the full deflection (1.41x the earlier figure). Stage 1: 3.22 / 4.64 mm free new / worn, 4.56 / 6.57 loaded, plunger stroke to build 7.07 mm. Stage 2: 2.47 / 3.25 and 3.49 / 4.60, stroke 5.10 mm. Spring (0.40 mm wire, D 3.2, 19 coils, k 0.42 N/mm, [assumed] catalogue-class): slack-strand tension 8.1 to 20.2 N (stage 1), 8.0 to 14.1 N (stage 2). A pad runs out of stroke at 0.26 % / 0.31 % chain stretch, which is only about 1.3 to 1.5 service intervals at an assumed 0.2 percent per interval. The tensioners do not remove orientation slop: 5.6 deg new, 10.6 deg worn (13 to 26 mm at the foot). The slotted take-up joints are not drawn.

**Locks (new in CAD).** A radial 3 mm pin engages a hole in the 20 mm horn disc (tip at r 6.5 mm, so the contact centre is near r 8.25 mm). The shoulder housing is fixed to the dome at 100 deg from P0, the elbow housing on link 1 at 270 deg from the E-to-P0 axis; a cam servo box of 23 x 12 x 25 mm behind each is an **assumed** size (the repo only gives 14 g and 0.23 N m for an SCS0009). Collisions over 41 poses: none with the dome, claws, other legs or leg parts (`x8_lock.json`, now with a real other-legs test; the first version had a stub there). Nominal clearance is under 0.5 mm in a few places (0.1 mm from the elbow housing to the S2 body and to chain 2). Pin load at 8.25 mm: 130 N shoulder (181 N on three legs), elbow 34 / 46 N; pin shear 18 MPa; bearing 12 to 17 MPa, so the horn rim must be metal. Release under load relies on the joint servo holding torque while the pin retracts and on 0.6 to 1.2 deg of lash; if the load is still on the pin, 19 to 38 N of friction has to be pulled by a cam servo that only has enough force (about 77 N at a 3 mm cam arm) at its stall torque. The shoulder housing has nothing to attach to (the floor under P0 is open), the elbow cam servo needs a bracket off link 1, and the 3 mm pin equals the 3 mm horn thickness so the horn gets a notch, not a hole.

**Torques and endurance** (`x10_corrections.json`). Shoulder at 4 kg: 1.08 N m on four legs = 1.10x the repo continuous 0.98 N m, 1.50 N m = 1.53x on three legs (the skeptic also subtracted link, servo and chain weights and got 1.00 / 1.42). With the STS3250 it is 0.66x / 0.92x. Elbow 0.28 / 0.38 N m. The three-leg case assumes equal foot loads, which a lifted leg does not give (the CG sits on the support edge unless the body shifts about 66 mm). Standing on a 63.9 Wh usable pack at 8.99 W electronics: no lock 44 min (repo current law) or 139 min (copper loss only); shoulder lock only 120 or 377 min; **both locks 7.1 h**, 4.6 h if the lock servos stay powered at an assumed 0.6 W each. So "7 hours" needs both locks and an unpowered hold. No pack model, no buck efficiency, and nobody has measured a held STS3215.

**Mass.** Claw 197 g (155 cm3 CAD volume at PETG 1.27 g/cm3 [assumed]; an analytic shell check gives 199 g), chain 54.4 g, aluminium sprockets 19.2 g, steel 5.7 g per leg. A full leg is about 401 g with both servos, 442 g with both locks; the "299 g" in x4 is a share used for the CG model, not a leg mass. The 163 g of lock hardware for eight locks is not in the 4 kg used for statics.

Figures: `leg_cad3/figures/fig1_leg_real_width.png`, `fig2_wrist_stack.png`, `fig3_before_after.png`.

## Untested / unproven

1. Everything is CAD and arithmetic; nothing printed, wound or run.
2. Chain width is one vendor listing; the stack fails above about 9.3 mm. Sprocket tooth width 2.8 mm is from memory. A custom 9-tooth flanged aluminium sprocket is not a stock part. Chain mass per metre varies 0.12 to 0.15 kg/m between vendors (plus or minus 6 g per leg).
3. Wrist dowel bearing fails in PETG as drawn (above). A fix is not designed or drawn.
4. Tensioner spring, guide and plunger do not fit as drawn; take-up slots not drawn; spring tolerance (about 10 percent) would drop the tension below 8 N.
5. Parts the CAD leaves out: a bracket from the dome to sprocket S and its lug at P0 (it floats; chain 1 loads it with 110 to 131 N and 0.8 N m); the elbow stud is 4 mm on the same axis as the servo output shaft, its M3 screw and spline, so the spool needs a custom hub or a bored horn; a chain master link or clip (wider than 8.61 mm); servo ears, wires and real horn thickness; retention for the wrist pin; the dome interior (battery, ribs).
6. Claw orientation cannot be set at assembly except in steps: a 9-tooth sprocket indexes 40 deg and the dowel pattern is 120 deg, so the worst-case set error is plus or minus 20 deg without a vernier (for example 8 against 9 holes) or a clocking feature.
7. Chain length and slack assume the phase-average C0 = p(N-9)/2; with nine teeth the strand height varies 0.56 mm with phase and the effect on the 0.45 mm slack is not modelled.
8. Zero-tolerance stacks: layer gaps 0.3 mm, the flange touches the lune wall (0.25 mm3, gap 0.0), FDM tolerance about 0.2 mm.
9. Lock mechanics as above; cam servo size and torque assumed. Endurance numbers need both locks.
10. Servo shaft side loads (about 130 to 170 N at the pin) have no limit in the repo; the shoulder runs at 1.10x the repo continuous rating on four legs (1.53x on three), so heating is unproven. Whole-robot CG +45 mm and the 4 kg mass are assumptions; the repo has no tip-angle limit.
11. Only all four legs at the same pop-out position were checked, not legs moving out of step.

## Independent check

Two skeptics worked from the code and rebuilt things themselves. **Confirmed, reproduced to a fraction of a mm3 or under 1 percent:** closed-pose overlaps (590 / 35 / 2.5 / 0 / 0), the four relief volumes, zero residual at 360 further poses, kinematics and 1:1 claw orientation, stance (foot radius, dome base, travel angles), tip angle arithmetic, claw volume and mass, tensioner deflection and spring arithmetic, stretch limits, lock arithmetic, endurance arithmetic, mass sums, chain-link counts. **Wrong or overstated and now corrected here:** wall margin (0.47 not 0.66 mm), "dome slot" (swept volume), PETG dowel bearing, spring buildability, claw weight in the statics, stale a_c 28 in the wrist loads, lock arm (8.25 mm not 10), "diagonal" tipping and the 694 mm width (a corner-to-corner figure), leg mass, the elbow-lock "outside the ball" metric and a stubbed other-legs test in x8 (now fixed and re-run), the bush that is not in the CAD. **Not checked by either skeptic:** datasheets for the servos, spring catalogue availability, PETG data (the 19 and 44 MPa allowables come from an earlier repo review), pack and buck efficiency, the 4 kg and CG assumptions.

## Questions for Forest

Keep going on the chain version? Open fixes are the wrist insert, the tensioner housing, an elbow hub, a dome bracket, a vernier and a master link; or switch to the two-bar-set parallelogram (lighter, four layers, but also never detailed)? Must the closed ball roll or right itself? Is a mechanical lock acceptable, since it decides standing time? Accept the narrower stance (foot radius 197 mm vs the 231 mm design point)? True eighths vs the sketch scale? Hip yaw for walking?
