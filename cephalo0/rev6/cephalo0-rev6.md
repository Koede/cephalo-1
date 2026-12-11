# Cephalo-0 rev 6.1: arm and joint geometry with real mechanisms

Written 2026-12-06, second pass (rev 6.1) the same day.  Folder `/home/user/cephalo-1/cephalo0/rev6`.  Nothing outside this folder was edited.  Tags: [CAD] [calc] [repo] [datasheet] [web] [recall] [assumed] [sim].
Forest's rule (2026-12-05): every degree of freedom comes from a real constraint (pin, stop, cord, gear, linkage).  Nothing is posed by script.  In the MuJoCo runs a part moves only when an actuator or a load moves it, against real stops.

## Rev 6.1: second pass (read this first)

Rev 6.1 closes the failing CAD lines of the first rev 6 hand-over (stage 6), finds the cause of the coupler problem of S2, settles the coupler design, and adds the pose table.  The sections 0 to 11 below are the stage 6 note; every statement that 6.1 made wrong carries a line starting "6.1:".  What changed in files: `CHANGELOG.md`.  What the others must change: `changes_for_others.md`.  Tags: [CAD] [calc] [repo] [datasheet] [recall] [assumed] [sim].

### R0. Result in one page

1. **CAD: 158 of 160 lines pass** (stage 6: 140 of 154).  The 154 old lines: 152 pass.  The 6 new lines all pass.  The two that do not pass are explained and bounded in R1: the hull-method ring line of rotor A (780.2 mm3, a hull artefact: exact ring 0.0 mm3) and the OPEN notch of the A coupler lug slot (66.6 mm3, needs the snap cover decision).  The regression with the cants at zero gives **159 of 160** (only the OPEN notch; stage 6: 153 of 154) [CAD, `rev6_checks_out.txt`].
2. **The biggest problem I found is not in the list of 14 lines.**  The trimmed A root segment (segment 2) carried zero-thickness fins left by a boolean on coincident faces (the same cut is used for B segment 1, where no fin was measured).  They have no volume, so every overlap line passed, but they touched the B band: `min_gap` read 0.0 mm at 24 to 48 deg of relative rotor angle.  I fixed the geometry (`rev6_joints.seam_relief` now cuts with the cutter).  The brute-force rotation test then gives a true smallest gap of 3.00 mm (A blade to the B band) and 1.49 mm (B blade to the cap) [CAD].
3. **The rotor ring "collision" of 1138 mm3 was not real.**  The old line revolves the convex hull of the blade outline; the trimmed root is concave.  The exact ring (per-slice annuli of the solid) has 0.0 mm3 overlap and 2.89 mm (A) and 1.40 mm (B) clearance; an independent test that turns the blade through 360 deg in 1.5 deg steps has 0.0 mm3 at all 240 angles in both directions.  The old line stays in the check list and still fails (780.2 mm3 after the geometry fix).  Two coupler and bolt collisions were real and are fixed (A coupler plate moved to the -y side; B L0 bolt moved; A upstream bore).
4. **The S2 coupler problem was a model error.**  The coupler `connect` equality in `arm_gen.py` was 685 times softer in the slot model than in the model without the slot joint, and the slot limit was soft.  At a 13 N foot load the pin stretched 0.19 mm, which is 1.8 deg of leg angle whatever the play.  A one-arm static test against the analytic linkage shows it: stretch 0.194 mm and a residual error of 1.8 deg (stage 6 model) against 0.003 mm and 0.03 deg (6.1) [sim, `coupler/static_test_*_out.txt`].  With the model fixed, S2 passes with a real slot: lift 56.8 mm and feet 17.3 / 8.4 N at the design play of 0.02 mm (rigid coupler 57.7 mm, 14.4 / 11.3 N) [sim].
5. **Tolerated lost motion: 0.05 mm total** with rigid links (lift 56.2 mm, feet 19.2 / 6.5 N; 0.1 mm gives 21.7 / 4.0 N and fails the 5 to 20 N band).  The chain stiffness matters as much: at 0.02 mm of play the feet stay in the band only at **30 kN/mm or more** (20.0 / 5.7 N, on the edge); 10 kN/mm gives 21.4 / 4.4 N, 1 kN/mm a lift of 46.8 mm [sim, stiffness values assumed].  Two 5 x 3 mm aluminium plates with pins in bronze inserts are 31 kN/mm; steel 61 kN/mm; a pin bearing directly in the printed lug 4.4 kN/mm [calc].
6. **Coupler design settled: cone seat with Belleville stack, steel plates, pins in bronze inserts.**  Worst-case lost motion 0.020 mm [calc, assumed tolerances].  The flexure is rejected: an elastic element in the chain counts like lost motion (R2.4).
7. **A new finding from the fix: the B crank carries the body-hinge moment.**  With the stiff coupler, the B crank servo (enabled and holding, as `s3_deploy.py` leaves it) takes 2.3 N m (47 % of stall) at hover and the L0 bolts get 629 N instead of 1133 N; S3 fails the D7 L0 lines.  With the B crank switched off before the spin the L0 bolts carry 1158 N and S3 passes 28 of 29 [sim].  Firmware must switch the B crank off (or limit its torque) in propeller mode.
8. **Pose table:** `pose_table.json`, 4 arms x 4 poses.  The plant ends the A leg at -134.21 deg (CAD stop -134.515) and the B body hinge at -155.07 deg (CAD -156.0) under the stand-up load with 0.02 mm of play; at the as-printed 0.86 mm the A leg ends at -130.62 deg, which is the cosim D2 number (-130.6) [sim].  So D2 was the coupler model and the as-printed play, not the firmware table.
9. **Physics on the final model:** S1 15 of 15, S3 26 of 29 (28 of 29 with the B crank off), S6 3 of 3.  S3 D1 now passes (A exit hinge -63.36 deg for a target of -63.233; stage 6: -63.97, from the 0.3 mm of play: the first 6.1 pass with the stiff equality and 0.3 mm gave -63.96).  S2: see R2.

### R1. The 14 failing CAD lines

The table is in `CHANGELOG.md` with causes and fixes.  In short: lines 1, 2, 13 (B L0 insert and bolt against segment 1) closed by moving the L0 bolt (rho 24.0 -> 23.5 mm, 50 -> 56 deg) [CAD]; lines 3 to 8 (A deploy against body, 0.03 to 0.39 mm3) closed by rebuilding the swing pocket from the whole surface of every moving part (pocket volume A 3035 mm3, B 1674 mm3; stage 6: 2177 and 1105) [CAD]; line 10 (A coupler plate against the body, 75.5 mm3) closed by putting the plate and the lever pin on the -y side [CAD]; lines 11, 12 (A bolt L2, 7.77 mm3) closed by a clearance bore in segment 1 [CAD]; line 9 (rotor ring) not a collision (above); line 14 (notch) open.

Smallest clearances now [CAD, `rev6_ring_bruteforce_out.txt`, `rev6_ring.py`]:

| Pair | Exact ring | Brute force (1.5 deg steps) |
|---|---|---|
| rotor A blade against the B band, B arms, eye | 2.89 mm, overlap 0.0 | 3.00 mm (band), 4.05 mm (B arms), 0.0 mm3 |
| rotor B blade against the A arms, cap, eye | 1.40 mm, overlap 0.0 | 1.49 mm (cap), 8 mm or more (A arms), 0.0 mm3 |

The ring is smaller than the brute-force gap by 0.1 mm: it is the conservative one (the 0.05 mm opening removes slivers, the revolve has 192 segments).

Lines written or changed after a first result (labelled, not bent):

* **New lines, written after the first full rev 6 run:** the exact ring (overlap, clearance 1.0 mm) per rotor, and the two L0 insert lines (swept through 87 deg; stowed gap 0.3 mm).  The stage 6 hull line is unchanged and still reported.
* **The 0.05 mm opening in the ring slices** was chosen after a first prototype gave a false 534 mm3 overlap from zero-width spikes of the trimmed blade.  The brute-force test does not use it.
* **The B L1 rho 6.79** (stage 6) stays.
* **Model of record changed after the first S3 pass:** the first S3 pass of 6.1 ran on the 0.3 mm coupler model and gave D1 -63.96 deg.  I changed the default model to the design play of 0.02 mm and reran.  Both passes are in `phys6/out/` (`stage61_first_pass/`).

### R2. The coupler: cause, fix, design

**R2.1 Cause.**  The stage 6 model gave 24 N on each A foot and 1.5 N on each B foot at any play, and an offset of about 0.3 mm of A leg travel that did not shrink with the play.  In MuJoCo a soft constraint has a diagonal R = (1 - d) / d x (inverse mass).  The coupler `connect` had `solimp 0.99 0.999 0.0005` and the default `solref`, so in the slot model its regularisation R was 685 times larger than in the rigid model (the inverse mass of the constraint, estimated from `body_invweight0`, is much larger when the slide with its 0.3 kg armature is in the chain) and it stretched under the foot load.  The slot limit (`solimp 0.95 0.99`) was soft as well.  I did not look at the equality because the slot looked like the only compliance in the chain.

**R2.2 One-arm static test** (`coupler/static_test.py`).  One A arm in leg mode, root segments fixed, the crank held by a stiff position servo, a vertical force at the foot.  Analytic expectation: the exit hinge angle equals the kinematic solution of the crank-rocker, whatever the load; a lost motion s lets the load move the leg back by s / 2 / (dL/dtheta) at most, with dL/dtheta = 0.1140 mm/deg at the leg end [calc].  Crank, 150.83 -> -24.93 deg; crank a 12.130 mm, coupler b 50.696 mm.

| Total play (mm) | Foot load (N) | Expected (deg) | Stage 6 model (deg) | Rev 6.1 model (deg) | Stretch of the connect, stage 6 / 6.1 (mm) |
|---|---|---|---|---|---|
| 0 | 13 | 0 | 0.003 | 0.0002 | 0.0003 / 0.0000 |
| 0.02 | 13 | 0.088 | 1.992 | 0.116 | 0.194 / 0.003 |
| 0.1 | 13 | 0.439 | 2.322 | 0.465 | 0.194 / 0.003 |
| 0.3 | 13 | 1.316 | 3.137 | 1.323 | 0.193 / 0.003 |
| 0.3 | 40 | 1.316 | 4.176 | 1.384 | 0.294 / 0.009 |

The stage 6 model is off by the same 1.8 deg at every play with a slot joint; without the slot joint (play 0) the same equality stretches only 0.0003 mm, so the rigid case passed in stage 6 and every model with a slot failed.  The 6.1 model follows the analytic line to 0.03 deg at 13 N.

**R2.3 S2 stand-up against the lost motion** (`phys6/s2_play.py`, `coupler/coupler_lost_motion.png`, `coupler/coupler_analysis_out.txt`; criteria T1 to T4 fixed before the sweep was read: lift >= 50 mm, tilt <= 8 deg, every foot 5 to 20 N, crank <= 80 % of stall) [sim]:

| Lost motion (mm) | Lift (mm) | Feet A / B / A / B (N) | A leg end / B body hinge (deg) | T1 to T4 |
|---|---|---|---|---|
| 0 (rigid) | 57.7 | 14.4 / 11.3 / 14.6 / 11.3 | -134.33 / -155.50 | pass |
| 0.02 (design, cone seat) | 56.8 | 17.3 / 8.4 / 17.5 / 8.4 | -134.21 / -155.07 | pass |
| 0.05 | 56.2 | 19.2 / 6.5 / 19.3 / 6.6 | -134.07 / -154.72 | pass |
| 0.1 | 55.3 | 21.7 / 4.0 / 21.8 / 4.1 | -133.85 / -154.30 | fail (feet) |
| 0.3 | 53.3 | 25.2 / 0.4 / 25.3 / 0.7 | -132.97 / -154.44 | fail (feet) |
| 0.86 (as printed) | 47.8 | 24.4 / 0.4 / 25.1 / 1.7 | -130.62 / -156.10 | fail (lift, feet) |
| 0.02 + 30 kN/mm chain | 55.9 | 20.0 / 5.7 / 20.2 / 5.7 | -134.09 / -154.73 | fail by 0.2 N (edge) |
| 0.02 + 10 kN/mm chain | 54.9 | 21.4 / 4.4 / 21.5 / 4.4 | -133.79 / -154.16 | fail (feet) |
| 0.02 + 1 kN/mm chain | 46.8 | 23.4 / 2.4 / 23.5 / 2.4 | -130.24 / -150.82 | fail (lift, feet) |

Tilt peak 5.7 to 6.3 deg and A crank peak 3.6 to 3.8 N m (73 to 77 % of stall) in every row.  **Tolerated lost motion: 0.05 mm** with rigid links; with an elastic chain the sum of the play and the stretch at the coupler peak force (about 750 N) must stay under about 0.05 mm, which means 30 kN/mm or more.  The rigid case does not give the ideal 12.9 N on each foot (14.4 / 11.3 N): four feet are statically indeterminate, and the rigid model's foot heights differ by the legs' own geometry.  A foot-height error of 0.5 mm unloads two feet [assumed, 10 N per mm].

**R2.4 Design decision.**  Cone seat (half angle 15 deg) with a Belleville stack stays (`rev6_coupler.py`): the preload acts along the pin and takes the lost motion up without adding compliance along the coupler force.  A flexure replaces lost motion with elasticity of 1 to 10 kN/mm, and the sweep shows that this fails S2 the same way as 0.3 mm of play.  The chain needs steel plates (61 kN/mm) or aluminium plates of at least 5 x 3 mm each with bronze inserts (31 kN/mm); the lever pin may not bear directly in the printed lug (4.4 kN/mm).  [calc, E from recall, section assumed].

**R2.5 The B crank finding.**  Hover with the stiff coupler: B crank 475 per mille of stall (2.3 N m), L0 and L0n bolts 814 N at the maximum run and 629 N at hover, B body-hinge pin load 4833 N; stage 6 had 0.09 N m, 1132 N and 1084 N because the soft coupler leaked the load.  With `REV61_B_CRANK_OFF=1` the numbers are 1158 N and 1279 N and S3 passes 28 of 29 (D4 as written fails, as in stage 6 and rev 5).  A servo gear train will not hold 2.3 N m for long; the bolts must carry the moment.  This is an interface item for the firmware (switch off) and the electronics (torque limit).

### R3. The pose table

`pose_table.json`: arms 0 and 2 (A), 1 and 3 (B) x stowed, propeller, leg end, stance.  For each joint: CAD stop, the MuJoCo limit, the loaded angle from a rev 6.1 run, the difference, the lock-sense window and the servo goals (crank and winch, counts of 4096 per turn from the stowed home).  Stop compliance [sim]: MuJoCo joint-range limit, `solref 0.002 s` damping ratio 1, `solimp 0.99 0.995 0.0005` rad; the plant limit sits 0.1 deg beyond the CAD stop for swing hinges and 0.5 deg beyond the knuckle curl value; the B swing hinge stop penetrates 0.009 deg at 0.34 N m (38 N m per deg).  A real stop is stiffer.

| Arm, pose, joint | CAD (deg) | Loaded (deg) | Why they differ |
|---|---|---|---|
| A, stowed, exit hinge | 0 | -0.009 to -0.013 | detent seat and end faces (S6) |
| A, propeller, exit hinge | -63.233 | -63.36 / -63.35 | plant limit 0.1 deg beyond the CAD stop (-63.333) plus 0.03 deg of soft-limit penetration; stage 6 had -63.97 from the 0.3 mm of play (the 6.1 first pass with 0.3 mm gave -63.96) |
| A, leg end and stance, exit hinge | -134.515 | -134.21 | the leg is held by the crank toggle, not by a stop: crank position loop under 3.8 N m (-134.33 with rigid links), 0.12 deg from 0.02 mm of play (static test: 0.116) |
| B, propeller, swing hinge | -87.453 | -87.562 | plant limit -87.553 plus 0.009 deg of penetration |
| B, propeller, body hinge | 0 | -0.249 | held by L0, L0n; clearance and bolt play |
| B, leg end and stance, body hinge | -156.0 | -155.07 | toggle of the B crank-rocker under the foot load; lost motion and the crank position loop (-155.50 with rigid links) |
| any knuckle, propeller | -12.0 | -12.516 | the plant curl limit is -(12 + 0.5) = -12.5 deg; the cord pulls to the limit |
| any knuckle, stowed and leg | 0 | 0.003 | end faces |

**Cosim D2** (firmware leg ends -134 and -156 against plant -130.6 and -149.8 to -152.2) is explained: the cosim plant had the soft coupler equality and 0.3 mm of play.  The same A leg end (-130.62 deg) appears in 6.1 at the as-printed play of 0.86 mm.  At the design play the plant is within 0.31 deg (A) and 0.93 deg (B) of the CAD stops.  Lock-sense: a window of +-1.5 to +-2 deg around the loaded angle (rule in `rev6_pose_table.py`; [assumed]).  Sense the exit hinge angle, not the crank: near the toggle one degree of the hinge is 9.6 deg of crank (A) and 5.5 deg (B).

### R4. Regenerated outputs

`arms_deliver.py` (no longer needs `sim_results.json`), `rev6_patch_actuators.py`, `parts_spec.json`, `loads.json` (the A stance rows moved with the leg end and the canted segments), `actuators.json`, `arms_actuators.json`, `parts_list.csv`, the STL parts (`cephalo0_stl/`, `stl/`, `mjcf/parts/`), the MJCF (`mjcf/`, `phys6/mjcf/`), `mjcf/INTERFACE.md`.  Physics on the final model [sim, `phys6/out/*_p.json`]: S1 15 of 15; S3 26 of 29 (D4 as written; D7 L0 and L0n of the B body hinge for the reason in R2.5; with the B crank off 28 of 29); S6 3 of 3.  The S2 four-variant run (`s2_standup.py`) was not rerun; the sweep above replaces it.  Rotor inertia: A 0.0217 kg m2, B 0.0159 kg m2 per arm [CAD].

### R5. Unproven in 6.1

The ranked list is at the end of the note (section 11).

## 0. Result in one page (stage 6; 6.1 changes are in the Rev 6.1 section above)

1. **Blade incidence is solved by a canted exit hinge.**  The pin axis of the A exit hinge is turned 16.860 deg about the outward radial line.  The pin axis of the B swing hinge is turned -14.335 deg.  At the propeller stop every blade segment of both blades has 16.0 deg of incidence to the rotor plane, measured on the posed CAD frames (15.95 to 16.05 deg; the two root segments are 14.9 and 15.2 deg) [CAD, `rev6_incidence.py`].  Rev 5 CAD had 0 deg and gives no lift [sim].
2. **Lowest incidence that hovers with margin.**  Hover at 51.6 N needs 81 % of 3.6 N m at 14 deg, 76 % at 16 deg, 91 % at 12 deg [sim, blade-element, `phys6/out/inc_sweep.json`].  The 80 % line is at 14.5 deg [sim, interpolated].  I chose 16.0 deg: 2.74 N m per rotor at 1744 rpm (A) and 2045 rpm (B), 76 % of the ESC limit.  The flight study assumed 18 deg (1625 / 1878 rpm).  The rpm goes up 7 and 9 %.
3. **The biggest problem found.**  The first canted build stalled the B body hinge at -19 deg in the S2 stand-up: the retracted L1 bolt met the L0 insert.  A canted bolt axis drops 7.7 mm toward the root over 31 mm of lateral reach.  Fix: L1 goes to the other side of the arm (the -y face), where the tilt goes away from the root.  S2 then runs through (section 6).  Body2 has to mirror its L1 bolt and cam.
4. **(6.1: the S2 statement in this item is withdrawn, see R2.)  Zero-play coupler: designed, not proven.**  A cone seat (half angle 15 deg) with a Belleville stack takes the worst residual lost motion from 0.86 mm (as printed) to 0.020 mm [calc, assumed tolerances], at 5.2 USD per arm [assumed].  But the S2 stand-up only passes with a RIGID coupler in the model: lift 57.4 mm, feet 10.4 to 15.4 N.  With any slide joint in the coupler, even 0.001 mm of play, the model gives 49.8 mm and puts 24 N on each A foot and 1.7 N on each B foot.  The offset is about 0.3 mm of A leg travel that does not shrink with the play.  I did not find the cause.  It is either a model artifact or a real sensitivity of a four-point stance to a 0.5 mm foot-height error.  A bench test has to settle it.
5. **Stow detent and hold.**  Ball plungers in a conical dimple: A exit 0.30 N m, B body hinge 0.60 N m, B swing hinge 0.30 N m, knuckles 0.05 N m, release at 3 deg.  S1 passes 15 of 15 (without the detent 12 of 15).  The A crank takes 0.66 N m (13 % of stall) in the swing.
6. **Lock bolts and skin.**  The B and A bolt tails now end inside the inner skin (L2 +0.49 mm, L1 +0.29 mm, L0 +3.01 mm; rev 5 -0.76 and -1.25 mm).  The B body-hinge lock path is drawn and sized: Ø5 bolt, steel insert, 2.3 mm Al doubler, CFRP straps.  The A coupler-slot notch stays OPEN at 66.47 mm3 (rev 5: 66 to 68).
7. **CAD checks: 140 of 154 pass** (6.1: 158 of 160, see R0) (rev 5: 153 of 154).  The regression with the cants set to zero gives 153 of 154 (only the OPEN notch).  14 lines are listed as FAIL or OPEN with numbers in section 8.  Most are 0.03 to 17 mm3 contacts of the canted parts with each other or with body parts; the largest is the A rotor ring against the other rotor's arms (1138 mm3).
8. **Physics (6.1: S1 15 of 15, S3 26 of 29, S6 3 of 3 on the final model; S2 in R2):** S1 15 of 15, S2 lift 47.6 mm at the rev 5 play of 0.3 mm and 57.4 mm with a rigid coupler, S3 26 of 29 (D1 0.74 deg off, D4 tail knuckles as in rev 5).

## 1. What changed from rev 5

| Item | Rev 5 | Rev 6 |
|---|---|---|
| A exit hinge axis | straight (perpendicular to the arm) | canted +16.860 deg about the outward radial line [CAD] |
| B swing hinge axis | straight | canted -14.335 deg [CAD] |
| Propeller stop A / B | -60 / -84 deg | -63.233 / -87.453 deg [CAD] |
| A leg swing end | -134.0 deg | -134.515 deg (feet at the height of the B feet by bisection on the posed solids) [CAD] |
| Blade incidence | 0 deg (flight study 18 deg) | 16.0 deg at every blade segment [CAD] |
| Slot walls | straight | swing pocket: A 2177 mm3, B 1105 mm3 (body2 cuts it) [CAD] |
| B lock L1 | +y face | -y face, rho 6.79, length 15, tip y 24.5 [CAD] |
| A lock L2 | rho 10.5, length 18 | rho 11.0, length 16 [CAD] |
| B locks L0, L0n | Ø4, bore from y 40 | Ø5, steel insert Ø8, bore from y 38.5 [CAD] |
| Coupler pin joints | plain pin, 0.3 mm assumed play | cone seat plus Belleville stack, 0.020 mm worst case [calc] |
| Stow hold | servo power or jaw friction | ball-plunger detents [calc, sim] |
| Seam angles | 63.847 / 86.574 deg | the same (kept as the reference); the arm root is trimmed instead (A sphere R+8, B R+0.4) [CAD] |

## 2. Item 1: blade incidence

### 2.1 How much incidence

Hover trim for 5.26 kg (51.6 N), free air, plan polar [assumed], blade-element in MuJoCo on the deployed CAD pose [sim, `phys6/inc_sweep.py`].  Rows are fixed pitch on a horizontal chord, as in the flight study.

| Incidence | rpm A / B | Torque per rotor | % of 3.6 N m |
|---|---|---|---|
| 0 deg (rev 5 CAD) | no lift | 0.17 N m | no hover |
| 8 deg | 2969 / 3569 | 5.13 | 142 |
| 10 deg | 2472 / 2944 | 3.89 | 108 |
| 12 deg | 2144 / 2538 | 3.26 | 91 |
| 14 deg | 1916 / 2256 | 2.93 | 81 |
| **16 deg** | **1744 / 2045** | **2.74** | **76** |
| 18 deg (flight study) | 1605 / 1880 | 2.64 | 73 |
| CAD frames of rev 6 (chord from the segment axis) | 1744 / 2045 | 2.74 | 76 |

The last row is the same as 16 deg.  So the CAD frames really carry 16 deg.  The 80 % line is at 14.5 deg.  I took 16 deg for three reasons: the root segments sit 1 deg low, the bore play of a printed hinge is 2 to 3 deg [recall, physics report item 8], and 14.5 deg leaves nothing for either.

### 2.2 Candidates

Only (a) was built and run.  The others are estimates and say so.

| | (a) canted exit hinge (BUILT) | (b) roll hinge plus pitch stop | (c) wedge or twisted block | (d) other: ramp on a straight stop |
|---|---|---|---|---|
| Angle | cant A +16.860, B -14.335 deg gives 16.0 deg [CAD] | roll 16 deg about the blade axis [assumed] | wedge 16 deg [assumed] | ramp gives only the bore play, 2 to 3 deg [recall] |
| Slot sweep, clearance | the segment slides 3.5 to 4 mm sideways in the swing; pocket A 2177 mm3, B 1105 mm3, depth 4.5 mm past the wall, 0.4 mm clearance [CAD] | the roll happens outside the slot; no pocket [calc] | none, but the stowed arm is not flat (below) | none |
| Flush stow | yes: stowed shape is the rev 5 shape; S1 U1 radius 150.02 mm without the ears (limit 150.15) [sim] | yes if the roll hinge is outboard of the exit hinge | **no**: a 16 deg twist of an 80 mm chord lifts each edge 11 mm [calc, 40 sin 16] | yes |
| Leg-mode effect | A feet move 38 mm sideways; leg end -134.515 deg [CAD]; the stand-up still works (S2) | the roll hinge needs its own lock in leg mode | the leg twists too | none |
| Pin load at hover | A j2 1310 N, B j1 1255 N at 1625 / 1878 rpm (hand 1245, 1229 N, +5 and +2 %) [sim, S3 D7] | extra pin carries the whole 1.42 N m: about 95 N at a 15 mm stop lever [calc] | none (rigid) | none |
| Hinge moment | 1.42 N m per blade [repo flight study]; about the canted axis cos(cant): 1.36 N m (A), 1.38 N m (B); the rest goes into the lug faces [calc] | 1.42 N m on the roll stop | carried by the wedge | n/a |
| Lock load | L2 and L1 as rev 5 (B L0 931 N each at 1625 rpm in S3) [sim] | one more lock for the roll | none | n/a |
| Park angles | exit stops A -63.233, B -87.453 deg; rotor index unchanged; park in S6 within 0.3 deg [sim] | as (a) | as rev 5 | as rev 5 |
| Rotor inertia, one arm | A 0.02170 kg m2 (rev 5 0.02185), B 0.01586 (0.01598): -0.7 % [CAD, `rev6_inertia.py`; PETG 1.27 g/cm3 solid, upper bound] | + roll hinge, about +10 g [assumed] | + wedge, about +6 g [assumed] | none |
| Look | blades pitched like a propeller, root swept: blade axis +7.3 deg (A) and -12 deg (B) in the rotor plane; the A feet sit 38 mm off the arm line [CAD] | similar | bulky wedge | flat paddle |
| Verdict | **chosen**: no new part, no new joint; the incidence is a property of the pin axis | needs a drive for the roll (aero and centrifugal twist on a flat blade are unstable); not credible without an extra actuator [assumed] | not flush: breaks the ball | cannot reach 14 deg |

The canted exit hinge is a credible mechanism.  The costs are a swing pocket in the slot walls (body2 cuts it) and the loss of the symmetry of the stowed arm about the slot.

### 2.3 Geometry of the canted hinge

* The pin axis is the stowed y axis rotated by the cant about the outward radial line through the hinge.  The same rotation turns the barrels, pins, bushes, lever pin, coupler plane, lock bores, bolts and the cord drum [CAD, `rev6_joints.cant_T`].  Nothing else about the stowed arm changes.
* The cant is found from the kinematics of the stowed frame, not from the solid: `rev6_design.py` bisects the cant until the posed blade chord has the target incidence.  Result in `rev6_config.json`.
* Pictures: `figures/rev6_fig_exit_hinge_sections.png` (sections at y = 0, the coupler plane and the lock plane for ball, propeller swing and leg), `figures/rev6_fig_incidence.png` (deployed blades and incidence along the span), `figures/rev6_fig_leg_cycle.png`, `figures/rev6_fig_propeller_cycle.png`.

### 2.4 Measured incidence (CAD frames, propeller pose)

The chord is the lateral axis of each posed segment frame.  Incidence is its angle to the rotor plane [CAD, `rev6_incidence.json`].

| Group | Segments | Incidence |
|---|---|---|
| A (blade of 8 segments, 2 to 9) | 2 | 14.86 deg (hinge root) |
| | 3 to 9 | 15.95 to 16.03 deg |
| B (blade of 6 segments, 1 to 6) | 1 | 15.21 deg (hinge root) |
| | 2 to 6 | 15.97 to 16.05 deg |

The blade is rigid between the knuckles, so the 16 deg holds along the span.  The knuckles open 12 deg each about straight pins and do not twist it.  In the propeller pose the blade axes sit +7.3 deg (A) and -12 deg (B) off the radial in the rotor plane, and the two rotor planes are about 38 mm thick [CAD].  The blade-element model uses `hypot(x, y)` for the radii and the segment axis for the chord (`aero_mj.true_frames`).

### 2.5 Swing pocket and flush stow

A canted segment moves sideways as it swings.  The outer corner of the exit segment reaches about 4 mm past the arm's own width.  I take the slot wall at |y| = 41.5 mm: half arm width 40 plus the body2 slot gap of 1.5 mm [repo body2 `SLOT_GAP`; assumed to apply sideways].  If the real wall is further out the pocket is smaller.  `rev6_features.swing_pocket(g)` is the swept volume of every part of the arm outside |y| = 40 mm and inside the sphere, over all three joint orders for ball to propeller and ball to leg, in 3 deg steps, as a height map of 1 mm cells with 0.4 mm clearance [CAD].

| Group | Side | Volume | Depth past the wall | Extent in the stowed frame |
|---|---|---|---|---|
| A | -y wall | 2177 mm3 | to |y| 46.0 mm | x 80 to 146, z -93 to 120 |
| B | +y wall | 1105 mm3 | to |y| 45.5 mm | x 75 to 146, z -37 to 123 |

The pocket is a stepped envelope (0.25 mm depth steps).  It is conservative.  With the pocket cut, the deploy checks fall from large overlaps to 0.03 to 0.39 mm3 slivers (section 8).

## 3. Item 2: zero-play coupler

### 3.1 Clearance budget

Diametral clearance summed along the coupler chain: crank pin, coupler, lever pin, and the A slot.  Tolerances are assumed (ISO 286 from memory, FDM hole oversize assumed) [assumed, `rev6_coupler.py`].

| Build | Worst | Mean | 95 % | Best |
|---|---|---|---|---|
| as printed (rev 5 assumption) | 0.860 mm | 0.480 | 0.720 | 0.100 |
| reamed H7 holes, h6 dowels | 0.064 | 0.032 | 0.047 | 0.000 |
| **reamed + cone seats + Belleville (chosen)** | **0.020** | 0.010 | 0.017 | 0.000 |
| split-eye flexure clamp | 0.032 | 0.016 | 0.025 | 0.000 |

The rev 5 physics used 0.3 mm total.  With four printed pin joints in the chain that number was on the optimistic side (mean 0.48 mm).

### 3.2 The chosen joint

* Cone seat, half angle 15 deg (tan 0.268 > friction 0.15 [recall], so it does NOT lock: the pin still turns).  A radial tolerance of +-0.03 mm moves the pin axially by +-0.11 mm; the spring works over that stroke [calc].
* A: preload 30 N, normal force on the cones 116 N, friction torque 33 N mm per joint, both joints 66 N mm = 1.3 % of the crank stall.  Belleville stack 4 in series, De 8, Di 3.2, t 0.2, h0 0.35 (DIN 2093 A class, Almen and Laszlo formula): 0.246 mm of stack travel, 30.2 N, 92 N/mm [calc].
* B: preload 45 N, friction torque 99 N mm = 2.0 % of stall; same discs, 0.436 mm of travel, 45.1 N [calc].
* The cone stays seated all round up to a radial load of 2 F tan(alpha): 16 N (A) and 24 N (B).  The stand-up peaks are 375 N and 1279 N.  Beyond 16 or 24 N the pin leans on its loaded side; that is elastic (0.002 mm and 0.006 mm at 200 kN/mm [assumed]), not lost motion [calc].
* Remaining lost motion: worst 0.020 mm, 95 % 0.017 mm, wear is taken up by the spring.
* Cost: 1.5 g per arm (6 g for four), about 5.2 USD per arm (21 USD for four), six extra parts per arm, one reaming setup [assumed].

### 3.3 S2 stand-up with the lost motion varied

**6.1: this table and the text under it are the stage 6 result and are withdrawn.  The offset that did not shrink with the play was the soft coupler equality of the model (R2.1).  The sweep of 6.1 is in R2.3.**

S2: the robot lifts 5.26 kg from the floor on four legs.  Pass lines were written before the first run (`phys6/s2_standup.py`): lift >= 50 mm, tilt < 8 deg, crank < 3.9 N m, winch < 235 N.  `s2_play.py` adds **P10: every foot between 5 and 20 N** (ideal 12.9 N).  The band I state for the rigid coupler is 10.4 to 15.4 N.  Rev 5 gave 10.6 to 15.2 N [repo].  All runs: friction 0.6, detent set dA, final rev 6 model, `phys6/out/s2_play_flip.log` [sim].

| Lost motion (total, mm) | Lift (mm) | Feet A, B, A, B (N) | Crank peak (N m) | Coupler peak (N) | P1 lift >= 50 | P10 feet 5 to 20 N |
|---|---|---|---|---|---|---|
| 0.3 (rev 5 model) | 47.6 | 24.5 / 1.0 / 24.9 / 1.3 | 3.62 | 640 | FAIL | FAIL |
| 0.1 | 49.3 | 24.2 / 1.4 / 24.3 / 1.7 | 3.68 | 674 | FAIL | FAIL |
| 0.05 | 49.8 | 24.2 / 1.5 / 24.3 / 1.6 | 3.74 | 678 | FAIL | FAIL |
| 0.02 (chosen build, worst case) | 49.6 | 24.0 / 1.7 / 24.1 / 1.8 | 3.71 | 682 | FAIL (0.4 mm short) | FAIL |
| 0.02, stiffer slot limit (3 kg, 0.4 ms) | 50.4 | 24.1 / 1.6 / 24.2 / 1.7 | 3.74 | 696 | pass | FAIL |
| 0.005 and 0.001 (L1 contact off, early model) | 49.8 | 24.0 / 1.7 / 24.1 / 1.8 | 3.7 | 685 | FAIL | FAIL |
| **0 (rigid coupler)** | **57.4** | **15.3 / 10.4 / 15.4 / 10.5** | 3.82 | 1363 | pass | pass |

What this says, in plain words:

1. A rigid coupler passes S2.  Lift is 57.4 mm.  All four feet carry 10.4 to 15.4 N.
2. Every model with a slide joint in the coupler fails the foot-sharing line, and the lift is 47.6 to 50.4 mm.  The result does not move between 0.001 and 0.05 mm.
3. The linkage kinematics say that 0.02 mm of lost motion lets the A leg fall back by only 0.18 deg (dL/dtheta is 0.114 mm/deg at the end, 12 deg past the toggle) and 0.3 mm by 2.6 deg [calc, `rev6_coupler.py` section 4].  The sim moves the A leg 2.7 deg at 0.02 mm (-131.6 against -134.3 deg rigid) and 3.7 deg at 0.3 mm.  So the sim carries an extra offset of about 0.3 mm of coupler length that does not shrink with the play.  I did not trace it.  The 10-times heavier slot armature and a stiffer limit moved it by only 0.8 mm of lift.
4. A four-point stance is statically indeterminate.  A foot-height error of 0.5 mm (about 10 N per mm of leg stiffness [assumed]) is enough to unload two feet.  So even a true 0.02 mm may be too much, and the printed legs will bend.  The band of 10.4 to 15.4 N applies only to the rigid case.
5. **I cannot say that the chosen coupler meets S2.**  The design is sized (3.2).  The proof needs a bench test of the printed, reamed, cone-seated coupler: free play under 0.02 mm, and the foot-height spread of the four legs on a flat plate.

The S2 numbers above were run with the L1 fix of section 6 (L1 on the -y face).

## 4. Item 3: stow detent and body-hinge hold

A spring ball plunger in the lug cheek (axis parallel to the pin) bears on a conical dimple in the facing barrel face.  Flank 45 deg, friction 0.15 [assumed].  In MuJoCo it is a passive joint torque: ramps to the hold torque over a seat half width of 0.3 deg and falls to zero at 3 deg (`phys6/plant.py`, `DETENTS`).  The real dimple gives a constant torque on the ramp, which holds at least as well [calc].

| Set | A exit | B body hinge | B swing | Knuckles | S1 result (15 checks) |
|---|---|---|---|---|---|
| none | 0 | 0 | 0 | 0 | 12 pass: U1 hold (0.199 deg, radius 150.44 mm), S1a y90 drop, S1b x90 lock failure fail |
| dD exits only | 0.30 | 0.60 | 0.30 | 0 | 14 pass: S1a y90 drop fails (end 1.12 deg) |
| dC half | 0.15 | 0.30 | 0.15 | 0.02 | 14 pass: U1 radius 150.22 mm fails |
| **dA chosen** | **0.30** | **0.60** | **0.30** | **0.05** | **15 of 15** |
| dB strong | 0.80 | 1.50 | 0.80 | 0.10 | 15 of 15 |

Torques in N m [sim, `rev6_detent.py`].  I took dA, the weakest set that passes.

Hardware [calc, `rev6_detent.py`]:

| Joint | Hold torque | Radius | Plungers | Spring force each | Dimple depth |
|---|---|---|---|---|---|
| A exit hinge | 0.30 N m | 11 mm | 2 | 10.1 N | 0.58 mm |
| B body hinge | 0.60 N m | 20 mm | 2 | 11.1 N | 1.05 mm |
| B swing hinge | 0.30 N m | 8 mm | 2 | 13.9 N | 0.42 mm |
| knuckle seat | 0.05 N m | 7 mm | 1 | 5.3 N | 0.37 mm |

Ø3 ball plungers (M5) give 10 to 20 N, Ø2 plungers 3 to 6 N [recall].  The knuckle seat at 5.3 N is at the top of a Ø2 plunger.  The fallback is a 0.5 mm printed ramp with the rev 5 tail spring.

Checks with the final model (chosen set) [sim]:

* **S1** (`phys6/s1_stow.py`): 15 of 15 pass.  Stowed hold: max joint error 0.015 deg, radius 150.02 mm without the B root hinge ears (limit 150.15; **margin 0.13 mm**).  Drops of 20 mm, belly, x90 and y90, with bolts in, with the lock failed (L2 or L1 out, L0 and L0n out) and with a roll shock of 3 rad/s: all pass, worst end error 0.27 deg, worst peak 11.4 deg.  Servos switched off for 3 s: joints stay within 0.1 deg.
* **Release by the servos**: A swing crank peak 0.66 N m (13 % of the 4.9 N m STS3250 stall; 0.37 N m without the detent), winch 33 N (limit 80 N) [sim, S3 D2].  S2 crank peak 3.62 N m with the detent against 3.9 N m allowed, winch 32 N against 235 N [sim].  
* **S6 return** (`s3_deploy.py return`): 3 of 3 pass [sim, `phys6/out/s6_final.log`]: R0 brake from 2060 rpm in 1.12 s with 19.2 / 20.9 A regen on the bus; R1 both pins in after 3.1 s, rotor index error A -0.26 deg and B 0.06 deg (limit 0.6); R2 all arms back to stowed within 0.02 deg, all bolts in, radius 150.02 mm without the B root ears (limit 150.15).  Event note: after 12 s of cord reel-in the knuckles were not all within 1 deg of stowed and the A exit hinge was at -64.5 deg; the later stow steps finish the job.

## 5. Item 4: lock bolts, skin, load path

### 5.1 Bolt tails through the inner skin

Retracted tails against the inner skin at r 148.8 mm, measured on the solids [CAD, `rev6_lockpath.py`]:

| Bolt | Rev 5 | Rev 6 | Change |
|---|---|---|---|
| A L2 | -0.76 mm (stood past the skin) | **+0.49 mm** inside | rho 10.5 to 11.0, length 18 to 16 |
| B L1 | -1.25 mm | **+0.29 mm** inside | rho 6.2 to 6.79, length 18 to 15, now on the -y face |
| B L0 / L0n | not stated | +3.01 mm | Ø5, length 14, stroke 9 |

L1 side effect: the extended L1 tail ends at y 39.5, 0.5 mm inside the arm face.  The body drive has to pull the bolt from its retracted position.  The engaged depth in the segment bore is 6 mm for L2 (bore y 34 to 40) and 7.4 mm for L1 (bore y 23.9 to 31.9) [CAD, `phys6/arm_gen.py` `RF_LOCK_Y`].

### 5.2 B body-hinge lock load path

Two bolts, one per side of the arm, lever 24 mm about the hinge pin.  Task moment 41 to 53 N m gives 854 to 1104 N per bolt [calc].  Rev 5 MuJoCo hover: 877 N per bolt = 42.1 N m [sim].  Hand numbers 1047 / 807 N at 1805 rpm and 1369 / 1050 N at 2060 rpm [repo].

Path drawn: **bolt Ø5 17-4 PH H1025 (yield 1000 MPa [recall]) -> steel insert Ø8 x 6.5 in the printed root segment (y 32 to 38.5, Ø8.6 counterbore for the bush nose) -> body bush, nose to y 38.5 -> 2.3 mm Al doubler on the band wall (r 124 to 148.4, +-9 deg about the bolt) -> four 6 x 3 mm UD CFRP straps to the hub bar.**

| Case | Bolt force | Bending (MPa) | Shear | Von Mises | Safety to yield | Bolt on insert | Insert OD on printed lug | Bush on Al doubler |
|---|---|---|---|---|---|---|---|---|
| hover, MuJoCo | 877 N | 232 | 45 | 245 | 4.08 | 27 MPa | 16.9 MPa (SF 2.67 on 45 MPa [assumed]) | 48 MPa (SF 8.4) |
| task upper moment 53 N m | 1104 N | 292 | 56 | 308 | 3.24 | 34 | 21.2 (SF 2.12) | 60 (SF 6.7) |
| hand 1805 rpm | 1047 N | 277 | 53 | 292 | 3.42 | 32 | 20.1 (SF 2.23) | 57 (SF 7.0) |
| hand 2060 rpm | 1369 N | 363 | 70 | 382 | 2.62 | 42 | 26.3 (SF **1.71**) | 74 (SF 5.4) |

* Bending lever: 3.25 mm (load at the middle of the insert length).  The rev 5 bolt (Ø4, free length 4.3 mm) would see 937 MPa at 1369 N.  Ø4 with the bore from y 38.5: 545 MPa.  Ø5 with the bore from y 38.5 (this rev): 363 MPa [calc].
* The skin cannot be the path.  A spherical shell has a point stiffness of 50 N/mm [calc, E 2100 MPa recall]: 1232 N moves it 24 mm.  The bush on 1.2 mm of PETG alone sees 91 to 143 MPa and cannot carry it.
* Doubler bond: 1.87 MPa at 1369 N on 731 mm2 (lap shear 2 to 4 MPa [recall]): secondary, not the path.  Four M2 A2-70 screws through doubler and wall carry 342 N each in shear (165 MPa, SF 1.6): they clamp the doubler, the bush bears on it.
* CFRP strap: 68 MPa tension (SF 15), epoxy lap 40 x 6 mm 5.1 MPa (SF 2.9), screwed end 103 MPa bearing on 3 mm CFRP (SF 2.9) [calc, recall strengths].
* Net force on the band wall: 2 x F = 1754 N at hover, 2738 N at 2060 rpm; moment 42.1 to 65.7 N m about the hinge pin.
* **Drawn in the rev 6 CAD:** the Ø5 bolts, the steel inserts, the counterbore, the body bore from y 38.5.  **Not drawn (body2 owns them):** the Al doubler, the straps, the lock housing.  No FEA, no wall test.  The weak point is the insert on printed PETG at 2060 rpm (SF 1.71 on an assumed 45 MPa).

### 5.3 The OPEN A coupler-slot notch (66.47 mm3), restated

Rev 5: 66 to 68 mm3.  Rev 6: **66.47 mm3**, unchanged by the canting.  What it is: the coupler lug slot in A segment 2 breaks through the outer skin where the coupler enters from the skin side late in the leg swing.  The opening is a window of about 7 x 8 mm (x 113.8 to 120.9, y 25.5 to 33.7, z -92.1 to -81.8 in the stowed frame), wall 0.00 mm at r 150.00 mm [CAD].  A flush hinge cannot be driven through 135 deg from the body without it.  Options, none built:

1. Accept the window and close it with a printed snap cover (a 7 x 8 mm patch, flush to the sphere).  Cheapest.  Visible as a seam.
2. Make the coupler enter from the palm side.  Changes the linkage and the lug; the A leg would need a new solution (not tried).
3. Move the lug slot 1.2 mm inward; costs 1.2 mm of lever and the toggle margin (not tried).

I recommend 1.  It is a look change, so it is a decision for Forest.

## 6. The L1 stall in S2, and the fix

First rev 6 S2 run: B arms stuck at -19.6 deg, body tipped to 67 deg, crank at stall [sim].  The contact was `boltg_L1` against `jaw_L0_0` in segment 0 at a body-hinge angle of -19.1 deg, 205 N.  With the L1 contact switched off S2 ran through (47.6 mm), so L1 was the cause.  Rev 5 had no such contact [sim, rev 5 diag].

Geometry [CAD, physics frame].  The B L1 bolt axis is parallel to the canted swing-hinge pin, so it tilts 14 deg toward the root as it goes out.  At lateral 31 mm it sits 7.7 mm nearer the root than a straight bolt.  That puts it 24.6 mm from the body-hinge pin, on the 24.0 mm arc that the L0 insert sweeps (insert Ø8, bolt Ø4).  The retracted L1 tip is at y 32.5, and the L0 insert covers y 32 to 38.5.  Rev 5 had it 32.2 mm from the pin: clear.

Options:

1. **L1 on the other side of the arm (-y).**  The tilt then takes the bolt away from the root (39.9 mm from the pin).  **Built.**  S2 then runs as the L1-off case.  All 154 CAD checks give the same result as before the flip.  Costs nothing; body2 must mirror its L1 bore and cam.
2. Move L0 and L0n to rho 20 mm: clear, but the lock load goes up by 20 % (24/20) and the insert moves.  Not built.
3. Retract L1 to y 40.5 (stroke 16 mm): the tail goes through the skin.  No.

Cam: L1 also stays retracted from 70 deg to 180 deg of selector angle (rev 5 sent it back in at 170 deg).  That is in `phys6/plant.py` and in `changes_for_others.md`.

## 7. Physics checks, all on the final model

Scripts: `phys6/s1_stow.py`, `s2_standup.py`, `s2_play.py`, `s3_deploy.py`.  Chosen detent set dA.  Pass lines are those written before the first run (see each script).  Lines changed after a result are labelled.

* **S1 stow and drops:** 15 of 15 (section 4).
* **S2 stand-up (sync variant, 0.3 mm play, friction 0.6):** lift 47.6 mm (needs 50: FAIL, as in rev 5), tilt 6.0 deg, crank 3.62 N m, winch 32 N, coupler pin 640 N, sag 0.05 mm, sit-down passes.  With a rigid coupler: 57.4 mm.  Section 3.3 has the sweep.  The B-lead variants (`phys6/out/s2_flip.log`) lift 47.6 mm with tilt 1.7 to 1.8 deg; A-first tips to 85 deg.  P4 (foot slip below 30 mm, written before the first run) fails in every variant (74 to 299 mm); P4r, written after the run, passes (below the leg travel of 130 mm).
* **S3 propeller deploy and hover, 26 of 29 pass:**
  * D1 FAIL: the A exit hinge reaches -63.97 deg by the crank, and the target is the rev 6 stop -63.233 +-0.5 deg.  It is 0.74 deg past.  (The label said -60 because I did not change it before the run; the test itself compares with `NOM_A2`, the rev 6 stop.  I corrected the label text only.)  Cause: bore play of 2 to 3 deg [recall].
  * D2 pass: crank 0.66 N m, winch 33 N.
  * D3 pass: 12.6 deg at 200 rpm with the cord taut.
  * D4 FAIL (as written): driven joints reach their stops, the tail knuckles stay closed at 200 rpm (as in rev 5); D4r and D4t pass: the knuckles open by 1658 rpm and every blade joint is within 1 deg of its stop at hover (worst -0.06 deg).
  * D5, D6, D7, D8 pass.  D7 pin loads at hover against the hand numbers: A j2 1310 N (+5 %), B j1 1255 N (+2 %), B body-hinge bolt 931 N each against 1133 / 873 N (within 30 %).  D8 reads thrust minus weight -7.9 N on the stand (59.7 N against 51.6 N): see the note under unproven.
* **S6 return:** 3 of 3 pass [sim, `phys6/out/s6_final.log`]: R0 brake from 2060 rpm in 1.12 s with 19.2 / 20.9 A regen on the bus; R1 both pins in after 3.1 s, rotor index error A -0.26 deg and B 0.06 deg (limit 0.6); R2 all arms back to stowed within 0.02 deg, all bolts in, radius 150.02 mm without the B root ears (limit 150.15).  Event note: after 12 s of cord reel-in the knuckles were not all within 1 deg of stowed and the A exit hinge was at -64.5 deg; the later stow steps finish the job.

## 8. CAD checks (`rev6_checks.py`, all rev 5 checks rerun plus new ones)

**6.1: this section is the stage 6 result (140 of 154).  The 6.1 result is 158 of 160 (R0, R1, `CHANGELOG.md`); with the cants at zero 159 of 160.**

**140 of 154 checks pass** (`rev6_checks_out.txt`, 3 min 13 s).  Rev 5: 153 of 154.  With the cants set to zero (`REV6_CANT=0,0`) the same script gives **153 of 154**: only the OPEN notch (65.6 mm3) fails.  So every line below except the notch comes from the canting.

Failed or OPEN, with numbers (14 lines: 13 FAIL, 1 OPEN):

| # | Check | Value | Comment |
|---|---|---|---|
| 1 | B: pins and bushes against segments (they sit in bores) | 16.948 mm3 | cause not traced; zero at cant 0 (regression), so it comes from the canted pin cluster |
| 2 | B: pins, bushes, lever pin, stop insert in their bores | 16.948 mm3 | same as 1 |
| 3 to 5 | deploy A ball to propeller (all together, root first, tip first): arm and hardware against body or eye | 0.029, 0.389, 0.029 mm3 | slivers after the pocket |
| 6 to 8 | deploy A ball to leg (3 orders) | 0.047 mm3 each | slivers |
| 9 | rotor A: swept ring against fixed body, other rotor, its arms | 1138.094 mm3 | the raised A root corner against the B root hinge ears; needs the body engineer |
| 10 | A: coupler plate swept over the whole leg swing against body parts | 75.511 mm3 | canted coupler plate; cause not traced; zero at cant 0 (regression) |
| 11, 12 | A: bolt L2 extended in ball and in propeller mode, against every segment | 7.767 mm3 each | not traced; zero at cant 0 (regression), so the canted bolt and the canted bore do not coincide at one place |
| 13 | B: bolt L0 extended in ball mode, against every segment | 0.6 mm3 | not traced; zero at cant 0 (regression) |
| 14 | OPEN: A coupler lug slot in segment 2 breaks through the skin | 66.474 mm3 | section 5.3 |

One more line failed in the first full run: B lock bores, wall to the edge of the lug barrel, 0.999 mm against the limit of 1.0 mm.  It also failed at cant zero.  I changed the B L1 rho from 6.80 to 6.79 mm; the wall is now 1.009 mm.  This is a design value change; the limit is untouched.  The S1, S2 and S3 runs used rho 6.80; the 0.01 mm shift is far below what they resolve.

## 9. Model fidelity

* The CAD is the manifold3d solid; the checks are volume overlaps in mm3 with a 0.05 mm3 tolerance in places (see `rev6_checks.py`).  The stepped pocket is an envelope, not a machined shape.
* MuJoCo model: hinge axes on the CAD pins; knuckle and exit stops from the CAD; cord as one spatial tendon per arm with wrap drums at the lever radius; coupler as a crank-rocker with a connect equality and a slide "slot" for lost motion; bolts as slide joints with capsule contact on jaw boxes; the detent as a passive joint torque; the aero as a blade-element per segment on the plan polar [assumed].  Time step 0.2 ms.
* 6.1: the 0.3 mm offset of the slot model was the soft coupler equality (R2.1), fixed.  The one-arm static test follows the analytic linkage to 0.03 deg at 13 N.  S2 is now usable for lost motion down to 0.001 mm; the elastic cases use assumed stiffness values, and a 100 kN/mm slide is numerically unstable in this model.  The equality is as stiff as MuJoCo allows (impedance 0.9999): the model has no compliance of its own in the coupler any more, so all elasticity in S2 is the explicit `cstretch` joint.
* 6.1: stops are MuJoCo soft limits (R3); a steel pad is stiffer.  The servo is a position loop with a DC motor; the gear train has no friction or backlash that would hold a load unpowered, so the B crank result of R2.5 is a model result that needs a bench check.
* Hinge pins have bore play in the physics model of 2 to 3 deg at the A exit hinge [recall, from physics].  The incidence in flight will carry that.
* Ground effect is on in S3 (stand) and off in the hover trim.  They disagree by 8 N at the flight-study rpm.  Not resolved.
* Not modelled: print warp, layer anisotropy, wear of the cone seats and dimples, temperature, cord stretch under load beyond the tendon stiffness.

## 10. How to run, and what was regenerated

See `README.md`.  Every script is under 5 minutes.  6.1 regenerated `arms_deliver.py` output (`actuators.json`, `arms_actuators.json`, `parts_spec.json`, `parts_list.csv`), `loads.json`, `cad_out.txt`, `tendon_check.json`, the STL, the MJCF and the checks; the rev 6 text fields of the actuator table are put back by `rev6_patch_actuators.py`.  `arms_sim.py` (the straight-axis single-arm model) is not run for rev 6.  Leg shape is the 12 deg curl without palm relief and the steering is the moving-mass pack, as pending with Forest; the arm geometry here assumes both.

## 11. Untested hardware / unproven

Ranked, most important first.

1. **Coupler chain: free play and axial stiffness on the real print.**  The sim says the chain must have a lost motion plus stretch of about 0.05 mm or less, which means free play under 0.02 mm and an axial stiffness of 30 kN/mm or more (R2.3).  The design (cone seat, Belleville stack, steel plates, bronze inserts) is sized, not built.  Bench test: print, ream, cone-seat; dial gauge at the leg tip for free play; pull the coupler with 750 N and measure the stretch; stand the leg on a plate and measure the four-foot height spread (0.5 mm unloads two feet [assumed]).
2. **B crank in propeller mode.**  The sim shows the crank servo carrying 2.3 N m of the body-hinge moment when it stays enabled, and the bolts sharing the rest (R2.5).  Whether a real STS3250 unpowered holds, slips or breaks at that torque is not known.  The firmware has to switch it off or limit it; not tested on hardware or with a gear model.
3. **Body3 mirrors L1, moves the A plate and slot to -y, moves the B L0 bolt, cuts the larger pocket (A 3035, B 1674 mm3 of wall) and builds the load path.**  Nothing of the body is changed here.  The pocket has no stiffness check; the Al doubler and straps are untested.
4. **Printed hinge bore play.**  A 2 to 3 deg bore play on the canted hinge goes straight into the incidence (16 +- 2 deg).  Hover torque at 14 deg is 81 % of the ESC limit.  A ream or a bush in the bore is needed; I assumed a bush.
5. **Loaded angles and lock-sense windows are those of MuJoCo soft stops.**  The window rule is mine (R3, `rev6_pose_table.py`).  The leg end row is read from the stand-up (no run without ground contact), and the knuckle rows in the leg and stance poses have the CAD and limit values only.  A steel pad stop is stiffer than the plant stop.
6. **Hover rpm 7 to 9 % above the flight study.**  The flight2 trim must be rerun with the CAD frames.  S3's stand thrust is 8 N above the weight at the old rpm; the cause (ground effect or the polar) is not isolated.
7. **Detent plungers.**  Ø3 ball at 10 to 14 N is at the top of the stock range; the knuckle 5 N seat needs a different part; dimple wear; friction 0.15 is assumed.
8. **Insert on printed PETG**: SF 1.71 at 2060 rpm on an assumed 45 MPa.  Print-direction test needed.
9. **CAD check lines that do not pass.**  The hull-method ring line of rotor A (780.2 mm3) fails by construction (hull of a concave outline); the check owner has to accept the exact-ring and brute-force lines instead.  The A coupler notch is OPEN (66.6 mm3, a 7 x 8 mm window; decision with Forest).  Zero-thickness fins were found and removed on the A root segment; other trimmed segments were not scanned for them beyond the rotor pairs of R1.
10. **Physics runs not repeated in 6.1:** the four-variant S2 (`s2_standup.py`), the S3 D4 line as written (tail knuckles, known since rev 5), and 2060 rpm (the A rotor reaches 1925 rpm at the 3.6 N m ESC limit).  S1 radius margin is 0.13 mm (150.02 against 150.15).
