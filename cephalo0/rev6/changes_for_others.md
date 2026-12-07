# Cephalo-0 rev 6.1: what the other engineers must change

Written 2026-12-06 by the rev 6.1 arm and joint engineer.  Folder `/home/user/cephalo-1/cephalo0/rev6`.  Every number carries a tag: [CAD] [calc] [repo] [datasheet] [recall] [assumed] [sim].
Rev 6 and 6.1 change the arm geometry.  Nothing outside `rev6/` was edited.  Section A below is new in 6.1 and says what changed since the first rev 6 hand-over (stage 6).  Sections 0 to 4 are the rev 6 lists, with the lines that 6.1 made wrong corrected in place (marked `6.1`).

## A. Rev 6.1: new, per owner

### A1. Physics (`/home/user/cephalo-1/cephalo0/physics`)

1. **The coupler `connect` equality must be as stiff as a hinge limit.**  In the stage 6 `arm_gen.py` the A coupler (and the B coupler) was a `connect` with the default `solref` and `solimp 0.99 0.999 0.0005`.  MuJoCo gives such a constraint a soft diagonal R = (1 - d) / d x (inverse mass), and in the slot model that R was 685 times larger than in the rigid model.  At a foot load of 13 N the pin stretched 0.19 mm, which is 1.8 deg of A leg angle, whatever the slot play.  That is the "offset that does not shrink with the play".  Use `solref 0.0004 1` and `solimp 0.9999 0.9999 0.0005` for the `connect`, and `solimp 0.9999 0.9999 0.0002` for the slot limit (stage 6: 0.95 0.99).  After the change the stretch at 13 N is 0.003 mm [sim, `coupler/static_test_rev61_out.txt`].  `REV61_CONNECT_OLD=1` restores the old values.
2. **Keep the coupler play an explicit joint**, as in `phys6/arm_gen.py` (`cslot`, `SLOT_HALF`), and any elasticity another explicit slide (`cstretch`, env `REV61_STRETCH_K`, N/m).  The model of record is now 0.02 mm of play (`cephalo0_phys.xml`); 0.3 mm is `cephalo0_phys_slot0p3.xml`.  Do not try a slide stiffer than about 30 kN/mm with the 0.3 kg armature at dt 0.2 ms: 100 kN/mm blows up [sim].
3. **S2 stand-up now passes with a real slot.**  Lift 56.8 mm and feet 17.3 / 8.4 N (A / B) at 0.02 mm; 57.7 mm and 14.4 / 11.3 N rigid [sim, `coupler/coupler_analysis_out.txt`].  Please use `phys6/s2_play.py` for the budget; the old statement "24 N and 1.5 N at any play" is withdrawn.
4. **B crank in propeller mode (new finding).**  With the stiff coupler the B crank servo, if it stays enabled and holding (as `s3_deploy.py` leaves it), carries 2.3 N m (47 % of 4.9 N m stall) of the body-hinge moment at hover, and the B L0 and L0n bolts see 629 N instead of 1133 N [sim, `phys6/out/S3_deploy_p.json`].  The S3 D7 L0 lines fail for that reason.  Stage 6 hid it: the soft coupler leaked the load (0.09 N m).  The A crank is switched off after its swing in `s3_deploy.py`; the B crank has to be switched off (or torque limited) before the spin as well.  Run with the B crank switched off before the spin (`REV61_B_CRANK_OFF=1 python3 s3_deploy.py all`): the L0 and L0n bolts carry 1158 N, the body-hinge pin 1279 N, and S3 passes 28 of 29 (only D4 as written fails, as in stage 6) [sim, `phys6/out/S3_deploy_pb.json`].
5. **Seam relief cut** (`rev6_joints.seam_relief`): cut with the cutter, not with the cut-out piece (zero-thickness fins, see CHANGELOG).  Any physics script that builds its own segments from `rev6_joints` gets it for free.
6. S3 D1 now passes: the A exit hinge reaches -63.36 deg for a target of -63.233 (stage 6: -63.97, from the 0.3 mm of play).  The plant limit is 0.1 deg beyond the CAD stop (-63.333).

### A2. Body (`/home/user/cephalo-1/cephalo0/body3` and `body2`)

1. **A coupler plate and lever pin on the -y side of the A arm** (`COUP_Y["A"] = -27.9`, `LEVER_PIN_Y["A"] = (-32.7, -24.0)`).  The canted plane moves a +y plate 8.1 mm toward the tip, into rotor B.  The slot in the cap that takes the plate is on the -y wall now: take `rev6_features.body_cutter(g, P)` as it is.
2. **Swing pocket**: rebuilt from the whole surface of every segment and moving part, joint step 1 deg, clearance 0.5 mm: `rev6_features.swing_pocket(g)`.  A 2177 -> see `rev6_checks_out.txt`; take the volumes from the function.  Smooth it for the print as before.
3. **B L0 and L0n bolts**: rho 23.5 mm and 56 deg from the arm tangent (rev 6: 24.0 and 50).  The bores in the body and the inserts move with them: take `rev6_features.LOCK` and `L0_ANGLE_DEG`.
4. **A L2 bolt**: the segment upstream of the lug (segment 1) gets a clearance bore for the canted bolt (`A_UPSTREAM_BORE`).
5. The OPEN notch (66.6 mm3) is not closed: see `decisions_for_forest` of the hand-over (snap cover on the cap).
6. The coupler chain has to be stiff (section A4).

### A3. Firmware

1. Servo goals and windows for every pose: `pose_table.json` (angles, loaded angles, lock-sense windows, counts).  Use the window of the table, not the stage 6 +-3 deg.  The leg end angles of the sequence table (-134 and -156) are the CAD stops: with the 0.02 mm coupler the plant ends at -134.2 and -155.1 deg under 17 and 8 N on the feet [sim]; with the as-printed 0.86 mm it ends at -130.6 and -156.1 (the cosim D2 numbers).
2. B crank: switch it off or limit its torque (`torque_frac`) before the spin (A1.4 above).
3. Detent break-out torques and the S6 order are as in section 2.

### A4. Electronics and mechanical design

1. **The coupler chain must be at least 30 kN/mm stiff** (axial, pin to pin, including the pin bearings): at 0.02 mm of play the feet stay in the 5 to 20 N band only at 30 kN/mm or more (A 20.0 N, B 5.7 N); at 10 kN/mm they are 21.4 / 4.4 N and at 1 kN/mm the lift is 46.8 mm [sim, assumed values of the series stiffness].  Two aluminium plates of 5 x 3 mm with the pins in bronze inserts give 31 kN/mm [calc, E [recall], section [assumed]]; two steel plates 61 kN/mm; a pin bearing directly in the printed lug 4.4 kN/mm: not acceptable.
2. The flexure alternative is rejected for the coupler (any elastic element in the chain counts like lost motion); the Belleville stack acts along the pin, not along the coupler force, and adds no chain compliance.
3. Crank servo peak 3.7 to 3.8 N m in the S2 stand-up (76 to 78 % of stall) at every play [sim].


## 0. The five changes in one list (rev 6)

1. The A exit hinge and the B swing hinge pin axes are canted about the outward radial line: A +16.860 deg, B -14.335 deg [CAD, `rev6_config.json`].  This gives 16.0 deg of blade incidence at the propeller stop.
2. The propeller stop angles move: A exit hinge -63.233 deg (rev 5: -60), B swing hinge -87.453 deg (rev 5: -84).  A leg swing -134.515 deg (rev 5: -134.0) [CAD].
3. B lock L1 moves to the other side of the arm (side -1, the -y face).  The canted L1 bolt on the +y side stalled the B body hinge at -19 deg (section 1 of the physics list).
4. Passive stow detents on every exit joint, the B body hinge and the knuckles (ball plunger in a conical dimple).
5. Lock bolts: A L2 rho 11.0 length 16, B L1 rho 6.79 length 15, B L0 and L0n now Ø5 with a steel insert.  The tails end inside the inner skin.  The A coupler pin and the B lever pin get a cone seat with a Belleville washer.

## 1. Physics (`/home/user/cephalo-1/cephalo0/physics`)

How to point the model at rev 6: `rev6/mjcf/INTERFACE.md`.  The working copies are in `rev6/phys6/`.  Short list:

* `arm_gen.py`: import `rev6_features` (not `rev5_features`) and alias `sys.modules["rev5_joints"]` to `rev6_joints`.  Joint axes are arbitrary unit vectors now (`kax`), the cord drum cylinders use `zaxis`, the lock bolts use a rotated axis and capsule `fromto`.  Per-lock bolt radius `RF.LOCK_DIA[name][0]/2`.  No new bodies and no new actuators (22 actuators, 63 joints, 80 bodies, as rev 5) [sim].
* `plant.py`: (a) `cam_fraction("B","L1",th)` is `smooth((th-45)/25)`: L1 stays retracted from 70 deg to 180 deg of selector angle.  In rev 5 it dropped back into the jaw at 170 deg.  With the L1 bolt in the jaw the B body hinge cannot swing, so the leg sequence must keep L1 out.  (b) `DETENTS` torque profile (env `REV6_DETENT`) applied to `qfrc_applied`.  Real hardware is a ball plunger; the model is the torque curve.
* `aero_mj.py`: `incidence_deg < 0` means "take the chord from the CAD segment frame".  `NOMINAL` and `RADII` come from `rev6_joints` (swing about the canted axis; radius is `hypot(x, y)` of the posed solid).
* `build_phys.py`: options `noslot`, `slot <mm>`, `slotstiff <mm>` write the S2 coupler-play variants.
* Hover trim at the CAD incidence (free air, no ground, 5.26 kg): A 1744 rpm, B 2045 rpm, 2.74 N m per rotor = 76 % of the 3.6 N m ESC limit [sim, `rev6/phys6/out/inc_sweep.json`].  The flight study assumed 18 deg and gave 1625 / 1878 rpm.  Rev 5 CAD at 0 deg incidence gives no lift [sim].  S3 (`s3_deploy.py`) still uses the flight2 rpm table (1625 / 1878) for the D6 / D7 spool-up.  On the stand the thrust at those rpm is above the weight (stand Fz -8 N): the stand has ground effect, the trim does not.  Please re-trim in `flight2/identify.py` with `incidence_deg=-1`.
* S2 stand-up (6.1, replaces the stage 6 text): use `rev6/phys6/s2_play.py`.  The stage 6 result "any slide joint gives 24 N / 1.5 N" came from the soft coupler equality, see A1.  Rigid coupler 57.7 mm lift, feet 14.4 / 11.3 N; 0.02 mm play 56.8 mm, 17.3 / 8.4 N; 0.05 mm 56.2 mm, 19.2 / 6.5 N; 0.1 mm 55.3 mm, 21.7 / 4.0 N; 0.3 mm 53.3 mm, 25.2 / 0.4 N [sim].
* S3 D1 (A exit hinge to -60.0 +-0.5): the target is now -63.233 (`RF.prop_swing("A")`).  6.1 reaches -63.36 deg by the crank (stage 6: -63.97 with the 0.3 mm slot).
* Detents: `DETENTS = [("A",2,0.30,0.3,3), ("B",0,0.60,0.3,3), ("B",1,0.30,0.3,3), ("A",3,0.05,0.3,3), ("B",2,0.05,0.3,3)]` is the chosen set (hold torque N m, seat half width deg, release angle deg).

## 2. Firmware (sequences, servo goals, new steps)

Servo goals change where the geometry changed.  Everything else is as rev 5.

| Step | Rev 5 | Rev 6 | Note |
|---|---|---|---|
| A crank, stowed | 150.83 deg | 150.83 deg | same [CAD] |
| A crank, propeller swing | 76.16 deg (exit hinge -60) | 72.78 deg (exit hinge -63.233) | 3.39 deg less crank travel [CAD, `arms_linkage`] |
| A crank, leg end | -24.84 deg (exit hinge -134.0) | -24.93 deg (exit hinge -134.515) | |
| B swing hinge, propeller stop | -84.0 | -87.453 | cord payout to the stop: take the tables from `fwtables.py` rebuilt on rev 6 (it reads the posed CAD) |
| B body hinge, leg end | -156.0 | -156.0 | same |
| A selector (L2) | 90 deg out | 90 deg out | same |
| B selector L1 | out at 90, back in at 170 | **out from 70 deg and stays out to 180 deg** | new: do not send the L1 back into the jaw before the body-hinge swing is finished |
| B selector L0, L0n | out at 170 | out at 170 | same |

New steps and constraints:

1. **B leg swing**: send the selector to 170 deg (L1 and L0, L0n all out) before the body hinge moves.  With L1 in, the L1 bolt stops the swing.  (In rev 6 the L1 bolt is on the -y face, so it no longer meets the L0 insert at -19 deg; the rule still holds because L1 holds the swing hinge.)
2. **Detent break-out**: the servos feel an extra torque of up to 0.30 N m at an A exit hinge, 0.60 N m at a B body hinge, 0.30 N m at a B swing hinge and 0.05 N m at a knuckle, over the first 3 deg [calc, `rev6_detent.py`].  A swing: crank peak 0.66 N m with the detent (0.37 without) against 4.9 N m stall [sim].  No change of goals is needed.  Do not read a first-3-degree "stall" as a fault.
3. **Stow**: the arm now settles into its seat.  The stow command should end with `goal = stowed` and a 0.3 deg dwell; the servo can then be switched off (S1 U4 passes with servos off) [sim].
4. **Hover trim**: with 16 deg of incidence the hover rpm is A 1744, B 2045 (free air) [sim].  The 18 deg tables are 7 to 9 % low.
5. **S6 return**: unchanged in order (spin down, park pin, bolts out, cord reel-in, arms stow, bolts in).  The A exit hinge comes back from -63.2 deg.

## 3. Body2 (`/home/user/cephalo-1/cephalo0/body2`)

Import the rev 6 body cutter: `rev6_features.body_cutter(g, P)` and `rev6_features.apply_body_features(P, parts)`.  They contain:

1. **Swing pocket in the slot wall** (new).  The canted segment moves sideways as it swings.  Cut `rev6_features.swing_pocket(g)` from every body part, placed with `C.place(pk, k, P)` for each arm of the group [CAD].
   * A: 2177 mm3, on the -y wall only, to |y| = 46.0 (the wall face is at 41.5), x 80 to 146, z -93 to 120 in the arm's stowed frame.
   * B: 1105 mm3, on the +y wall only, to |y| = 45.5, x 75 to 146, z -37 to 123.
   * The pocket is a stepped envelope of 1 mm cells (0.25 mm depth steps), 0.4 mm clearance included.  Smooth it for the print.
2. **Lock bores**: B L0 and L0n are Ø5 (bolt) in a Ø5.4 bore and a steel insert Ø8 x 6.5 (y 32 to 38.5) with a Ø8.6 counterbore in the root segment; the body bore is Ø8 + clearance from y 38.5 out (rev 5: Ø4, bore from y 40).  A L2: rho 11.0, length 16.  B L1: rho 6.79, length 15, **on the -y side**.  Tip positions (y of the extended tip): L0 32.0, L1 24.5, L2 34.0; strokes 9, 8, 8 mm.
3. **Tails**: the retracted tails now end inside the inner skin (r 148.8): A L2 +0.49 mm, B L1 +0.29 mm, B L0 +3.01 mm of margin [CAD, `rev6_lockpath.py`].  Rev 5: L2 -0.76 mm, L1 -1.25 mm.  The B L1 extended tail ends at y 39.5, 0.5 mm inside the arm face: the body drive has to pull the bolt from its retracted position and push it in from the arm side.  The old "drive from the extended position" does not fit.
4. **Cam**: B L1 follows the new profile in section 1 (out from 70 deg).  L0 and L0n as before.
5. **B body-hinge lock load path**: draw the 2.3 mm Al doubler (r 124 to 148.4, +-9 deg about the bolt), the 4 CFRP straps 6 x 3 mm and the lock housing as in `rev6_lockpath_out.txt`.  The CAD of rev 6 does not contain them.  Loads: 877 N per bolt at hover [sim], 1104 N at the task moment 53 N m, 1369 N at 2060 rpm [repo hand].  The bush on 1.2 mm PETG alone (91 to 143 MPa) cannot carry it; the doubler can (48 to 74 MPa on the bush).
6. **Seams**: the rev 5 seam angles are kept (`seam_ref` in `rev6_config.json`, 63.847 and 86.574 deg).  Seam relief is trimmed in the arm root (A: sphere R+8, B: R+0.4), not in the body.
7. **A coupler slot**: the OPEN notch (66.47 mm3 of the lug slot breaking through the skin late in the leg swing) is not closed.  See section 5 of the note.  The canted coupler plate is cut into the slot floor by `body_cutter`; 75.5 mm3 of the swept plate still meets the body parts (OPEN).

## 4. Electronics

* Hover rpm at 16 deg: 1744 / 2045 [sim].  ESC torque at hover 2.74 N m = 76 % of the 3.6 N m limit.  At 14 deg it is 81 % (over the 80 % line).  Pick the ESC and the motor for 2060 rpm at 3.6 N m, as before; the margin at hover is what changes.
* Rotor inertia: A arm 0.0217 kg m2 per arm (rev 5: 0.0219), B arm 0.0159 (rev 5: 0.0160), both -0.7 % [CAD, PETG solid 1.27 g/cm3 assumed, upper bound].  The brake and spool-up tables are unchanged to 1 %.
* Detents add no electronics.  The B selector (SCS0009, 0.23 N m stall) now holds L1 retracted for 110 deg of travel; the cam load on it is unchanged.
* Crank servo (STS3250): peak 3.62 to 3.81 N m in the S2 stand-up (74 to 78 % of the 4.9 N m stall) [sim].  The leg end holds the load on the toggle, so the holding current at stand is small.
