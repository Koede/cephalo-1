# Cephalo-0 rev 6: what the other engineers must change

Written 2026-12-06 by the rev 6 arm and joint engineer.  Folder: `/home/user/cephalo-1/cephalo0/rev6`.  Every number carries a tag: [CAD] [calc] [repo] [datasheet] [recall] [assumed] [sim].
Rev 6 changes the arm geometry.  Nothing outside `rev6/` was edited.  The items below are what the owners of physics, firmware, body2 and electronics have to do to match it.

## 0. The five changes in one list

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
* S2 stand-up: use `rev6/phys6/s2_play.py` for the lost-motion sweep.  A rigid coupler gives 57.4 mm lift and 10.4 to 15.4 N per foot.  Any slide joint in the coupler, even 0.001 mm of play, gives 49.8 mm and puts 24 N on each A foot and 1.5 N on each B foot.  The slot model has an offset of about 0.3 mm of A leg travel that does not shrink with the play.  I did not find the cause (see `cephalo0-rev6.md` section 4).  Please find it before trusting a play budget.
* S3 D1 (A exit hinge to -60.0 +-0.5): the target is now -63.233.  Update the check to `RF.prop_swing("A")`.  Rev 6 reaches -63.97 deg by the crank: 0.74 deg past the stop, play in the bore (D1 text still says -60).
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
