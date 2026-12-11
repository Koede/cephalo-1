# Cephalo-0 legs up: can the arms leave the shell going up and arch over to the floor?

Date 2026-12-11.  Folder `/home/user/cephalo-1/cephalo0/legs_up`.  Geometry of record: rev 6.1 (`../rev6`), read only.  Nothing outside this folder was written.
Tags: [CAD] measured on the posed rev 6.1 solids, [calc] hand or script number, [repo] read from a repo file (cited), [sim] MuJoCo run, [assumed], [recall], [web] (none used).
Forest's rule (2026-12-10 request): "you can bend up if that works too".  He chose "Leg swing at the root": the arms leave going UP and arch over to the floor instead of swinging down 135 to 156 deg.

## 1. Outcome

**No.  The up-bend does not work with the Cephalo-0 knuckles, and it was killed at step 1 by the direction of the curl.**

1. The knuckles curl toward the body (the palm side).  Every segment of the stowed arm is turned +12 deg from its neighbour in the same sense, and in leg mode the CAD shows the same sense (+12.5 to +10.3 deg) [CAD, `results/s1_geometry.json` `sign`].  The knuckles can open (to straight, back stop at -0.5 deg) and close (to the stowed curl, end faces seated); they cannot bend the other way [CAD, `rev6_joints.J`: range -12.5 .. +0.5 deg from stowed; MJCF `a0_j3` range -12.5 .. 0 deg, `rev6/mjcf/cephalo0_phys.xml`].
2. An arm that leaves going up and keeps that curl turns back toward the ball.  It cannot come down outside the shell.  With the first free segment above horizontal the lowest point of the free arm is the hinge region: A -94 to -105 mm, B -64 mm [CAD, `s1b_extra.json`].  The floor line of the rev 6.1 stance is z = -210.15 mm and the ball's own bottom is z = -150 mm.  The A arm is 116 mm short of the floor and B is 146 mm short.
3. Every (root swing, knuckle curl) the knuckles can reach puts the lowest point on the floor line only when the first free segment points DOWN: A at -134.5 (full curl), -113.9 (half curl), -92.8 (straight); B at -156.0, -140.1, -126.4 [CAD, `roots`].  So the only way to the floor is a swing that goes through the horizontal.  That is today's down-swing, or a shorter one with a straighter leg.
4. The shorter ones do not stand.  The foot load closes the knuckles (section 4), so a loaded leg always ends at full curl, and a full-curl leg is the stowed arc turned rigidly about its root hinge.  Then the root swing is fixed by the foot height: 134.5 deg (A) and 156.0 deg (B) for 60 mm of belly clearance.  MuJoCo agrees: with the crank goals stopped at 40, 60 and 80 percent of today's swing the body does not rise at all (belly 0.0 mm); at 90 percent it rises 25.8 mm and sags back to the floor when the servos are switched off; at 100 percent it rises 56.8 mm [sim, `results/s3_swing_sweep_*.json`].
5. **What it would take.**  Knuckles that bend the other way, 24 to 30 deg from the stowed curl instead of 12.5.  Then group A arches over: root swing -54.2 deg, first segment 8.4 deg above horizontal, feet at radius 299 mm (today 262), tip angle 43.2 deg (today 41.4), no collision on the path [CAD].  Group B still cannot leave going up: it needs -105.9 deg and leaves 25.6 deg DOWN, because its arm is 31 mm shorter and its root is 24 mm higher [CAD].
6. **It would be worse than today in every load line** (section 4): nothing stops the foot load from closing the arch (a back-side cord would carry 784 N at the first knuckle, the STS3215 stalls at 294 N), the crank-rocker toggle is lost (holding torque 2.12 N m against 0.19 N m today), and the propeller back stop conflicts with a 24 deg knuckle range.

**Recommendation: keep today's down-swing.  Do not adopt the up-bend for A or B.**  No hybrid helps (item 4).  Smallest change list: none.  The one lever I found that cuts the swing is the height of the root hinge (section 6), which is a different design (a separate leg hinge, the rev 4 idea rev 5 dropped).

## 2. What I did

| Step | Result | Files |
|---|---|---|
| 1 geometry on the CAD | done, kills the idea | `s1_geometry.py`, `s1b_extra.py`, `legs_lib.py`, `results/s1_*.json`, figures 1 to 3 |
| 2 mechanism and loads | done for today's leg and for the reverse-knuckle variant R (the only way to the floor); static, hand numbers on the posed CAD axes | `s2_loads.py`, `results/s2_loads.json`, figure 4 |
| 3 physics | NOT the up-bend stand-up (it does not survive step 1).  Instead one MuJoCo test with servo goals only: stop the cranks at a fraction of today's swing | `s3_swing_sweep.py`, `results/s3_swing_sweep_*.json`, figure 5 |
| 4 verdict | section 7 | this note |

Everything is built from the rev 6.1 CAD: the segments are turned about their real pin axes (`rev6_joints.poses_from`, canted exit hinge included).  The check that this reproduces the repo: the stance with today's deltas gives lowest z -210.15 mm, belly clearance 60.1 mm, foot circle radius 266.3 mm (A 261.6, B 271.0), tip angle 41.4 deg, reach 317.4 mm, feet level to 0.0003 mm, the same numbers as `rev6/cephalo0_joints.json` [CAD, `legs_lib.stance_metrics`].  The MuJoCo control run at 100 percent gives lift 56.8 mm and feet 17.3 / 8.4 / 17.5 / 8.4 N, the same as the 0.02 mm row of `cephalo0-rev6.md` R2.3 [sim].

A note on counts: the task said 12 deg x 10 knuckles (A) and x 7 (B).  The free knuckles are 7 for A (joints 3 to 9, 84 deg of curl in all) and 5 for B (joints 2 to 6, 60 deg), because the exit hinge replaces one knuckle and A has two fixed root segments [CAD, `rev6_joints.kind_of`].

## 3. Step 1: geometry

### 3.1 Which way the curl turns (CAD frames, not by hand)

Heading of every free segment chord in the arm's x-z plane, deg above horizontal, x outward, z up [CAD, `results/s1_geometry.json`].

| Pose | A free segments 2 to 9 | Step between neighbours |
|---|---|---|
| stowed | 60, 72, 84, 96, 108, 120, 132, 135.8 | +12 (toward the ball) |
| propeller | 0 (all) | 0 |
| leg (today) | -68.7, -56.3, -44.6, -33.5, -23.0, -12.6, -2.3, +0.9 | +12.5 .. +10.3 (the canted exit hinge tilts the plane a little) |

A knuckle can only open from the stowed curl to straight (propeller, delta -12) and close again.  Today's leg is the stowed curl turned by -134.5 deg.  The curl turns the arm toward its left, the palm side.  Leaving up with that curl bends the arm back toward the ball, never down.

### 3.2 Reach of the free arm for every swing and every curl the knuckles can hold

Root swing at which the lowest point of the arm is on the floor line z = -210.15 mm.  Relative heading r is the angle between neighbouring segments (12 = stowed curl, 0 = straight, negative = bent the other way).  h0 = heading of the first free segment [CAD, `roots`].

| r (deg) | A swing | A h0 | A foot radius | B swing | B h0 | B foot radius | Buildable with rev 6 knuckles |
|---|---|---|---|---|---|---|---|
| 12 (stowed curl, today) | -134.5 | -68.7 | 262 | -156.0 | -75.8 | 271 | yes |
| 6 | -113.9 | -47.9 | 318 | -140.1 | -59.8 | 287 | yes, but not holdable (4.1) |
| 0 (straight) | -92.8 | -27.7 | 330 | -126.4 | -46.1 | 291 | yes, not holdable |
| -0.5 (back stop) | -91.1 | -26.1 | 330 | -125.4 | -45.1 | 291 | yes, not holdable |
| -12 | **-54.2** | **+8.4** | 299 | -105.9 | -25.6 | 267 | **no** (24 deg from stowed) |
| -15 | -46.2 | +16.0 | 282 | -102.8 | -22.5 | 255 | no |
| -18 | -39.0 | +22.7 | 269 | -99.8 | -19.5 | 252 | no |
| -24 | -30.0 | +31.4 | 216 | -98.5 | -18.2 | 211 | no |

Reading: with the knuckles as built (rows 12 to -0.5) every floor solution has h0 below zero.  The only rows with an upward start are A with the knuckles bent the other way.  B never starts up, even at -24.  Figure 1 shows the arm shapes and the lowest-point curves.

The up-bend request itself, native curl, at the swings it would use [CAD, `s1b_extra.json`]:

| Group | Root swing | h0 (deg) | Lowest point of the free arm (mm) | Tip x, z (mm) | Short of the floor line (mm) |
|---|---|---|---|---|---|
| A, curl 12 | -20 | 40.9 | -101 | 149, 132 | 109 |
| A, curl 12 | -54.2 | 8.5 | -94 | 263, 78 | 116 |
| A, straight | -54.2 | 8.5 | -94 | 358, -54 | 116 |
| B, curl 12 | -60 | 20.2 | -64 | 271, 88 | 146 |
| B, straight | -80 | 0.2 | -65 | 351, -53 | 145 |

(The hinge pin of A is at z = -85.5 mm and the B pin at -61.0 mm [CAD].)

### 3.3 Stance with the variant R knuckles (group A only), against today

[CAD, `stance`].

| | Today (A -134.5, B -156.0) | A variant R (-54.2, r -12) with B today |
|---|---|---|
| lowest z (mm) | -210.15 | -210.15 |
| belly clearance (mm) | 60.1 | 60.1 |
| feet level (spread, mm) | 0.0 | 0.0 |
| foot circle radius A / B / mean (mm) | 261.6 / 271.0 / 266.3 | 299.4 / 271.0 / 285.2 |
| tip angle (deg) | 41.4 | 43.2 |
| max reach (mm) | 317.4 | 309.6 |
| overlap arm against arm (mm3) | 0.0 | 0.0 |

The A foot is 11.6 mm off the arm plane (canted hinge; today 8.0 mm).

### 3.4 Path of every segment

Poses turned about the real pin axes in 2 to 3 deg steps, tested against the real rev 6.1 body solids (cap, band, upper body, with slots, pockets and eye; 19 s to build) [CAD, `paths_A`].

* Swing first (0 to -54.2 with the stowed curl), then the knuckles 12 to -12: 0.0 mm3 against the body at every step.  Lowest point on the path -210.14 mm, reached only at the last frame.  The foot never goes through the floor and never goes through the shell.
* Knuckles first, in the slot, then the swing: 0.0 mm3.
* Today's down-swing through the same checker: 0.0 mm3 (the baseline, rev 6.1 deploy checks agree).
* The four arms in the variant R stance: 0.0 mm3 between every pair.
* Own slot and swing pocket: the swing 0 to -54.2 is a part of the 0 to -134.5 swing for which the rev 6 pocket was cut (`rev6_features.swing_pocket`, all three joint orders) [repo].  No new pocket for the swing itself.  The reverse bend happens outside the ball and needs no pocket.
* Rotor and mast: not touched.  The arm is outside the sphere after the swing and the check against the whole body solids is zero.  The arm is in the A rotor plane only in the propeller pose.

Not tested: the A arm against the B rotor's swing ring while the rotors are parked is covered by the body solids; a moving pair was not swept.

### 3.5 What the reverse bend asks of the knuckle itself

Variant R needs each of the 7 A knuckles to travel from the stowed curl (+12) to -12 relative, which is 24 deg of delta against 12.5 today.  Neighbouring segments of the CAD overlap by 0.0 mm3 up to the back stop (-0.5) and by 5.4 mm3 at -3, 11.9 mm3 at -6, 18.4 mm3 at -9 and **24.9 mm3 per knuckle at -12** [CAD, `relief_overlap_neighbours_A_mm3`].  That volume is the skin-side wedge and the arc-groove pad that would have to be relieved, and the groove stop is at the wrong angle.  Every one of the 7 knuckles of both A arms changes (14 per robot), and so does the cord path (3.2 below).

## 4. Step 2: mechanism and loads

Static, four equal feet, vertical foot force W/4 = 5.421 kg x 9.81 / 4 = 13.3 N [calc; mass from the task and `cephalo0-physics.md`].  Torque about every joint axis of the posed CAD, sign by the rev 6 delta convention (positive pushes toward larger delta; for a knuckle that is toward the stowed curl) [calc, `s2_loads.py`].  No friction, no drop factor.

### 4.1 Where the foot load goes today (the numbers that decide)

| Joint | A: torque (N m) | A: where it goes | B: torque (N m) | B: where it goes |
|---|---|---|---|---|
| root (A exit j2 / B body j0) | 1.81 | crank-rocker toggle | 1.78 | crank-rocker toggle |
| first knuckle | 1.53 | flexion stop, 91 N on the end faces | 1.55 | flexion stop, 91 N |
| ... | 1.37, 1.15, 0.88, 0.57, 0.23 | flexion stop, 87 to 21 N | 1.35, 1.08, 0.75, 0.38 | flexion stop |
| last knuckle | -0.12 (A j9) | opens: tail spring 0.5 N m/rad x 12 deg = 0.105 N m [repo rev 5 spring rate, assumed] | 0.01 | stop |

Every knuckle with the foot outboard of it gets a torque toward the stowed curl.  So the load presses the end faces together, the cord is slack, and the legs have no other stable shape than full curl.  This is why partial-curl legs (r = 6, 0) are not holdable: the load closes them.  The foot load on the A tail knuckle j9 is slightly negative (the contact is inboard of it); it is the spring's job, a margin of about 0.015 N m on an assumed rate (not a finding about the up-bend; noted for the owner of rev 6).

### 4.2 Variant R, the same foot load

| Joint | A variant R: torque (N m) | Direction | Back-side cord needed (lever 2.5 mm) |
|---|---|---|---|
| root (j2) | 2.28 (+26 percent) | back toward stowed | crank only (4.3) |
| j3 | 1.96 | CLOSING, no stop on this side | 784 N |
| j4 | 1.57 | closing | 626 N |
| j5 | 1.19 | closing | 475 N |
| j6 | 0.84 | closing | 335 N |
| j7 | 0.53 | closing | 213 N |
| j8 | 0.29 | closing | 115 N |
| j9 | 0.11 | closing | 44 N |

The arch is the opposite of a cantilever: a foot force pushing up on an arch flattens it.  The torque closes every knuckle toward straight and toward the stowed curl, and nothing in the knuckle resists that.  The rev 6 cord sits on the palm side and pulls the same way as the load.  The back stop (now at straight) sits on the wrong side.  What could hold it:

* A back-side cord.  The cord can sit at most 4.5 (pin depth) - 1.2 (wall) - 0.8 (half the 1.6 mm channel) = 2.5 mm from the pin [calc, rev 6 `J.kinds` e = 4.5, `CH_D` 1.6], so 784 N at j3.  The STS3215 winch stalls at 294 N [repo `actuators.json`] and the S2 pass line is 235 N.  Not possible.
* One lock per knuckle: 7 per arm, 14 for A [assumed design].  Not designed and not in the rev 6 hardware list.
* A mechanical ratchet at the reverse position: a new knuckle.

Cord length for variant R: the exit swing 15.5 mm lever x 54.2 deg = 14.7 mm plus 7 knuckles x 10.5 mm x 24 deg = 30.8 mm, 45.5 mm in all, against a winch travel of 45 mm [calc; repo `actuators.json` cord travel 45 mm].  Today's leg needs 36.4 mm [repo].  So the palm cord is at the end of its stroke even before a back-side cord is added.

### 4.3 Crank, toggle and locks

[calc, `rev6_features.linkage_for` of record: A crank radius 12.10 mm, coupler 50.70 mm, crank axis (74.0, -58.0); B crank 9.78 mm, coupler 51.77 mm, axis (99.1, -25.8)]

| | A today | A variant R | B today | B variant R |
|---|---|---|---|---|
| root swing (deg) | -134.5 | -54.2 | -156.0 | -105.9 |
| crank angle (deg; stowed 150.8 / 139.8) | -24.9 (toggle) | 82.7 | -40.8 (toggle) | 19.7 |
| hinge torque per crank torque | 9.6 | 1.08 (the minimum of the linkage) | 5.5 | 1.03 |
| root moment from the foot (N m) | 1.81 | 2.28 | 1.78 | 1.73 |
| crank torque to hold (N m) | **0.19** (3.8 percent of 4.9 stall) | **2.12** (43 percent of stall; 130 percent of 1.63) | 0.32 (6.6 percent) | 1.68 (34 percent; 103 percent of 1.63) |

1.63 N m is the repo's "rated stall / 3 assumed" continuous figure for the STS3250 [repo `cephalo0-rev6` R3 discussion, `actuators.json`].  Today the A leg sits on the toggle at the leg end, crank -24.93 deg [repo], and the servo carries almost nothing; the 100 percent run of section 5 shows 0.08 mm of sag with the servos off [sim].  The up-bend stance is not on a toggle.  It sits 10 deg of crank from the propeller position, in the weakest part of the linkage, where the servo must hold the foot moment by torque.  The repo S2 crank peak during the stand-up is already 3.6 to 3.8 N m (77 percent of stall) [sim, rev 6.1 R2.3] and that is with the toggle at the end.

MuJoCo shows the same thing off the toggle: with the cranks stopped at 90 percent of today's swing (A target -121.1 deg) the foot load pushes the A leg back to -107 deg with the crank at its 3.8 N m peak, and with the servos off the body sags 25.8 mm to the floor [sim, `results/s3_swing_sweep_1.0_0.9_0.8.json`].

Locks: the A lock L2 has bores at the stowed and the propeller position only (propeller -63.2 deg) [repo `rev6_features.LOCK`].  A stance at -54.2 has no bore; it needs a new bore and a new bolt position, or the servo holds it.  The B body-hinge locks L0 / L0n are stowed-only [repo].

Hinge pin and bushes: the foot force is 13 N and the root moment 1.8 to 2.3 N m.  The pins are sized for 1.3 to 2.0 kN in the propeller [repo].  The pin is not the limit in either direction.  A drop of 3 g [assumed] would give 5.4 N m at the A root: not computed further.  The stage 5 S1 drop loads (pin below 337 N, cord below 44 N) are for stowed arms in ball mode [repo `cephalo0-physics.md`], not for legs.

### 4.4 Where the up-bend is worse than today

1. No stop on the load side of the knuckles (784 N back cord, or 14 locks).
2. No toggle: crank holding torque x 11 (A) and x 5 (B).
3. 45.5 mm of palm cord against 45 mm of travel.
4. New A lock bore, and a larger hinge moment (+26 percent) from the longer foot lever.
5. Propeller back stop: the blades must stay straight in flight under a 1.3 to 2.0 kN pull, which the knuckle back stop carries [repo].  A knuckle that can bend 12 deg past straight needs a stop that retracts in leg mode.  A new mechanism in every knuckle.
6. B cannot do it at all.

Where it is better: root stroke 54 deg instead of 134.5 (A), crank sweep 68 deg instead of 176 deg, a wider stance (tip angle +1.8 deg).  None of this survives item 1.

## 5. Step 3: physics

The up-bend stand-up was not simulated, on purpose.  The plant's knuckle range is -12.5 .. 0 deg [repo MJCF], so the stand-up would end with straight arms in the air (that is the "requested" row of Figure 2).  Making a plant with a 24 deg reverse range and a back-side cord would be changing the model to get an answer for a mechanism that does not exist; I did not do it.

What I ran instead is an actuator-command test on the unchanged rev 6.1 plant [sim, `s3_swing_sweep.py`; `rev6/phys6/s2_standup.py` imported read only, its LEG targets changed in memory; sync variant, crank 40 deg/s, mu 0.6, 5.42 kg, 0.02 mm coupler play, detent set dA]:

| Crank goals (percent of today) | A / B swing goal (deg) | Belly after stand-up (mm) | Feet A / B / A / B (N) | A leg end (deg) | Crank peak A / B (N m) | Sag, servos off (mm) |
|---|---|---|---|---|---|---|
| 40 (up-bend request) | -53.8 / -62.4 | 0.0 | 0 / 0 / 0 / 0 | -55.3 | 0.37 | 0.0 |
| 60 | -80.7 / -93.6 | 0.0 | 0 / 0 / 0 / 0 | -82.2 | 0.37 | 0.0 |
| 80 | -107.6 / -124.8 | 0.0 | 18.2 / 0.0 / 18.3 / 0.6 | -107.0 | 1.80 | 0.0 (on its belly) |
| 90 | -121.1 / -140.4 | 25.8 | 25.3 / 0.3 / 25.5 / 0.5 | -107.1 | 3.78 | 25.8 (falls) |
| 100 (control = today) | -134.5 / -156.0 | **56.8** | 17.3 / 8.4 / 17.5 / 8.4 | -134.2 | 3.82 | 0.08 |

At 40 percent the legs hang in the air, no foot touches the floor, the body stays on its belly.  Tilt peak is 1.4 deg.  Between 80 and 90 percent the stand-up starts to work only as long as the servo holds; at 100 percent the toggle holds it.  Row 100 equals the rev 6.1 value (56.8 mm, 17.3 / 8.4 N).  The 80 and 90 percent rows show the A feet loaded while the B feet carry almost nothing.  The B body hinge ends at -128.6 (80 percent, goal -124.8) and -131.9 deg (90 percent, goal -140.4): the load pushes it back, and a B leg at -132 has no clearance under the ball (CAD: -4.8 mm at -130, +7.3 mm at -135).  One run per row, no repeat.

Sit back into ball mode: not tested for the up-bend (no stance).  Today's sit-down passes (S2 P7) [repo `cephalo0-rev6.md` section 7].

Figure 5 (left) is this table.  Figure 5 (right) is the geometry rule in section 6.

## 6. A better variant?  One observation, not a recommendation

A loaded leg is the stowed arc (radius 150 mm) turned rigidly about its root hinge.  Its lowest point is z = z_C' - 150, where C' is the ball centre turned about the pin.  So the swing that gives 60 mm of belly clearance depends on the height of the hinge [calc, planar arc model, `s1b_extra.py`; it reproduces today's two roots to 0.5 deg: A 134.0 against 134.5 (canted), B 156.4 against 156.0]:

| Root hinge polar angle (deg from bottom pole) | Root swing for a full-curl leg on z = -210.15 | Foot radius (mm) |
|---|---|---|
| 30 (the arm root, joint 0 of A) | 93.1 | 202 |
| 42 (joint 1) | 112.7 | 235 |
| 54 (A exit, today) | 134.0 | 261 |
| 66 (B body hinge, today) | 156.4 | 278 |

A leg hinge at the arm root would cut the A swing from 134 to 93 deg, at the cost of a smaller stance (foot circle 202 mm; tip angle falls from 41 to about 34 deg [calc, square footprint]) and of a second hinge on A.  That second hinge is the rev 4 design that rev 5 dropped because of the lock play in the ground loop (`cephalo0-rev5.md` section 2).  I did not build or check it.  I list it because it is the only lever I found that shortens the swing without a new knuckle.

## 7. Verdict table: today's down-swing against the up-bend

| Line | Today (A -134.5, B -156.0) | Up-bend as asked (native knuckles) | Up-bend variant R (reverse knuckles) |
|---|---|---|---|
| reaches the floor | yes | **no** (116 / 146 mm short) | A yes, B no |
| root swing | 134.5 / 156.0 deg | 54 / up to 106 deg, in the air | A 54.2, B 105.9 (leaves down) |
| stance: foot circle, tip angle, belly | 266 mm, 41.4 deg, 60.1 mm | none | A 299 mm; mean 285 mm; 43.2 deg; 60.1 mm |
| crank sweep | A 175.8 deg, B 180.6 deg [CAD linkage] | n/a | A 68 deg |
| palm cord stroke | 36.4 mm [repo] | n/a | 45.5 mm (limit 45) [calc] |
| peak servo torque in the stand-up | A 3.8, B 1.2 N m [sim] | n/a | not simulated; static hold 2.12 N m A [calc] |
| holding torque at the crank, static | 0.19 / 0.32 N m [calc] | n/a | 2.12 / 1.68 N m [calc] |
| hinge moment at the root | 1.81 / 1.78 N m [calc] | n/a | 2.28 / 1.73 N m [calc] |
| knuckle load path | flexion stops, 91 N, cord slack | n/a | none (784 N back cord or 14 locks) |
| lock bolts | stowed / propeller only; toggle holds the leg | n/a | new A bore at -54 deg or servo hold |
| parts that change | 0 | n/a | 14 knuckles, 14 stops, 14 locks or a back cord, 1 bore per A arm, a retractable propeller stop: about 50 part changes [assumed] |
| risk | known (S2 passes 56.8 mm) | dead | high: new knuckle, no load path |
| firmware and pose table | none | n/a | new leg pose rows, new cord table, new knuckle stop logic in propeller mode |
| propeller mode | unchanged | none | **changed**: the knuckle back stop has to retract or be moved |

## 8. Figures

* `figures/fig1_sign_and_reach.png`: arm shapes for the swings of the request (top left), the reverse-knuckle arches (top right), and the lowest point against root swing for several curls (A, B).
* `figures/fig2_frames_A.png`, `figures/fig3_frames_B.png`: **the sequence of frames of the up-bend leg motion on the CAD** (section silhouette of the posed solids).  Row 1: the request with native knuckles, swing 0 to -54 and then the knuckles let go to straight (the arm ends 100 mm above the floor line).  Row 2: variant R, the knuckles bent from +12 to -12 (the arch comes down to the floor line).  Row 3: today's swing.  The "lowest z -130" in the first frames is the fixed root segment of A.
* `figures/fig4_loads.png`: joint torques of today against variant R, and the crank holding torque.
* `figures/fig5_sim_lift_and_root_height.png`: MuJoCo lift against the swing goal, and the swing against the height of the root hinge.

## 9. Ranked open problems

1. **The curl sense (blocking).**  The knuckles close toward the ball and cannot bend the other way.  Nothing else matters until a knuckle that does exists.
2. **No holding element for an arch** (784 N back cord, or one lock per knuckle).
3. **The crank-rocker toggle is lost** (2.12 N m against 0.19 N m, 130 percent of the assumed continuous rating).
4. **B cannot leave going up** even with reverse knuckles (arm 220 mm, root z = -61 mm).  At best B leaves 25.6 deg down.
5. **Propeller mode** needs a straight blade held by a back stop under 1.3 to 2.0 kN.
6. **Cord stroke** 45.5 mm against 45 mm.
7. A new lock position for A, and the relief of the 7 knuckles (24.9 mm3 each in the CAD).
8. The A tail knuckle j9 carries -0.12 N m in today's stance against a spring of 0.105 N m [assumed rate]: not a finding about the up-bend, flagged for the rev 6 owner.

## 10. Untested hardware / unproven

1. Everything in variant R is a hand or CAD number.  No MuJoCo model of reverse-bending knuckles or of a back-side cord exists, and I did not build one.
2. The claim that a loaded partial-curl leg closes to full curl rests on the static torque sign (every knuckle has the foot outboard) and on the 90 percent MuJoCo row, where the A legs are pushed back.  A bench test of one leg at r = 6 under 13 N is not done.
3. Loads are static, vertical, frictionless, W/4 each.  The S2 feet carry 8.4 to 17.5 N [sim].  Drops and slip are not included.
4. The STS3250 continuous torque (1.63 N m) is "rated stall / 3 assumed in the repo".  The real servo is not characterised.
5. The overlap volumes of the reverse bend are overlaps of the as-built segments (with the arc-groove pad and barrels), not a designed relief.
6. The leg-root-height table is a planar arc model checked at two roots; the rev 6.1 canted hinge shifts it by 0.5 deg.  A hinge at polar 30 or 42 is not built.
7. The MuJoCo sweep has one run per fraction, with the over-centre extra of -1.5 deg crank that `s2_standup.py` adds for every target; at 90 percent it is not a toggle push.
8. Plant limits: the A exit hinge range is -134.6 .. 0 deg and the B body hinge -156.1 .. 0 deg [repo MJCF]; the stops are MuJoCo soft limits (rev 6.1 R3).

Criteria: none was changed after a result.  The only labelled addition is the MuJoCo fraction sweep (section 5), written after step 1 as an actuator-command cross-check; it has no pass line of its own.
