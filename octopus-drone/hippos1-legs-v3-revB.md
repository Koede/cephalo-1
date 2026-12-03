# Hippos-1 legs v3, rev B: no covers, real fits, motion test (2026-11-19)

Supersedes the "Rev A full leg assembly" section of `claude/hippos1-legs-v3.md` (the concept, joint and DOF studies there still stand).
Forest: "No pod covers" and "make sure everything will work irl so no collisions in the slightest, test movement with actual mechanical continuity".

Code (`claude/code/hippos/legs_v3b/`): `hippos_legs_cad.py` (single source: solids in the leg rest frame, joint tree, struts, toggle), `legs_cad_verify.py` (clearance rules and scans), `legs_motion.py` (motions closed on the CAD kinematics, loads), `legs_motion_test.py` (whole-robot test), `legs_cad_export.py`, `viewer/index.html`. Rev A files in `legs_v3/` are history; `legs_cad_checks.py` there is not to be trusted (see below).
Viewer: https://claude.ai/artifact/8gLENf5UHo2W7gbkeX7PGa (rev B).

## What was wrong with rev A's check
- It measured only printed structure, motors and the push rod, and skipped every pair on a "touch by design" list by name. That list included forearm vs fore cannon and cannon vs pastern, so the 140 deg carpus fold was never checked. It is 120 deg.
- Belts, pulleys, bearings, pins, lines, springs and the toggle were not checked at all, and 27 part pairs per leg shared volume (no seats or bores; lines drawn through parts).
- Motions were study stick-figure frames with joint values clamped to the limits; the hoof was not constrained to the ground.

## Rev B model
- **Every fit is modelled.** Bearing seats, bores and running fits carry FIT = 0.05 mm radial clearance (n-gon holes sized so the clearance holds at any rotation). No two solids share volume.
- **No covers.** Pod envelopes removed from the export and viewer.
- Fore 47 parts, hind 38. Four legs 15.59 kg; Centauri-1 39.8 kg.
- Belts on stock lengths: yaw 490-5M-15 (98T), centres 138.21; shoulder 525-5M-25 (105T) on the fixed 148.6 centres with a 16 mm idler pushing the +x span in by 10.3 mm (slack-free length would be 523.6). Pulley ODs at pitch - 0.57.
- Yoke: 6805 seat with lip in the outboard cheek, hub is the 56T pulley on 2 x 61810, deck 2.5 mm above the hub; flange height follows max(plate 46, motor r, 48) + 2 (48: the stifle crank pin + rod end swing r 48).
- Cradle: RS02 in a clamp ring on three posts (clear of the belt), abduction stubs fixed in the lugs (rear on the motor, front in a 6802 in the bracket). **Hind abduction axis at y -82** (fore -65): the femur's front edge passes the front journal at full protraction with 25 deg inward twist, so the old "15 deg" exception is gone. Front lug at x 78..86.
- Middle segments: 6800 pair for the 10 mm elbow / hock pin in the arms; tendons lie on the drums (centre line at R + 1.55).
- Hind push rod with rod ends on 8 mm crank pins; cranks 9.5 mm wide between the plates.
- **Gas spring:** 6/15 series, 30 mm stroke, 400 N, eye to eye 114 / 84 mm (est. from the series' 2 x stroke + 32 body + two eyes; confirmed listings at gasspringsshop.com start at 50 mm stroke: the 30 mm size is NOT confirmed). Studs at y 45 on plate B and the outer arm, anchors by grid search. Lever at the stand 17.6 (fore) / 13.7 mm (hind): offload 74 % / 76 % of the standing torque (10.7 / 7.7 N m), used in the loads below. Length over all motions 86.5..111.3 mm.
- **Fore distal leg redesigned:**
  - Forearm fork is C-shaped (cheeks bulge forward, bridge 48..60 mm above the carpus) so the folded cannon has room behind. Cannon: eye on 2 x 6800 between the cheeks, narrow neck, loft to the fetlock fork.
  - **Carpus toggle** in the plane y 19..26 outside the fork: anchors 12 mm behind the axis, 36 mm above / below; links 36.05 mm; 8 mm anchor pins in 4.5 mm tabs. Locked = knee 1.95 mm over centre resting on the +y end of the carpus pin (snap-through 0.11 mm). Fold branch: knee goes back.
  - **Carpus servo on the forearm** (caudal face, 58..103 mm above the carpus), spool r 9, line straight to the knee pin. Was on the humerus: any route across the elbow fouled the humerus arm or the servo itself.
  - Return spring: torsion spring on the carpus pin's -y end.
- **Fetlock (both ends):** servo on the cannon's front face (fore: below the carpus; hind: below the hock), spool on -y, 2 mm line to a side crank on the pastern (lever 18 mm, 9.5 mm travel for 30 deg, about 5 N m at stall). No line crosses a joint. Stance is carried by a **TPU 95A buffer** (14 x 14 x 7.5) under a shelf on the fork, on a 20 mm horn: fetlock range 0..+30 flex, a few degrees of give under load. Replaces "spring in the cannon" (the cannon tube is 31..53 mm long).
- Hoof: GE 8 E ball in the pastern tip, cup in the hoof core; the TPU ring touches the pastern only past 15 deg combined tilt.
- Fetlock servos add swing inertia low on the leg (55 g at the cannon); not re-run in the study's inertia.

## Clearance (legs_cad_verify.py)
Rules: same node -> no shared volume; different nodes -> exact distance (manifold min_gap) >= 1.5 mm; declared running fits / belt wraps / lines on spools -> >= 0.02 mm (list RUN in the file); elastic contacts reported (buffer, centring ring). Lines, gas spring and toggle links are rebuilt at every pose.
- Limits found: **shoulder flex 50..140** (scapula plates meet the forearm head at 142; was 132), **stifle 50..146** (tendon to pivot motor at 148), **carpus fold 0..120** (forearm servo meets the fetlock fork at 122), fore pivot 0..60, hind pivot -9..67, twist +-25, sideways +-10, fetlock 0..30, hoof +-15 both ways.
- Whole joint space: fore 1741 poses, hind 580 poses, tightest moving pair 1.5 mm (designed side gaps), nothing under the rule.
- Stifle below 44 deg: push rod meets the crank hub (dead point at 20). Range starts at 50; rod-to-crank angle >= 30 deg in every motion.

## Motion test (legs_motion.py, legs_motion_test.py)
Each frame re-solved on the CAD kinematics: ball centre 24 mm above the planted sole; past the ball joint's 15 deg the hoof rolls on its heel / toe edge about a fixed ground point; nothing clamped.
- Slip of the contact point (full 3D tree against the planted point): <= 2e-5 mm; IK residual <= 1e-7 mm; all joint values inside the limits.
- Hoof roll: gallop up to 8.1 deg onto the toe, 1.5 deg onto the heel; trot 0.3; none elsewhere.
- Continuity: largest frame step 13.9 deg (jump, shoulder); joint speeds against the motors at 39.6 V: lowest margin x1.79 (jump, fore shoulder), gaits >= x2.2.
- Mechanisms: push-rod length exact; toggle locked in every stance frame; gas springs inside the stroke.
- Distances over all motions (every 2nd frame): inside a leg >= 1.5 mm; leg to leg > 12 mm; neck receiver 8.6 mm (stand, 25 deg twist, pivot motor RS03); octopus 54 mm; hoof cores 6 mm above the ground. Gallop with all four legs at the twist / swing limits: fore hooves 3.6 mm apart.
- **Carpus servo too slow for stride.** The spool turns 378 deg for 120 deg of fold (3.2 : 1); STS3215 at about 270 deg/s (est., not re-checked) gives 84 deg/s of fold, against 1670 deg/s that the study's walk asked for. Gaits and the jump run with the carpus locked (hoof clearance comes from the leg flexing: 45..70 mm path lift). The rear-up keeps its 115 deg fold and is slowed to 3.9 s for the rise.
- **Lie-down is on the hooves only:** pivots at 372 (fore) / 254 mm (hind) (stand 468 / 378). The carpus kneel needs a pad that is not designed.
- Loads at 39.8 kg with the real offload: **hind stifle trot x0.95, fore shoulder trot x0.97, hind stifle gallop x0.99** of the rule; rear-up hips x1.06; rest >= 1.29. Jump 121 mm.
- Passive loads (est.: weight share / duty x 1.5): toggle up to 1300 N in a gallop (711 trot) either way: 8 mm pins 36 MPa bearing on the 4.5 mm tabs; elbow tendon 1150 N (hind 415); buffer 833 N = 4.3 MPa (16 % strain, 3.5 deg of fetlock give); shoulder belt 1070 N peak; push rod 1635 N at its worst angle.

## Open
- **Body shell.** `chassis_v4` is still the old shape (with the v2 pods) and the leg stacks, scapula / femur and some lower parts pass through it. With no covers the shell has to be redrawn around the legs; what sits inside the body there is not modelled.
- Trot / gallop joints under the rule: decision still with Forest (hind stifle on a 1.5:1 belt + lighter printed parts, or 2:1 shoulder).
- Carpus fold in stride: faster actuator, shorter line travel (attach nearer anchor A: about 1.3 : 1) or a passive fold. Not chosen.
- Gas spring 30 mm stroke listing; STS3215 speed; belt working tension (est.).
- Gas spring upper stud is cantilevered 24 mm from plate B (450 N): needs a boss or through bolt.
- Front sling; screw holes, belt idler slot, tendon anchors and tensioners, wiring; dynamics sim; fetlock give and servo masses in the study.
