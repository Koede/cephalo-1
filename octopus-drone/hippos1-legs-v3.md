# Hippos-1 legs v3: fresh architecture study (2026-11-18)

Forest: "Before raytracing and all that, let's replan the legs." Picked: **fresh architecture study**; goals **more agile** and **more horse-like**. **Forest picked concept B (horse-true fore and hind), 2026-11-18.** Joint build study done (recommended set, not yet confirmed joint by joint); added horse DOFs picked 2026-11-19 (last section). No CAD yet.

Code: `claude/code/hippos/legs_v3/legs_v3_study.py` (loads, actuator choice, agility, horse score), `legs_v3_frames.py` (animation frames, fore-hind leg clearance, kneel), `legs_v3_joints.py` (joint ranges, loads, build options for B), `act_table.json` (actuator data the study reads). Rotatable 3D model with all four concepts and seven motions: https://claude.ai/artifact/K4gSq5MYF6YC15miYVcorJ

## Basis
- Same body (0.75 scale): front hip x 219 z 368, rear hip x -150 z 378; Centauri-1 33.4 kg with today's legs (hand3 on all arms, arm tail), front share 60 %, CoM z 500 (est.).
- Cases: stand, walk 0.3 m/s, trot 0.6, fast trot 0.9, gallop 1.6 (duty 0.32, half-sine loads aimed at the CoM, swing inertia), trot + 0.25 g push, get up, jump 100 mm, drop landing from 250 mm, rear up 40 deg. Knee offload spring = 80 % of the standing knee torque on every concept.
- Rule: rated >= 1.2 x rms (stand, walk, trot), peak >= 1.1 x peak (every case), no-load speed at 39.6 V >= 1.5 x gallop joint speed. Knee belt ratio picked from 1.0-3.0 per leg.
- Actuators from `actuators.json` (research 2026-11-18, shop listings; robstride.com gave no content): RS00 5/14 N m 310 g $185, RS02 6/17 405 g $205, RS03 20/60 880 g $275, RS04 40/120 1420 g $296, RS06 11/36 621 g $255, AK70-10 8.3/24.8 621 g $399. The lightest that passes is **RS06 on every pitch and knee joint in all four concepts** (plus RS06 front / RS02 rear abduction): actuators do not separate the concepts, geometry does.

## Concepts and results
| | A current pantograph | B horse-true fore + hind | C agile two-link | D one horse-hind module |
|---|---|---|---|---|
| Legs | today's module, front turned end for end, knee motor on the femur's scapula arm | fore: scapula from a pivot 100 mm higher, humerus, column slaved to the scapula, carpus locked in stance / folded in swing; hind: femur 147, tibia 140, cannon 158 (horse proportions), spring rod; all motors in the body | thigh 215, shank 235, knee motor in the body | B's hind leg on all four, motors in the body, spring rods |
| Four legs / Centauri-1 | 9.6 / 33.8 kg | 10.0 / 34.1 | 9.5 / 33.7 | 9.8 / 34.0 |
| Jump (hoof clearance) | 152 mm | **168** | 159 | 132 |
| Body drop to gallop | **30 mm** (legs stand at 95-98 % of length) | 0 | 0 | 0 |
| Hoof impact mass, worst | 6.7 kg | 2.8 | **0.9** | 1.6 |
| Fore-hind leg gap, worst | +173 mm | +31 (gallop, with its own footfall timing) | **-30 (jump tuck, kneel: knees meet)** | +103 |
| Belly when kneeling | 48 mm | 40 (kneels on the carpi) | 66 | 83 |
| Horse score (7 checks) | 3.9 | **7.0** | 1.8 | 4.0 |
| Tightest margin / required | push, front hip x1.14 | push, front pivot x1.04; trot shoulder x1.13 | trot knee x1.10 | trot rear knee x1.11 |

- Rear-up holds the rear hips at about 26 N m = 2.4 x RS06 rated on every concept: seconds, not minutes (est.). RS03 rear hips (+0.52 kg, +$40 for the pair) would bring it to 1.3 x rated.
- B segments: fore scapula 149, humerus 111, column 275 (carpus at half), pivot (236, 468); hind femur 147, tibia 140, cannon 158, pivot (-135, 378).

## B joint build study (2026-11-18, `legs_v3_joints.py`; sheets joints_1_legs.png, joints_2_options.png)
Ranges over all seven motions (deg): fore pivot 4..120, shoulder flex 54..171, elbow 24..141, carpus 0..150; hind pivot -1..73, stifle 49..171, hock 14..136. Ground load per leg up to 493 N front, 329 N rear (gallop). Joint speeds in the gallop: fore 405 / 700 deg/s, hind 540 / 745 deg/s.

**Finding: the shoulder / stifle motor must ride on the upper segment** (coaxial with the pivot, housing on the scapula / femur). Mounted on the body it drives the lower segment's absolute angle and the pivot motor then carries both joints' torque: 48 N m peak, 24 N m rms in the trot + push (RS06: 36 / 11). On the upper segment the loads stay as the study assumed (pivot 32 peak, shoulder 39 peak).

**Packaging:** the two RS06 of the front pivot must sit one each side of the scapula (pivot inboard, shoulder motor outboard): both inboard would reach y 68 mm, inside the neck sheath block (+-74). Split, the inner face is at about y 118.

| Joint | Recommended | Numbers | Alternatives |
|---|---|---|---|
| Scapula / hip pivot | RS06 direct, outboard stub axle on a 6805 | 493 / 329 N radial | cantilever on the RS06 bearing only |
| Shoulder drive 1.5:1 | 5M belt 25 mm 36T:54T | 911 N peak (working 700, break 7980), 269 N rms | Dyneema 3 mm capstan 20/30 mm (1305 N, SF 5.4); push rod impossible (crank would sweep 177 deg) |
| Stifle drive 1:1 | parallelogram push rod, cranks 40 mm, rod 10 x 8 carbon | 814 N peak, buckling 13 kN; 29 deg transmission only at kneel / tuck | belt 48T:48T (738 N); capstan 3 mm (940 N, SF 7.4) |
| Elbow / hock (slaved) | crossed Dyneema 3 mm tendons on 30 mm drums, series spring in the stance line | elbow 22 N m -> 724 N (SF 10); hock 10 N m -> 331 N (SF 21); no dead point | spring push rod (836 / 383 N, near dead point at the ends); rigid rods rejected |
| Carpus | toggle strut lock + STS3215 on the humerus pulling a release / fold cable, spring re-extends | load folds it in 60 % of the stance samples, up to 11 N m: a stop alone cannot hold it | passive cable from the elbow (no servo) |
| Shoulder / stifle offload | mini gas spring strut | 7.3 / 5.3 N m, about 245 N on a 30 mm lever | shock cord over a cam; torsion spring rejected |
| Fetlock, hoof, abduction | as v2 (Dyneema + coil spring in the cannon, TPU shoe; front abduction behind the sheath block on torque tubes, rear RS02) | | |
| Bearings | pivot stubs 6805; shoulder and stifle 2 x 6805; elbow 2 x 6802 (6800 too small, 610 N each); hock and carpus 2 x 6800 | | |

Not done: dynamics sim (MuJoCo with the overload monitor), shell / pod rework for the higher front pivot, belt tensioner and tendon tensioning details, cable routing across the pivot, the carpus servo on the leg's 12 V bus.

## Added horse DOFs (2026-11-19, `legs_v3_dofs.py`, `dof_checks.py`; figures dof_1_twist..dof_4_hoof.png; parts in `dof_parts.json`)
Forest: "We want these legs to have full dof range", then picked **"add the missing horse DOFs, keep the coupling"** (elbow/hock tendons, carpus lock/fold stay).

| Decision | Picked | Rejected (why) |
|---|---|---|
| Leg twist | **hip / shoulder yaw, RS02 + belt, +-25 deg**, yaw axis vertical through the pivot, above the pitch stack, 2 x 61810 spaced 20 mm (fs 3.0) | RS06 direct (+3.1 kg, jump 109 mm); swivel hoof only (no steering, can be added for $40); twist in the cannon (distal mass, not horse anatomy); none |
| Fetlock | **STS3215 (12 V, 2.94 N m) under the elbow / stifle pulling a 2 mm Dyneema flexor line to the pastern**; the spring still carries stance. Flick 0.03 N m, pawing 1.3 N m (x2.2). 12 V from a Pololu D42V110F12 (12-60 V in, 9 A; the D36V50F12 tops out at 50 V, under the 50.4 V full 12S bus) | servo at the fetlock (front swing inertia +25 %); body motor + tendon over every joint (+4 RS00, carpus routing); latch only; keep passive |
| Front sling | **assumed: rocker arm + goBILDA 190 mm shock per side** (Forest left it open), 25 mm travel, 15 N/mm, 6.1 Hz; goBILDA publishes no rate or stroke: weigh it | MGN15H slide (57.8 N m vs 32 N m, x1.8); active lead screw; rubber mounts; none |
| Hoof roll | **SKF GE 8 E spherical bearing at the pastern (C0 27.5 kN, 15 deg tilt, $12) + printed TPU centring ring** | TPU pad (0.8-2.6 deg only); single-pin rocker; active servo |

Checks with everything added (`dof_checks.json`):
- Centauri-1 **38.1 kg** (+4.0). Front pivots go to **RS03**; the rest stay RS06 (abduction RS06 / RS02); jump 157 mm (was 168). Tightest: front shoulder in a trot x1.02, gallop x1.07, rear-up hips x1.11 (all >= 1 against the rule).
- **Front yaw at 1.5:1 fails** (24.2 N m vs 25 needed, x0.97): use a **2:1 belt** (32.3 N m, x1.29); rear at 2:1 too (x1.9), one part type.
- Interval checks (plan view, mm): yaw-swept pitch stack (r 79) to the neck sheath block 27 mm clear; stack to stack 214; left-right hooves with both legs yawed in 25 deg 197 apart; hoof ball joint x56 static.
- **Packaging finding:** only 18 mm between the front pitch stack and the shell over the shoulder on the centre-line profile; the yaw bearing + pulley need about 35 mm.

**Fixes (2026-11-19, Forest: "fix those"; `shoulder_check.py`, `shoulder_fig.py` -> shoulder_pod.png, `shoulder_v3_hung.json`):**
- **Yaw drive 2:1** (RS02, 24T:48T 5M belt, 48T pitch dia 76 mm, 654 N peak tension): 32.3 N m, front x1.29, rear x1.90, 1015 deg/s.
- **Shoulder pods.** The real shell (not the centre-line profile) is only 100-140 mm wide at the top over the front pivot, so B's front pitch stack (y 113-245, up to z 512) was already outside today's shell, yaw or not. Each side gets a shoulder pod: superellipsoid (n = 6), centre (191, +-178, 483) mm, **249 x 186 x 176 mm**, top z 571, 542 mm across both pods (476 over today's pauldrons). It stands up to 153 mm above today's chest line at its front edge (x 297, where the chest has dropped to z 411) and 16 mm past the chest front: a full horse shoulder.
- **RS02 hung upside down behind the stack** (belt centres 118 mm, its 24T pulley level with the 48T yaw pulley). With the RS02 standing on top (centres 75 mm) it hit the yaw-swept stack by 9.5 mm and needed the pod 30 mm taller (top 601).
- Range checks (envelope points of the swept stack (yaw +-25, abduction +-10 about (y 142.5, z 489.5)), yaw bearing housing, RS02 + pulley, against superellipsoid / box inequalities): RS02 to swept stack 16.9 mm; pod to neck sheath block 10.9 mm; pod to Cephalo-2 (render meshes, hand3 on all arms) 31.6 mm.
- 3D model (concept page) shows the pods on B; Centauri-1 with the additions 38.1 kg, jump 157 mm.
- Not done: the shell itself (chassis_v4 still has the v2 front pod; the pod is a separate solid in the previews), rear yaw packaging against the rear swing unit and tail mount, sling rocker layout, front abduction axis and torque tubes for the higher pivot.

## Rev A full leg assembly (2026-11-19, Forest: "now build full thing")
Code: `claude/code/hippos/legs_v3/hippos_legs_cad.py` (every part as a manifold3d solid in the leg's rest frame + the joint tree; single source), `legs_cad_checks.py` (solid-to-solid distances over the joint ranges), `legs_cad_export.py` (limits and CAD mass fed back into the study, pod envelopes, viewer data), `viewer/index.html`. Viewer: https://claude.ai/artifact/8gLENf5UHo2W7gbkeX7PGa Bought parts at datasheet envelopes; printed parts are first-pass solids (no screw holes, bearing seats or tensioners): not STL-ready.

Built: 36 parts per foreleg, 33 per hind leg. Joint tree: carrier brackets -> abduction cradle (axis x at y -65, z +22 from the pivot) -> yaw yoke (2 x 61810 on a fixed spindle, 56T hub, RS02 hung behind on 28T:56T, centres 138) -> upper segment (plates A/B, motor 2 on plate B, stub in a 6805 in the outboard cheek) -> middle -> lower (-> cannon at the carpus) -> pastern -> hoof (GE 8 E).

Changes forced by the build:
- **Middle segments straddle the upper ones.** The belt (fore) and push rod (hind) run between the scapula / femur plates, so a humerus / tibia in that plane would cross them. Humerus and tibia are now a 25 mm shaft through the 6805 pair with one arm each side (y 23..35 and -45..-33); the column / cannon head sits between the arms.
- **Tendon pair is parallel, not crossed** (earlier text said crossed: crossed lines counter-rotate; the column must stay parallel to the scapula). Loads unchanged.
- **Yoke sized by the pivot motor:** RS03 (r 53) on the forelegs raises the flange, hub and deck by 7 mm and widens the inboard cheek.
- **No beam under or beside the stack** (the leg sweeps there when it twists inward): the abduction shaft runs in two body brackets. **The front sling is not in this build:** on a simple rocker the shock would see about 2 kN at a 4.5:1 ratio; it needs a bell crank and room that the shell study has to find.
- Fetlock and carpus servo lines pass through the joint axes (carpus, elbow, hock) so their length does not change with the joint.

Clearances (>= 2 mm everywhere inside these ranges; 2 mm is the designed side gap of the arms): fore pivot 3..60, shoulder flex 50..**132** (elbow head meets the scapula plates at 134), carpus fold 0..**140** (pastern meets the forearm at 150), hind pivot -7..65, stifle 50..**146**, twist +-25 and sideways +-10 at every pitch, except hind inward twist beyond 15 deg with the femur at 65 deg (femur meets the front journal lug). Gaits need shoulder 124 / stifle 115 / fold 110: inside. The old kneel (171) and jump tuck (165) are not reachable: kneel pivot heights 245 mm fore / 233 mm hind.

Loads at the CAD mass (four legs **15.2 kg** against 13.0 assumed for the same parts without the sling; Centauri-1 **39.4 kg**), built configuration (RS03 fore pivots, RS06 elsewhere, 36T:54T shoulder, 1:1 stifle rod):
- **Hind stifle in a trot x0.96 and fore shoulder in a trot x0.99 of the continuous rule** (9.5 and 13.3 N m rms). Gallop x1.01 / x1.04, rear-up hips x1.07, everything else >= 1.3.
- Jump 115 mm (150 without the flex limits; 157 before the CAD mass).
- Fixes to choose from: stifle on the 1.5:1 belt already sized as the alternative; shoulder 2:1; lighter printed parts (plates and arms are solid here, 55 % fill assumed); offset column so it folds beside the scapula (flex to about 158).
- Envelope covers ("pods"): fore 320 x 212 x 210, hind 323 x 212 x 205, 564 mm across; indicative only. Swept parts themselves: 10.5 mm to the neck sheath block, 55 mm to Cephalo-2 (render poses); abduction motor and brackets 17 mm to the block. Hind cover reaches x -345 (rump at about -304): rear packaging against the rump and tail mount is open.
