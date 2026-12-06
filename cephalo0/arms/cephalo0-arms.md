# Cephalo-0 arm drives, locks and MuJoCo proof

Folder: `/home/user/cephalo-1/cephalo0/arms`. Date: 2026-12-06. Work for the Cephalo-0 build pack (Forest's rule of 2026-12-05: joints get their motion from real constraints and a real actuator through a real transmission, never from a script rotating CAD parts).

Tags: [CAD] measured on the solids, [calc] hand arithmetic, [repo] read in this repository, [datasheet] none were read here, [web] none used, [recall] from memory, not checked, [assumed] my choice, [sim] MuJoCo 4.1.0 result.

## 1. Outcome in nine lines

1. Every moving joint of the four arms is driven by three servos per arm in the pocket: one cord winch (STS3215), one crank-rocker servo (STS3250) for the leg-exit swing, and one lock selector (SCS0009). That is 12 actuators. The blade beyond the exit hinge carries no servo. [repo] spec-sheet/sec1_geom.py counts 14 servos (832 g) per arm for the old plan; this plan has 3 (143.5 g plus about 25 g of links, bolts and cams). The mass model must be updated.
2. Group B (arms 1 and 3) works in MuJoCo end to end with actuator commands only: cord curl and release of the knuckles, deployment by spin and cord payout, latch, hover and 2060 rpm, return to the stowed pose, leg swing by the crank-rocker, and a stand-up that lifts a quarter of the robot weight by 57.5 mm. [sim]
3. Group A (arms 0 and 2) works for the propeller cycle and the stowed pose, but its leg-exit swing does NOT. The leg-exit hinge (joint 3) sits after the propeller-exit hinge (joint 2). The crank-rocker needs joint 2 to be rigid. With the 0.3 mm lock clearance the leg stops 12 deg short (-145 of -157) and lifts nothing. With a 0.1 mm preload it reaches -155.7 but lifts only 7.6 mm. This is the biggest problem. [sim]
4. Second problem, group A: nothing holds joint 3 against the cord in propeller mode (the cord pull folds it from -12 to 0 deg) and nothing stops it at -12 deg either. The design has no actuator for that stop. [sim]
5. Third problem, group B: the blade pull acts 31 mm above the body-hinge pin, so the lock on joint 0 carries 41 N m at hover and 53 N m at 2060 rpm. One Ø3 bolt at 14 mm fails. Two Ø4 bolts at 24 mm hold in the model (1609 N and 2093 N total). [calc, sim]
6. The cord cannot reach the tail knuckles (wall 0.06 mm for A joint 7, -0.11 mm for B joint 5). The tail needs torsion springs. [CAD]
7. At hover the blade pin loads in MuJoCo match the hand numbers to 0.0 % (A) and 0.7 % (B). The stops carry almost nothing, because the tension line re-centres the blade. [sim, calc]
8. The crank-rocker pin loads are high at the leg end: 570 N per N m of hinge torque, 1.37 kN in the stand-up. The printed lugs fail (76 MPa bearing against 40). [sim, calc]
9. I propose one geometry change that Forest must decide: a 12 deg leg curl with the palm relief removed (section 3). It makes the legs stiffer, but the body stands 44 mm lower.

Checks: `arms_checks.py` gives MODEL 34 of 34 pass (model agrees with CAD and hand numbers) and DESIGN 23 of 29 pass. The 6 DESIGN FAIL lines are the findings above.

## 2. Frames, conventions, inputs

- Arm frame: x outward, z up, y across the arm, mm. Polar angle phi from the bottom pole. Positive rotation is CCW from +x to +z (same as `J0.mat()`). MuJoCo hinge axis is `0 -1 0`, q = delta from the stowed pose. [repo] cephalo0_joints.py
- Group A joints: 0 and 1 fixed, 2 swing (60 deg, propeller exit, barrel R10, Ø4 pin), 3 leg swing (157 deg, barrel R15, Ø3 pin), 4 to 9 knuckles. Group B: 0 body hinge (156 deg, proud Ø3 pin), 1 swing (84 deg), 2 to 6 knuckles. [repo]
- Segments: 31.4 mm chord, 12 deg each, 80 mm wide, 25 to 13 mm thick. Clearance between printed parts `clr` 0.3 mm. [repo]
- Mass of each segment: CAD volume x PETG 1.27 g/cm3 x 40 % fill, plus steel pins and brass bushes. Fill is [assumed]. A: 26.3, 28.8, 27.5, 25.4, 26.0, 24.7, 23.3, 21.9, 20.6, 15.5 g. B: 31.0, 28.8, 27.2, 25.3, 23.4, 21.5, 15.8 g. Blade beyond the exit hinge: A 185 g, B 142 g (the flight study used 335 and 260 g with servos). [CAD, assumed]
- Servos (all [repo] joint-study/sim/servos.py and cephalo1-design-state.md): STS3250 4.9 N m stall, 74.5 g; STS3215 2.94 N m, 55 g; SCS0009 0.23 N m at 6 V, 14 g. Gear ratio 1:345 and 4096 counts per turn are [recall]. Rotor inertia 1e-7 kg m2 and efficiency 0.65 are [assumed]. The SCS0009 is a 6 V part and needs a 12 to 6 V buck on the rotor.

## 3. Geometry changes proposed (not edited in `cephalo0_joints.py`)

| Change | Numbers | Why |
|---|---|---|
| Remove the 18 deg palm relief (`relief_deg` 0) | free knuckle range -12.5 to 0.0 deg measured on the solids | The ground reaction pushes every leg joint toward MORE curl. A palm cord cannot hold a leg. With the relief gone the stowed end faces are a hard flexion stop. [CAD] |
| Leg curl 12 deg per knuckle (equal to the stowed curl) instead of 6 deg | foot at r 262, z -211 mm (A) and r 269, z -212 (B), against r 213, z -255 and r 223, z -255 at Stage 0 | Leg posture then equals the flexion stop. The body stands 44 mm lower and the stance is 49 mm wider. Forest decides. [CAD] |
| Back stop 0.5 deg past straight (Stage 0: 2 deg) | cone of a straight blade: 0.5 deg x 7 joints = 3.5 deg at the tip, not 14 deg | The pins sit 3 to 6 mm below the blade centre of gravity, so every joint rolls onto its back stop. [CAD, calc] |
| Torsion springs on the tail knuckles (A joints 7 to 9, B joints 5 to 6) | 0.5 N m/rad toward the flexion stop | The cord cannot reach them. [assumed] |
| B body hinge: two Ø4 steel bolts at 24 mm from the pin, along the segment | 1047 N each at 2060 rpm | See section 6. [calc, sim] |
| Lever pin on the first swinging segment 10 mm from the hinge pin | coupler force 570 N per N m at the end | Larger lever or metal lug ends needed. [sim] |
| A: swap the order of the two exit hinges (leg-exit first, as in B), or make joint 2 play-free | not built | The only way I found that is not sensitive to play. Forest decides. |

## 4. (a) Load cases

### 4.1 Leg stance (4.745 kg on four feet, 11.6 N each) [calc from CAD, repo W = 4.745 kg]

Torque at each joint for a vertical foot load, positive CCW = toward more curl. All joints are loaded toward the flexion stop.

| Joint (new 12 deg curl) | A: lever mm, torque N m at W/4 (W/3, W/2) | B |
|---|---|---|
| leg-exit hinge | 128, 1.42 (1.90, 2.85) | 132, 1.46 (1.94, 2.92) |
| next knuckles | 125 to 29 mm, 1.39 down to 0.34 | same series |

Stand-up from the belly: the foot reaches the floor at swing -135 deg. Hinge torque from there to the end: max 1.67 N m (A) and 1.71 N m (B), 1.52 and 1.56 at full swing. A palm cord can hold the stance (92 to 184 N at the 15.5 mm lever) but cannot lift, because lifting needs a CW push. Hence the crank-rocker. [calc]

### 4.2 Propeller (blade without servos) [calc, sim]

| | A at 1575 rpm | A at 2060 | B at 1805 | B at 2060 |
|---|---|---|---|---|
| pull at the exit hinge | 1161 N | 1985 N | 1144 N | 1490 N |
| centrifugal moment at the pin if held on the stop | -4.19 N m (j2), -4.65 (j3) | -7.17, -7.95 | -4.38 (j1) | -5.71 |
| lift moment | +1.59 | +1.59 | +1.36 | +1.36 |

The flight study's root pulls (2081 N A, 1822 N B at hover) are higher because its blade carries servos. I keep the study's values as a conservative bound. Pins sit 3 to 6 mm below the blade centre of gravity, so centrifugal pull rolls every joint toward its CW stop. The CW stop at the exit hinge and the back stops are therefore deploy stops. The numbers above are the load IF the blade were held on the stop. In MuJoCo the blade re-centres: the moment changes by about 3 N m per degree, so the blade sits 0.2 to 2 deg off the stop and the stop carries 0 to 1.9 N m (section 8). [sim]

Moment about the B body hinge (joint 0), blade deployed: pull 1290 N at hover acts 31 mm above the pin: -41.1 N m at 1805 rpm, -53.5 N m at 2060 rpm. [calc]

### 4.3 Ball mode

Arm flush, held by the cord (CCW) and the lock jaw (CW). Rolling and handling shocks are NOT simulated. A 50 g shock on the 263 g of arm beyond joint 2 would give 13 N m, equal to about 920 N on a 14 mm bolt. The 50 g is [assumed]. Unproven.

### 4.4 Pocket loads (spin acceleration at 2060 rpm)

| Part | A | B |
|---|---|---|
| STS3250 (S_L) | 425 g, 311 N | 470 g, 344 N |
| STS3215 (W) | 473 g, 255 N | 335 g, 181 N |
| SCS0009 (Lk) | 296 g, 41 N | 502 g, 69 N |

[calc] Servo survival at this acceleration is unproven.

## 5. (b) Drive choice

| Joint | Drive | Why |
|---|---|---|
| Knuckles (A 4 to 6, B 2 to 4) | Cord on the palm side, lever 10.5 mm | Fits the 13 to 25 mm thick segments. A cord pulls toward curl. Gravity and centrifugal pull open them to the back stop. |
| Tail knuckles (A 7 to 9, B 5 to 6) | Torsion spring to the flexion stop | Wall left under a lever-10.5 channel: 0.06 mm (A joint 7), -0.11 mm (B joint 5). [CAD] |
| Prop-exit swing (A 2, B 1) | Opens by spin, paced by the cord (paid out, so the cord is a brake). Cord returns it. Bolt latches it. | Needs no actuator at the hinge. Cord on the barrel: lever 10.9 mm, 11.4 mm of cord for 60 deg, 16.0 mm for 84 deg. [calc] |
| Leg-exit swing (A 3, B 0) | Crank-rocker toggle, STS3250 | Pushes and pulls. Dead centres lock both ends. A cord on the 15.5 mm barrel could hold the load (92 to 184 N) but cannot push, and would need 42.5 mm of cord for 157 deg. |
| Locks | One SCS0009 cam per arm | A: one bolt. B: two bolts on one 3-position cam. |

Alternatives that lost: a servo per joint (does not fit, blade mass, 14 servos per arm); one cord also on the leg-exit hinge (cannot push); a coaxial lever on the leg barrel (needs a large cutout). Cord length change from stowed, hand calc against engine: A propeller 21.3 mm (21.2), leg 42.5 mm (42.4); B propeller 22.6 mm (22.5), leg 10.7 mm (10.65). [calc, sim]

Capstan: the cord bends through about 217 deg in the leg pose (12 deg stowed curl per joint plus the swing). With mu 0.15 [assumed], e^(mu theta) = 1.82. The winch must pull 1.82 times the tip load. At the 200 rpm deploy the cord carries 125 N (A) and 57 N (B), so the winch needs 227 N and 103 N against 294 N stall. The engine does not model cord friction. [calc]

Crank-rocker (leg-exit), crank axis from the pocket search: A crank at (89.6, -49.7) mm, a = 9.79, b = 45.4, lever 10 mm; B crank at (99.1, -25.8), a = 9.79, b = 51.8, lever 10 mm at -30 deg. Crank sweep 181 deg. Hinge torque per crank torque 1.02 in the middle, up to 8 at the ends. [calc] Figure `figures/fig4_linkage.png`.

## 6. (c) Cord and linkage geometry

- Straight Ø1.6 channels at y = 0 cut into copies of the segment solids, `stl/arm_{A,B}_segNN_cord.stl`, generated by `arms_cad.py`. A cord joints 2 to 6, B joints 0 to 4. Walls to the palm face: A 1.43, 1.60, 2.94, 1.74 mm; B 6.15, 5.54, 3.93, 2.21 mm. Walls to the skin 13.4 mm or more except B segment 0 (1.70 mm). All at least 1.2 mm, no overlap with pins or bushes, every segment stays one piece. [CAD]
- Cord length against angle: MuJoCo tendon with wrap cylinders at the lever radius against lever x angle. Worst error 0.08 mm (A), 0.03 mm (B). `tendon_check.json`. [sim vs calc]
- Not cut yet: slit for the coupler in the slot floor, slot through the segment lug, the cord run from the spool to the first channel, the jaw lugs at y = 28 mm. The engine puts the winch on the straight run into the first channel.

## 7. (d) Hinge locks and stops

| Hinge | Ball | Propeller | Leg | Hard stop |
|---|---|---|---|---|
| A joint 2 (prop-exit) | bolt L2 blocks opening (jaw 1) | latched open by L2 (jaw 2) against folding | bolt L2 holds it stowed | groove end at -60 deg (CW), stowed end faces (CCW) |
| A joint 3 (leg-exit) | toggle dead centre + over-centre crank stop + end faces | NOT SOLVED: needs a stop at -12 deg and a hold against folding | crank-rocker; end stop at -157 deg | groove end |
| B joint 0 (body hinge) | two Ø4 bolts at 24 mm (L0) | same, carries 41 to 53 N m | bolts retracted; crank-rocker | groove end -156.8 deg, crank over-centre stop |
| B joint 1 (prop-exit) | bolt L1 (reach only while joint 0 is stowed) | latched by L1 | held by cord and flexion stop only | groove end -84 deg |

Facts from MuJoCo [sim]:
- B body hinge lock force 1609 N at 1805 rpm, 2093 N at 2060 rpm (one bolt carrying all; hand 1711 and 2228 N). The bolt feels 53 N of friction pushing it out: the cam must be self-locking.
- Latch L1 and L2 carry 0 N at hover. They are for gusts and low rpm.
- In leg mode joint 1 of B is held only by the cord. A cord slack of 1.5 mm opened it 8.5 deg under gravity; with 0.2 mm slack it stays within 1.8 deg. The winch table must follow the crank to 0.2 mm.
- Over-centre: the crank sits 3 deg past dead centre on its stop. At the end the rocker position is set by the linkage, not by the stop, which is why play in joint 2 shows up 15 times larger at the A leg end.

Lock sensing: servo position and load on the bus show the cam position. They do NOT show that a jaw is present. A reed or tact switch per bolt is proposed, not designed. No sensor measures the angle of a passive hinge.

Stresses (hand, all allowables [assumed]: steel dowel shear 210 MPa = 420 / 2, printed PA-CF bearing 40 MPa):
- Ø4 exit pin, 2060 rpm, this blade: A 79 MPa shear, 21 MPa bearing. Flight-study blade (3560 N): 142 MPa and 37 MPa. B 60 and 16 MPa (study: 94 and 25). Pass.
- Ø3 leg-exit pin A, 2060 rpm: 1813 N, 128 MPa. Pass.
- B body-hinge bolts, two Ø4 at 24 mm: 1047 N each, shear 42 MPa, bending 167 MPa, bearing 22 MPa per lug. Pass. One Ø3 at 14 mm: 3820 N, 270 MPa. Fail.
- B coupler pins Ø3: 1369 N peak, shear 97 MPa, bearing 76 MPa on a 4 x 4.5 mm printed lug. Fail: use metal link ends and an 8 mm lug.
- The band wall must take 50 N m at the bolt housings. Not checked.

## 8. (e) Pin retention and assembly

- Pins: steel dowels, Ø4 (knuckle and swing) and Ø3 (leg swing, body). Brass bush OD 6 and OD 4.5. [repo]
- Retention: each dowel has one external retaining-ring groove at one cheek end and a press fit into the other cheek (printed lug, 0.05 mm interference). Axial loads are small (side gust under 30 N [assumed]). No part number chosen.
- Printing clearance between parts is 0.3 mm [repo]. The bush fit is separate: press bush into printed bore with 0.05 to 0.1 mm interference [assumed]. Play at the lock jaw is 0.3 mm. Section 7 shows why that is too much for A.
- Order: print segments, ream bores, press bushes, thread the cord through the channels of the straightened arm (wire pull), fit pins and rings joint by joint from the tip to the root, crimp the cord at the last cord joint, fit coupler and bolts, close the pocket cover. Threading after assembly is not proven.
- Lug load check: the largest lug load is the B coupler lug above. All others pass.

## 9. (f) MuJoCo model and what it showed

Model: `mjcf_gen.py` builds each arm from the CAD (pin points, masses and inertias per segment, cord-channel meshes). Variants: `mjcf/arm_{A,B}_prop.xml` (rotor on a vertical hinge, spin), `arm_{A,B}_leg.xml` (crank-rocker), `arm_{A,B}_leg_stance.xml` (floor, belly, rotor on a vertical slide with W/4 mass). Hinges sit on the real pin axes. Knuckle limits are the measured -12.5 to 0 deg. Exit-hinge stops are joint limits at the swing. The cord is one spatial tendon through wrap cylinders at the lever radius, one-sided elastic (60 kN/m, EA 25 kN [assumed]). The winch is a slide joint with armature J/r2. Servos are DC motors (torque = kt V - c w, force limited at stall). The locks are capsule bolts on slide joints against jaw boxes. The leg swing is a four-bar (crank body, coupler body, connect equality).

Demo results (`sim_results.json`, `sim_traces/`, figures):

| # | Demo | Group B | Group A |
|---|---|---|---|
| 1 | Knuckles curl from straight to the leg curl by cord pull, and back | -12.5 to 0.0 deg in 1.1 s, cord 9.5 N; paying out returns them to -12.5 by gravity. In leg pose: cord paid 16 mm gives -12.5, cord taut gives 0.2 to 0.3 deg (stop holds). | Knuckles reach 0.0 but joint 3 folds 12.1 to 0.0 deg: FAIL |
| 2 | Stowed 12 deg curl, flush | after the full cycle max joint error 0.09 deg, last segment out to 149.5 mm of 150 | 0.09 deg, 149.4 mm |
| 3 | Exit swing deploys, stops, latches | spin 200 rpm and cord payout 26.6 mm: -84.13 deg (stop -84.1), L1 latched at 0.00 mm | -60.11 deg (stop -60.1), L2 latched |
| 4 | Hover and 2060 rpm | pin loads within 0.7 % of hand; cord slack 4.0 mm, tension 0; latch 0 N; L0 1609 N and 2093 N; stops at hover: j4 to j6 0.15 to 0.17 N m | pin loads within 0.0 %; slack 3.8 mm; j2 stop 0.42 (0.53 at max) N m, j3 stop 1.17 (1.85) N m |
| 5 | Leg swing lifts a share of the weight | lifts 57.5 mm (hand 61 mm), foot 12.5 N against 11.6 N share, servo peak 2.91 N m of 4.9, unpowered sag 0.51 mm, coupler peak 1369 N | cannot: free swing ends at -145.2 deg; in the stand-up it stalls at -129.6 deg just after foot contact (-129.2), lift 0 mm, foot force 6.0 N, servo peak 0.45 N m (see below) |

A lock-play sweep (`A_lock_gap_sensitivity` in `sim_results.json`): lock clearance +0.3, +0.05, 0.0, -0.1 mm gives leg end -145.2, -150.5, -152.2, -155.7 deg and stand-up lift 0.0, 0.6, 1.9, 7.6 mm.

Spin-up at 200 rpm with the cord taut: the elastic cord holds the swing within 3 deg only up to about 93 rpm (A) and 142 rpm (B). Deploy by paying out the cord below that speed. [sim, calc]

Contact and binding problems met:
1. Bolt pushed out along its axis by jaw friction (up to 53 N). First run, the bolt held only 15 N, the jaw slipped past it and the B hinge swung open. Fixed in the model with a stronger bolt drive; the real cam must self-lock.
2. Soft stops: early settings gave 0.3 to 1.3 deg penetration. The stiffer limit settings give 0.1 deg.
3. The four-bar closes through a soft constraint. At 4 g link mass it deflected 5 deg per 0.5 N m. At dt 0.2 ms and 30 g links it is 0.1 deg per N m. The 30 g is a model number, not the real link mass.
4. Cord reel-in against a latched swing: the first test commanded a length the arm could not reach and the knuckles over-curled by 5.5 deg. The target is now the true taut length plus 0.5 mm, and the winch is limited to 100 N while curling [assumed servo torque limit register].
5. Cord friction and jamming are not in the engine (section 5 gives the capstan estimate).
6. The coupler line passes 1.8 mm from the hinge axis at the leg end, so the coupler force is 570 N per N m. The model shows 1.37 kN in the stand-up.

Simplifications: planar linkage at y = 0 (the servo bodies are at y 2.5 to 37.5 mm); lift applied as forces at the segment centres of gravity, scaled with rpm squared; no aerodynamic drag about the mast; rotor inertia is a placeholder (spin-up dynamics mean nothing); no shocks; bush friction mu 0.15 [assumed] applied from the pin reactions; winch placed on the straight run to the first channel; the servo position loop is a simple P loop (12 V at 5 deg of spool error) [assumed].

Model fidelity: right for kinematics (cord length to 0.1 mm, pin points from the CAD, ranges measured on the solids), blade pin loads (within 1 % of hand), and gross lock and stop behaviour. Not right for: impact forces at stops and jaws (soft contacts, time constant 2 ms), the toggle ends (hyper-sensitive to play, so the result there is a bound, not a number), cord friction, printed-part compliance, and anything dynamic in the spin-up.

## 10. (g) Files

| File | What |
|---|---|
| `README.md` | run commands |
| `actuators.json` | INTERFACE: 12 actuator instances |
| `parts_list.csv` | 74 rows |
| `parts_spec.json` | part solids for the body engineer's boolean check (servo boxes oriented and checked inside the zone, bolts, crank, coupler) |
| `mjcf/` | generated MJCF, `gen.py`, `smoke_test.py`, meshes |
| `stl/` | cord-channel segment STLs, `stl/parts/` pocket parts |
| `arms_checks.py`, `arms_checks_out.txt` | PASS/FAIL lines |
| `figures/` | four figures |
| `loads.json`, `cord_paths.json`, `tendon_check.json`, `sim_results.json`, `sim_traces/` | numbers behind the note |

Zone contract: pocket parts (servos, crank, coupler, bolts, cams) attach to the cap or band shell wall (see `mounted_on` in `actuators.json`). Servo boxes sit at r 88 to 120 mm, polar angle 29 to 100 deg, y -35.5 to 37.5 mm: inside the zone and not overlapping (boolean, 0 mm3). The positions of the W and Lk servos are mine and need the body engineer's agreement.

## 11. Untested hardware / unproven (ranked)

1. Group A leg-exit hinge order. The crank-rocker fails with 0.3 mm of play in joint 2 and the stand-up fails even with a preload. Unresolved: the stop at -12 deg and the hold against folding for joint 3 in propeller mode.
2. B body-hinge lock: 41 to 53 N m through two printed lugs and bolt housings into a 2 mm band wall. Not stress-checked in the shell.
3. Cord: friction through 217 deg of bend in Ø1.6 channels, UHMWPE stiffness and creep, anchor, threading in assembly, wear on printed grooves. Capstan factor 1.82 is an estimate.
4. Servo survival at 300 to 500 g spin acceleration, and the SCS0009 6 V supply.
5. Crank-rocker lugs and pins at 1.4 kN (and 1.6 kN at W/2): metal ends needed.
6. Stop pads: if a gust holds the blade on the stop, the hand moment is 3 to 8 N m, not the 0 to 1.9 N m of the model. Pad area is not designed.
7. Self-locking cam against 53 N of bolt friction, and bolt sensing (jaw present). No sensor measures passive hinge angles; the lock logic needs one.
8. Ball-mode shocks, and rolling shocks on the cord and the lock.
9. Slots in the slot floor and lugs for the coupler, and the jaw lugs, are not in the CAD.
10. Mass: the new drive is 12 servos, the blade study assumes servos on the blade. The mass and flight models are not updated.
