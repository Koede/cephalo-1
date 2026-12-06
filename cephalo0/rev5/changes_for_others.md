# Cephalo-0 rev 5: what the flight, body and electronics engineers must change

Read `cephalo0-rev5.md` first for the reasons. This file is the numbered list. Tags: [CAD] measured on the solids, [calc] hand number, [sim] MuJoCo run (`sim_results.json`), [repo] taken from a repo file, [assumed] a number I chose and did not measure. Arm frame: x outward, z up, y across, mm; polar angle from the bottom pole. A = arms 0 and 2 (cap rotor, 10 segments). B = arms 1 and 3 (band rotor, 7 segments).

Nothing in this list has been agreed with the three engineers. Every item is a request. Items marked OPEN are not solved.

## Flight engineer

F1. Blade geometry of A changes slightly. Inner radius 102.7 mm (rev 4: 107.7), outer radius 361.5 mm (361.7), propeller diameter 726.3 mm (726.7). B is unchanged: 132.3 to 325.3 mm. Rotor planes unchanged: A blade z -90.8 to -67.5 mm, B blade z -35.5 to -11.6 mm. Seams unchanged at 63.8 and 86.6 deg. [CAD, `blade_radii.py` with output in `blade_radii_out.txt`; diameter from `rev5_joints.json`] Please rerun the aero and the mass loop with the new A radii.

F2. Blade masses from the CAD (PETG 1.27 g/cm3 at 40 % fill [assumed], pins and bushes included): A 189 g (rev 4: 185 g), B 141 g (142 g). The blade carries no servo; all servos stay in the pockets. The flight study used 335 g (A) and 260 g (B) with servos on the blade, which gives hover root pulls of 2081 N and 1822 N [repo, quoted in `loads_out.txt`]. With the CAD masses the hover root pulls are A 1169 N at 1575 rpm and B 1136 N at 1805 rpm [calc]. The up-stop pad and pins are still sized to the study values (1.77 N m, 2.1 kN [task]). Please say which blade mass flight will really use.

F3. Group A deploy order changed. The crank servo swings the exit hinge to the propeller stop with the rotor at standstill (L2 retracts, hinge swings 0 to -60 deg, L2 extends, 2.8 s plus 0.6 s in the sim [sim]). Then spin to 200 rpm with the cord taut, pay out 29.0 mm of cord, then spin up to hover. B keeps cord payout and spin: payout 26.6 mm, swing 84.1 deg to the stop [sim]. In the sim the A deploy ends 14.4 s after the start of the run and the B deploy 10.9 s; the full deploy, flight, curl-in, stow and return takes 48.5 s (A) and 35.0 s (B) of sim time. The slew rates (winch 20 mm/s, crank 40 deg/s) are [assumed].

F4. Do not spin above about 200 rpm with the cord taut. At 200 rpm with the cord taut, A knuckle j3 yields to -11.9 deg (elastic cord, EA 2.5e4 N [assumed]) and the uncorded tail knuckles j7 and j8 open to -12.6 and -11.8 deg against their torsion springs (0.5 N m/rad [assumed]) [sim]. B at the same condition moves at most 4.1 deg (swing hinge) and 3.2 deg (j5). I did not test above 200 rpm taut. OPEN: the real safe speed depends on the real cord and spring.

F5. Blade tilt of B from lock play. The B body hinge is held by two Ø4 bolts at 24 mm with 0.3 mm play: 0.72 deg of tilt from the play alone [calc], 2.29 deg at hover in the model including soft contact, 1.58 deg with zero play [sim]. Please say if 2.3 deg is acceptable. A has no equivalent: its exit hinge stays within 0.01 deg of the stop when the lock play changes from 0.3 mm to 0.0 mm [sim].

F6. Pin and stop loads you can use for the rotor loads. A exit hinge pin 1177 N at 1575 rpm, 2014 N at 2060 rpm (hand 1169 and 2000 N). B body hinge bolts 1047 and 807 N at 1805 rpm, 1369 and 1050 N at 2060 rpm (44.5 and 58.1 N m with the two bolts at 24 mm; hand 41 and 53 N m [task]). B swing hinge pin 1143 N and 1488 N [sim]. The A stop carries 0.49 N m at hover and 0.75 N m at 2060 rpm in the sim, while the hand net moment about the exit pin is -2.8 N m at hover [calc]. I did not reconcile the two (rev 4 had the same gap). OPEN: please check the net moment about the A exit pin and say which one the stop must carry.

F7. Stance numbers for the ground controller [CAD]. Leg curl 12 deg per knuckle (rev 4: 6), no palm relief. Feet level within 0.1 mm, lowest point z = -210.2 mm, belly clearance 60.2 mm, foot circle radius 267.8 mm (arms 264.7, 271.0, 264.7, 271.0), tip margin 189.2 mm, tip angle 42.0 deg, maximum reach radius 303.5 mm. Leg swing: A 134 deg, B 156 deg from stowed. Stand-up per arm lifts a quarter of the robot (11.6 N at 1.186 kg [sim, repo mass]) by 55.6 mm (A) and 55.8 mm (B) with 12.0 N and 12.2 N in the foot [sim]. First foot contact at swing -111.2 deg (A) and -130.5 deg (B).

F8. Mass: arm with drive 357.7 g (A, rev 4: 352.6 g) and 345.7 g (B, 343.4 g) [CAD, `mass_table.md`]. Four arms: +14.8 g in total. Rotor mass used in the stand-up runs: 0.854 kg (A) and 0.871 kg (B) [CAD].

## Body engineer

B1. Pocket parts (the arm engineer's servos, in the arm frame, x outward, z up). Axis is the servo shaft, y is where the shaft sits across the pocket. [loads.json, `arms_actuators.json`, `stl/parts/*.stl`]

| rotor | part | axis x, z (mm) | polar, radius | y range of the body (mm) | top of part z (mm) |
|---|---|---|---|---|---|
| A | S_L crank servo STS3250 | 74.0, -58.0 | 51.9 deg, 94.0 | 2.5 to 37.5 | -41.4 |
| A | W winch STS3215 | 61.6, -78.8 | 38.0 deg, 100.0 | -35.5 to -0.5 | -48.3 |
| A | Lk selector SCS0009 | 86.6, -72.6 | 50.0 deg, 113.0 | 17.4 to 42.7 | -59.9 |
| B | S_L crank servo | 99.1, -25.8 | 75.4 deg, 102.4 | 2.5 to 37.5 | -11.7 |
| B | W winch | 70.7, -70.7 | 45.0 deg, 100.0 | -35.5 to -0.5 | -38.1 |
| B | Lk selector | 101.7, -21.6 | 78.0 deg, 104.0 | -32.7 to -7.3 | -9.0 |

With these, your suite gives 53 PASS and 0 FAIL, and the 4 ARMS-IF lines PASS: parts inside the pocket zone, below z = -32.8 for rotor A and below +6.0 for rotor B at r 86 to 125, turned 360 deg in 4 deg steps (2072 candidate pairs) meeting no fixed or other-rotor part [CAD]. My copy of your suite is in `body_check/` (only the two path edits in `body_params.py` and `body_checks.py`). To reproduce in your folder, point the arm-parts path at `rev5/stl/parts` and the actuator file at `rev5/arms_actuators.json`.

B2. Cuts the arm hardware needs in your rotor shells. The solids are in `body_cutters/body_cutter_A_arm_frame.stl` and `body_cutter_B_arm_frame.stl` (arm frame; place them with each arm's own rotation like any arm part). Volumes: A 3319 mm3, B 4860 mm3 [CAD]. Each cutter holds:
  a. The floor slit for the coupler plate: the swept plate (A plate 5.0 mm wide at y = 27.9, B plate 6.0 mm wide at y = 0, plus 0.3 mm clearance each side) intersected with the shell from 8 mm below the slot floor up to 1.2 mm under the skin. The pocket below that is your cavity.
  b. For B only: the plate path through your centre ear at the proud root hinge. The ear keeps two parts, each 4.7 mm wide. Please check them for strength: they carry the B body hinge pin load, 1132 N at 2060 rpm [sim].
  c. The cord guide hole, Ø2 at y = 0: A from (86.14, -92.37) at the slot floor to (78.77, -84.47), B from (133.47, -59.42) at the root hinge face to (104.25, -49.72) [CAD]. Each hole ends in your pocket cavity, 8 mm under the slot floor. Route the cord from there to the winch spool.
  d. Bolt bores Ø4.4 for the Ø4 lock bolts, in the pocket side walls at |y| 40 to 62 mm: A L2 at (109.22, -79.35), +y only. B L0 at (126.51, -39.44), both +y and -y. B L1 at (136.26, -28.96), +y only [CAD].

B3. NOT designed, you must: (1) bolt guide housings and the bearing surface for each Ø4 bolt in the shell wall (the bores are the only thing cut); (2) the three cam housings for the SCS0009 selectors (A one cam, 90 deg; B one cam, 180 deg, three bolts); (3) the cams must give the bolt strokes: A L2 8 mm, B L0 9 mm, B L1 8 mm [CAD]. The bores in the arm segments are cut; nothing was drawn for the cams or the bolts' jaws beyond the bores.

B4. Loads on your parts from the arms [sim]. B body hinge bolts into your wall: 1369 N and 1050 N at 2060 rpm each Ø4 bolt in single shear (109 MPa in the steel dowel; the wall bearing was not checked). A exit hinge pin load is carried by the tie plate: 2014 N at 2060 rpm (hand 2000 N); your tie plate A check (23.6 MPa on 88 mm2, about 2.08 kN) and tie bar B check (16.3 MPa on 112 mm2, about 1.83 kN) [calc from your check lines] sit on the study values and so cover the sim loads. Stand-up: no load goes into the rotor shells except the hinge pins.

B5. Accelerations at 2060 rpm on the servo mounts [calc, `loads_out.txt`]: A S_L 351 g (257 N), A W 292 g (158 N), A Lk 411 g (56 N), B S_L 470 g (344 N), B W 335 g (181 N), B Lk 483 g (66 N). Your mounts and the potting must take these.

B6. Mass and CG: the pocket parts are unchanged in mass (74.5 + 55 + 14 = 143.5 g per arm). Their positions moved, so your mass loop must read the new positions from `arms_actuators.json` and `stl/parts`. Crank and coupler links 9 g per arm and lever pin 0.5 g [assumed, `parts_list.csv`]; they are in `stl/parts/arm_*_crank.stl` and `arm_*_coupler.stl`.

B7. Interfaces that did NOT change: seams 63.8 and 86.6 deg, tie planes (A z = -85.52 mm, B z = -30.25 mm), pocket width |y| up to 45, rotor sweep annulus r 86 to 125 mm. [CAD]

## Electronics engineer

E1. 12 actuators, three per arm, one bus per arm [repo servo table, `arms_actuators.json`]. Arms 0 and 2 are group A, arms 1 and 3 group B.

| id | model | bus, bus id | supply | stall torque | stall current |
|---|---|---|---|---|---|
| arm0_W, arm2_W (A), arm1_W, arm3_W (B) | STS3215 | arm0_bus 1, arm1_bus 4, arm2_bus 7, arm3_bus 10 | 12 V | 2.94 N m | 2.7 A |
| arm0_SL, arm1_SL, arm2_SL, arm3_SL | STS3250 | arm0_bus 2, arm1_bus 5, arm2_bus 8, arm3_bus 11 | 12 V | 4.9 N m | 4.2 A |
| arm0_LK, arm1_LK, arm2_LK, arm3_LK | SCS0009 | arm0_bus 3, arm1_bus 6, arm2_bus 9, arm3_bus 12 | 6 V | 0.23 N m | 0.9 A |

The SCS0009 needs a 6 V rail (buck from the 12 V bus), 4 x 0.9 A = 3.6 A at stall. The STS3250 stall torque is "rated stall / 3 assumed in the repo" [repo]. Please confirm all three servo data against the datasheets: I did not.

E2. The crank servo (S_L) is now the single deploy actuator for group A: it swings the exit hinge 0 to -60 deg (propeller) and 0 to -134 deg (leg). Crank range A 150.8 to -24.8 deg (175.7 deg sweep, dead centre at both ends, over-centre stop 3 deg past the leg end), B 139.8 to -40.8 deg (180.6 deg) [calc, `arms_linkage.py`]. Position resolution 0.088 deg per count; a 0.5 deg gear backlash gives a swing error of 0.05 to 0.09 deg at the leg end and 0.46 to 0.49 deg mid-swing [calc].

E3. Torque and cord loads the servos must deliver [sim]:
  a. Crank, A propeller deploy peak 0.26 N m; A leg swing peak 0.29 N m; B leg swing peak 1.10 N m.
  b. Crank at stand-up (a quarter of the robot): A 2.47 N m (50 % of 4.9), B 2.82 N m (58 %). B needs 2.82 N m for part of a 5.5 s stand-up: plan the current (about 58 % of stall is roughly 2.4 A if current scales with torque [calc]) and the thermal limit; I did not model heat.
  c. After the leg end the servo can be switched off: sag 0.24 mm (A) and 0.52 mm (B) at W/4. The over-centre stop must be real.
  d. In propeller flight the A crank servo can be switched off; the stop and bolt L2 hold the blade. The links carry 10 N at hover and 18 N at 2060 rpm from their own centrifugal load [sim]. The B crank servo is not used in propeller mode.
  e. Winch cord force: A deploy 41.7 N, A and B leg swing 48.5 N and 48.4 N, taut cord at 200 rpm 76.8 N (A) and 40.0 N (B), stow curl 11.3 N (A) and 9.3 N (B) [sim]. Spool radius 10 mm, so 76.8 N is 0.77 N m on the winch servo, below the 2.94 N m stall. Cord travel from stowed: A 45 mm (propeller 25.0 mm, leg 36.2 mm of cord change [calc]), B 27 mm (propeller 22.5 mm, leg 10.6 mm). One count is 0.0153 mm of cord.

E4. Lock bolts. Move a bolt only at rotor standstill and with the arm unloaded; the B body bolts carry 1047 and 807 N at hover and cannot be pulled in flight [sim]. Strokes: A L2 8 mm, B L0 9 mm, B L1 8 mm [CAD]. The cam force needed was not modelled: the sim bolt actuator is an ideal position servo (forcerange 400 N [assumed]). OPEN: the cam rise angle (under 8 deg) and the SCS0009 torque (0.23 N m) were not checked against bolt friction or a jammed bolt.

E5. No lock sensing exists. A reed or tact switch per bolt is proposed, not designed: 8 switches (2 A arms x 1 bolt, 2 B arms x 3 bolts [calc]). Servo load read-back on the bus is all there is; a bolt with no jaw present cannot be detected.

E6. Order of commands (from the sim; the firmware is yours). A propeller: L2 out (retract) at standstill, crank to propeller, L2 in, spin to 200 rpm taut, winch payout 29.0 mm, spin to hover, crank servo off. A leg: L2 retract, the winch moves the cord in step with the crank (36.2 mm of cord change in all), crank to the leg end over-centre stop. B propeller: L1 retracts (L0 and L0n stay extended), spin to 200 rpm taut, payout 26.6 mm lets the swing hinge go to its stop, L1 extends into its propeller bore. Return is the reverse; every step of the stow cycle in the sim ends with the segments within 0.1 deg of stowed.

E7. Mass and power for the budget: servo masses 55 g, 74.5 g and 14 g per arm (143.5 g) are unchanged. Idle current and heat of 12 servos were not modelled.

E8. Not designed: the bus wiring through the rotors, slip-ring channels for four buses (this is your folder), the 6 V buck, the cam position end stops, any current limit.
