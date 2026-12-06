# Cephalo-0 body, version 2: rev 5 arms, power findings, open items closed, assembled MuJoCo robot

Folder: `/home/user/cephalo-1/cephalo0/body2` (copy of `../body`, which is untouched). Date: 2026-12-06. Work for the Cephalo-0 build pack. Rule followed (Forest, 2026-12-05): joints get their motion from real constraints and real actuators, never from a script posing CAD parts. Electronics are real parts driven by firmware-like code.

Tags: [CAD] from the solids in this folder, [calc] hand arithmetic or a script, [repo] read in this repository, [web] search-result text only, [recall] my memory, unchecked, [assumed] my choice, [sim] MuJoCo 4.1.0 result.
What changed from v1 is in `changes_since_v1.md`. Run commands are in `README.md`.

## 1. Outcome

1. **The body fits the rev 5 arms.** 248 parts and lumps (169 drawn, 79 lumps) pass 60 of 60 body checks: no part touches another across a full turn of either rotor, no body part enters a parked pocket, the rev 5 servos, crank, coupler and bolts touch no body part, the rev 5 pocket parts carried by each rotor sweep clear of everything, the lock drive parts clear every extended and retracted bolt, the steering stage clears at all nine corners, the CG is on the mast axis to 0.55 mm. The two v1 interface failures (A servos in the B spokes, B lock servo in the deck) are gone with rev 5. [CAD]
2. **Biggest problem: the B body-hinge lock has no load path yet.** One bolt carries 1369 N at 2060 rpm (1047 N at hover). As drawn the Ø4 bolt bends to 937 MPa. The shell cannot take the radial part of the force: its point stiffness is 50 N/mm, so 1369 N would move it 24 mm. The doubler bond shear is 1.87 MPa, too high to rely on. What is needed is a screwed doubler plus a CFRP strap to the B plate bar, a steel bolt with a lug bore that starts at y 38.5 (545 MPa) or a Ø5 bolt (279 MPa), and a steel insert in the arm lug. The strap is not drawn, and no model includes wall flexibility. Section 3. [calc]
3. **Two real rev 5 findings from the check script (2 ARMS-IF FAIL lines).** The retracted bolt L2 tail pokes 0.76 mm past the inner skin (r 148.8) and the retracted L1 tail 1.25 mm past it and 0.05 mm past the outer skin. The bolt axes must move inward by 0.7 mm (L2) and 1.18 mm (L1), or the stroke or length must shrink. Section 3. [CAD]
4. **Real mass is 5.002 kg raw, 5.260 kg in the closed loop** (x1.05 and 7.4 g blade-tip ballast). Hover is 1658 rpm (A) and 1900 rpm (B), 2.78 N m per rotor, 1255 W electrical, **3.06 min** on 64 Wh usable. Flight study 4.75 kg and 2.33 min; body v1 5.22 kg and 2.99 min; power study 3.10 min. The loop assumes 40 mohm pack resistance and 8.3 W loss per ESC (8.2 W at the power-study torque). Both are assumed or taken from the power study, not measured. Section 6. [calc]
5. **Park budget.** Per rotor the match-drilled flat pin passes (A 0.52 deg, B 0.34 deg, limit 0.573 deg) as in v1. But the arm sees the difference of the two rotors' errors: the A-to-B worst case is 0.86 deg with flat pins (RSS 0.38). A tapered-nose pin gives 0.43 deg. The cone is not drawn. MuJoCo catches both rotors within 0.40 deg (A) and 0.23 deg (B). Section 5. [calc, sim]
6. **Motor-off coast catch (T4) does not work from speed.** With the motor released or shorted the pin catches a rotor only up to 4 rad/s (38 rpm, rotor A, pin load 859 N of 1067 N) and 2 rad/s (19 rpm, rotor B, 540 N of 628 N). Hover is 174 and 199 rad/s. A free coast needs 45 s (A) and 58 s (B) to get down to those speeds. The required sequence: brake with the ESC alive (1.2 s at 50 A, 419 J and 480 J go back to the pack), creep at 0.1 to 0.3 rad/s with the pin out, cut the torque 0.15 deg before the index, pin in. If the ESC logic is dead (BMS under-voltage cut) no sequence works: land before 27 V. Section 5. [sim]
7. **Motor heat.** With a two-node model the winding is at 107 C at the end of the hover (82 K rise, stator-to-mast resistance 0.25 K/W [assumed]). At 2 K/W it is 150 C. That resistance is the number to bench-test. A winding NTC and an abort at 130 C are required. Section 5. [calc, assumed]
8. **Assembled robot in MuJoCo.** Body plus the four rev 5 arm models as real bodies with their real hinges, cord tendons, winch slides, bolt slides, crank and coupler loops, at rest in ball mode on a floor: loads, stays still, arms flush, mass 5009.6 g and CG equal the CAD list. 27 PASS lines (26 checks and the summary). Nothing is posed: every arm joint is at its zero. Section 7. [sim]

Checks in this folder: body 60 PASS 0 FAIL; ARMS-IF 8 PASS 2 FAIL (findings); body MJCF smoke 16 PASS; physics T0 to T4 27 PASS 0 FAIL; robot smoke 27 PASS 0 FAIL.

## 2. Layout and figures

Frame: sphere centre at the origin, +z up, arm k at azimuth 90 k deg (arm 0 on +x). Rotor A = bottom cap = arms 0 and 2. Rotor B = band = arms 1 and 3. Upper body fixed on the mast. Seams at polar 63.8 and 86.6 deg. [CAD]

- Arm pockets (45 mm below the slot floor, |y| <= 45, polar 25 to 100 deg) belong to the arm engineer. Rotor-carried parts at r 86 to 125 mm: rotor A parts below z -32.75 (blocker: B spokes), rotor B parts below z +6.0 (blocker: deck). [CAD, check]
- Stack from the top (z in mm): avionics three boards 50 x 50 x 8 at z 85.5 / 96.5 / 107.5; BMS on the pack top z 75.5 to 83.5; pack on the Y' tray; X' carriage; ESC boxes on the deck top z 11 to 23 at az 225 and 315; deck z 7 to 9; drum B and lock B; rotor B stack; rotor A stack (bearing pair 13.2 mm apart); drum A and lock A at the mast end.
- Figures (cut from the CAD solids): `figs/section_y0.png`, `section_x_diag.png`, `sections_z.png`, `sweep_zones.png`, new `lock_sections.png` (the three bolt axes with housing, bush, doubler, rev 5 bolt locked and retracted, and the skin radii), new `upper_body_plans.png` (ESC, pack, avionics levels), and the MuJoCo plots `physics_T1_spinup.png`, `T2_stage.png`, `T3_park.png`, `T4_coast.png`.

## 3. Rev 5 adopted (job a)

**Parts and cutters.** Pocket parts are read from `../rev5/stl/parts` and `../rev5/arms_actuators.json`; seams from `../rev5/cephalo0_joints.json`. The shell takes the rev 5 body cutters (arm slots, tub liners) and the proud B root hinge ears (3.87 mm proud at polar 66 deg; in the assembled robot only these ears leave the R 150 mm sphere). Each of the four arms is a set of CAD lumps (`arm_masses.py`): 10 segments (A, of which 0 and 1 are fixed to the cap) or 7 (B), three pocket servos, hardware. Rev 5 arm mass is A 357.7 g and B 345.7 g by its definition. Here A is 407.4 g (that 357.7 g, plus 52.8 g of fixed segments, minus the 3 g cam and housing placeholder) and B is 342.7 g (345.7 g minus 3 g). The 3 g is not counted because body2 draws and weighs those parts.

**Lock housings** (`body_housings.py`), for the three bolts L2 (A), L0 and L0n, L1 (B):
- bush O8 (y 40.3 to 46), housing O12 to y 62, cam sleeve O16 (y 50 to 60), cam lever starting 7 mm off the axis so it clears the retracted bolt;
- one 2.3 mm Al doubler per slot side, r 124 to 148.4, +-9 deg about each bolt, kept clear of the seam rims, Ø4.4 holes for every bolt on that side;
- A drive: shaft extension, horn, link. B drive: a cross torque tube O5 at (x 118, z -18) with three levers and cam links; the spot was found by `tube_search.py` (v1 spot hit the swept crank and coupler by 5.3 mm, the new one clears by 1.6 mm in silhouette; the 3D check meets 0 mm3 against the pocket parts, the swept coupler and the swept crank);
- all parts are clipped to the inner skin sphere (r 148.3).

**B body-hinge lock load path** (calcs section 7). Design load 1369 N per bolt (rev 5 simulation, 2060 rpm; hover 1047 N), moment 41 to 53 N m on two bolts at a lever of 24 mm. [repo, calc]

| item | as drawn | fix |
|---|---|---|
| bolt bending, Ø4, free length 4.3 mm | 937 MPa | lug bore starts at y 38.5: 545 MPa (needs steel above 708 MPa for SF 1.3); or Ø5: 279 MPa |
| bush bearing on 1.2 mm PETG + 2.3 mm Al | Al 74 MPa OK, PETG 143 MPa (PETG about 50 MPa) | the doubler must carry it, PETG alone fails |
| doubler bond | 1.87 MPa shear on 731 mm2 | 4 x M2 screws are the primary path, bond is secondary |
| skin as the path | 50 N/mm point stiffness, 24 mm | cannot be the path |
| CFRP tie strap, 6 x 3 mm UD from each doubler to the B plate bar | 68 MPa | needed, 4 straps, 10 g lumped as `tie_straps_B`, NOT drawn |
| arm lug (printed PETG) | 39 MPa bearing | steel insert (arm engineer, open) |

**Arm interface checks rerun** (`body_checks.py`, tag ARMS-IF): 8 PASS, 2 FAIL.
- PASS: pocket parts touch no body part (28 instances against 102 solids); servos, crank and coupler inside the pocket zone; rotor-carried parts inside the free sweep zone; pocket parts turned 360 deg meet nothing (2376 pairs, step 4 deg); lock drive parts clear of the rev 5 bolts extended and retracted (296 pairs); housings and levers clear of the servos, crank and coupler; the torque tube clears the pocket parts and both swept parts; retracted L0 tail inside the skin by 3.47 mm.
- FAIL (findings for the arm engineer): retracted L2 tail +0.76 mm and L1 tail +1.25 mm past the inner skin.
- No collisions among the 248 parts and lumps: all static pairs 0.00 mm3, rotors turned 360 deg against fixed parts and each other, stage at nine corners (worst overlap 0.02 mm3). [CAD]

## 4. Power findings absorbed (job b)

| finding | where it went | result |
|---|---|---|
| ESC 51 x 44 x 12, two | box 51.5 x 44 x 12, deck top at az 225 / 315, 2 mm Al plate. Under the deck both hit the B-carried pocket sweep (and the rev 5 B servo tops at z -9). | top of the plate to the stage tray 6.5 mm |
| rotor board slot 6 to 8 mm | slot 6 mm, board needs 5.6 | 0.40 mm margin; board OD 71.2 (r 35.6; r 36 intruded 2 mm3 into the pockets), ID 52 |
| BMS 62 x 30 x 8 | on the pack top z 75.5 to 83.5 | 2.0 mm below the lowest avionics board |
| 10 AWG phase leads through the mast bore | 6 leads 3.59 mm OD, 4 wall slots (13 mm for the leads, 14 mm for the brush leads) | bore fill 34 % by my list, 37 % by the power study, limit 40 %; lead length A 260 mm, B 197 mm |
| rotor-board enable and separate MCU supply | no extra ring: the enable is an MCU GPIO, the order comes over the data ring pair; a hardware enable line would need a 9th ring and the drum cannot grow (B drum top is 0.5 mm below the deck) | no CAD change |
| ESC loss 8.2 W each, 40 mohm pack | mass loop (section 6) | hover 3.06 min |

**Avionics room and what limits it.** Free column from z 85.5 to the top of the shell. Three 50 x 50 x 8 boards now; four 50 x 50 x 8 boards fit on an 11 mm pitch to z 135, a 60 x 60 board up to z 142. The largest square board is 168 mm at z 86, 131 mm at z 114, 84 mm at z 135, 49 mm at z 144. Limits in order: (1) the pack sweep: BMS top is at z 83.5 and the stage moves it +-30 mm below the lowest board; (2) the eye camera at +x (z 24 to 42): not a limit above z 45; (3) the shell radius: the top boards shrink to about 50 mm squares; (4) CG height: 100 g at z 110 lifts the CG 2.7 mm; (5) mass: 50 g costs 0.06 min; (6) three CFRP ribs only. Heat: still air in a plastic ball, 3 W is acceptable, 10 W is not [assumed]. [calc]

## 5. v1 open items closed (job c)

**Rotor bearings under the gyro couple.** Two 61806-2RS class bearings per rotor [recall: C 4400 N, C0 3000 N], now 13.2 mm apart (v1: 7 mm), 60 N wave washer preload [assumed]. H = 4.83 N m s per rotor. At a vehicle rate of 2 rad/s: couple 9.7 N m, 731 N per bearing (v1 span: 1379 N), static factor 3.8 (v1: 2.1), L10 2189 h (A) and 1910 h (B). At 1 rad/s L10 is 17500 h and 15200 h. A 5 % blade-pull asymmetry gives L10 above 5e6 h. Cost: the stack grows 1.4 mm at the top and the B stator sleeve is cut 2 mm (clearance 2.37 mm to the rotor A top collar). [calc]

**Motor thermal margin.** Two-node model (stator 204 g, C1 86 J/K; sleeve plus half the mast and deck 106 J/K; R12 0.25 K/W, R2a 4 K/W, all [assumed]). Copper 80 W per motor at 2.78 N m (2.1 times the rated 1.3 N m [web]). End of the 184 s hover: winding +82 K (107 C); at R12 0.5, 1, 2, 4 K/W: 115, 129, 150, 171 C. Options: stator +8 mm on A (57 W, 85 C, +56 g per motor), +4 mm on B (66 W, 94 C, +28 g); a KV 160 with a 2:1 stage is not workable on 8S (398 rad/s motor speed against 325 rad/s no-load); a 12 % larger diameter is blocked by the pocket sphere. Required: winding NTC and an abort at 130 C. A second hover needs a cool-down. [calc]

**Park lock budget.** Slot clearance 1.5 mm = 0.573 deg at R 150. Per rotor, match-drilled flat pin: A 0.52 deg, B 0.34 deg (v1 numbers confirmed); unmatched A 0.91 deg, so match-drilling is required. A-to-B relative: flat pin worst-case 0.86 deg, RSS 0.38; tapered-nose pin 0.43 deg (A 0.26, B 0.17 alone). Not in the chain: shell flexure between hub and slot under the lock reaction, and the arm's own mounting error in the shell. MuJoCo T3: caught from +-5 deg with +-0.3 N m disturbance within 0.40 deg (A) and 0.23 deg (B); creep approach 0.1 to 0.5 rad/s ends within 0.22 deg. [calc, sim]

**Motor-off coast catch (T4).** The rotor starts 10 deg out, pin spring-loaded on the surface, then given a speed toward the notch with the motor released (high impedance) or the windings shorted. Pin strength is a 6 mm cantilever, yield 600 MPa [assumed]: A 1067 N, B 628 N.

| rotor | released: caught up to | peak pin force there | next grid speed |
|---|---|---|---|
| A | 4 rad/s (38 rpm) | 859 N | 8 rad/s: position holds, pin overloaded (1704 N) |
| B | 2 rad/s (19 rpm) | 540 N | 4 rad/s: position holds, pin overloaded (1439 N) |

Below 0.3 rad/s (B at 1 rad/s shorted) the pin spring friction stops the rotor 3 to 9 deg short of the notch, so the speed loop must push it in (T3 does). The v1 question is answered: the catch fails from any useful speed. [sim]

**Retention of rotor boards and drum sleeves at 2060 rpm.** Rotor board 30 g: 43 N; 4 x M2.5 screws, 11 N each, bearing 2.7 MPa on FR4. Drum sleeve 35 g: 42 N, hoop stress 0.046 MPa. The sleeve retention (bond plus 3 x M2 screws) is not drawn; the risk is thermal fit. [calc]

**Mast wall slots.** Four slots (A phase az 0, z -119.5 to -113.5; B phase az 180, z -64.25 to -58.25; brush carrier slots az 90 and 270), no two in one azimuth line, 55 mm or more apart in z. Net second moment 67 % and 63 %; with Kt 3 and a 2 rad/s gyro couple of 9.7 N m: 32 and 34 MPa against 6061-T6 yield 275 MPa [recall], factor 8. Landing shocks are not checked. [calc]

**Balance weights and trim.** The v1 brass slugs had 0.03 mm of CG authority and are removed. CG at stage zero is 0.55 mm off the axis in the CAD. Trim: pack and BMS shifted on the tray up to 1.5 mm (0.16 mm of CG), two steel ballast cups on the stage outrigger ends (+-0.21 mm each), and the stage neutral (1 mm of CG costs 9.6 mm of the 30 mm steering travel). Scatter (arm masses +-3 g, harness 70 g +-20 mm, pack seating +-1 mm) is about 0.32 mm. Weighing the real vehicle is still needed. [calc]

## 6. Mass, CG and inertia (job d)

| | flight study | body v1 | power study | **body2** |
|---|---|---|---|---|
| mass | 4.746 kg | 5.224 kg | n/a | **5.260 kg** (raw 5.002 kg) |
| hover rpm A / B | 1575 / 1805 | 1653 / 1894 | | 1658 / 1900 |
| torque each | 2.51 N m | 2.76 N m | 2.76 N m | 2.78 N m |
| electrical | | 1285 W | 1230 W (bus) | 1255 W |
| hover time | 2.33 min | 2.99 min | 3.10 min | **3.06 min** |

Mass groups from the CAD list: rotor A parts 1384 g, rotor B parts 1357 g (these two include their share of the arm lumps, as the list is by owner), fixed body 2262 g; the four arms are 1500 g (A 2 x 407.4 g, B 2 x 342.7 g). Spin inertia about the mast: I_A 0.0278, I_B 0.0243 kg m2 (v1 0.0422 / 0.0368). Angular momentum at hover H_A = H_B = 4.83 N m s; the 7.4 g ballast is on rotor A at r 0.32 m (the loop picks the side from the sign of the mismatch). Envelope: 4.86 kg gives 3.57 min, 5.66 kg gives 2.62 min. ESC loss: 8.2 W at 2.763 N m, scaled with torque squared, ring harness 2 mohm, fixed loads 29.1 W from `power_budget.json`, 8S pack 2.7 Ah with 40 mohm [assumed], land by 27 V. [calc]

Where my 3.06 min differs from the power study's 3.10 min: the power study ran at its own mass; here the mass is 5.26 kg and the electrical load is 25 W higher. The flight study value of 2.33 min was for 4.75 kg and the drive efficiency 0.72; the real drive is 0.83.

## 7. MuJoCo body model v2 (job e)

**Body model** (`mjcf/cephalo0_body.xml`, `_fixed.xml`, `body_mjcf.py`): 14 degrees of freedom, all real joints (free body, two rotor hinges, two crank hinges, two stage slides, two lock pin slides). The arms are welded child bodies `arm0..arm3` of the rotors (propeller pose, mass, centre and inertia tensor from the CAD lumps). No mocap, no equality constraints. Physics tests (`body_physics.py`), 27 PASS:
- T0: mass 5009.6 g and CG equal the CAD list; arm masses equal the lumps; rotor inertias.
- T1: both rotors reach hover speed (FOC loop on 8S, peak current 48.6 A, duty below 0.9); motor torque equals aero torque (2.82 / 2.83 N m against 2.78); free body yaw peaks at 0.017 rad/s through the spin-up with the ballast; reaction on the free body matches within 10 %.
- T2: stage slide follows 40 mm sin(crank angle) at nine corners (error 0.1 mm), CG shift equals the CAD prediction, servo torque inside stall, unpowered hold drifts 0.15 mm at 20 deg tilt if the servo breakaway is 0.1 N m (the real breakaway is unknown).
- T3: park lock (above). T4: coast catch (above).

**Assembled robot** (`robot_mjcf.py` writes `mjcf/cephalo0_robot.xml`; test `mjcf/robot_smoke_test.py`). Built by copying the rev 5 arm generator output (`rev5/mjcf_gen.py build(g, "prop")`) and attaching it to the cap (rotor A, arms 0 and 2) and the band (rotor B, arms 1 and 3): every name gets the prefix `a{k}_`, angles are converted to radians, the mount body is turned 90 k deg, meshes are the rev 5 arm meshes (copied to `mjcf/arm_meshes/`; `rev5/` is not written to). The rev 5 placeholders are replaced by the CAD lumps: mount (fixed segments, winch spool), segments with the hardware that sits on them and the tip ballast, bolts 3 g, servos with their box inertia. A floor and three concentric R 150 mm contact spheres on the cap, band and upper body (rolling resistance 0.5 mm [assumed]); the ball rests on the floor at the bottom pole.

Smoke test (27 PASS 0 FAIL): 72 bodies, 55 joints, 20 actuators, 122 sensors, 4 tendons, 2 equalities load; total mass 5009.60 g against the CAD list 5009.56 g (ball mode, 248 parts and lumps plus 7.4 g ballast); CG within 0.01 mm of the list (x -0.509, y -0.205, z -18.54 mm; in ball mode the arms are stowed, so z differs from the propeller-mode -30.6); each arm mass equals its lumps; 4 s at rest on the floor: no hinge moves more than 0.125 deg (a2_crank), no slide more than 0.001 mm, the ball moves less than 0.5 mm/s at the end; the outermost arm point is at R 150.000 mm at the file's pose and 150.107 mm after settling (limit 0.15 mm); the B root hinge ears stand 3.865 mm proud (rev 5 design); cords are at their stowed length (206.7 mm A, 197.7 mm B); all bolts are in their jaws without a command; commanding `a0_bolt_L2_act` to 8 mm moves the joint and the sensor reads 8.00 mm. The coupler links chatter up to about 1 rad/s in short bursts (4.5 g link on a soft equality loop with the crank servo unpowered); this is a modelling artefact and is printed as INFO.

Names: full generated table in `mjcf/ROBOT_NAMES.md` (every joint with type, range and what drives it; every actuator with ctrl range and meaning; sensors; tendons; equalities). In short:
- Body: joints `Ffree, hingeA, hingeB, slideX, slideY, hingeCX, hingeCY, slideLA, slideLB`; actuators `motorA, motorB` (duty -1..1), `servoX, servoY` (rad), `pullA, pullB` (1 = pull pin); sensors `encA, velA, encB, velB, posCX, posCY, posX, posY, posLA, posLB, tauA, tauB, cg, vcg, quatF, wF`.
- Arm k: joints `a{k}_j{i}` (segment hinges, q = delta from stowed, + counter-clockwise from +x toward +z), `a{k}_winch` (slide), `a{k}_bolt_{L2|L0|L0n|L1}` (slide, 0 = in the jaw), `a{k}_crank` and `a{k}_coupler` (arms 0 and 2); actuators `a{k}_winch_motor` (volts, -12 to 12), `a{k}_crank_motor` (arms 0, 2), `a{k}_bolt_*_act` (position target in m, 0 to stroke); sensors `a{k}_cord_len`, `a{k}_q{i}`, `a{k}_F{i}` and `a{k}_T{i}` (pin force and torque), `a{k}_winch_x`, `a{k}_bolt_*_x`; tendon `a{k}_cord` (one-sided: slack below the stowed length); equality `a{k}_coupler_pin` (arms 0, 2).

Fidelity statement: rigid bodies; the arms attach to rigid cap and band bodies, so shell flexibility is not in the model (the lock load path is hand calculation only); no aero in the MJCF (apply it from outside as in `body_spec.json`); B leg-exit crank and coupler (9 g) are a lump on the mount (the linkage is in the rev 5 leg model only); spheres are contact proxies, rolling over the seams is not modelled; ideal bearings, no slip-ring drag.

## 8. Decisions for Forest

1. **Tapered-nose park pin.** Needed because the flat pin gives 0.86 deg A-to-B against 0.573 deg. Recommended: adopt it (A and B), draw the cone and match-drill.
2. **Arm engineer changes.** Move the bolt axes L2 inward 0.7 mm and L1 inward 1.18 mm (or shorten stroke); lug bore starts at y 38.5; steel insert in the lug; Ø5 bolt is the safer fix (279 MPa). Recommended: Ø5 bolt and the 0.7 / 1.18 mm shifts together.
3. **B lock load path.** Approve screwed doublers and four CFRP straps (10 g, not drawn) and a wall test before the first loaded flight. Alternative: a stiffer band wall with a local CFRP lay-up.
4. **Motor thermal.** Bench-test R12 first; fit the NTC in any case. If R12 is above 0.5 K/W, add stator length (A +8 mm for +56 g, B +4 mm for +28 g; together about 0.1 min of hover).
5. **ESC on the deck top.** Accept (under the deck is blocked by the B-carried sweep). The boxes sit on 2 mm Al plates at the two free deck diagonals, 6.5 mm below the stage tray.
6. **Landing rule.** Land by 27 V pack voltage and keep the ESC alive until both pins are in. Recommended: write it into the firmware requirements.
7. **No 9th slip ring** for the rotor-board enable. Recommended: keep it on the data ring pair.

## 9. Files and how to run

See `README.md`. `./run_all.sh` rebuilds everything in about 2 minutes. `body_spec.json` is the interface file (version 2).

## 10. Untested hardware / unproven (ranked)

1. **B lock wall path.** Strap and screws not drawn; no FEA, no bench; all models use a rigid wall. If it fails, B arms cannot hold the propeller pose under load. Needs a wall test at 1369 N per bolt.
2. **Bolt steel and lug.** 937 MPa as drawn; steel grade, hardening and the arm lug insert are unknown. The rev 5 lug is printed PETG.
3. **Winding temperature.** Every thermal constant is assumed, R12 most of all; the motor itself (RO80 KV105 class) is known only from search text and runs at 2.1 times its rated torque.
4. **Park accuracy and the coast catch.** Tapered cone not drawn; match-drilling tolerances assumed; shell flexure and the arm mounting error are not in the chain; pin strength assumes yield 600 MPa on a 6 mm cantilever; T4 is a rigid-body simulation of the pin and a notch, the real impact and the lead-in friction are not known.
5. **ESC and pack numbers.** ESC loss (8.2 W) comes from the power study; pack resistance 40 mohm is assumed; the BMS cut-off behaviour is a document statement. The 3.06 min depends on them.
6. **Bearings.** C and C0 are from memory for a 61806 class bearing; the preload value and the effect of the 10 um clearance are assumed; no life test.
7. **Slip rings.** Commodity rings are rated near a few hundred rpm; these run at 1650 to 1900 rpm; the custom drum rating is unknown. Servo moves must be serialised per rotor (one servo above 1 A at a time).
8. **Assembled robot.** Only the ball-mode rest state is tested. The deployment (bolt retract, winch pull, propeller swing) with rotors on hinges and the arms under rotor motion has not been run; B leg-exit is not in the model; the coupler loop chatters when the crank servo is unpowered.
9. **Mast wall slots, landing shocks, retention of drum sleeves.** Hand checks only; landing and ball-mode shocks not checked; the sleeve retention is not drawn.
10. **Stage.** STS3215 breakaway torque is unknown (T2 holds only if it is above about 0.1 N m); CG scatter and the real mass need a weighing.
11. **Avionics.** Boards are volumes, not designs; the heat limit (3 W) is assumed.
