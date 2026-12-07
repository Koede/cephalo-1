# Cephalo-0 body, version 3: rev 6.1 arms, new park mechanism, pose sensing, ESC boxes

Folder: `/home/user/cephalo-1/cephalo0/body3` (copy of `../body2`, which is untouched). Date: 2026-12-06. Work for the Cephalo-0 build pack. Rule followed (Forest, 2026-12-05): joints get their motion from real constraints and real actuators, never from a script posing CAD parts. Electronics are real parts driven by firmware-like code.

Tags: [CAD] from the solids in this folder, [calc] hand arithmetic or a script, [repo] read in this repository, [web] search-result text only, [recall] my memory, unchecked, [assumed] my choice, [sim] MuJoCo 4.1.0 result.
Run commands are in `README.md`. What the other engineers must change is in `changes_for_others.md`.

## 1. Outcome

1. **The body fits the rev 6.1 arms and has a park that works in simulation.** 284 parts and lumps (206 drawn, 78 lumps). Body checks 61 PASS, 1 FAIL; ARMS-IF 10 PASS, 0 FAIL; body MJCF smoke test 16 PASS; physics T0 to T4 27 PASS, 0 FAIL; assembled robot smoke test 22 PASS, 4 FAIL. The 1 body FAIL and the 4 robot FAIL lines are explained in section 8. None of them was loosened to pass. [CAD, sim]
2. **Biggest problem: the A rotor has no free place to park, and the unit I found sits in a layer with 2 mm to spare.** At r 43 to 110 mm the A arm hardware reaches z -41 and the B arm hardware reaches z -88, so no layer is free. Only the annulus r 110 to 134 mm separates them (A hardware up to about z -57, B hardware down to about z -58; occupancy probe `out/probe.py` and the sweep checks, which turn both rotors through 360 deg). The two seam pins (r 121 mm, az 143 and 323) go into that annulus. With the tip retracted at z -55 they clear the A hardware by 2 mm (z -56 gave 3.2 mm3 of overlap) [CAD sweep]. The seam servo has force margin 1.76 over detent plus friction with the horn at 11 mm, and the horn drawn is 8 mm (too short for the 18 mm stroke). The bistable detent is not in the simulation and nothing here is built. Section 4. [CAD, calc]
3. **Park concept.** Two bistable servo pins with a 15 deg nose and a hardened bush. B is pinned to the fixed body first (pin on the deck underside, up into a bush in the B drum flange, r 33 mm, stroke 8.5 mm). Then A is locked to B by two seam pins on rotor B going down into lugs on rotor A (stroke 18 mm). The body2 flat pin gave 0.858 deg A-to-B error against 0.573 deg of slot clearance. The v3 chain gives 0.115 deg A-to-B (RSS 0.047), B 0.291 deg worst case (RSS 0.139), A to the fixed body 0.406 deg worst case (RSS 0.147). Tolerances are assumed, not measured. [calc]
4. **Park works in MuJoCo with contacts.** B is caught from -5 to +5 deg offsets with a 0.3 N m disturbance (worst excursion 0.30 deg), A from -3 to +3 deg (0.32 deg). Creep at 0.1 to 0.3 rad/s with the torque cut 0.15 deg early ends in the bush within 0.21 deg (B) and 0.20 deg (A). Motor-off coast catch: B up to 4 rad/s, A up to 8 rad/s released; with a factor 1.5 on the pin yield load, B 2 and A 4 rad/s. Hover is 217 and 185 rad/s, so the ESC must brake first (1.4 s at 50 A). A released at 0.3 rad/s stalls 2.5 deg short on the pin friction alone, so the creep must be powered. The contact is soft, so part of the 0.3 deg excursion is model compliance. [sim]
5. **Pose sensing.** `rev6/pose_table.json` exists and is used (the task text said it did not). The angle part of every pose bit comes from servo position feedback on the existing bus, using the table's windows. The only new sensors are 8 Hall bolt-in switches (1 per A arm, 3 per B arm). The six masks 0x09, 0x12, 0x24 do not change. No conductor crosses a hinge or a slip ring. The B propeller winch window and the stowed windows in counts are not in the table. Section 5. [repo, calc]
6. **Mass and hover.** Raw mass 5.140 kg (body2 5.002 kg); closed-loop mass 5.421 kg (body2 5.260 kg). Hover is 1770 rpm (A) and 2076 rpm (B), 2.83 N m per rotor, 1363 W electrical, **2.73 min** on 63.9 Wh usable (body2 3.06 min). Flight study 4.75 kg and 2.33 min. The loop uses 40 mohm pack resistance (assumed) and 8.2 W ESC loss (power study). Section 9. [calc]
7. **ESC boxes grew to the design2 size** (58.5 x 49.9 x 14.6 mm PETG on a 2 mm Al plate). The far corner is 1.67 mm from the inner skin. Heat: design2's box reaches 63.2 C at max thrust held 184 s against a 60 C PLA-class limit. The v3 housing reaches 53.9 C (one-node) and 43.8 C (two-node), because of more thermal mass and surface. These are lumped numbers with assumed constants. Section 6. [calc, assumed]
8. **The B body-hinge lock path is now drawn:** screwed doublers and CFRP straps (bolt O5 in rev 6, 279 MPa; strap 68 MPa). The wall flexibility is still in no model. Section 7. [CAD, calc]
9. **Assembled robot in MuJoCo with the four rev 6.1 arm models:** loads, mass and CG equal the CAD list (5164.07 g, CG z -17.9 mm, ball mode). Nothing is posed. Three of the four robot FAIL lines are in the rev 6.1 A-arm model itself: the arm engineer's own `rev6/mjcf/cephalo0_phys.xml` gives the same 0.2084 deg drift. Section 8. [sim]

Checks in this folder: body 61 PASS 1 FAIL; ARMS-IF 10 PASS 0 FAIL; body MJCF smoke 16 PASS; physics T0 to T4 27 PASS 0 FAIL; robot smoke 22 PASS 4 FAIL.

## 2. What changed from body2, and why

| # | Change | Why | Where |
|---|---|---|---|
| 1 | Arms rev 5 -> rev 6.1 (canted hinges, A exit +16.860 deg, B swing -14.335 deg; stops A -63.233 / B j1 -87.453 propeller; B bolts O5 with steel insert; rev 6 swing pockets) | the arm engineer's current design | `body_params.py` (rev5 names kept as aliases of the rev 6 modules), `rev6_cache.py`, `body_housings.py` |
| 2 | Real rev 6 swing pockets cut from every body part (`cut_pockets`); body cutters from `RF.body_cutter` | the generic pocket zone is larger than the real pocket | `body_design.py` |
| 3 | Park: flat pin + solenoid at the A pole disc and flat pin + servo at the B flange removed. New: B pin on the fixed body, two seam pins on rotor B into lugs on rotor A; tapered nose, hardened bush | A-to-B error 0.858 deg > 0.573 deg; no free layer for an A pin to the fixed body | `park_parts.py`, `park_mjcf.py`, `park_spec.json` |
| 4 | Pose sensing: 8 Hall bolt-in switches + servo position feedback; rotor MCU LOCK1..6 pins reused | the pose bits had no source in body2 | `pose_sense.py`, `pose_sense.json` |
| 5 | ESC housing 51.5 x 44 x 12 -> 58.5 x 49.9 x 14.6 mm, plate 2 mm, hold-up capacitors 2 x 100 uF | design2 board size and thermal finding | `body_design.py`, `body_calcs.py` sections 14 to 16 |
| 6 | Sensor board O22 x 8 mm at the mast end (replaces the flow/ToF board and the A lock nose) | design2 sensor board | `body_design.py` |
| 7 | Rotor board height 6.0 -> 5.6 mm | design2 power report | `body_params.py` |
| 8 | Sweep annulus 86..125 -> 110..134 mm (labelled changed criterion) | the layer where rotor hardware separates | `body_checks.py` |
| 9 | Snap covers (window covers) excluded from the r <= 148.8 check (labelled changed criterion); new sweep check of arm hardware against the rings | covers are flush to the sphere by design; the new park needs the hardware sweep proven | `body_checks.py` |
| 10 | New check: no part enters the REAL swing pocket | the generic envelope check FAILs for a reason that has to be shown, not asserted | `body_checks.py` |
| 11 | Housing and sleeve trims against seam rings and fixed shell (218 mm3 total) | rev 6 housings meet the rings | `body_design.py` `trim_clashes` |
| 12 | CFRP straps drawn (yoke strap + per-bolt straps) instead of a 10 g lump | the load path is now a part | `body_housings.py` |
| 13 | Telemetry field `theta_mech` (16 bit, 0.00549 deg/LSB) | the park needs the mechanical angle; angle14 is electrical | `park_spec.json` |
| 14 | Mass loop at 16 deg blade incidence with the rev 6 sim scaling (5.26 kg gives rpm 1744 / 2045, Q 2.743) | rev 6 uses 16 deg; body2 used 18 | `body_mass_loop.py` |
| 15 | MJCF: new park joints (`slideLB` = B pin on F, `slideLA` = the two seam pins on rotor B), contact meshes, friction loss 0.5 N | new park | `body_mjcf.py`, `park_mjcf.py` |
| 16 | Robot MJCF uses the rev 6.1 arm generator; helper-body mass taken out of the winch lump so the total equals the CAD list | rev 6.1 | `robot_mjcf.py` |

Mass changes (raw list, body2 5002.2 g -> body3 5140.1 g, +137.9 g) [CAD]: park hardware +72.2 g (97.0 g new, 24.8 g old removed); ESC housings, plates, capacitors +45.3 g; straps +15.7 g; remainder +4.7 g (rev 6 housings, doublers, segments, shell trims). The sensor board (8 g) replaced the flow board (8 g).

## 3. Layout and figures

Frame: sphere centre at the origin, +z up, arm k at azimuth 90 k deg (arm 0 on +x). Rotor A = bottom cap = arms 0 and 2. Rotor B = band = arms 1 and 3. Upper body fixed on the mast. Seams at polar 63.8 and 86.6 deg. [CAD]

- Park pins are in the figure `figs/park_pin.png` (B pin plane az 90, seam pin plane az 143, nose in the bush). ESC box: `figs/esc_box.png`. Pose sensors and logic: `figs/pose_sensors.png`. Lock-path sections through the three bolt axes: `figs/lock_sections.png`. Others: `section_y0.png`, `section_x_diag.png`, `sections_z.png`, `sweep_zones.png`, `upper_body_plans.png`, and the MuJoCo plots `physics_T1_spinup.png`, `T2_stage.png`, `T3_park.png`, `T4_coast.png`.
- Stack from the top (z in mm): avionics three boards at z 85.5 / 96.5 / 107.5; BMS on the pack top z 75.5 to 83.5; pack on the Y' tray; X' carriage; ESC boxes on the deck top (plate z 9 to 11, housing to z 25.6) at az 225 and 315; deck z 7 to 9; B park pin and bracket under the deck (z -17.5 to 7) at r 33, az 90; drum B; rotor B stack; seam units at r 121 (pin tip retracted z -55, engaged z -73, lug z -73 to -63); rotor A stack; sensor board at the mast end (z -148 to -140). [CAD]
- Arm pockets are the real rev 6 swing pockets; rotor-carried parts follow the sweep zones in `body_spec.json` (`sweep_zones`, r 110 to 134 mm: A parts below z -56.0, B parts between z -62.0 and the deck at z 6.0). [CAD, check]

## 4. Park mechanism (design of record)

Full numbers are in `park_spec.json`. Summary:

- **Pin.** O6 land, 6 mm nose at 15 deg half angle, tip O2.8, 17-4PH H1025 (yield 1000 MPa [recall], certificate not seen). Bush O8 with bore 6.014 mm and a 30 deg funnel, mouth O8, depth 1.72 mm. Capture: +-4.5 deg at r 33 (B) and +-1.2 deg at r 121 (seam). The seam lug is 16 mm wide, so the pressed pin sits on it only within +-3.8 deg. [calc]
- **Drive.** SCS0009-class bus servo (14 g, 0.23 N m [recall]), one per pin unit, bistable detent 8 N (holds at both ends with no power, fails as it is), compliant link 1 N/mm with 5 N preload. B stroke 8.5 mm, horn 6 mm, 38 N at stall, margin 3.2 over detent plus friction. Seam stroke 18 mm, horn 11 mm needed, 21 N at stall, margin 1.76. [calc]
- **Strength.** Cantilever bending capacity at yield: B pin 2610 N, seam pin 1325 N each. Loads in service: B 14 N at the 0.47 N m creep cap, 30 N at the 1.0 N m plant cap; seam 2 to 4 N each. The pin is the fuse: bush bearing at the yield load is 92 MPa (B bush) and 22 MPa (seam bush). [calc]
- **Sequence.** ESC brake from hover to below 2 rad/s (50 A cap, 1.4 s, 509 to 597 J back to the pack); index search about 1 rad/s (at most 6.3 s per turn); B first: creep 0.1 to 0.3 rad/s with the pin pressed 5 N on the flange face; torque cut 0.15 deg before the bush (firmware `cx_esc.c`); pin drops in. Then the seam index relative to B, the same creep, both seam pins down. About 9 s in all. To unpark, command the pin out before any torque. [calc, repo]
- **Torque path while parked.** A, cap spokes, two seam lugs, seam pins, band B, B spokes and the B drum flange, B pin, bracket, deck, mast. The B pin carries both rotors (86 N m at yield). [calc]
- **F4 (BMS cut-off in flight, physics A6.2).** The 0.34 to 6.5 kN "pin" loads in that report are the arm lock bolts. The park pins are retracted in flight. If a drop happened with a pin engaged, 6.5 kN is 2.5 times (B) and 4.9 times (seam) the pin yield load. [calc, repo]
- **Alignment budget** (slot clearance 1.5 mm at R 150 = 0.573 deg): B 0.291 worst / 0.139 RSS; seam (A to B) 0.115 / 0.047; A absolute 0.406 / 0.147 (71 % of the clearance at worst case). Not in the chain: flexure of band and cap under the park torque. [calc]

## 5. Pose sensing

Full detail in `pose_sense.json`. Pose from the existing servo bus (crank and winch positions, 4096 counts per turn, 0.08789 deg per count) with the windows of `rev6/pose_table.json` (loaded stops: A leg -134.2 deg, B j0 leg -155.1 deg; lock windows +-1 deg stow and propeller, +-1.5 deg leg). One omnipolar Hall switch (TI DRV5032 class [recall]) with a 2 x 1 mm N45 magnet in each bolt tail: bolt in = low. 8 switches in all. The six bits are computed in the rotor MCU firmware from the bolt-in inputs and the servo counts and go out in the existing status field, so the masks 0x09, 0x12, 0x24 do not change. The rotor MCU (STM32G071KB) has 30 of 30 pins used; the six LOCK1..6 pins become bolt-in inputs (A uses 2, B uses 6). A broken wire reads "bolt not in", so the stand-up faults instead of walking (safe direction). The leg bit has no bolt: it is held by the crank toggle, and the A leg window is 328.7 crank counts wide near dead centre, so the leg bit must not be used as a position measurement. [calc]

Open: the B propeller winch window is not in the table; stowed windows in counts are not in the table (I used +-12 counts, a calculated number); the Hall places and the magnet pockets are assumed; the cosim `world.lock_bits` must be replaced by the same function.

## 6. ESC box, boards, thermal

- ESC housing 58.5 x 49.9 x 14.6 mm (board 55.5 x 46.9 x 11.6 plus two 1.5 mm walls [repo power2 s7]) on a 2 mm Al plate, 15.8 g PETG and 16.8 g Al each. Far corner at r 147.13 mm: 1.67 mm from the inner skin (power2 says 1.17 mm). Housing top z 25.6, tray bottom z 29.5: 3.9 mm. [CAD]
- Heat (design2 `s_thermal` one-node model, C 42 J/K, R 6.19 K/W, reproduces its 63.2 C): this body at max thrust held 184 s with the design2 box 62.3 C; with the v3 housing (90 cm2, 67 J/K, R 5.78 K/W) 53.9 C one-node and 43.8 C two-node. PETG limit about 75 C [recall]. Steady hover held for ever would stay above 60 C for any housing here; the 3 min flight does not get there. A closed-ball heat run is still needed. [calc, assumed]
- Hold-up: 2 x 100 uF 50 V cans beside each housing (design2 needs 84 uF). Ripple and ESR are not checked. [assumed]
- Rotor board 5.6 mm in an 8 mm slot (2.4 mm free); no mezzanine fits (8.6 mm needed). Cable bend radii: 10 AWG phase lead needs 10.5 mm at 3 x OD, 12 mm is available at the mast bore. [calc]
- Motor winding: unchanged from body2 in method (two-node, R12 0.25 K/W assumed): 101 C at the end of hover; 144 C at R12 2 K/W. R12 is the number to bench-test. [calc, assumed]

## 7. B body-hinge lock path in rev 6.1

Bolt O5 with a steel insert, bush nose from y 38.5: 279 MPa at 1369 N and a lever of 2.5 mm (O4 would be 501 MPa). The skin cannot carry the radial part (50 N/mm point stiffness, 24 mm of movement at 1369 N), so the load goes by screws into the Al doubler (2.3 mm, 2 x M2) and by a CFRP strap (6 x 3 mm UD, run 68 mm) to the B plate bar end: strap 68 MPa against 600 MPa allowable [recall]; strap lap on the doubler 8.2 MPa; doubler bond to the PETG wall 2.7 MPa (factor 0.7 to 1.4: the screws carry the rest). Retracted bolt tails: L2 0.49 mm and L1 0.29 mm inside the inner skin (r 148.8), L0 4.71 mm. These margins are close and CAD-only. [calc, CAD] None of the models has a flexible wall. [fidelity statement]

## 8. Checks and tests, and what failed

**Body checks (`out/checks_out.txt`): 61 PASS, 1 FAIL.** The FAIL is "no body part enters an arm pocket (parked pose)": it uses the generic envelope (|y| <= 45, polar 25 to 100 deg, inner 3D radius 78.5 to 83.5 mm), which is larger than the real rev 6 swing pocket. It names 7 grazes: rotor_board_A 1.6 mm3, ESC plates 13.1 mm3, ESC housings 3.3 mm3, snap covers 112.9 mm3. All body parts are cut by the real pocket in `body_design.cut_pockets`, and the **added check "no body part enters the REAL rev 6 swing pocket" PASSES (129 solids, each below 0.05 mm3).** The generic check stays in the list and stays FAIL. [CAD]

Criteria changed in body3 (labelled, not bent):
- Rotor sweep annulus 86..125 mm -> 110..134 mm. Reason: the layer where rotor hardware separates (section 1, item 2). The check tests the same thing in the new annulus; the old annulus has no free layer.
- Snap covers excluded from "every interior part lies inside r <= 148.8" (they are flush to the sphere by design).
- New: hardware-vs-rings sweep check and the real-pocket check.
- Robot smoke test line "park lock pins rest on their engaged stops (+0.5 / -0.5 mm)" -> "park pins stay at engaged q = 0 within 0.05 mm" (the v3 pins are bistable servo pins; body2 had spring pins).

**Body MJCF smoke test: 16 PASS.** **Physics T0 to T4: 27 PASS.** T1 once failed in an intermediate run (reaction test 12.4 % against 10 %); it passed after the mass loop re-ran. I did not find the cause. [sim]

**Robot smoke test: 22 PASS, 4 FAIL** (`out/robot_smoke_out.txt`). The mass test failed by 0.24 g at first: the arm model has two helper bodies (winch slide 0.01 g, crank slot slide 0.1 g on A arms) that are not in the CAD list. Their mass is now taken out of the winch lump (labelled in `robot_mjcf.py`), and the test passes with its 0.1 g limit unchanged.

| FAIL | Value | Limit | Cause |
|---|---|---|---|
| no hinge moves more than 0.2 deg in 4 s | 0.2084 deg (a2_j2) | 0.2 deg | the rev 6.1 A exit hinge; same number in the arm engineer's own `rev6/mjcf/cephalo0_phys.xml` (0.2084 deg a2_j2, 0.2079 deg a0_j2) |
| flush after 4 s of settling | 150.432 mm | 150.15 mm | same hinge: 0.43 mm at the tip |
| arms move out when settling | 0.432 mm | 0.15 mm | same |
| no slide moves more than 0.1 mm | 0.1135 mm (slideX) | 0.1 mm | body: the X' stage slide; marginal, cause not diagnosed |

The first three do not change when the crank servo is held (tested with a voltage hold). The drift is the soft coupler pin of the rev 6.1 arm model, not the body. The test prints the baseline from the arm engineer's model as an INFO line. [sim]

## 9. Mass, CG, inertia

Raw 5140.1 g (206 drawn solids and 78 lumps, CAD solids times density, bought masses, rev 6.1 arm lumps). Closed loop at 1.05 margin: 5.421 kg, ballast 24.0 g on rotor A at r 0.32 m (net spin momentum zero). Spin inertia I_A 0.02961, I_B 0.02525 kg m2; I_body_z 0.00991 kg m2. Hover 1770 / 2076 rpm, Q 2.827 N m, shaft 1139 W, electrical 1363 W (fixed loads 29.1 W), bus 46.0 A at 29.6 V, drive efficiency 0.84 to 0.86. Pack 8S 2.7 Ah, 40 mohm [assumed]: hover 2.73 min from SOC 0.941 to the 26.4 V cut-off, end current 51.6 A. Voltage headroom: Vq needed 11.3 / 12.9 V of 17.1 V. Envelope: 5.02 kg 3.21 min, 5.82 kg 2.33 min. [calc]

CG in the MJCF (ball mode, with ballast): [-0.624, -0.624, -17.874] mm; the xy offset is trimmed by the pack offset, two ballast cups and the stage neutral as in body2. [CAD]

## 10. MuJoCo models

- `mjcf/cephalo0_body.xml`, `cephalo0_body_fixed.xml`: fragment with the new park (`slideLB`, `slideLA`, contact meshes in `mjcf/contact/`, actuators `pullA`, `pullB`, gain 20, ctrl -1 engage, +1 retract, -0.25 pressed). The bistable detent (8 N) is NOT modelled: friction is 0.5 N and the servo holds the pin. Same format as body2.
- `mjcf/cephalo0_robot.xml` (+ `ROBOT_NAMES.md`, `robot_cad_list.json`): body plus four rev 6.1 arm models, 74 bodies, 57 joints, 20 actuators, 122 sensors, 4 tendons, 2 equalities. Ball mode, nothing posed.
- Aero torque is applied from outside (see `body_spec.json`, `mjcf`). Rotor B hover and A hover figures are in `park_spec.json` `coast_catch`.

## 11. Decisions for Forest

1. **Accept the seam park (A locked to B, B pinned to the fixed body).** Recommended: yes; there is no other free layer. Alternative: redesign the A rotor to leave room for a pin to the fixed body (costs the arm layout).
2. **Seam servo.** Fix the horn to 11 mm and bench-test force with the detent; or use a stronger servo (about 0.5 N m class). Recommended: 11 mm horn first.
3. **Pose sensing: Hall bolt-in switches plus servo feedback.** Recommended: yes. The arm engineer must add the B propeller window and the magnet pockets.
4. **The generic pocket check.** Recommended: keep it as a FAIL with the real-pocket PASS next to it, or retire it when the arm engineer agrees.
5. **Hover time 2.73 min** against 3.06 min in body2 and 2.33 / 2.94 in the flight study. The body is 0.16 kg heavier. Accept or ask for a mass cut (the seam park is 72 g net).

## 12. Open problems, ranked

1. **Seam park unit.** 2 mm tip clearance to the A hardware; horn too short as drawn; servo margin 1.76; the bistable detent and its 8 N hold are untested; A stalls short at 0.3 rad/s without powered creep; the unit is cantilevered from a bracket on rotor B.
2. **B lock wall path.** Strap and screws are drawn but no model has a flexible wall; no test at 1369 N per bolt.
3. **Pose sensing.** B propeller window and stowed windows missing; Hall places and magnet pockets assumed; no firmware; the cosim must replace `lock_bits`.
4. **Park accuracy.** 0.406 deg worst case against 0.573 deg; tolerances assumed; band and cap flexure not in the chain; contact in MuJoCo is soft.
5. **Winding temperature** (R12 assumed) and **ESC box heat** (lumped, assumed constants).
6. **Bolt tail margins** 0.29 and 0.49 mm against the inner skin: close; CAD only.
7. **Rev 6.1 A exit hinge drift** 0.21 deg in the arm model (arm engineer).
8. **Hold-up capacitor** ripple and ESR not checked; the stage X' slide drift 0.1135 mm (marginal).
9. Everything on the list in section 13.

## 13. Untested hardware / unproven (ranked)

1. Seam servo force with the real detent, linkage and 11 mm horn; seam pin and bush wear; pin tip against the lug under creep.
2. B pin bracket and deck stiffness under the park torque (the B pin carries both rotors).
3. B lock wall path at 1369 N per bolt (strap, screws, shell wall).
4. Hall bolt-in switches and magnets: operate distance 3 mm [assumed]; centrifugal load 646 g at 2077 rpm on the arm hardware radius [calc].
5. Servo position feedback as a pose source: backlash, coupler lost motion and cord stretch (table gives A leg 0.3 deg, B leg 0.9 deg, propeller 0.1 deg loaded offset).
6. Motor and ESC heat; bearing and slip ring ratings at 1770 to 2080 rpm (slip rings are rated near a few hundred rpm for commodity parts [recall]).
7. Pin material (17-4PH H1025 yield) and bush hardness: not seen on a certificate.
8. Landing and ball-mode shocks, drum sleeve retention, mast slots: hand checks only.
9. Stage servo breakaway torque, CG scatter and real mass: need a weighing.
10. Assembled robot: only the ball-mode rest state is tested; the rotors turning with the arms deployed are not.

## 14. Files and how to run

See `README.md`. `./run_all.sh` rebuilds everything. `body_spec.json` (version 3), `park_spec.json` and `pose_sense.json` are the interface files.
