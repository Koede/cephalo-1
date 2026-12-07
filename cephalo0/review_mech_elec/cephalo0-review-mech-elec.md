# Cephalo-0 review: mechanics and electronics (reviewer, adversarial)

Date 2026-12-06. Folder `/home/user/cephalo-1/cephalo0/review_mech_elec`. Reviewer: one engineer who did not design the parts. I read and measured. I fixed nothing outside this folder.

Tags: [CAD] [calc] [repo] [datasheet] [web] [recall] [assumed] [sim]. No datasheet was opened. Every [web] number is search-result text, not a page I read. Nothing tagged [web], [recall] or [assumed] is a fact.

Forest's principle (2026-12-05): real electronics and real constraints, never script-posed CAD. I used the MuJoCo kinematics only to place CAD meshes. No dynamics were used for any geometry result.

## 1. Outcome

Two CAD interferences are real and exact. The avionics rib av_rib_2 cuts 306.5 mm3 into the stowed arm 3 tip segment (stops the build). In the propeller pose the B rotor arm hubs cross the A rotor lock housings and cam sleeves by up to 14 mm3 and 1.0 mm (stops the flight). The second one is new in body3: the body3 housing is 1778 mm3, the body2 one is 1532 mm3, and with the old one there is no overlap. The body checks missed both because they test pockets and parked poses, not whole arms or the propeller pose.

The motor in the repo is an assumed motor. Public pages give 21 pole pairs (one listing), 120 mohm phase to phase, 103 uH and Kt 0.087 [web]. With those the copper loss goes from 77 W to 89 to 109 W, the winding reaches 119 to 144 C in a 164 s hover, and the hover time of the 8S 2.7 Ah pack falls from 2.7 min to 1.5 to 1.7 min (60 mohm pack and 85 % usable capacity, both [assumed]). The firmware has 14 pole pairs. The encoder (AS5047P class on a 28-pole ring) is not a documented use. The slip rings in the design are rated 250 to 800 rpm [web] and the rotors turn at 2045 rpm.

My independent spool-up re-run reproduces design2's 26.4855 V bus minimum exactly at 40 mohm. At 60 mohm it is 25.95 V and the 26.4 V line fails. The thrust margin at the body3 mass is about 27 % against the repo's own 30 % rule. PETG strength by orientation is 19 to 44 MPa [web], the repo uses 45 MPa [assumed].

What held: the ball is exact (150.000 mm) for the A segments and the shells. Hover time, the UV warning gap, the hinge pin load and the S3 co-sim number reproduce. Most of the repo's pass counts match the output files. Criteria changed after results are labelled by their authors. The failures I found are mostly gaps in what is checked, not hidden results.

## 2. Ranked findings

Order: stops the build, stops the flight, degrades, cosmetic. Inside a class, by how sure the evidence is and how hard the fix is. CONFIRMED means an exact calculation or a file I read. PLAUSIBLE means it rests on [web], [recall] or [assumed] input.

| rank | id | severity | area | status | finding | owner |
|---|---|---|---|---|---|---|
| 1 | F01 | stops the build | geometry | CONFIRMED | Avionics rib av_rib_2 cuts through the stowed arm 3 tip segment | body engineer (body3) |
| 2 | F02 | stops the flight | geometry | CONFIRMED | Rotor B arm hub crosses the rotor A lock housing and cam sleeve in the propeller pose | body engineer (body3), with the arm engineer (B hub shape) |
| 3 | F03 | stops the flight | electronics | PLAUSIBLE | The motor model and the rotor position sensing are not the real RO80 and not a proven sensor set-up | electronics engineer and body engineer; firmware engineer for the defaults |
| 4 | F04 | stops the flight | electronics | PLAUSIBLE | Slip rings are rated far below the rotor speed | electronics engineer |
| 5 | F05 | stops the flight | loads | PLAUSIBLE | Printed PETG carries the hinge bearing loads at a strength the repo assumes and the web does not give | arm engineer |
| 6 | F06 | stops the flight | electronics | CONFIRMED (sim re-run) | The spool-up has 0.085 V of margin and fails at a pack resistance of 60 mohm. The pack does not exist as a product. | electronics engineer (pack and sim), body engineer (pack mass) |
| 7 | F07 | stops the flight | aero | PLAUSIBLE | Hover torque, thrust and the coaxial wake are not measured. The thrust margin at the body3 mass is below the repo's own rule. | flight engineer and physics engineer |
| 8 | F08 | degrades | loads | PLAUSIBLE | The F4 fall load (6.5 kN) is about 100 MPa on a printed bush | arm engineer and physics engineer |
| 9 | F09 | degrades | electronics | CONFIRMED (repo's own open FAIL) | Bus peak 43.3 V is above the 42 V input of the LT8648S / LT8640S class buck parts. The TVS does not protect the band between 36 and 58 V. | electronics engineer |
| 10 | F10 | degrades | electronics | CONFIRMED (reproduced) | The undervoltage warning gives less than the 60 s needed at low pack resistance | electronics engineer and firmware engineer |
| 11 | F11 | degrades | electronics | CONFIRMED | The ESC watchdog is never started in the ARM build | firmware engineer |
| 12 | F12 | degrades | electronics | CONFIRMED | Part numbers: 15 distinct MPNs on 31 of 281 BOM lines, none verified by their owner | electronics engineer |
| 13 | F13 | degrades | mechanism | PLAUSIBLE | Several mechanical states rest on a bore, a speed threshold or a servo torque, not on a stop | arm engineer, firmware engineer |
| 14 | F14 | degrades | mechanism | CONFIRMED (the doc says so itself) | The body3 park is not simulated and nothing in it is built | body engineer (body3) |
| 15 | F15 | degrades | geometry | PLAUSIBLE | Body3: bush, rod and snap-cover overlaps in the voxel run that the body checks do not cover | body engineer (body3) |
| 16 | F16 | degrades | claims | CONFIRMED | The 6.1 headline says S2 passes. The pass line P4 (written before the run) fails in every variant, and the design needs 0.02 mm of lost motion. | arm engineer |
| 17 | F17 | degrades | claims | CONFIRMED | Criteria written or changed after a result (all labelled by their authors; listed here as separate lines) | all engineers |
| 18 | F18 | degrades | claims | CONFIRMED | Some reproduction criteria compare a number with the same engineer's own earlier number | electronics engineer |
| 19 | F19 | degrades | geometry | CONFIRMED | Clearances of 0.05 to 0.5 mm are used as pass margins on FDM parts | body engineer and arm engineer |
| 20 | F20 | cosmetic | geometry | CONFIRMED | The ball is a ball only without the B root ears; shell_band ears are 4.8 mm proud, the note says 3.87 mm | arm engineer |

## 3. The five things most likely to stop the first build

1. **F02. B rotor hub against the A rotor lock hardware.** Exact overlap 14.1 mm3 (housing) and 12.8 mm3 (cam sleeve), window 104 to 128 deg, twice per relative turn per pair. See `rev_fig_crossing.png`, `rev_pair_fine_housing.txt`. It appears with the body3 housing and not with the body2 one. The rotors cannot turn against each other as drawn.
2. **F01. Rib av_rib_2 in the stowed arm 3 slot.** Exact overlap 306.5 mm3, same in body2 and body3 (`rev_pair_check_rib_body3_out.txt`). The sphere cannot close with arm 3 stowed.
3. **F03. Motor and angle sensor are assumed.** Pole pairs 14 in the firmware (`cx_esc.c:13`) against 21 [web]. R and Kt change the copper loss by 12 to 32 W per motor and the winding temperature by 12 to 50 C (`rev_motor_thermal_out.txt`). The 28-pole ring with a 2-pole-type chip is not a documented set-up. The first spin on the bench will show it.
4. **F04. Slip ring speed rating.** Rated 250 to 800 rpm [web] for commodity rings, 250 to 300 rpm for the design's class. The rotors run 1744 to 2060 rpm. No sim covers wear or bounce at that speed. The ring feed carries the rotor board power.
5. **F05. PETG hinge bush and insert strength.** Allowable 19 to 44 MPa by orientation [web] against 45 MPa [assumed]. Insert margin 1.71 becomes 0.72 to 1.46. Bush bearing 15.6 MPa at hover, 22 MPa at 2060 rpm [calc]. Print orientation is not specified. Next in line: F06 (pack, spool-up margin 0.085 V) and F07 (thrust margin about 27 %).

## 4. Findings in detail

### F01 (stops the build, geometry, CONFIRMED). Avionics rib av_rib_2 cuts through the stowed arm 3 tip segment

- **Claim attacked:** body2: 60 of 60 body checks, no part touches another. body3: the body fits the rev 6.1 arms (body3 checks 61 PASS, 1 FAIL).
- **What I did:** Voxel point test at 0.5 mm pitch of every arm segment against every body part in the stowed pose. Then the exact manifold3d boolean of the two MJCF meshes.
- **Result:** Segment a3_seg5 against F:av_rib_2: 108 surface voxels, depth 1.5 mm. Exact overlap 306.5 mm3, box x -3..3, y -110..-91.5, z 246.5..249.5 in the file frame (robot at +150 mm) [CAD]. Identical in body2 and body3 (arm 3 seg 5 and the rib did not change). The body checks test the arm pocket parts and the swing pocket against the body. They never test a whole stowed arm segment against a rib.
- **Evidence:** `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_geom_voxel_body3_out.txt`; `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_pair_check_rib_body3_out.txt`; `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_pair_check_rib_body2_out.txt`; `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_pair_check.py`
- **Suggested fix:** Move the rib azimuth off the arm 3 slot or cut a 6 mm notch in the rib. Add a check of every stowed arm segment against every body solid (not only the pockets).
- **Owner:** body engineer (body3)

### F02 (stops the flight, geometry, CONFIRMED). Rotor B arm hub crosses the rotor A lock housing and cam sleeve in the propeller pose

- **Claim attacked:** body3 section 1 item 2: the annulus r 110 to 134 mm is a free layer, A hardware up to z -57 mm, B hardware down to z -58 mm, checked by turning both rotors through 360 deg. rev6: swept ring clearance 2.89 mm (A) and 1.40 mm (B).
- **What I did:** Turned each rotor through 360 deg in 6 deg steps in the propeller pose (body3 robot MJCF), voxel test of its arm segments against all the other bodies. Then exact manifold3d overlap of the flagged pairs at 2 deg steps.
- **Result:** Rotor A sweep: 0 hits. Rotor B sweep: 32 hits, all arm 1 and arm 3 segment 0 (the B hub, 49184 mm3) against arm0/arm2 housing_L2 and cam_sleeve_L2 (rotor A lock hardware). Exact overlap: housing up to 14.1 mm3 (window 104 to 128 deg of relative angle), cam sleeve up to 12.8 mm3 (102 to 126 deg), repeated 180 deg later. Overlap box about 7 x 5 x 4 mm at r about 132 mm, z -62 to -58 mm, depth 1.0 mm [CAD]. With the body2 housing (1532 mm3) the same pair has 0.00 mm3. The body3 housing is 1778 mm3. So the body3 enlargement made it. Four crossings per relative turn. Relative speed at hover is 1744 + 2045 rpm [repo], which is 63 Hz, so about 250 strikes per second if the CAD is built as drawn.
- **Evidence:** `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_geom_sweep_body3_out.txt`; `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_geom_sweep_body3.json`; `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_pair_check_rz_body3_out.txt`; `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_pair_fine_housing.txt`; `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_pair_fine_cam.txt`; `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_fig_crossing.png`
- **Suggested fix:** Trim housing_L2 and cam_sleeve_L2 by 1.5 mm on the face that meets the B hub, or lower the B hub. Add the propeller-pose rotor sweep (both rotors, all relative angles, whole arm hardware) to body_checks.py as a new line. Keep the old sweep line.
- **Owner:** body engineer (body3), with the arm engineer (B hub shape)

### F03 (stops the flight, electronics, PLAUSIBLE). The motor model and the rotor position sensing are not the real RO80 and not a proven sensor set-up

- **Claim attacked:** body_spec.json motor: R 0.0425 ohm, L 60 uH, 14 pole pairs, Kt 0.0788 (the file tags R, L, pole pairs as [assumed]). firmware cx_esc.c line 13 uses the same. Encoder: AS5047P-class chip with a 28-pole ring magnet (body2 body_spec, tagged [assumed]).
- **What I did:** Searched public RO80 KV105 pages. Re-ran the copper loss, the two-node winding model of body2 section 5 and the pack flight time with the vendor numbers. Searched the AS5047P magnet requirement.
- **Result:** Vendor [web]: 21 pole pairs (one third-party listing only, not the CubeMars page), phase-to-phase R 120 mohm, L 103 uH, Kt 0.087 (search-result text of an earlier search, page not opened), rated 1.3 N m at 15 A and 48 V, peak 4 N m at 50 A, no-load 5040 rpm, standard (Hall) version 352 g, Lite 265 g. (a) With the wrong pole-pair count the electrical angle is wrong and the motor cannot be commutated. (b) R 60 mohm per phase-equivalent (120 / 2) gives 89 W (Kt 0.087) to 109 W (Kt 0.0788) copper loss per motor at 2.74 N m, against 77 W in the repo [calc]. Winding after 164 s of hover: 94 C (repo R, no temperature feedback), 107 C (repo R with +0.393 %/K), 119 C (vendor R, Kt 0.087), 144 C and the 130 C abort at 144 s (vendor R, Kt 0.0788). With R12 0.5 K/W the vendor case reaches 132 C [calc, own two-node model, constants of body2 assumed there]. (c) Body3 power 1363 W gives 2.70 min of hover with the design pack (doc 2.73). With 60 mohm pack, 85 % usable capacity it is 1.68 min, with the vendor copper loss added 1.52 min [calc]. (d) The AS5047P is an on-axis chip made for a 2-pole diametric magnet [web: forum threads, datasheet reference magnet 8 mm x 3 mm]. A 28-pole ring is not a documented use. The hollow mast leaves no on-axis place. No Hall input appears in the ESC BOM, although the repo chose the 352 g Hall version.
- **Evidence:** `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_motor_thermal_out.txt`; `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_motor_thermal.py`; `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_hover_time_out.txt`; `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_hover_time.py`; `/home/user/cephalo-1/cephalo0/body3/body_spec.json (motor)`; `/home/user/cephalo-1/cephalo0/firmware/src/cx_esc.c:13`
- **Suggested fix:** Buy one RO80. Measure R, L, Ke and the pole count (spin-down). Put the measured numbers into body_spec, the firmware defaults and the sims. Decide the angle sensor on a bench: 2-pole diametric magnet on a stub, or a magnetic encoder made for ring magnets, or the motor Halls for the start.
- **Owner:** electronics engineer and body engineer; firmware engineer for the defaults

### F04 (stops the flight, electronics, PLAUSIBLE). Slip rings are rated far below the rotor speed

- **Claim attacked:** The ring feeds and the signal path through slip rings at rotor speed (design2 and body3 use a commodity ring class).
- **What I did:** Searched public slip-ring ratings.
- **Result:** Commodity rings are rated 250 to 800 rpm [web]. The ring in the design (SNM022A-12 class) is rated 250 to 300 rpm [web]. Some capsule rings go to 2500 rpm [web]. The rotors turn at 1744 rpm (A) and 2045 rpm (B) in hover and up to 2060 rpm [repo]. That is 2.5 to 8 times the rating. No sim models wear, noise or bounce at that speed. s6_ring_dropout models dropout only.
- **Evidence:** `/home/user/cephalo-1/cephalo0/electronics/design2/sims/out/s6_ring_dropout.json`; `/home/user/cephalo-1/cephalo0/electronics/design2/boards/power/bom.csv`
- **Suggested fix:** Pick a ring rated 2500 rpm or more, or move the power across by a rotating transformer. Bench-run the ring at 2100 rpm for an hour with the real load before more design.
- **Owner:** electronics engineer

### F05 (stops the flight, loads, PLAUSIBLE). Printed PETG carries the hinge bearing loads at a strength the repo assumes and the web does not give

- **Claim attacked:** Insert-on-PETG margin 1.71 (PETG allowable 45 MPa [assumed]).
- **What I did:** Searched PETG print strength by build orientation. Recomputed the insert and the hinge-bush bearing stress. Searched creep data.
- **Result:** PETG tensile strength [web]: 38.5 MPa flat, 44 MPa on edge, 19 MPa upright. A paper with Weibull values gives 47 / 50 / 30 MPa [web]. The insert margin 1.71 becomes 0.72 to 1.46 depending on orientation [calc]. Hinge bush bearing on PETG is 15.6 MPa at hover and 22 MPa at 2060 rpm [calc]. The A hinge pin load I get is 1302 N, the repo has 1317.6 N [calc]. No creep-rupture or fatigue data for PETG at 15 to 22 MPa for minutes of load was found. Build orientation is not specified in the repo.
- **Evidence:** `/home/user/cephalo-1/cephalo0/rev6/rev6_joints.py`; `/home/user/cephalo-1/cephalo0/rev6/parts_list.csv`
- **Suggested fix:** Specify print orientation per part. Use brass or steel bushes in the knuckle and swing hinges. Print and pull-test five coupons per orientation before the hover test.
- **Owner:** arm engineer

### F06 (stops the flight, electronics, CONFIRMED (sim re-run)). The spool-up has 0.085 V of margin and fails at a pack resistance of 60 mohm. The pack does not exist as a product.

- **Claim attacked:** design2 S3: bus never below 26.4 V in the spool-up at SOC 15 %, at the 40 mohm pack [assumed].
- **What I did:** Re-ran design2 s3 (ngspice co-simulation of pack, BMS board, ESC boards, harness and motors) unchanged, with only the pack cell resistance changed in-process. Same 70/30 split of R0 and R1 as the design.
- **Result:** 40 mohm: bus minimum 26.4855 V, identical to the design2 file (26.4855 V). Margin 0.085 V. 60 mohm: bus minimum 25.95 V, criterion FAIL. Modulation 0.90, both rotors 95 % of speed after 2.65 s, final rotor speed 97 % of target (193.6 against 199.0 rad/s) [sim]. The 8S 2.7 Ah 531 g pack is scaled from a 6S 4000 mAh listing. I found no product [web]. Per-cell R 3.5 + 1.5 mohm is [assumed].
- **Evidence:** `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_spoolup_R40_soc15_cap2.7.json`; `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_spoolup_R60_soc15_cap2.7.json`; `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_spoolup_pack.py`; `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_fig_aero_spool.png`; `/home/user/cephalo-1/cephalo0/electronics/design2/sims/out/s3_spoolup.json`
- **Suggested fix:** Choose a real pack with a datasheet. Measure its resistance at 15 % SOC and 45 A. Re-set the S3 pass line from the measured value, not from the design value.
- **Owner:** electronics engineer (pack and sim), body engineer (pack mass)

### F07 (stops the flight, aero, PLAUSIBLE). Hover torque, thrust and the coaxial wake are not measured. The thrust margin at the body3 mass is below the repo's own rule.

- **Claim attacked:** 51.6 N at 1744 / 2045 rpm, 2.74 N m per rotor, 76 % of the 3.6 N m limit; thrust margin 31 % (physics doc).
- **What I did:** Wrote an independent blade-element model (momentum plus blade element, Prandtl tip loss) from the repo blade geometry. Four polars, pitch 14, 16 and 18 deg, wake gain 0 and 1 (full mean B induced velocity added to A: a bracket, not a model).
- **Result:** The plan polar is calibrated by bisection so that the figure of merit is 0.45 (flight/mass_loop.json cd0 0.114): it is an input, not a result [repo]. My bracket over all cases: 1.63 to 3.26 N m per rotor, that is 45 to 91 % of 3.6 N m. At 16 deg: 1.66 to 3.06 N m. The repo value 2.74 N m is inside the bracket. Tip alpha 3.5 to 7 deg, Cl at the tip 0.31 to 0.6 (no stall problem in my model). The body3 closed-loop mass is 5.421 kg and Q is 2.827 N m (78.5 %). By interpolation of the physics doc (+0.25 kg gives 25 % margin, 5.26 kg gives 31 %) the thrust margin is about 27 %, below the 30 % rule [calc]. Pitch error from bore play of 2 to 3 deg moves the hover speed by -11 % and +16 % (physics doc). No wind-tunnel or bench thrust data exist.
- **Evidence:** `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_aero_bem.py`; `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_aero_bem.json`; `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_fig_aero_spool.png`; `/home/user/cephalo-1/cephalo0/flight/mass_loop.json`; `/home/user/cephalo-1/cephalo0/physics/cephalo0-physics.md:13`
- **Suggested fix:** Bench-test one rotor on a thrust and torque stand at 3 pitch settings before the flight design is frozen. Treat 3.3 N m as the design torque until measured.
- **Owner:** flight engineer and physics engineer

### F08 (degrades, loads, PLAUSIBLE). The F4 fall load (6.5 kN) is about 100 MPa on a printed bush

- **Claim attacked:** physics F4 fall: the structure survives.
- **What I did:** Read the physics F4 result and recomputed the bearing stress from the pin and bush geometry in rev6_joints.py (pin 4 mm, bush outer 6 mm).
- **Result:** 6.5 kN on a 4 mm pin over the bush length of 16 to 18 mm is 90 to 100 MPa [calc]. That is 2.3 to 5 times a PETG allowable. The physics doc has 1 of 5 seeds passing. This is the fall case, not hover.
- **Evidence:** `/home/user/cephalo-1/cephalo0/physics/cephalo0-physics.md`; `/home/user/cephalo-1/cephalo0/rev6/rev6_joints.py`
- **Suggested fix:** Metal bushes, or a limit on the fall height. State the F4 pass rate in the headline.
- **Owner:** arm engineer and physics engineer

### F09 (degrades, electronics, CONFIRMED (repo's own open FAIL)). Bus peak 43.3 V is above the 42 V input of the LT8648S / LT8640S class buck parts. The TVS does not protect the band between 36 and 58 V.

- **Claim attacked:** design2 V1 item 5 and S4: bus peak 43.3 V (case b) fails the 36 V stand-off line; the 45 V hard limit passes.
- **What I did:** Read s4_decel.json. Searched the LT8648S input rating.
- **Result:** s4_decel.json: 43.34 V in case b (BMS charge-OC trip at 25 A regen), 33.78 V with the BMS closed [sim]. LT8648S VIN 42 V [web]. LT8640S class is also 42 V [recall]. SMCJ36A clamps near 58 V at its peak current [recall]. So the buck is over its rating by 1.3 V for the duration of the spike and the TVS does not clamp it. The 50 V hold-up cans run at 87 %.
- **Evidence:** `/home/user/cephalo-1/cephalo0/electronics/design2/sims/out/s4_decel.json`; `/home/user/cephalo-1/cephalo0/electronics/design2/cephalo0-power2.md:73`
- **Suggested fix:** Use a 60 V input buck on those rails (the TPS54560B on the power board is a 60 V class part [recall]) or limit regen to the BMS charge limit in the controller.
- **Owner:** electronics engineer

### F10 (degrades, electronics, CONFIRMED (reproduced)). The undervoltage warning gives less than the 60 s needed at low pack resistance

- **Claim attacked:** design2: the 27.04 V warning gives 31 to 76 s before the 22.4 V BMS trip for a pack of 30 to 60 mohm.
- **What I did:** Rebuilt the flight with a constant-power pack model and the repo OCV table.
- **Result:** At 100 % capacity: 27.7 s (30 mohm) to 72.7 s (60 mohm). At 85 % capacity: 23.6 s to 61.8 s [calc]. This is within 3.3 s of the design2 numbers at 100 %. At 30 mohm and 85 % the warning gives 24 s. The need is 60 s [assumed]. design2 offers a coulomb-counting estimator that costs 94 s of flight.
- **Evidence:** `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_uv_warning.py`; `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_uv_warning.json`; `/home/user/cephalo-1/cephalo0/electronics/design2/sims/out/s_uv_estimator.json`
- **Suggested fix:** Accept the estimator and test it with a real pack. Do not rely on the fixed 27.04 V line.
- **Owner:** electronics engineer and firmware engineer

### F11 (degrades, electronics, CONFIRMED). The ESC watchdog is never started in the ARM build

- **Claim attacked:** cephalo0-firmware.md item 11: the independent watchdog is off by default (CX_IWDG_START, set only for the ESC).
- **What I did:** Searched all build files and sources for CX_IWDG_START.
- **Result:** CX_IWDG_START is defined once, in cmake/host.cmake line 41, for one variant of the host test. No ARM target defines it. So an ESC firmware hang is caught only by the external FAULT_N path from the flight MCU. hal_stm32.c line 283 shows the start code behind the flag [repo].
- **Evidence:** `/home/user/cephalo-1/cephalo0/firmware/cmake/host.cmake:41`; `/home/user/cephalo-1/cephalo0/firmware/targets/stm32/hal_stm32.c:283`; `/home/user/cephalo-1/cephalo0/firmware/cephalo0-firmware.md:105`
- **Suggested fix:** Define CX_IWDG_START in the ESC ARM target and test that a hung main loop resets the ESC.
- **Owner:** firmware engineer

### F12 (degrades, electronics, CONFIRMED). Part numbers: 15 distinct MPNs on 31 of 281 BOM lines, none verified by their owner

- **Claim attacked:** design2 BOMs: Candidate MPN column, 'MPN verified' column.
- **What I did:** Listed every MPN. Searched the public pages for the ones I could.
- **Result:** All 15 are marked 'no' in the verified column. I checked by search: BSC030N08NS5 exists [web]. LMR36006 exists and is a 0.6 A part [web]; I did not check the rail load. TPS2663 exists [web]. STM32G071KBU6 exists, 36 KB RAM [web]. STS3250 exists [web]. LT8648S exists, 42 V VIN [web]. UCC27211 exists, 120 V boot, VDD 8 to 17 V [web]. Not checked (recall only): BQ76952, INA240A1, LT8640S, NCP18XH103F03RB, SMCJ36A, SN65HVD72, STM32G431CBT6, TCAN1042 or TJA1051T/3, TPS54560B. The other 250 lines have no part number. The pack and the slip ring have no part number. The hot-swap part is a family name (TPS2663 family).
- **Evidence:** `/home/user/cephalo-1/cephalo0/electronics/design2/boards/*/bom.csv`
- **Suggested fix:** The owner reads the datasheet for each MPN and sets 'verified'. Fix the part numbers for the pack, the slip ring and the ring eFuse.
- **Owner:** electronics engineer

### F13 (degrades, mechanism, PLAUSIBLE). Several mechanical states rest on a bore, a speed threshold or a servo torque, not on a stop

- **Claim attacked:** rev6 section R2 and S3: joints reach their stops; the arm holds in the propeller pose.
- **What I did:** Read arm_gen.py, S3_deploy_p.json and the 6.1 note R2.5 and S3 D4.
- **Result:** (a) The A propeller position is held by the L2 bolt in a bore (arm_gen.py line 156). Bore play is 2 to 3 deg [recall] and D1 moved by 0.74 deg with it. (b) The tail knuckles open by centrifugal force. They are closed at 200 rpm and open by 1658 rpm [sim]. Hover of rotor A is 1744 rpm, 5 % above that. I did not trace what the knuckles do between 1658 and 1744 rpm. (c) With the stiff coupler the B crank servo carries 2.3 N m (47 % of stall) of the body-hinge moment, if it is left enabled. A servo gear train will not hold that. The note says the bolts must carry it and the firmware must switch the servo off. (d) S3 D7: the L0 bolt load is 629 N in the sim against 1133 N by hand (two FAIL lines).
- **Evidence:** `/home/user/cephalo-1/cephalo0/rev6/phys6/out/S3_deploy_p.json`; `/home/user/cephalo-1/cephalo0/rev6/phys6/arm_gen.py:156`; `/home/user/cephalo-1/cephalo0/rev6/cephalo0-rev6.md:76`
- **Suggested fix:** Make (a) a real stop (a boss, not a bore). Bench-test the knuckles with a spin rig from 1500 to 2100 rpm. Put the servo switch-off into the sequence list.
- **Owner:** arm engineer, firmware engineer

### F14 (degrades, mechanism, CONFIRMED (the doc says so itself)). The body3 park is not simulated and nothing in it is built

- **Claim attacked:** body3 section 1 item 2 and 3: park works in simulation.
- **What I did:** Read the body3 note, the park spec and the checks.
- **Result:** The seam servo horn drawn is 8 mm, the stroke needs 11 mm; the force margin 1.76 is for the 11 mm horn. The A hardware and the B hardware have 2 mm of layer between them. The bistable detent is not in the simulation. A-to-B error 0.115 deg uses assumed tolerances. The pin catches a coasting rotor only up to 38 rpm (B) and 76 rpm (A), so the ESC must brake first [sim T4].
- **Evidence:** `/home/user/cephalo-1/cephalo0/body3/cephalo0-body3.md`; `/home/user/cephalo-1/cephalo0/body3/park_spec.json`
- **Suggested fix:** Draw the 11 mm horn and rerun the 2 mm layer check with it. Build the pin on the bench before the next design stage.
- **Owner:** body engineer (body3)

### F15 (degrades, geometry, PLAUSIBLE). Body3: bush, rod and snap-cover overlaps in the voxel run that the body checks do not cover

- **Claim attacked:** body3: ARMS-IF 10 PASS, the real-pocket check passes with 129 solids.
- **What I did:** Voxel run of the body3 robot MJCF in stowed, propeller, leg and mid-deploy poses.
- **Result:** L1 bush against B segments: 27.3 and 8.0 mm3. L1 rod: 4.0 mm3. snap_cover_A0 overlaps the segment solid by 101.9 of 112.9 mm3 [CAD, voxel estimate, pitch 0.5 mm]. Some of these may be bores that the segment mesh does not show. I did not run the exact boolean on them. body3 checks leave the covers out; that is a labelled changed criterion.
- **Evidence:** `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_geom_voxel_body3_out.txt`; `/home/user/cephalo-1/cephalo0/body3/out/checks_out.txt`
- **Suggested fix:** The owner runs the exact boolean on each pair in CAD. Put the covers back into the check.
- **Owner:** body engineer (body3)

### F16 (degrades, claims, CONFIRMED). The 6.1 headline says S2 passes. The pass line P4 (written before the run) fails in every variant, and the design needs 0.02 mm of lost motion.

- **Claim attacked:** rev6 6.1 item 4: with the model fixed, S2 passes with a real slot, lift 56.8 mm.
- **What I did:** Read S2_play_p.json for all 8 variants.
- **Result:** P4 foot slip below 30 mm (written before the run) fails in all 8 variants: 64 to 88 mm. P4r (below 130 mm) was written after the run and passes. P9 (feet 5 to 20 N) fails at 0.1, 0.3, 0.86 mm and in the soft chain variants. Crank 3.82 N m against 3.9 N m at the design play (2 % margin on P2). The sweep uses friction 0.6 only. The as-printed lost motion is 0.86 mm and gives a lift of 47.8 mm (FAIL). The pass needs 0.02 mm from a cone seat and Belleville stack that is designed, not built. The 6.1 note says 'I cannot say that the chosen coupler meets S2' in section R2, which is honest. The headline sentence is not.
- **Evidence:** `/home/user/cephalo-1/cephalo0/rev6/phys6/out/S2_play_p.json`; `/home/user/cephalo-1/cephalo0/rev6/cephalo0-rev6.md:15`; `/home/user/cephalo-1/cephalo0/rev6/cephalo0-rev6.md:58`
- **Suggested fix:** Put P4 and the lost-motion condition into the headline. Bench test of the printed coupler is the gate.
- **Owner:** arm engineer

### F17 (degrades, claims, CONFIRMED). Criteria written or changed after a result (all labelled by their authors; listed here as separate lines)

- **Claim attacked:** Each doc says that lines changed after a result carry a label.
- **What I did:** Searched the three notes for criteria added or changed after a result and compared with the output files.
- **Result:** (1) rev6 D4 as written FAILS (tail knuckles at 200 rpm); D4r and D4t were added and pass. (2) rev6 P4 fails, P4r added after the run. (3) body3 sweep annulus changed from 86..125 to 110..134 mm (note table row 8). (4) body3 generic pocket check stays FAIL, the real-pocket check was added and passes. (5) body3 checks leave out the covers. (6) design2: the ring-feed 1 ms mean line was added after the result. (7) design2: VPRE was changed to 1.0 V after VPRE 1.5 V gave 24.8 A; the stage 3/4 result of 4.4 A at 1.5 V was not reproduced and the cause is not isolated. (8) rev6 R2.3 lists the pass lines T1 to T4 only. The run file also holds P4, which fails (F16). None of these is hidden. The headline sentences of the notes often leave out the failing original line.
- **Evidence:** `/home/user/cephalo-1/cephalo0/rev6/cephalo0-rev6.md:349`; `/home/user/cephalo-1/cephalo0/body3/cephalo0-body3.md:33`; `/home/user/cephalo-1/cephalo0/electronics/design2/cephalo0-power2.md:362`; `/home/user/cephalo-1/cephalo0/electronics/design2/cephalo0-power2.md:364`
- **Suggested fix:** Print the original line next to the new one in every headline count.
- **Owner:** all engineers

### F18 (degrades, claims, CONFIRMED). Some reproduction criteria compare a number with the same engineer's own earlier number

- **Claim attacked:** design2 s_thermal3: reproduction 53.9 C and 101.6 C 'reproduces body3 thermal_v2 (101.5 C)'.
- **What I did:** Read the criteria in s_thermal3.json and rebuilt the winding model.
- **Result:** The four reproduction lines pass against stage 6 or body3 values. They do not test the physics. My own two-node model gives 94 to 107 C with the repo R and 119 to 144 C with the vendor R. All constants (R12 0.25 K/W, R2a 4 K/W, C1 86 J/K, C2 106 J/K) are [assumed].
- **Evidence:** `/home/user/cephalo-1/cephalo0/electronics/design2/sims/out/s_thermal3.json`; `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_motor_thermal_out.txt`
- **Suggested fix:** Label such lines 'regression' and do not count them in the pass total.
- **Owner:** electronics engineer

### F19 (degrades, geometry, CONFIRMED). Clearances of 0.05 to 0.5 mm are used as pass margins on FDM parts

- **Claim attacked:** Ball 'does not stick out' by 0.13 mm and 0.009 mm margins (rev6). ESC box margin 0.05 mm (design2). Rotor sweep clearance 0.5 mm.
- **What I did:** Read the margins in the three notes. My B-sweep smallest clearance is 0.5 mm (a1_seg1 to shell_upper) and A is 1.5 mm (a0_seg4 to shell_band), at voxel pitch 0.5 mm.
- **Result:** FDM tolerance on a 300 mm part is of the order of 0.2 to 0.5 mm [assumed]. Margins at or below 0.13 mm cannot be met by a printed part. The 0.5 mm clearance of my sweep is at the resolution of the test.
- **Evidence:** `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_geom_sweep_body3_out.txt`; `/home/user/cephalo-1/cephalo0/electronics/design2/cephalo0-power2.md:V1 item 1`
- **Suggested fix:** State a tolerance budget per fit and add it to each margin. Test fit on one printed shell half.
- **Owner:** body engineer and arm engineer

### F20 (cosmetic, geometry, CONFIRMED). The ball is a ball only without the B root ears; shell_band ears are 4.8 mm proud, the note says 3.87 mm

- **Claim attacked:** rev6: stowed radius 150.02 mm without the B root ears (limit 150.15); ears 3.87 mm.
- **What I did:** Vertex-exact radius of every stowed mesh from the shell centre.
- **Result:** All A segments 150.000 mm, shell_upper and shell_cap 150.000 mm, B seg00 153.865 mm, shell_band 154.808 mm [CAD]. The ears are meant. The band value 154.81 is 4.81 mm proud.
- **Evidence:** `/home/user/cephalo-1/cephalo0/review_mech_elec/rev_ball_radius.py`
- **Suggested fix:** Correct the number in the note.
- **Owner:** arm engineer

## 5. What changed since the stage 6 commit (re-check of the deliveries)

Reference: git HEAD 020cc5f (read-only copies in the scratchpad, `git archive`). I did not run any state-changing git command.

- **rev6 6.1.** Working tree: 65 modified and 36 untracked files under rev6/ [git status, read-only]. CAD checks: HEAD 154 checks, 140 pass, 14 FAIL; 6.1: 160 checks, 158 pass, 2 FAIL [`rev6_checks.json`]. The two left are the old rotor-ring line (780.2 mm3, kept on purpose) and the open coupler lug slot (66.6 mm3). The coupler S2 model error was found and fixed in 6.1. The note itself says the chosen coupler is designed, not proven. The newest file in rev6/ is 12:35, before I started, so no later delivery changed it.
- **body2.** Unchanged against HEAD. av_rib_2 vs stowed arm 3 seg 5 is present in body2 and body3 (F01). The rev6 phys MJCF in the working tree still reads its meshes from `body2/stl` (meshdir). So the rev6 sims run on the body2 housing, not on the body3 one.
- **body3.** New in the working tree (284 parts, rev 6.1 arms, new park). Its lock housing L2 is 1778 mm3, body2's is 1532 mm3. That is the cause of F02. Its own checks: 61 PASS, 1 FAIL (explained), ARMS-IF 10 PASS. Last file change 12:56.
- **design2 v3.** 104 modified and 61 untracked files [git status]. v3 closes the missing crystal, adds hold-up banks and body3 functions. Four FAILs stay (S4 43.3 V, S5 eFuse timing, S9 restart, S1b VPRE). Last change 14:16, before my first read. My S3 re-run reproduces its numbers exactly (F06).
- **Outside my scope, changed during my review:** `firmware/src/cx_rotor.c` and tests (14:36) and `physics/plant.py` (14:30). I did not re-check them.
- **Side effect of my own run (disclosed).** Importing the design2 `plant` module rewrites `design2/lib/models/av_stubs.lib`. Its mtime became 14:34. `git status` shows no content change against HEAD. I wrote nothing else outside this folder.

## 6. Claims sampled against output files (35)

| id | note | claim | checked against | verdict |
|---|---|---|---|---|
| C01 | rev6 | 158 of 160 CAD checks pass | rev6_checks.json: 160 checks, 158 ok; the two FAIL lines are the old rotor-ring line (780.2 mm3) and the open coupler lug slot (66.6 mm3) | matches |
| C02 | rev6 | stage 6 count (HEAD) vs 6.1 | HEAD rev6_checks.json: 154 checks, 140 ok, 14 FAIL. 6.1: 160 / 158 | matches the changelog |
| C03 | rev6 | S1 15 of 15 | S1_stow_p.json: 15 checks, 15 ok | matches |
| C04 | rev6 | S3 26 of 29 (D4 as written and two D7 L0 lines fail) | S3_deploy_p.json: 29 checks, 26 ok; fails D4, D7 arm 1 L0 (629 N), D7 arm 3 L0 (629 N) | matches |
| C05 | rev6 | S6 3 of 3 | phys6/out/s6_final.log read earlier | matches |
| C06 | rev6 | A hinge pin load 1317.6 N | own hand calc 1302 N | reproduced within 1.2 % |
| C07 | rev6 | bolt bending 363 MPa | own hand calc | reproduced |
| C08 | rev6 | stowed radius 150.02 mm without B ears; ears 3.87 mm | vertex check: A 150.000, B seg00 153.865, band 154.808 | ears of the band 4.8 mm, differs from the note |
| C09 | rev6 | rotor ring: 0.0 mm3, clearance 2.89 / 1.40 mm | own A sweep 0 hits, min clearance 1.5 mm; B sweep min clearance 0.5 mm to shell_upper (different pair set) | A matches; B hub hits found elsewhere (F02) |
| C10 | rev6 | S2 passes with a real slot, lift 56.8 mm | S2_play_p.json: P1 passes; P4 fails in 8 of 8; P9 fails in 5 of 8 | headline omits P4 (F16) |
| C11 | rev6 | P4r written after the run passes | S2_play_p.json check text 'P4r (written after the run)' | criterion changed after result, labelled |
| C12 | rev6 | D4 fails as written; D4r and D4t pass | S3_deploy_p.json D4 FAIL; knuckles False after 1.7 s | criterion changed after result, labelled |
| C13 | rev6 | design needs 0.02 mm lost motion; as printed 0.86 mm gives 47.8 mm lift | S2_play_p.json variant 0.86: 47.8 mm, FAIL | matches; design is not built |
| C14 | body2 | 60 of 60 body checks, nothing touches across a full turn | voxel and exact check of stowed arm 3 seg 5 against av_rib_2: 306.5 mm3 | contradicted for whole-arm vs rib (F01) |
| C15 | body3 | 61 PASS 1 FAIL body checks | out/checks_out.txt: 61 PASS, 1 FAIL (generic pocket) | matches |
| C16 | body3 | real pocket check passes (129 solids, each below 0.05 mm3) | checks_out.txt line 6 | matches; the check was added after the generic one failed (labelled) |
| C17 | body3 | free layer r 110..134: A hardware to z -57, B hardware to z -58 | exact overlap of B hub with housing_L2 at z -62..-58 | contradicted (F02) |
| C18 | body3 | sweep annulus changed 86..125 to 110..134 | note table row 8 | criterion changed, labelled |
| C19 | body3 | mass 5.421 kg, hover 2.73 min at 1363 W | body_mass_loop.json 5.4211 kg 2.7317 min; own model 2.70 min | reproduced |
| C20 | body2 | hover 3.06 min at 1255 W, 40 mohm | own model 3.03 min | reproduced |
| C21 | body3 | motor R, L, pole pairs [assumed] | vendor [web] 21 pole pairs, R_LL 120 mohm, L 103 uH | tag honest, values differ (F03) |
| C22 | body3 | winding 101.5 C at end of hover | own two-node 94.4 C (no feedback) to 107.3 C (feedback) | within 7 C of the repo; not independent |
| C23 | physics | hover torque 76 % of 3.6 N m | 2.74 / 3.6 = 76.1 %; body3 2.827 / 3.6 = 78.5 % | arithmetic matches |
| C24 | physics | thrust margin 31 % | interpolated 27 % at 5.421 kg | lower than the rule 30 % (F07) |
| C25 | flight | polar calibrated, FM 0.45 | flight/mass_loop.py calibrate_plan forces FM 0.45 | an input, not a result |
| C26 | design2 | 27.04 V warning gives 31 to 76 s | own model 27.7 to 72.7 s at 100 % capacity | reproduced within 3.3 s |
| C27 | design2 | S3 SOC 15 %: bus minimum 26.485 V | own re-run 26.4855 V (40 mohm); 25.95 V at 60 mohm | exact reproduction; not robust (F06) |
| C28 | design2 | S4 case b bus peak 43.3 V, FAIL vs 36 V | s4_decel.json 43.343 V, ok False | matches |
| C29 | design2 | ESC housing 53.9 C; winding 101.6 C | s_thermal3.json reproduction lines pass | circular (F18) |
| C30 | design2 | ring feed 1 ms mean line added after seeing the result | power2.md line 362 says so | labelled |
| C31 | design2 | VPRE changed after the 1.5 V result; stage 3/4 4.4 A not reproduced | power2.md line 364 | labelled; cause not isolated |
| C32 | design2 | no datasheet read, so no [datasheet] tag | all 15 MPNs 'verified: no'; no [datasheet] tag in the V text | consistent |
| C33 | design2 | ESC box 16.4 mm, 0.05 mm margin | power2.md V1 item 1 | margin below FDM tolerance (F19) |
| C34 | firmware | IWDG start set only for the ESC | host.cmake:41 only; no ARM target | contradicted (F11) |
| C35 | body3 | park A-to-B error 0.115 deg | tolerances [assumed], detent not simulated, horn 8 mm vs 11 mm | unproven (F14) |

Counts: matches or reproduced 16 (C01 to C07, C13, C15, C19, C20, C23, C26, C27, C28, C32); contradicted or incomplete 6 (C08, C10, C14, C17, C24, C34); criteria added or changed after a result, labelled by the author 6 (C11, C12, C16, C18, C30, C31); circular, assumed or unproven 7 (C09, C21, C22, C25, C29, C33, C35). Total 35.

## 7. What I could not check

- No hardware. No datasheet was opened. WebFetch of vendor pages (cubemars, robotshop) failed on the network, so every vendor number is search-result text.
- I did not run the CAD generators. All geometry results use the STL meshes inside the MJCF files. The exact booleans are on those meshes, not on the CAD source.
- I did not re-run the MuJoCo dynamics (S1, S2, S3, S6, physics T0 to T4). I read their output files.
- Circuit sims: only S3 was re-run with other parameters. The kill chain (FAULT_N, OC_N into TIM1_BKIN, flight MCU) was read in the notes and firmware, not re-simulated. The ring feeds and eFuses (S5, S6, s_ringfeed) were read, not re-run. The ESC and slip-ring behaviour at speed has no model to re-run.
- No FEA. PETG stresses are hand numbers. Creep and fatigue: no data found.
- Flutter and the gyroscopic couple: not recomputed. I used the body2 value (couple 9.7 N m at 2 rad/s). Tip speed 71 m/s at 2045 rpm is low Mach, so I did not expect a flutter problem, but I did not compute it.
- Wake interference: my wake term is a bracket (full mean B induced velocity on A). It is not a model.
- The meaning of the 'tail knuckle' behaviour between 1658 and 1744 rpm: not traced.
- 26 of the 31 BOM lines with MPNs are unchecked or checked only by search; 250 lines have no MPN.
- The exact boolean was not run on the F15 pairs (L1 bush, L1 rod, snap covers).

## 8. Untested hardware and unproven (ranked)

1. RO80 motor constants (R, L, Ke, pole pairs) and the rotor angle sensor set-up. Bench spin-down and a sensor test are needed.
2. Slip ring at 2100 rpm with the real load and life.
3. Rotor thrust and torque at 51.6 N: one rotor on a stand at three pitch settings.
4. Hover torque against the 3.6 N m limit with both rotors turning (wake).
5. PETG hinge and bush strength by print orientation, with creep at 15 to 22 MPa.
6. Zero-play coupler (cone seat, Belleville): free play under 0.02 mm and chain stiffness above 30 kN/mm. S2 depends on it.
7. The pack: a real 8S 2.7 Ah product, its resistance at 15 % SOC and 45 A.
8. Park pins and detent (body3): nothing built.
9. Tail knuckles opening by centrifugal force: spin rig, 1500 to 2100 rpm.
10. ESC watchdog reset (F11), the UV estimator on a real pack, the eFuse trip times (S5).
11. Printed fit: tolerances of 0.2 to 0.5 mm against clearances of 0.05 to 0.5 mm in the notes.

## 9. Method and scripts (all in this folder)

| file | what it does |
|---|---|
| `rev_geom_voxel.py` | Own scanline-parity voxelizer (0.5 mm), surface-voxel lookup, EDT clearance. Poses: stowed, propeller, leg end, mid-deploy at 0.25, 0.5, 0.75 (swing only, curl first, together). Env XML, REV6_DIR, SCRATCH, OUTJSON. |
| `rev_pair_check.py, rev_pair_check_rz.py` | Exact manifold3d overlap of one pair (static pose; with a rotor angle). |
| `rev_geom_sweep.py` | 360 deg sweep of each rotor in the propeller pose, 6 deg steps. |
| `rev_ball_radius.py` | Vertex-exact radius of the stowed pose. |
| `rev_aero_bem.py` | Independent blade-element model, four polars, wake bracket. |
| `rev_hover_time.py, rev_motor_thermal.py, rev_uv_warning.py` | Pack flight time, two-node winding temperature, UV warning gap. |
| `rev_spoolup_pack.py` | Re-run of design2 s3 with a changed pack resistance (imports design2 code unchanged). |
| `rev_findings_data.py, rev_make_report.py` | Findings data; builds findings.json and this note. |
| `rev_fig_crossing.py, rev_fig_aero_spool.py` | Figures. |

Figures: `rev_fig_crossing.png` (F02), `rev_fig_aero_spool.png` (F06, F07).

Re-run example: `XML=/home/user/cephalo-1/cephalo0/body3/mjcf/cephalo0_robot.xml SCRATCH=<tmp dir> python3 rev_pair_check_rz.py a3_seg0 arm0_housing_L2 108 114 120`.

## 10. Positive results (what held)

- Ball: A segments, shell_upper and shell_cap are exactly 150.000 mm.
- Rotor A sweep in the propeller pose: 0 hits in 60 angles.
- Hover time 3.03 min against 3.06 (body2), 2.70 against 2.73 (body3).
- UV warning gap reproduced within 3.3 s.
- S3 co-sim bus minimum reproduced exactly at the design pack.
- A hinge pin load 1302 N against 1317.6 N. Bolt bending 363 MPa.
- rev6 158 of 160, S1 15 of 15, S3 26 of 29, body3 61 of 62: counts match the files.
- Authors label criteria changed after a result in all cases I found.
