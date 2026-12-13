# Cephalo-0 physics, stage 6: the whole robot in MuJoCo on the rev 6 arms

Written 2026-12-06 by the physics engineer. Folder `/home/user/cephalo-1/cephalo0/physics`. This section (A1 to A12) is the current result. The stage 5 note follows it unchanged, labelled STAGE 5.
Every number carries a tag: [CAD] [calc] [repo] [datasheet] [web] [recall] [assumed] [sim]. No web source was used. Nothing outside `physics/` was edited; the rev 5, rev 6, body2, flight, firmware and electronics files were read only.
How to run everything: `README.md`. Scripts carry their pass criteria in the docstring, written before the first run.

## A1 Result

Short version. The rev 6 arms fix most of what stage 5 found in the arms and the joints. They do not fix the flight problems, and they add one new one: the two rotors no longer cancel in spin momentum.

1. **New problem, the gyroscopic coupling, and the controller fix.** With 16.0 deg of blade incidence the two rotors carry a net spin momentum Hz = I_A w_A - I_B w_B = -0.116 N m s at hover [calc, `flight2/identified.json`]. That couples pitch and roll at Hz / I = 2.3 rad/s (stage 5: 0.6 rad/s). The stage 5 controller on the rev 6 robot tumbles in the cup take-off (tilt 177 deg) [sim]. Controller v3 feeds the measured rates back into the CG command through Hz (`KGYRO = 1`; the sign matters: +1 flies, -1 crashes [sim, `out/gy1`, `out/gy-1`]). **Where Hz comes from matters more than I expected.** Hz is a small difference of two large momenta (5.07 and 5.19 N m s), so the yaw loop's speed differential changes it by more than its nominal value. With Hz taken as HZ0 x collective (nominal speed ratio, `KGYRO_CMD = 0`) the cup take-off lifts at 7.1 deg of tilt, and with the lift slope 20 % low or cd0 20 % high the closed-loop take-off tumbles (tilt 180 and 89 deg) while the static hover trim of those cases is still inside the ESC limit (79 % and 85 %). With Hz computed from the rotor speeds commanded in the previous tick (`KGYRO_CMD = 1`, now the default) the lift-off tilt is 1.9 deg, the take-off hold rms falls from 0.32 / 0.30 m to 0.08 / 0.11 m, and both aero cases fly; other aero cases do not (A4) [sim, A4, A5]. A design fix also exists: 0.65 deg more cant on the B blades makes Hz zero at the same total thrust and torque (B 1998 rpm, A 1743 rpm, 2.73 N m) [calc, `torque_headroom.py`]. It is NOT built into the model; it needs Forest and the rev 6 engineer (A10).
2. **Cup take-off still fails on drift.** Final controller, seed 1: lift-off tilt 1.9 deg, drift in the first 3 s 1.08 m against the 0.5 m limit (stage 5: 0.70 m; the same controller with `KGYRO_CMD = 0`: 2.19 m). Over 5 seeds the drift is 0.76, 0.77, 1.08, 2.07 and 2.85 m: none is under the limit. **Seed 2 is lost after lift-off** (tilt 74 deg, lowest blade 7 mm from the floor, hold rms 15 / 32 m afterwards); the other four lift at 1.8 to 5.1 deg [sim, `out/ctl/final_seeds/S4_seeds_takeoff.json`, A6.1]. The robot is blind in the 0.12 m near-floor band (no flow, velocity assumed zero) and picks up speed there [sim, `traces/ctl/cmdnom/takeoff_cup.npz`].
3. **Torque headroom is thin, not gone.** Hover needs 2.74 N m per rotor, 76 % of the 3.6 N m limit; another +0.25 kg on top of the 5.26 kg gives 80 % and only 25 % of thrust margin (rule: 30 %). The worst case of the sensitivity ranges (cd0 +20 %, incidence -3 deg, lift slope -20 %) needs 103 %: no hover [sim, A7]. Raising the torque limit with Kt (+10 % gives 3.96 N m at the same 45.7 A) is the cleanest option; incidence and chord change it by 2 to 4 points only.
4. **The stand-up (S2) depends on sub-millimetre coupler stiffness.** A rigid coupler: belly lift 57.4 mm, feet 15.3 / 10.4 / 15.4 / 10.5 N, PASS. The designed cone-seat coupler with its 0.02 mm worst-case play, modelled as a slot: 47.6 to 49.6 mm, A feet 24 N, B feet 1 to 2 N, FAIL on lift (P1) and weight sharing (P9). Any slot, even 0.001 mm, drops the lift by 7.6 mm. I did not find the cause of the 0.3 mm offset in the slot model, so this FAIL may be a model artefact (A3, A12).
5. **Controller v3 gains: 0.5 / 0.2 delivered, not settled.** With `KGYRO_CMD = 0` the integral gains 0.5 / 0.2 beat the v2 values 0.25 / 0.1: take-off hold 0.32 / 0.30 m rms against 0.79 / 0.52 m, draught 1 m/s excursion 0.30 m against 0.72 m, CG 2 mm excursion 1.35 m against 2.24 m; 1.0 / 0.4 is unstable. With the delivered cross-feed (`KGYRO_CMD = 1`) I re-ran the three candidates: written tally 10 of 11 for 0.35 / 0.14 and 9 of 11 for 0.5 / 0.2 and for 0.25 / 0.1, one seed each, and the one extra check of 0.35 / 0.14 (CG 3 mm) is passed by 1.8 deg of margin. I kept 0.5 / 0.2 in the controller because every other result of this note was run with it; the gain choice is a flight-test tuning item (A5.1, A9). The stage 5 hypothesis that the integral clamp of 0.06 N m causes the CG wander is NOT confirmed: raising it to 0.23 N m changed nothing in the first five cases and made CG 2 and 3 mm slightly worse [sim, A5].
6. **CG 3 mm is lost; a preloaded trim rescues it.** A 3 mm CG step tumbles (tilt 16 deg, stage 89 %, final controller; 35 deg with `KGYRO_CMD = 0`). With the CG trim learned in the first flight preloaded (second flight; run with `KGYRO_CMD = 0`) the excursion falls from 0.74 to 0.35 m at 1 mm, from 1.35 to 0.45 m at 2 mm, and 3 mm flies (1.08 m, tilt 7.3 deg, exact trim, upper bound) [sim, one seed]. The firmware estimator learns the right sign on both axes and 30 to 130 % of the size in 16 s (A5.2).
7. **ESC loss.** With one ESC dead for good, the only policy that survives is: cut both rotors and let the vehicle fall on its coasting rotors (policy a). 10 of 10 runs (rotor A or B dead, 5 seeds each) survive: body spin 5 to 8 rad/s, impact 0.5 to 2.8 m/s, pin load 0.5 to 0.8 kN. Braking the healthy rotor survives in 6 of 10, doing nothing in 1 of 10, and those runs spin the body at 110 to 210 rad/s and load the pins up to 8 kN. With the controller left running and the torque coming back after 1 s (F3), all 10 runs fail. Detection takes 0.09 to 0.10 s. BMS cut-off (F4): 1 of 5 seeds meets the F4r limits, impact 0.6 to 2.7 m/s [sim, A6.2, A6.3]. Stage 5 had only the do-nothing case (policy d).
8. **Landing.** Flat floor, 5 seeds: all PASS (touch-down 0.002 to 0.067 m/s, tilt 2.3 to 7.1 deg, slide at most 0.017 m, no blade strike). On the launch cup (the vehicle hovers 0.19 m off the cup centre after the take-off drift): 4 of 5 PASS. In seed 5 the touch-down is soft (0.03 m/s, 6.6 deg) but a blade hits the cup wall with 108 N (limit 20 N) and the body ends at 26.5 deg of tilt [sim, `out/ctl/final_seeds/S4_seeds_land_*.json`, A6.1]. The bowl landing was not re-run (A12).
9. **Rev 6 arm results, and what turned.** FAIL to PASS: S1 (15 of 15, stage 5: 12 of 15), S6 (3 of 3, stage 5: stow failed by 0.37 deg), S2 P7 sit-down; S2 P1 (lift) and P9 (weight sharing) pass only with a rigid coupler. Still FAIL: S3 D1 x2 (0.74 deg past the new stop) and D4, and new D4t (0.02 deg), 25 of 29 against 26; S7 F3 (10 of 10 runs); S5 cup take-off drift. S7 F1 and F2 PASS. The stow detents work: the stowed hold is 0.015 deg, the roll shock and drops leave 0.25 deg at most (A3).

## A2 What I changed in the model for rev 6 (and what did not change)

* Pointed at rev 6: `arm_gen.py`, `build_phys.py`, `fwtables.py`, `aero_mj.py` read the rev 6 modules (`rev6_joints`, `rev6_features`); canted exit hinges (A +16.860 deg, B -14.335 deg), propeller stops A -63.233 deg and B -87.453 deg, leg stop A -134.515 deg [CAD, `rev6/rev6_config.json`]. 80 bodies, 63 joints, 22 actuators as before. Model mass 5.0115 kg, 5.2615 kg with the 0.25 kg margin (stage 5: 5.0096) [sim].
* Blade incidence: the aero takes the chord of each blade segment from its CAD frame (`incidence_deg < 0`, now the default) so the 16.0 deg of rev 6 comes from the geometry, not from a number I type. `incidence_deg = 18.0` gives the stage 5 model back.
* Stow detents: `DETENTS_DA` set (hold torque N m, seat half width deg, release angle deg): A exit hinge 0.30, 0.3, 3; B body hinge 0.60; B swing hinge 0.30; A and B knuckles 0.05 (model: a torque curve on `qfrc_applied`; hardware is a ball plunger in a conical dimple) [repo `rev6/phys6/plant.py`]. B lock L1 stays retracted from 70 to 180 deg of selector angle and sits on the -y face.
* S3 targets: D1 is now the rev 6 stop (-63.233 deg, `RF.prop_swing("A")`) instead of -60.0. S3 uses the rev 6 hover speeds (1744 / 2045 rpm) instead of the 18 deg table.
* New in `plant.py`: `aero_opts` (coaxial wake factor, ground effect on/off, incidence offset for both or one rotor, inflow model dynamic / static / none, polar scaling) and `sensor_opts` (gyro and accel noise scale, flow delay, flow noise, range dropout, burst dropout); `range.valid` goes False in a dropout. The defaults give the nominal plant. `plant_interface.json` is version 2, backward compatible.
* A bug in my own sensitivity code, found and fixed: after the `inflow = none` case the module-level aero solver stayed patched, so the next plant had no induced velocity (89.5 N of thrust at 1744 rpm). `AeroMJ` now restores the solver in every constructor. The numbers in A4 and A7 are from after the fix.
* Not changed: servo, ESC, supply, bolt, cam and sensor models; contact settings; dt 0.2 ms; the aero polar (plan polar of the flight study).

## A3 Campaign table, rev 6 against stage 5, and what changed verdict

Criteria are the ones written before the stage 5 runs, except the lines marked CRITERION CHANGED.

| ID | scenario | stage 5 | rev 6 (stage 6) | turned |
|---|---|---|---|---|
| S1 | unlock and stow, 20 mm drop, roll shock (`s1_stow.py`, 15 checks) | 12 of 15 (y90 drop left 1.07 deg, B body-hinge bolts out in an x90 drop opened 8.14 deg, radius criterion) | **15 of 15**: stowed hold 0.015 deg, radius 150.02 mm without the B root ears, drops leave at most 0.25 deg, roll shock 0.25 deg, pin below 337 N, bolt contact below 54 N | 3 FAIL to PASS (detents) |
| S2 | stand-up and sit-down, 5.26 kg, mu 0.6 (`s2_standup.py`, 4 variants, 40 checks; `s2_play.py`) | FAIL P1 lift 45.3 mm, P9 feet 24.6 / 1.1 / 24.7 / 1.2 N, P4 slip, P7 sit-down 0.88 deg | with the 0.02 mm slot (cone seat budget): FAIL P1 47.6 mm (sync) and 49.9 mm (A first), P9 feet 24.4 / 1.0 / 24.9 / 1.3 N, P4 slip 77 mm, P2 4.45 N m in the B-lead variants, P3 tilt 85 deg in A first. **Rigid coupler: P1 57.4 mm, P9 15.3 / 10.4 / 15.4 / 10.5 N, P10 PASS**, P4 slip 82 mm still FAIL as written (P4r PASS). P7 sit-down PASS in all variants (max 0.02 deg) | P7 FAIL to PASS; P1 and P9 PASS only with a rigid coupler |
| S3 | propeller deploy to hover speed on a stand (`s3_deploy.py`, 29 checks) | 26 of 29: D1 x2 (-59.33 against -60.0 +-0.5), D4 | **25 of 29**: D1 x2 (-63.97 deg, 0.74 deg past the -63.233 stop, 0.24 deg outside the band), D4 (tail knuckles not at the stops at 200 rpm, as written), D4t FAIL by 0.02 deg (arm 1 j1). D6 spool 3.4 s, bus 21.2 / 23.8 A. D7 pin loads +2 to +24 % over the hand numbers. D8 stand Fz -17.8 N (thrust 69.7 N against weight 51.6 N: the stand has ground effect, the free-air trim does not) | D1 stays FAIL (other side of the stop); D4t new FAIL |
| S4 | hover, v3 controller, cup (`s4_hover.py`) | PASS hold, tap, yaw, draught 0.3 / 1 / 1.5; CG 1 and 2 mm PASS as written and FAIL on position (H5r at 2 mm) | hold PASS (0.040 / 0.037 m rms), tap PASS (0.51 s), yaw PASS (2.64 s), draught 1 m/s PASS (0.42 m); take-off hold H1 PASS (0.08 / 0.11 m); CG 1 mm PASS, 2 mm PASS as written and FAIL on position (H5r, 1.32 m), 3 mm FAIL (tumble); see A5. Draught 0.3, 1.5, 2.0 m/s: not re-run (A12) | none |
| S5 | take-off from the cup, landing | take-off cup FAIL drift 0.70 m; bare floor FAIL; landing flat PASS; bowl FAIL | take-off cup FAIL: drift 1.08 m for seed 1, 5 seeds 0.76 to 2.85 m, median 1.08 m, seed 2 lost after lift-off (limit 0.5 m); lift-off tilt 1.9 deg (stage 5: 7.2 deg); landing flat PASS; landing on the launch cup 4 of 5 seeds (seed 5: blade strike 108 N, ends at 26.5 deg), flat floor 5 of 5; bowl not re-run | none |
| S6 | return to ball mode | PARTIAL: stow 0.87 deg (0.5 needed) | **3 of 3 PASS**: brake 1.16 s, regen -19.5 / -23.9 A, pins in 4.3 s, index -0.26 / -0.10 deg, stowed within 0.02 deg | FAIL to PASS (detents) |
| S7 | faults | F1 PASS, F2 PASS, F3 FAIL (A and B), F4 FAIL as written, PASS as F4r | F1 PASS, F2 PASS; F3 and F4: A6 | see A6 |

CRITERION CHANGED, labelled lines: (1) S3 D1 target: from -60.0 to -63.233 deg because the rev 6 design moved the stop; the +-0.5 deg band is the same, and it still fails. (2) `tests/test_plant.py`: the mass and the hover-rpm tests carry the rev 6 numbers (mass 5.0115 kg; hover rpm 1744 / 2045 within 5 % of the rev 6 engineer's trim instead of 1658 / 1900 of the body2 mass loop at 18 deg). The old comparison is printed in the test line. (3) H5r (position within 1 m in the CG case) was added after the stage 5 run and is carried here as a separate line.

The S2 numbers: coupler pin 671 / 399 N (slot, A / B) and 760 / 1363 N (rigid); crank torque 3.6 to 3.8 N m of 4.9 N m [sim, `out/S2_play_chosen.json`, `out/S2_standup.json`].

## A4 Aero sensitivity

One perturbation at a time, hover trim of the whole robot at 5.26 kg in free air from the CAD blade frames (`aero_tables.py`), then the closed-loop cup take-off and hold with controller v3 for the cases marked (`run_sens.py`; the controller's feed-forward hover speed is NOT changed with the case, so the height loop has to absorb the model error). Ground effect is off in the static trim because the trim is in free air: its row equals the nominal row; its effect is in the closed-loop take-off. "Hover time" is 63.936 Wh usable [repo body2 `body_spec.json`] over the terminal power; pack sag 40 mohm [assumed].

| case | hover rpm A / B (static, free air) | torque N m, % of 3.6 | hover time min | thrust margin at the limit | closed loop, first variant of the cross-feed (KGYRO_CMD 0, gains 0.5 / 0.2; run for three cases only): lift, tilt at lift, drift 3 s, hold rms x / y m, torque max, mean rpm A / B | closed loop, DELIVERED controller (KGYRO_CMD 1, cross-feed from the commanded speeds, gains 0.5 / 0.2): same quantities |
|---|---|---|---|---|---|---|
| nominal | 1744 / 2045 | 2.74, 76 % | 2.85 | 31 % | lifted at 8.2 s, tilt at lift 7.1 deg, 2.19 m, hold 0.32 / 0.30, tilt max 1.9 deg, 2.98, 1745 / 2048 | lifted at 8.5 s, 1.9 deg, 1.08 m, hold 0.08 / 0.11, tilt max 1.4 deg, 2.98, 1746 / 2048 |
| lift_slope_+20 | 1685 / 1935 | 2.70, 75 % | 3.04 | 34 % | static only | lifted at 8.0 s, 2.9 deg, 0.77 m, hold 0.06 / 0.07, tilt max 1.0 deg, 2.94, 1685 / 1939 |
| lift_slope_-20 | 1831 / 2197 | 2.84, 79 % | 2.59 | 27 % | lifted at 8.1 s, tilt at lift 180.0 deg, 2.53 m, hold 19.91 / 4.63, tilt max 180.0 deg, 3.60, 1206 / 415 | lifted at 10.7 s, 4.9 deg, 3.26 m, hold 0.20 / 0.32, tilt max 4.9 deg, 3.08, 1835 / 2200 |
| cd0_+20 | 1742 / 2059 | 3.06, 85 % | 2.49 | 18 % | lifted at 8.5 s, tilt at lift 89.5 deg, 1.05 m, hold 7.79 / 43.07, tilt max 89.5 deg, 3.60, 967 / 1713 | lifted at 8.0 s, 5.4 deg, 1.83 m, hold 0.16 / 0.13, tilt max 1.8 deg, 3.33, 1744 / 2061 |
| cd0_-20 | 1747 / 2030 | 2.43, 67 % | 3.31 | 48 % | static only | lifted at 8.0 s, 179.9 deg, 1.14 m, hold 22.89 / 3.01, tilt max 179.9 deg, 3.60, 874 / 474 |
| incidence_+3 | 1548 / 1810 | 2.61, 73 % | 3.38 | 38 % | static only | lifted at 8.0 s, 14.8 deg, 1.12 m, hold 0.57 / 0.33, tilt max 10.3 deg, 2.90, 1556 / 1822 |
| incidence_-3 | 2021 / 2385 | 3.07, 85 % | 2.16 | 17 % | lifted at 11.9 s, tilt at lift 5.7 deg, 2.58 m, hold 0.77 / 0.61, tilt max 3.3 deg, 3.06, 1973 / 2340 | lifted at 10.7 s, 60.4 deg, 9.15 m, hold 8.18 / 6.76, tilt max 60.4 deg, 3.60, 1843 / 2329 |
| ground_effect_off | 1744 / 2045 | 2.74, 76 % | 2.85 | 31 % | static only | lifted at 10.0 s, 180.0 deg, 7.05 m, hold 0.02 / 0.03, tilt max 180.0 deg, 3.60, 1527 / 249 |
| wake_kappa_x1.3 | 1713 / 2052 | 2.76, 77 % | 2.85 | 30 % | static only | lifted at 8.2 s, 90.0 deg, 3.07 m, hold 18.76 / 35.38, tilt max 90.0 deg, 3.60, 1049 / 1491 |
| wake_kappa_x0.7 | 1904 / 2046 | 2.74, 76 % | 2.75 | 31 % | static only | lifted at 8.3 s, 45.0 deg, 6.77 m, hold 31.13 / 10.44, tilt max 36.5 deg, 3.60, 1819 / 2078 |
| inflow_static | 1744 / 2045 | 2.74, 76 % | 2.85 | 31 % | static only | not run |
| inflow_none | 1271 / 1617 | 1.04, 29 % | 11.03 | 156 % | static only | not run |

**Static trim.** The hover speed moves by -11 % and +16 % for +3 and -3 deg of incidence (rotor A 1548 and 2021 rpm), by -3.4 % and +5.0 % for lift slope +20 % and -20 % (1685 and 1831 rpm), and not at all for cd0 (1742 to 1747 rpm), but the torque moves by +12 % and -11 % for cd0 +20 % and -20 % (3.06 and 2.43 N m: 85 % and 67 % of the limit). The wake factor moves rotor A only (x0.7: 1904 rpm, +9 %). Hover time is 2.2 to 3.4 min for the physical cases (nominal 2.85 min). The thrust margin at the torque limit falls below the 30 % rule in three cases: cd0 +20 % (18 %), incidence -3 deg (17 %) and lift slope -20 % (27 %). The `ground_effect_off` and `inflow_static` rows equal the nominal row by construction (no floor at the trim; steady inflow).

**Closed loop, three experiments, delivered controller** (the last column of the table; the middle column is the first variant of the cross-feed, `KGYRO_CMD = 0`, run for three cases only).

1. *Cup take-off, then hover.* Of the ten cases flown (nominal and nine perturbations) five fly: nominal, lift slope +20 % and -20 %, cd0 +20 %, incidence +3 deg (marginal: lift-off tilt 14.8 deg, hold rms 0.57 / 0.33 m, stage 88 %). **Five are lost:** cd0 -20 %, incidence -3 deg, ground effect off, wake factor x0.7 and x1.3. The first variant of the cross-feed lost lift slope -20 % and cd0 +20 % and flew incidence -3 deg (hold 0.77 / 0.61 m). So the cross-feed source changes which cases fly; neither variant covers all of them.
2. *Where the loss happens.* The static trim does not predict it: cd0 -20 % has the easiest trim (67 % of the limit) and is lost; cd0 +20 % has the hardest of the flying cases (85 %) and flies. In the lost take-offs the tilt passes 20 deg 3 to 10 s after `t_lift` (cd0 -20 %: 7.8 s; wake x1.3: 10.4 s), with the torque below the limit (2.6 to 3.1 N m); only with ground effect off does it go at lift-off, with the torque at the limit. So it is neither the lift-off instant nor torque saturation for most cases. I did not find the mechanism [`traces/sens_cmd/<case>/takeoff_cup.npz`].
3. *Hover start, no take-off* (hold 10 s from the nominal hover state with the aero error switched on at t = 0, `lane8f.sh`): 6 of 8 hold with the written H1 criterion, including cd0 -20 % and wake x1.3, which are lost in the take-off. Two fail: **incidence -3 deg** (rms 0.34 / 0.38 m, the torque reaches 3.60 N m: the static trim needs 85 %) and **wake factor x0.7** (lost, tilt 34 deg).

| aero case (hover start, no take-off) | hold 10 s: xy rms m (x / y), tilt max deg, stage max, torque max N m | verdict (H1 as written: rms below 0.15 m, tilt below 6 deg, stage below 80 %, torque below 3.6 N m) |
|---|---|---|
| lift slope +20 % | 0.011 / 0.032, 0.9, 30 %, 2.95 | PASS |
| lift slope -20 % | 0.053 / 0.066, 3.7, 67 %, 3.11 | PASS |
| cd0 +20 % | 0.035 / 0.046, 1.4, 39 %, 3.31 | PASS |
| cd0 -20 % | 0.019 / 0.042, 0.9, 29 %, 2.67 | PASS |
| incidence +3 deg | 0.030 / 0.047, 1.0, 31 %, 2.88 | PASS |
| incidence -3 deg | 0.341 / 0.381, 5.2, 77 %, 3.60 | FAIL |
| wake factor x 0.7 | 1.161 / 1.734, 34.2, 89 %, 3.60 | FAIL |
| wake factor x 1.3 | 0.056 / 0.046, 2.1, 51 %, 3.02 | PASS |

What this says: the hover itself tolerates lift slope +-20 %, cd0 +-20 % and incidence +3 deg; it does not tolerate incidence -3 deg (the torque limit) or a weaker coaxial wake (x0.7), and the take-off from the cup is fragile against every kind of error that I tried. The polar and the wake factor are [assumed], so the hover result depends on the bench tests of A8 (items 1 to 4); the take-off needs a tether and a soft floor until they are done.

**What is robust and what depends on the model** (my reading of the table, not a measurement):

* Robust: the torque is 2.4 to 3.1 N m in every physical case, the speed range is 1550 to 2400 rpm, the wake factor moves rotor A only.
* Model-dependent: cd0 (torque +-12 %), incidence (rpm -11 % to +16 % for +-3 deg), lift slope (rpm -3.4 % to +5 %). These three decide whether the 80 % torque rule holds, and they come from one polar (the plan polar of the flight study, never measured on the real blades) [assumed].
* Not robust in closed loop: the cup take-off (5 of 10 cases lost) and, in hover, incidence -3 deg and a weaker wake (above).
* Not physical: `inflow none` (no induced velocity): 29 % torque and 348 W. It is an upper bound for the lift an ideal rotor would give, not a case to design to.

### Thrust against speed (the table the bench test must reproduce)

Free air, rev 6 blade frames, 5.26 kg model, `aero_tables.py`. Three set-ups a stand can build: A alone, B alone, the pair at the hover speed ratio 1.1727 (B above A, wake factor 0.7 on A). The band is the +-5 % tolerance I propose for acceptance (A8).

| rotor A rpm | rotor B rpm | A alone T N / Q N m | B alone T N / Q N m | pair: T_A, T_B N | pair total T N, +-5 % band | pair Q_A = Q_B N m |
|---|---|---|---|---|---|---|
| 600 | 704 | 4.13 / 0.38 | 3.74 / 0.32 | 2.37, 3.74 | 6.1 (5.8 to 6.4) | 0.32 |
| 800 | 938 | 7.34 / 0.68 | 6.64 / 0.58 | 4.22, 6.64 | 10.9 (10.3 to 11.4) | 0.58 |
| 1000 | 1173 | 11.48 / 1.06 | 10.38 / 0.90 | 6.59, 10.38 | 17.0 (16.1 to 17.8) | 0.90 |
| 1200 | 1407 | 16.53 / 1.53 | 14.94 / 1.30 | 9.49, 14.94 | 24.4 (23.2 to 25.7) | 1.30 |
| 1400 | 1642 | 22.49 / 2.09 | 20.34 / 1.77 | 12.91, 20.34 | 33.3 (31.6 to 34.9) | 1.77 |
| 1500 | 1759 | 25.82 / 2.40 | 23.35 / 2.03 | 14.83, 23.35 | 38.2 (36.3 to 40.1) | 2.03 |
| 1600 | 1876 | 29.38 / 2.73 | 26.57 / 2.31 | 16.87, 26.57 | 43.4 (41.3 to 45.6) | 2.31 |
| 1700 | 1994 | 33.17 / 3.08 | 29.99 / 2.61 | 19.04, 29.99 | 49.0 (46.6 to 51.5) | 2.61 |
| 1744 | 2045 | 34.90 / 3.24 | 31.56 / 2.74 | 20.04, 31.56 | 51.6 (49.0 to 54.2) | 2.74 |
| 1800 | 2111 | 37.18 / 3.45 | 33.62 / 2.92 | 21.35, 33.62 | 55.0 (52.2 to 57.7) | 2.92 |
| 1900 | 2228 | 41.43 / 3.84 | 37.46 / 3.26 | 23.79, 37.46 | 61.3 (58.2 to 64.3) | 3.26 |
| 2000 | 2345 | 45.90 / 4.26 | 41.51 / 3.61 | 26.36, 41.51 | 67.9 (64.5 to 71.3) | 3.61 |
| 2100 | 2463 | 50.61 / 4.69 | 45.77 / 3.98 | 29.06, 45.77 | 74.8 (71.1 to 78.6) | 3.98 |
| 2200 | 2580 | 55.54 / 5.15 | 50.23 / 4.36 | 31.89, 50.23 | 82.1 (78.0 to 86.2) | 4.36 |

## A5 Control: gains, CG trim, sensors, flight2 v3

### A5.1 Integral gains: the whole campaign for each candidate

Sets run through take-off, hold 10 s, tap, yaw 90 deg, draught 1 m/s, CG 1, 2, 3 mm, landing (`run_set.sh`, `summarize_ctl.py`, `tally_ctl.py`). ref = v2 gains (kith 0.25, kiv 0.1, clamp 0.06), clamp = v2 gains with clamp 0.23, prop = 0.5 / 0.2 with clamp 0.23, mid = 0.35 / 0.14, hi = 1.0 / 0.4; these five use `KGYRO_CMD = 0` (Hz from HZ0 x collective). **final = prop gains with `KGYRO_CMD = 1`** (set `cmdnom`), the controller as delivered. The three gain candidates were then re-run with the delivered cross-feed (second table below). One seed (1) in every cell; seeds follow in A6.1.

| case | ref (v2 gains) | clamp 0.23 only | prop | mid | hi | **final** (prop + KGYRO_CMD 1) |
|---|---|---|---|---|---|---|
| cup take-off: lift, tilt at lift, drift 3 s | 8.2 s, 7.1 deg, 2.20 m | same | 8.2 s, 7.1 deg, 2.19 m | 8.2 s, 7.1 deg, 2.20 m | 8.2 s, 7.1 deg, 2.18 m | 8.5 s, **1.9 deg, 1.08 m** |
| take-off hold, last 8 s rms x / y | 0.79 / 0.52 m | same | 0.32 / 0.30 m | 0.46 / 0.40 m | lost (tilt 180 deg) | **0.08 / 0.11 m** (PASS H1) |
| hold 10 s rms x / y, tilt, stage | 0.083 / 0.112 m, 1.0 deg, 34 % | same | 0.078 / 0.043 m, 1.8 deg, 32 % | not run | lost (tilt 170 deg) | **0.040 / 0.037 m**, 1.0 deg, 29 % |
| tap: tilt, excursion, back within 0.1 m | 3.8 deg, 0.52 m, 0.93 s | same | 5.5 deg, 0.37 m, 3.59 s | **FAIL**: 4.7 deg, 0.43 m, never in 8 s | lost | 4.9 deg, 0.41 m, **0.51 s** |
| yaw 90 deg: time, tilt, excursion | 2.58 s, 1.0 deg, 0.33 m | same | 2.53 s, 3.0 deg, 0.41 m | not run | not run | 2.64 s, 1.6 deg, 0.17 m |
| draught 1 m/s: tilt, excursion, end | 2.2 deg, 0.72 m, 0.43 m | same | 2.3 deg, 0.30 m, 0.08 m | not run | not run | 2.1 deg, 0.42 m, 0.24 m |
| CG 1 mm: xy rms, xy max | 0.53 / 0.35, 0.87 m | same | 0.37 / 0.31, 0.74 m | not run | not run | 0.37 / 0.28, 0.69 m |
| CG 2 mm: xy rms, xy max | 1.11 / 0.49, 2.24 m | 1.17 / 0.56, 2.24 m | 0.68 / 0.55, 1.35 m | not run | not run | 0.64 / 0.50, 1.32 m (tilt 5.2 deg, stage 76 %) |
| CG 3 mm | tilt 2.1 deg, wander 8.5 m, stage 89 % | wander 8.7 m | **lost**: tilt 35.5 deg, stage 94 % | not run | not run | **lost**: tilt 16.1 deg, 26 m, stage 89 % |
| landing, flat floor (touch-down m/s, tilt deg, slide m) | PASS (0.001, 3.8, 0.012) | not run | PASS (0.005, 3.3, 0.009) | not run | not run | PASS (0.002, 4.9, 0.016) |

Reading. (1) With `KGYRO_CMD = 0` the take-off lift-off state is the same in every set (tilt 7.1 deg, drift 2.2 m): it is set on the floor before the integrators change anything. The gains only change what follows. The cross-feed source changes the lift-off itself (final: 1.9 deg). (2) 0.5 / 0.2 was the best of the sets that fly. It wins on take-off hold, draught and CG 1 and 2 mm and loses on the tap return and on CG 3 mm. (3) The stage 5 explanation of the CG wander, the 0.06 N m clamp (1.2 mm of CG), is not what limits it: clamp 0.23 alone gives the same results in five cases and slightly worse CG 2 and 3 mm. The wander is the time the integrator needs to learn the step, and it is largest where the CG error is largest. (4) The tap criterion (back within 0.1 m) is a fragile test: the hold itself wanders 0.04 to 0.11 m rms, so a 0.1 m gate is crossed at random. mid failed it, prop passed with 3.6 s, final with 0.5 s. Kept as written. (5) The gain study was run before I found the `KGYRO_CMD` effect; the v2 gains and a third candidate were then re-run with `KGYRO_CMD = 1` (next table).

Tally of the written checks per set (`out/ctl_tally.json`): ref 9 of 11, clamp 9 of 11, prop 8 of 11 (fails: CG 3 mm, take-off drift, take-off hold), mid 2 of 5 when stopped, **final 9 of 11 (fails: CG 3 mm, take-off drift)**. The H5r position line (xy max below 1 m): ref 1 mm 0.87 PASS, 2 mm 2.24 FAIL; prop 1 mm 0.74 PASS, 2 mm 1.35 FAIL.

**The same three gain candidates with the delivered cross-feed (`KGYRO_CMD = 1`), one seed each** (sets `refcmd`, `midcmd`, `cmdnom`):

| case | 0.25 / 0.1, clamp 0.06 (v2) | 0.35 / 0.14, clamp 0.23 | **0.5 / 0.2, clamp 0.23 (delivered)** |
|---|---|---|---|
| cup take-off: lift s, tilt at lift deg, drift 3 s m | 8.5, 1.9, 1.09 | 8.5, 1.9, 1.09 | 8.5, 1.9, 1.08 |
| take-off hold, last 8 s rms x / y m (H1: 0.15) | 0.18 / 0.10 | 0.14 / 0.11 | 0.08 / 0.11 |
| hold 10 s rms x / y m, tilt deg, stage | 0.03 / 0.02, 0.8, 32 % | 0.05 / 0.03, 1.1, 32 % | 0.04 / 0.04, 1.0, 29 % |
| tap: tilt deg, excursion m, back within 0.1 m s | 4.1, 0.46, 3.80 | 4.5, 0.45, 3.06 | 4.9, 0.41, 0.51 |
| yaw 90 deg: time s, tilt deg, excursion m | 2.64, 1.1, 0.13 | 2.64, 1.0, 0.13 | 2.64, 1.6, 0.17 |
| draught 1 m/s: tilt deg, excursion m, end m | 1.9, 0.63, 0.45 | 1.8, 0.51, 0.24 | 2.1, 0.42, 0.24 |
| CG 1 mm: rms x / y m, xy max m | 0.50 / 0.45, 0.88 | 0.39 / 0.38, 0.74 | 0.37 / 0.28, 0.69 |
| CG 2 mm: rms x / y m, xy max m, tilt deg | 1.06 / 0.47, 2.22, 1.9 | 0.76 / 0.65, 1.40, 2.1 | 0.64 / 0.50, 1.32, 5.2 |
| CG 3 mm: xy max m, tilt deg, stage | 4.7, 1.1, 89 % | 3.2, 8.2, 89 % | 26.2, 16.1, 89 % |
| landing flat floor: touch-down m/s, tilt deg, slide m | 0.061, 2.9, 0.007 | 0.005, 4.9, 0.016 | 0.002, 4.9, 0.016 |
| written checks passed (of 11) | 9 of 11 | 10 of 11 | 9 of 11 |
| written checks failed | H0 takeoff_cup; H1 takeoff_cup | H0 takeoff_cup | H5 cg_3; H0 takeoff_cup |

Reading. (1) With the delivered cross-feed the order changes. **0.35 / 0.14 has the best tally of the written checks (10 of 11, only the take-off drift fails); 0.5 / 0.2 and 0.25 / 0.1 have 9 of 11.** (2) What each is good at: 0.5 / 0.2 has the fastest tap return (0.51 s against 3.1 and 3.8 s), the best take-off hold and the smallest CG 1 mm and 2 mm excursions, and it is the only one that tumbles at CG 3 mm; 0.25 / 0.1 has the quietest hover (0.03 / 0.02 m) and does not tumble at CG 3 mm (4.7 m wander) but fails the take-off hold H1 by 0.03 m (0.18 against 0.15 m); 0.35 / 0.14 sits between them. (3) The one check that 0.35 / 0.14 wins is CG 3 mm, as written (tilt below 10 deg, stage below 95 %): tilt 8.2 deg, 1.8 deg of margin, one seed, and the position still wanders 3.2 m (H5r FAIL). That is not a safe margin. (4) **I kept 0.5 / 0.2 in `controller.py`.** The reason is only that every seed, S7, policy, sweep and aero result of this note was run with it, and a change needs all of them re-run. This departs from "choose by the whole campaign": by the written tally the whole campaign now prefers 0.35 / 0.14. I call the gains NOT settled: `kith` and `kiv` stay parameters in `flight_params.json`, and they are a flight-test tuning item (A9, A12). 
(5) Cup take-off, 5 seeds, with 0.35 / 0.14 (`out/ctl/seeds_mid/S4_seeds_takeoff.json`, `lane10f.sh`): lift-off tilt 1.8 to 7.7 deg, drift 0.76 to 2.88 m (none below 0.5 m), all five seeds lift and hold (hold rms x / y 0.06 to 0.46 m and 0.10 to 0.36 m; H1 passes in 3 of 5). With 0.5 / 0.2 seed 2 is lost (74 deg) and H1 passes in 3 of 5. Drift is the same to 0.02 m in the other four seeds; in seed 2 the lift-off tilt is 7.7 deg against 74 deg. One lost seed against none is not a significant difference, but it points the same way as the tally.
(6) The stage 5 explanation of the CG wander (clamp 0.06 N m) is rejected above, and the estimator is tested in A5.2: the problem that removes the CG tumble is a trim that is known before take-off.

### A5.2 CG-trim estimator and the second flight

The firmware estimator (`firmware/src/cx_ctrl.c`, `trim_rate`, `trim_max`) is in the reference controller (`TRIM_RATE`, default 0 = off, `TRIM_MAX` 3 mm). Test on the prop gains (`KGYRO_CMD = 0`) with the CG step cases (`out/ctl/trim`, `out/ctl/trim2`):

| CG error | no trim | estimator on, rate 0.3 /s, 16 s | learned trim mm (x, y) | second flight: trim preloaded, xy max |
|---|---|---|---|---|
| 1 mm (x 0.8, y -0.6 mm) | xy max 0.74 m | 0.71 m | -0.24, +0.79 | **0.35 m** (rms 0.20 / 0.06 m) |
| 2 mm (1.6, -1.2) | 1.35 m | 1.33 m | -1.05, +1.34 | **0.45 m** (rms 0.23 / 0.10 m) |
| 3 mm (2.4, -1.8) | lost, tilt 35.5 deg | lost, tilt 37.4 deg | not learned (crashed) | **1.08 m**, tilt 7.3 deg, with the exact trim (-2.4, +1.8 mm) |

Within one 16 s flight the estimator does not help (0.71 against 0.74 m) because it moves content out of the integrator, it does not speed up the learning. Across flights it does: the trim has the right sign on both axes and 30 to 130 % of the CG error after 16 s (1 mm: 30 % and 132 %; 2 mm: 66 % and 112 %). So the useful feature is the stored trim, not the estimator. Recommendation: switch the estimator on from the first flight (rate 0.3 /s), store the trim after landing, load it before the next take-off. Whether the real CG error is stable between flights is not known: it moves with the pack position [A12].

### A5.3 Sensor sweeps (hold and tap, final controller)

| sweep | hold: xy rms m, tilt max deg, stage max | tap: tilt max deg, excursion m, back within 0.1 m at s |
|---|---|---|
| nominal sensors | 0.04 / 0.04, 1.0, 29 % | 4.9, 0.41, 0.51 PASS |
| IMU noise x2 (gyro and accel) | 0.03 / 0.03, 1.0, 33 % | 5.7, 0.49, 0.51 PASS |
| flow delay x2 (80 ms) | 0.02 / 0.03, 1.0, 35 % | 5.1, 0.41, 0.51 PASS |
| range dropout 10 % of samples + 0.3 s every 2 s | 0.03 / 0.03, 1.2, 35 % | 4.6, 0.43, 0.51 PASS |
| all three together (IMU x2, flow delay x2, range dropout) | 0.02 / 0.03, 1.0, 32 % | 16.9, 1.33, 0.51 **FAIL (tilt 15 deg limit)** |
| IMU noise x4 | 0.03 / 0.03, 1.0, 28 % | 5.0, 0.43, 0.51 PASS |
| flow delay x4 (160 ms) | 0.07 / 0.09, 4.6, 44 % | 86.2, 12.89, 0.51 **FAIL (tilt 15 deg limit)** |

Reading (one seed per row, final controller, hover snapshot of the set `cmdnom`). The three sweeps as asked (IMU noise x2, flow delay x2 = 80 ms, range dropout) all PASS hold and tap. Hold rms is 0.02 to 0.03 m against 0.04 m nominal and the tap peak tilt 4.6 to 5.7 deg against 4.9 deg: the differences between these rows are one-seed noise, not an effect. The limit shows only when the sweeps are pushed: all three together fail the tap (peak tilt 16.9 deg, limit 15 deg; excursion 1.33 m) and a flow delay of 160 ms (x4) fails it with a tumble (86 deg, 12.9 m). IMU noise x4 still passes. So the margin on the flow delay is between 2 and 4, on the IMU noise above 4, and the stack of all three is already at the edge. The "back within 0.1 m" time of 0.51 s in the FAIL rows is where the path crosses the 0.1 m circle during the excursion: it is not a recovery. The draught case was not run in the sweeps (A12) [sim, `out/ctl/sw_*`]. The flow delay is the sensor property to measure on the real optical flow module [assumed 40 ms in the model, from `flight/sim.py`].

### A5.4 flight2 v3

Files in `flight2/`: `controller.py` (reference, version 3), `controller_spec.md` (v3 section 0a lists every change), `test_vectors.json` (version 3: 41 cases, 13 of them new in v3, and 7 stage-angle cases; the reference passes all to 1e-9; each case stores a tolerance = the larger of the base tolerance and 10 times the deviation seen in a float32 storage emulation: constants, inputs and the state after every tick rounded to float32, arithmetic inside a tick in double, which only approximates a real float32 port; worst deviation omega 1.7e-4 rad/s, CG shift 2.9e-6 m, state 1.7e-4; the three calibration-sum fields are excluded from the emulation), `flight_params.json` (version 3), `identified.json` (rev 6 values), `identify.py`, `make_test_vectors.py`, `make_params.py`. New constants: OM_A0 182.648, OM_B0 214.191, OM_MAX 245 rad/s, mixer, HZ0 -0.1163, KGYRO 1.0, TRIM_RATE 0, TRIM_MAX 3 mm, optional KGYRO_CMD, gains 0.5 / 0.2 / clamp 0.23. New state fields: `trim[2]`, `sc_prev`, `om_prev[2]`. The firmware port needs `kgyro`, `hz0`, `kgyro_cmd`, the two inertias and the state fields.

## A6 ESC loss, landing, first-flight conditions, seeds

### A6.1 Landing and cup take-off with seeds

Five noise seeds (the plant re-seeds the sensor noise and the rotor imbalance phase; the physics is the same) for the cup take-off, for landing on a flat floor, and for landing on the launch cup (the cup stays at the world origin; the hover point is 0.19 m off its centre because of the take-off drift). Hover snapshot of the set `cmdnom` (final controller). `tilt_lift_deg` is the largest tilt from lift-off to the end of the 30 s run, `hold8` the statistics of the last 8 s, `drift3_m` the distance from the start 3 s after lift-off; no traces were saved for the seed runs, so the time of the loss in seed 2 is not known. Landing criteria (written before the stage 5 runs): touch-down speed below 0.5 m/s, tilt below 10 deg, blade strike below 20 N, slide below 0.3 m.

**cup take-off**, 5 seeds.

| seed | t_lift | tilt_lift_deg | drift3_m | blade_zmin_mm | reach_s | hold8_x_rms | hold8_y_rms | hold8_tilt_deg | stage_frac |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 8.520 | 1.927 | 1.080 | 96.066 | 13.092 | 0.080 | 0.110 | 1.406 | 0.353 |
| 2 | 8.780 | 74.019 | 2.854 | 7.222 | 25.992 | 14.905 | 32.444 | 74.019 | 0.969 |
| 3 | 8.300 | 1.818 | 0.769 | 92.439 | 13.002 | 0.090 | 0.066 | 0.903 | 0.248 |
| 4 | 8.200 | 5.104 | 2.073 | 100.365 | 12.882 | 0.233 | 0.241 | 1.245 | 0.308 |
| 5 | 8.200 | 3.276 | 0.755 | 105.907 | 12.852 | 0.060 | 0.078 | 1.118 | 0.358 |
| mean +- std (min, max) | 8.400 +- 0.223 (8.200, 8.780) | 17.229 +- 28.420 (1.818, 74.019) | 1.506 +- 0.828 (0.755, 2.854) | 80.400 +- 36.863 (7.222, 105.907) | 15.564 +- 5.215 (12.852, 25.992) | 3.074 +- 5.916 (0.060, 14.905) | 6.588 +- 12.928 (0.066, 32.444) | 15.738 +- 29.141 (0.903, 74.019) | 0.447 +- 0.264 (0.248, 0.969) |

**landing, flat floor**, 5 seeds.

| seed | vz | tilt_deg | slide_m | blade_force_N | end_tilt_deg |
|---|---|---|---|---|---|
| 1 | 0.002 | 4.942 | 0.016 | 0.000 | 1.632 |
| 2 | 0.013 | 2.310 | 0.008 | 0.000 | 0.924 |
| 3 | 0.006 | 4.452 | 0.013 | 0.000 | 1.268 |
| 4 | 0.028 | 7.082 | 0.017 | 0.000 | 1.228 |
| 5 | 0.067 | 3.847 | 0.010 | 0.000 | 1.204 |
| mean +- std (min, max) | 0.023 +- 0.024 (0.002, 0.067) | 4.527 +- 1.555 (2.310, 7.082) | 0.013 +- 0.003 (0.008, 0.017) | 0.000 +- 0.000 (0.000, 0.000) | 1.251 +- 0.226 (0.924, 1.632) |

**landing on the launch cup (hover point 0.19 m off the cup centre)**, 5 seeds.

| seed | vz | tilt_deg | slide_m | blade_force_N | end_tilt_deg |
|---|---|---|---|---|---|
| 1 | 0.002 | 4.285 | 0.015 | 0.000 | 1.597 |
| 2 | 0.007 | 3.127 | 0.006 | 0.000 | 0.499 |
| 3 | 0.020 | 3.807 | 0.006 | 0.000 | 1.453 |
| 4 | 0.104 | 0.955 | 0.012 | 0.000 | 1.288 |
| 5 | 0.031 | 6.563 | 0.061 | 108.294 | 26.511 |
| mean +- std (min, max) | 0.033 +- 0.037 (0.002, 0.104) | 3.747 +- 1.811 (0.955, 6.563) | 0.020 +- 0.021 (0.006, 0.061) | 21.659 +- 43.318 (0.000, 108.294) | 6.270 +- 10.128 (0.499, 26.511) |


Reading. Landing on the flat floor is a robust PASS (5 of 5, large margins). On the cup it is 4 of 5: in seed 5 a blade strikes the cup wall (108 N) and the body ends tilted at 26.5 deg although the touch-down speed is 0.03 m/s. The take-off is the weak part: no seed meets the 0.5 m drift limit (0.76 to 2.85 m, median 1.08 m), and seed 2 is lost after lift-off. The seed changes only the sensor noise and the rotor imbalance phase, so a spread this large from noise alone says the cup take-off is near the edge of what the controller handles [sim]. The mean and std in the last row of the take-off table include the lost seed; read min, max and the median instead.

### A6.2 One ESC loses torque for 1 s (F3) and the BMS cut-off (F4), five seeds

**F4 BMS cut-off at hover (all power gone), 5 seeds**

| seed | fall_time_s | impact_speed_m_s | tilt_at_impact_deg | pin_peak_after_impact_N | bolt_contact_peak_after_impact_N | blade_strike_peak_N | worst_joint_not_tail_deg | tilt_end_deg |
|---|---|---|---|---|---|---|---|---|
| 1 | 0.94 | -2.72 | 3.84 | 5265.01 | 4777.50 | 900.27 | 1.24 | 3.71 |
| 2 | 1.62 | -0.59 | 9.72 | 339.22 | 249.43 | 68.07 | 1.22 | 5.15 |
| 3 | 0.96 | -2.71 | 3.20 | 6483.83 | 5463.64 | 593.23 | 10.05 | 35.48 |
| 4 | 0.94 | -2.72 | 2.56 | 1008.43 | 719.48 | 84.19 | 1.16 | 6.31 |
| 5 | 0.94 | -2.69 | 4.79 | 980.68 | 665.02 | 0.00 | 0.96 | 2.47 |
| mean +- std (min, max) | 1.08 +- 0.27 (0.94, 1.62) | -2.29 +- 0.85 (-2.72, -0.59) | 4.82 +- 2.56 (2.56, 9.72) | 2815.43 +- 2538.53 (339.22, 6483.83) | 2375.01 +- 2258.08 (249.43, 5463.64) | 329.15 +- 355.65 (0.00, 900.27) | 2.93 +- 3.56 (0.96, 10.05) | 10.63 +- 12.50 (2.47, 35.48) |

**F3 ESC A loses all torque for 1 s at hover (then returns), 5 seeds**

| seed | z_min_m | tilt_max_deg | xy_max_m | t_detect_s | yaw_change_deg | other_torque_peak_Nm |
|---|---|---|---|---|---|---|
| 1 | -0.00 | 21.88 | 5.70 | 0.10 | -2.26 | 3.60 |
| 2 | -0.00 | 84.61 | 32.81 | 0.10 | -53.57 | 3.60 |
| 3 | -0.00 | 127.39 | 13.58 | 0.10 | -108.56 | 3.60 |
| 4 | 0.00 | 83.50 | 26.13 | 0.10 | 15.98 | 3.60 |
| 5 | -0.05 | 151.64 | 10.86 | 0.10 | -132.32 | 3.60 |
| mean +- std (min, max) | -0.01 +- 0.02 (-0.05, 0.00) | 93.81 +- 44.36 (21.88, 151.64) | 17.81 +- 10.07 (5.70, 32.81) | 0.10 +- 0.00 (0.10, 0.10) | -56.15 +- 57.73 (-132.32, 15.98) | 3.60 +- 0.00 (3.60, 3.60) |

**F3 ESC B loses all torque for 1 s at hover (then returns), 5 seeds**

| seed | z_min_m | tilt_max_deg | xy_max_m | t_detect_s | yaw_change_deg | other_torque_peak_Nm |
|---|---|---|---|---|---|---|
| 1 | -0.01 | 22.06 | 4.65 | 0.10 | 19.69 | 3.60 |
| 2 | 0.00 | 28.38 | 9.30 | 0.10 | 28.62 | 3.60 |
| 3 | -0.00 | 34.56 | 10.96 | 0.09 | 35.38 | 3.60 |
| 4 | 0.00 | 90.61 | 42.75 | 0.10 | -94.29 | 3.60 |
| 5 | 0.00 | 84.09 | 36.03 | 0.10 | 125.56 | 3.60 |
| mean +- std (min, max) | -0.00 +- 0.00 (-0.01, 0.00) | 51.94 +- 29.25 (22.06, 90.61) | 20.74 +- 15.52 (4.65, 42.75) | 0.10 +- 0.00 (0.09, 0.10) | 22.99 +- 69.96 (-94.29, 125.56) | 3.60 +- 0.00 (3.60, 3.60) |


**F3, controller left running (policy d), 10 runs: 10 FAIL** (criterion written before the stage 5 run: tilt below 30 deg, belly above 0.30 m, back within 8 s). The vehicle reaches the floor in every run, the peak tilt is 22 to 152 deg for ESC A and 22 to 91 deg for ESC B, the body drifts 4.7 to 43 m, the heading changes by -132 to +126 deg, and the vehicle never recovers after the torque returns. The healthy ESC goes to its 3.6 N m limit in every run. **Detection works: 0.09 to 0.10 s after the fault** (rule: 0.2 s) in all ten. The spread between seeds is large (tilt peak 22 to 152 deg from sensor noise alone), so the single runs of stage 5 (tilt 20 deg, drift 6 m) were one draw of a chaotic outcome, not a typical value [sim, `out/ctl/final_s7/S7_f3_seeds.json`].

**F4, BMS cut-off at hover, 5 seeds** (impact speed negative = downward in this table; the policy tables of A6.3 give it positive downward). Fall 0.94 to 0.96 s and impact 2.7 m/s in four seeds; seed 2 falls for 1.62 s and hits at 0.59 m/s. Tilt at impact 2.6 to 9.7 deg. After the impact the peak pin load is 0.34 to 6.5 kN, the peak bolt contact 0.25 to 5.5 kN, the blade strike 0 to 900 N, the final tilt 2.5 to 35 deg [sim, `out/ctl/final_s7/S7_f4_seeds.json`]. The limits of the F4r line (pin below 2.1 kN, bolt contact below 500 N, driven joints within 5 deg of their stops) are met by 1 of 5 seeds (seed 2, the slow fall); seeds 4 and 5 miss only on bolt contact (719 and 665 N), seeds 1 and 3 on pin and bolt (5.3 / 4.8 kN and 6.5 / 5.5 kN). Stage 5 (rev 5, one seed) had 454 N and 287 N at 2.8 m/s and passed F4r. **So the stage 5 PASS of F4r does not hold over seeds on rev 6.** I did not diagnose why the loads are higher; the likely factors are the landing attitude and the blade strike (900 N in seed 1) [assumed, not tested]. The F4 impact speed itself (0.6 to 2.7 m/s) depends on how long the coasting rotors keep lifting, which is not controlled.

### A6.3 ESC loss that stays: the policies

Only the commands of `hw_interface.json` are used (0 coast, 1 speed with torque limit, 2 brake). Detection: the rotor speed falls below 0.9 of its command (the firmware rule of the spec without its 0.2 s dwell); the policy starts one CAN frame (2 ms) later. The dwell is added as a 0.2 s delay of policy a in the table "Policy a with a delay" below. a: cut both rotors (coast). b: brake the healthy rotor at 3.6 N m (the dead ESC stays dead). c1, c2: healthy rotor at a fixed torque of 1.0 or 2.0 N m. d: do nothing (the controller keeps commanding speeds). Hover 1.0 m, then 0.5 m (first-flight height limit). Seed 1 for every policy in the first table, 5 seeds for a, b, d (`s7_policy.py`, `lane6f.sh`); final controller.

**ESC loss that stays, hover at 1.0 m, seed 1**

| policy | failed ESC | detected after s | body yaw rate peak rad/s | tilt peak deg | fall s | impact speed m/s (down) | tilt at impact deg | blade strike N | pin peak after impact N | rotor rpm A / B at impact | drift m | final tilt deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| a: cut both | A | 0.096 | 5.4 | 9.9 | 1.15 | 0.52 | 4.6 | 82 | 543 | 999 / 1280 | 0.05 | 7.7 |
| b: brake healthy 3.6 N m | A | 0.096 | 125.1 | 51.2 | 0.84 | 3.21 | 2.9 | 321 | 1859 | 2085 / 1 | 0.02 | 26.3 |
| c1: healthy fixed 1.0 N m | A | 0.096 | 127.1 | 18.9 | 0.99 | 2.57 | 0.6 | 161 | 2068 | 262 / 2353 | 0.03 | 9.5 |
| c2: healthy fixed 2.0 N m | A | 0.096 | 145.6 | 112.5 | 1.32 | 0.69 | 16.0 | 2125 | 5979 | 263 / 2831 | 0.07 | 97.1 |
| d: do nothing | A | 0.096 | 121.3 | 12.0 | 0.99 | 2.60 | 0.4 | 0 | 2194 | 379 / 2195 | 0.03 | 12.0 |
| a: cut both | B | 0.092 | 7.0 | 10.2 | 0.95 | 2.76 | 0.5 | 0 | 756 | 1169 / 1218 | 0.02 | 10.0 |
| b: brake healthy 3.6 N m | B | 0.092 | 112.9 | 16.7 | 1.09 | 0.88 | 10.5 | 282 | 950 | 1 / 2038 | 0.11 | 8.0 |
| d: do nothing | B | 0.092 | 191.5 | 91.1 | 1.24 | 0.56 | 3.0 | 2074 | 6793 | 1944 / 431 | 0.05 | 14.0 |

**Same, all seeds (5 where run).** Survivable = pin peak after impact below 2.1 kN (the F4a limit), tilt at impact below 15 deg, final tilt below 30 deg. Values are min to max over the seeds.

| policy | failed ESC | seeds | survivable | yaw rate peak rad/s | tilt peak deg | impact speed m/s (down) | tilt at impact deg | blade strike N | pin peak after impact N | final tilt deg |
|---|---|---|---|---|---|---|---|---|---|---|
| a: cut both | A | 5 | 5 of 5 | 5.3 to 6.0 | 7.8 to 11.6 | 0.49 to 0.69 | 2.7 to 9.9 | 0 to 108 | 538 to 566 | 7.7 to 11.6 |
| b: brake healthy 3.6 N m | A | 5 | 1 of 5 | 124.3 to 125.7 | 51.2 to 96.4 | -0.70 to 3.33 | 2.6 to 14.3 | 321 to 1093 | 1712 to 6954 | 26.3 to 48.7 |
| c1: healthy fixed 1.0 N m | A | 1 | 1 of 1 | 127.1 to 127.1 | 18.9 to 18.9 | 2.57 to 2.57 | 0.6 to 0.6 | 161 to 161 | 2068 to 2068 | 9.5 to 9.5 |
| c2: healthy fixed 2.0 N m | A | 1 | 0 of 1 | 145.6 to 145.6 | 112.5 to 112.5 | 0.69 to 0.69 | 16.0 to 16.0 | 2125 to 2125 | 5979 to 5979 | 97.1 to 97.1 |
| d: do nothing | A | 5 | 1 of 5 | 118.1 to 179.8 | 12.0 to 94.7 | 2.59 to 2.61 | 0.4 to 0.8 | 0 to 1444 | 1718 to 4296 | 3.7 to 76.3 |
| a: cut both | B | 5 | 5 of 5 | 6.9 to 8.2 | 8.1 to 11.5 | 0.60 to 2.76 | 0.5 to 3.5 | 0 to 125 | 531 to 773 | 5.6 to 10.8 |
| b: brake healthy 3.6 N m | B | 5 | 5 of 5 | 111.5 to 112.9 | 12.9 to 25.6 | 0.55 to 3.09 | 0.7 to 11.0 | 83 to 350 | 950 to 1454 | 8.0 to 12.9 |
| d: do nothing | B | 5 | 0 of 5 | 167.7 to 206.6 | 53.2 to 91.1 | 0.45 to 0.59 | 0.9 to 9.2 | 687 to 2074 | 3496 to 8124 | 14.0 to 61.9 |

**Policy a with a delay: the policy starts 0.2 s after the detection (the dwell of the spec rule 4 on top of the 0.09 to 0.10 s of detection), 1.0 m, 5 seeds.** Survivable = pin peak after impact below 2.1 kN (the F4a limit), tilt at impact below 15 deg, final tilt below 30 deg.

| policy | failed ESC | seeds | survivable | yaw rate peak rad/s | tilt peak deg | impact speed m/s (down) | tilt at impact deg | blade strike N | pin peak after impact N | final tilt deg |
|---|---|---|---|---|---|---|---|---|---|---|
| a: cut both (0.2 s late) | A | 5 | 5 of 5 | 24.5 to 24.9 | 9.8 to 13.0 | 0.52 to 2.73 | 0.2 to 12.8 | 0 to 131 | 527 to 797 | 7.4 to 10.3 |
| a: cut both (0.2 s late) | B | 5 | 5 of 5 | 23.6 to 23.7 | 4.5 to 11.0 | 0.46 to 2.72 | 0.8 to 6.6 | 0 to 76 | 547 to 744 | 3.9 to 7.5 |

**ESC loss that stays, hover at 0.5 m (first-flight height limit), seed 1**

| policy | failed ESC | detected after s | body yaw rate peak rad/s | tilt peak deg | fall s | impact speed m/s (down) | tilt at impact deg | blade strike N | pin peak after impact N | rotor rpm A / B at impact | drift m | final tilt deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| a: cut both | A | 0.094 | 5.5 | 9.4 | 0.73 | 1.81 | 1.4 | 0 | 870 | 1185 / 1514 | 0.03 | 6.4 |
| b: brake healthy 3.6 N m | A | 0.094 | 123.5 | 72.8 | 0.85 | 0.53 | 11.5 | 1890 | 5238 | 1985 / 2 | 0.07 | 60.0 |
| d: do nothing | A | 0.094 | 109.1 | 10.5 | 0.99 | 0.40 | 1.7 | 0 | 1214 | 395 / 2248 | 0.04 | 9.8 |


Detection takes 0.09 to 0.10 s in every run; the policy starts 2 ms later. "Survivable" is a criterion I wrote after the first (single-seed) table and before the other seeds were run: pin peak after impact below 2.1 kN (the F4a limit of S7), tilt at impact below 15 deg, final tilt below 30 deg. The impact speed is the downward speed in the record before the first contact (10 ms records; an earlier version of the script read it one record late and gave wrong signs: fixed, all policy runs repeated).

Reading. **Policy a, cut both rotors, is the only one that works: 10 of 10 survivable.** With no torque on either rotor nothing spins the body: yaw rate peak 5 to 8 rad/s, tilt peak 8 to 12 deg, pin load 0.53 to 0.77 kN, blade strike 0 to 125 N. The rotors coast at 1000 to 1500 rpm at impact and still lift: impact 0.5 to 2.8 m/s against 4.4 m/s of a free fall from 1 m [calc]. Every policy that keeps torque on the healthy rotor spins the body to 110 to 210 rad/s: with the partner dead its reaction torque is unbalanced, 3.6 N m on a yaw inertia of 0.0619 kg m2 gives 58 rad/s2 [calc, `flight2/identified.json`]. Those runs land with 1 to 8 kN of pin load and blade strikes up to 2.1 kN. b (brake the healthy rotor) is survivable in 5 of 5 when ESC B is dead and 1 of 5 when ESC A is dead; d (do nothing, the stage 5 behaviour) in 0 of 5 (ESC B) and 1 of 5 (ESC A); c1 and c2 (fixed torque, ESC A, one seed): 1 of 1 and 0 of 1. A policy in which the healthy rotor holds a torque proportional to the body yaw rate (e) could cancel the spin, but it needs a torque mode that the ESC command set of `hw_interface.json` does not have (modes: coast, speed, brake, creep). I did not run it. With the policy 0.2 s later (the dwell of rule 4 on top of the detection; third table) policy a is still 10 of 10 survivable, but the body has spun up before the cut: yaw rate peak 24 rad/s instead of 5 to 8, tilt peak up to 13 deg, pin load 0.53 to 0.80 kN. The last table is 0.5 m, one seed and ESC A only.

### A6.4 First-flight conditions

The plant has a rigid floor, no tether, and a controller that holds the hover. What the data and simple calculations say for the first flights:

* **Height limit.** The free-fall energy from belly height h is m g h: 25.8 J at 0.5 m and 51.6 J at 1.0 m (5.26 kg), free-fall impact speed 3.1 and 4.4 m/s [calc]. In the plant a lower height did NOT soften policy a: ESC A, seed 1, at 0.5 m: impact 1.8 m/s, pin 0.87 kN, no blade strike; at 1.0 m: 0.5 m/s, 0.54 kN. The coasting rotors cushion a 1 m fall better than a 0.5 m fall. One seed and one rotor, so this is a hint, not a result. The limit still halves the worst case (free fall) energy.
* **Soft floor.** Stopping 5.26 kg from speed v over a foam depth d needs F = m v^2 / (2 d) [calc, uniform deceleration]: v = 2.8 m/s (the worst policy a impact) with d = 50 mm gives 410 N (8 g); d = 20 mm gives 1.0 kN. On the rigid floor of the plant, policy a gave 0.5 to 0.8 kN at the pins, so a foam of 50 mm or more should give a similar or lower load and reduce the blade strikes of the hard floor. Foam stiffness, bottoming and the friction of the blades on foam are [assumed] and not modelled.
* **Tether.** Not modelled. The data that argue for one: the cup take-off drifts 0.76 to 2.85 m in 3 s and one seed in five is lost after lift-off; the F3 runs with the controller left running wander 4.7 to 43 m. A slack tether with a radius of about 1.5 m at 0.5 m height would catch most of these; it cannot stop the fall and it must stay slack in normal flight [assumed, not designed or modelled].
* **Policy.** Cut both rotors on a failed ESC (policy a). The controller must stop commanding the dead rotor (detection by the rule: 10 % below command).

Recommended first flights (built into nothing; a plan): cup take-off only, tethered, 50 mm or more of foam under the cup and around it, height limit 0.5 m, policy a in the firmware, no payload above the 0.25 kg already counted, and the bench tests of A8 done first. A10 lists the decision.

## A7 Rotor A torque headroom (3.6 N m limit)

Static trim with the options of `torque_headroom.py` (rev 6 frames, free air, thrust sum = weight, yaw balance). The two rotors carry the same torque at trim (the yaw balance), so rotor A and B sit at the same fraction of the limit. Rules (written before the run): hover torque at most 80 % of the limit [rev 6 note, repo]; thrust margin at the limit at least 30 % [assumed: gust 1.5 m/s, tilt 6 deg and 0.25 kg extra].

| option | mass kg | hover rpm A / B | torque N m | limit N m | % of limit | thrust margin at the limit | speed margin to the limit (both rotors) | 80 % rule | 30 % margin rule |
|---|---|---|---|---|---|---|---|---|---|
| rev 6 as built (0.25 kg margin on board) | 5.26 | 1744 / 2045 | 2.74 | 3.60 | 76 % | 31 % | 14.6 % | ok | ok |
| no extra mass (5.01 kg) | 5.01 | 1702 / 1996 | 2.61 | 3.60 | 73 % | 38 % | 17.4 % | ok | ok |
| +0.25 kg more (5.51 kg) | 5.51 | 1785 / 2093 | 2.87 | 3.60 | 80 % | 25 % | 11.9 % | ok | short |
| +0.50 kg more (5.76 kg) | 5.76 | 1825 / 2140 | 3.00 | 3.60 | 83 % | 20 % | 9.5 % | over | short |
| incidence +1 deg both | 5.26 | 1671 / 1958 | 2.68 | 3.60 | 75 % | 34 % | 15.8 % | ok | ok |
| incidence +2 deg both | 5.26 | 1605 / 1880 | 2.64 | 3.60 | 73 % | 36 % | 16.7 % | ok | ok |
| incidence +3 deg both | 5.26 | 1548 / 1810 | 2.61 | 3.60 | 73 % | 38 % | 17.4 % | ok | ok |
| incidence -2 deg both | 5.26 | 1917 / 2256 | 2.93 | 3.60 | 81 % | 23 % | 10.9 % | over | short |
| incidence A +2 deg only | 5.26 | 1607 / 2018 | 2.67 | 3.60 | 74 % | 35 % | 16.1 % | ok | ok |
| incidence B +0.65 deg only (zero net spin momentum) | 5.26 | 1743 / 1998 | 2.73 | 3.60 | 76 % | 32 % | 14.8 % | ok | ok |
| chord A +10 % | 5.26 | 1700 / 2068 | 2.80 | 3.60 | 78 % | 28 % | 13.3 % | ok | short |
| chord both +10 % | 5.26 | 1710 / 1994 | 2.85 | 3.60 | 79 % | 26 % | 12.3 % | ok | short |
| chord both +20 % | 5.26 | 1682 / 1949 | 2.96 | 3.60 | 82 % | 22 % | 10.3 % | over | short |
| chord both -10 % | 5.26 | 1785 / 2107 | 2.63 | 3.60 | 73 % | 37 % | 17.0 % | ok | ok |
| Kt +10 % (limit 3.96 N m at 45.7 A) | 5.26 | 1744 / 2045 | 2.74 | 3.96 | 69 % | 44 % | 20.1 % | ok | ok |
| Kt +25 % (limit 4.5 N m at 45.7 A) | 5.26 | 1744 / 2045 | 2.74 | 4.50 | 61 % | 64 % | 28.1 % | ok | ok |
| worst case of the sensitivity: cd0 +20 %, incidence -3 deg, lift slope -20 % | 5.26 | 2113 / 2565 | 3.71 | 3.60 | 103 % | 0 % | 0.0 % | over | short |
| worst case with 2 deg more incidence (net -1 deg instead of -3) | 5.26 | 1914 / 2314 | 3.33 | 3.60 | 93 % | 8 % | 4.0 % | over | short |

Reading:

* As built: 76 % and 31 % thrust margin (A reaches the limit at 1998 rpm, 14.6 % above hover; B at 2343 rpm).
* The mass is the strongest lever: every +0.25 kg adds about 4 points of torque. At +0.25 kg more the 80 % rule is met only by rounding (80 %) and the 30 % thrust margin rule is missed (25 %); at +0.5 kg both fail.
* Incidence helps weakly: +2 deg both gives 73 % (hover 1605 / 1880 rpm), +3 deg 73 %, and -2 deg gives 81 %. It also changes the take-off thrust and the spin momentum. Not worth a geometry change by itself.
* Chord is the wrong way round in this polar: +10 % chord raises the torque (79 %), -10 % lowers it (73 %), because the profile drag grows with the area faster than the lift per rpm.
* Kt: the torque limit is Kt x I_lim. At the same 45.7 A, Kt +10 % gives 3.96 N m (69 %, margin 44 %), +25 % gives 4.5 N m (61 %, margin 64 %). The supply allows it: 27.8 V under load over Kt is about 3370 rpm at Kt 0.0788 and 2700 rpm at +25 %, against 2343 rpm for rotor B at the limit [calc]. This is the option that reaches the 30 % margin in the worst aero case: +25 % Kt with that case would need 3.71 of 4.5 N m (82 %).
* Worst case of the sensitivity ranges (cd0 +20 %, incidence -3 deg, lift slope -20 %): 103 %, no hover. Two degrees more incidence give 93 %: still over 80 %.

## A8 Bench-test design requirements (thrust stand and rotor bench)

All derived from A4 and A7. The aim of the bench is to turn the model-dependent parameters of A4 into measured ones before the first free flight.

1. **Thrust and torque against speed, one rotor at a time**, A alone (B folded), B alone (A folded), then the pair at the hover ratio. Speeds 600 to 2200 rpm (A) in steps of at most 200 rpm, held 5 s each, both directions. Compare with the table of A4.
2. **Measurement accuracy: thrust +-2 % of reading or 0.3 N, torque +-2 % or 0.03 N m, speed +-0.5 %, supply voltage and pack current logged.** A load cell of 100 N range per rotor with a torque cell of 6 N m. The reason: the three model-dependent parameters change the thrust at fixed rpm by +7 % to -9 % (lift slope +-20 %), +27 % to -26 % (incidence +-3 deg) and about 0 % (cd0), and the torque by +12 % to -11 % (cd0) [calc from the hover trims of A4]. To tell them apart the bench must resolve 2 %.
3. **Acceptance band: thrust of the pair within +-5 % and torque within +-8 % of the table.** Outside the band, re-fit the polar (slope, cd0, incidence offset) from the A-alone and B-alone curves and re-run `aero_tables.py` and `torque_headroom.py` before any flight.
4. **Coaxial wake factor:** the pair thrust of A (20.0 N at 1744 rpm) against A alone (34.9 N) gives kappa. Needed to +-0.1; at kappa 0.49 rotor A needs 1904 rpm (+9 %).
5. **Speed to the torque limit:** run each rotor up to 3.6 N m and record the speed and thrust. The model says A 1998 rpm (A and B at the common scale 1.146), 67.7 N of total thrust at the limit. If the real limit speed is more than 5 % lower, the hover has less than 30 % margin and the payload must come down.
6. **Spin momentum Hz:** measure I_A w_A - I_B w_B from rotor inertias and speeds at the hover ratio (model -0.116 N m s). Spin the pair and tilt the stand by hand: the reaction torque is Hz times the rate. Needed to +-0.03 N m s. If it is outside -0.12 +-0.06, retune KGYRO / HZ0 or cant B.
7. **Near-floor test:** thrust against height of the lowest blade (0.05 to 0.5 m) with a flat floor, to check the ground-effect factor (kmin 0.55 [assumed]) that the take-off depends on. Same for the optical flow sensor: valid height and noise over the real floor between 0.1 and 1.2 m.
8. **ESC loss test on the bench:** cut one ESC at hover speed on the stand with the other running, record the reaction torque and the detection time (rule: 10 % below command, 0.2 s). Check that the brake command works at hover speed on a rotor with a dead partner.
9. **Coupler stiffness (S2):** load the A coupler with 700 N and the B coupler with 1400 N on a rig and measure the lost motion with a 0.01 mm gauge. The model gives 7.6 mm of stand-up lift for the first 0.001 mm of slot, so the test matters more than the 0.02 mm budget.

## A9 Ranked problems (rev 6 findings)

1. **Take-off and hover are not robust to the aero model error.** The cup take-off with the delivered controller is lost in 5 of 10 aero cases (cd0 -20 %, incidence -3 deg, ground effect off, wake factor x0.7 and x1.3); from a hover start 6 of 8 hold, and incidence -3 deg (torque limit) and wake x0.7 do not (A4). The polar and the wake factor are [assumed]. Bench tests 1 to 6 decide it; until then the first flights are tethered (A10 D1).
2. **Cup take-off is not repeatable: drift 0.76 to 2.85 m in 5 seeds (limit 0.5 m), one seed lost after lift-off (tilt 74 deg).** The gains do not change it (with `KGYRO_CMD = 0` all sets give 2.2 m and 7.1 deg); the cross-feed source does (1.08 m, 1.9 deg for seed 1). Cause: lift-off state and the 0.12 m blind band; the lost seed shows the lift-off is sensitive to sensor noise and rotor imbalance phase. With 0.35 / 0.14 no seed is lost (seed 2 lifts at 7.7 deg) but the drift is the same (0.76 to 2.88 m; A5.1).
3. **Torque headroom** (A7): 76 % at hover, worst aero case 103 %; incidence -3 deg alone (85 %) already fails the hover-start hold.
4. **ESC loss with the controller still running is not survivable** (F3: 10 of 10 FAIL). The only policy that survives in the plant is cut both rotors (10 of 10); braking the healthy rotor 6 of 10, doing nothing 1 of 10 (A6.3). The firmware has to implement policy a, and the first flights need a soft floor and a height limit (A6.4). F4 (BMS cut-off): 4 of 5 seeds load the pins and the bolts above the F4r limits (pin up to 6.5 kN, bolt contact up to 5.5 kN).
5. **Landing on the launch cup: 4 of 5 seeds PASS, one strikes the cup wall with a blade (108 N) and ends tilted 26.5 deg.** Flat floor 5 of 5.
6. **S2 stand-up with a real coupler (0.02 mm of play) fails lift and weight sharing in the model;** the model has an unexplained 0.3 mm offset in the slot.
7. **CG error above 2 mm is lost** unless the trim is known (A5.2).
8. **The integral gains are not settled** (0.35 / 0.14: 10 of 11 written checks, 0.5 / 0.2 delivered: 9 of 11, one seed each) and **tap and CG performance are limited by the integrator learning time**, not by the clamp.
9. **Sensor margin:** flow delay x2 and IMU noise x2 and range dropout pass; all three together fail the tap (16.9 deg) and flow delay x4 tumbles (A5.3).
10. D1 (A exit hinge 0.74 deg past the stop) and D4t (0.02 deg): small, the stops and the bore play of rev 6.
11. **Plant test failed:** AeroMJ thrust against the flight study aero model at the hover speeds is +7.4 % on rotor A (limit 6 %); the CAD chord is not the cause (A11).

## A10 Decisions for Forest

Forest has two answers pending: steering = moving-mass pack, leg shape = 12 deg curl, no palm relief. The model and the build are consistent with those. The items below are NEW and change cost, look or the goal; I built the recommended option in every case.

| # | question | I recommend (built or planned) | alternatives |
|---|---|---|---|
| D1 | How are the first flights made? | Tethered (slack, about 1.5 m radius), over 50 mm or more of foam, height limit 0.5 m, cup take-off only, after the bench tests of A8. Nothing of this is in the plant; the height limit is a command | Free flight on the bare floor after the bench tests (cheaper, no tether work; the plant says the cup take-off is lost in one seed in five and that all ESC faults with the controller running hit the floor); first flights from a hand launch at 0.5 m (skips the take-off, changes how the robot is operated) |
| D2 | What does the firmware do when one ESC dies for good? | Cut both rotors at once (policy a, 10 of 10 survive in the plant). No change to the ESC command set | Add a torque mode to the ESC so that the healthy rotor can cancel the body spin (policy e, not tested; changes `hw_interface.json` and the ESC firmware); keep the controller running (policy d: 1 of 10 survive) |
| D3 | Torque headroom: how do we get margin on the 3.6 N m limit? | Ask electronics for a motor winding or an ESC rating with Kt +10 % at the same 45.7 A: 3.96 N m, hover at 69 %, thrust margin 44 % [calc, A7]; payload stays at the 0.25 kg already counted in the 5.26 kg (another +0.25 kg gives 80 % and 25 % margin). Built in the model: nothing, the model keeps 3.6 N m | +2 deg blade incidence (73 %, only 3 points, changes the arms and the spin momentum); accept 76 % and cap the payload at the 0.25 kg already counted; chord changes make it worse |
| D4 | Cancel the net spin momentum with 0.65 deg more cant on the B blades? | No. Not before the thrust-stand test of Hz (bench 6): the controller cross-feed already removes the problem in the plant, and a geometry change moves all four B arms and the CAD. Controller built with `KGYRO_CMD = 1` | Change the cant now (Hz = 0 at the same thrust and torque, B 1998 rpm, A 1743 rpm, 2.73 N m [calc]); costs a rev 7 of the B arms |
| D5 | The A and B couplers: what lost motion do we allow? | Zero within 0.01 mm under the working load (700 N A, 1400 N B), measured on a rig (A8 item 9). Keep the cone seat and the Belleville washer. The plant says any play, even 0.001 mm, loses 7.6 mm of stand-up lift; this may be a model artefact (0.3 mm offset not explained). Do not relax P1 and P9 | Accept the 0.02 mm budget and the S2 FAIL until the rig shows the real value; change the coupler to a pinned or bonded joint (look and service) |
| D6 | The cup take-off drifts 0.76 to 2.85 m in 3 s (limit 0.5 m) and one seed in five is lost | Keep the cup, accept the tethered first flights (D1), and test the near-floor thrust and the optical flow valid height on the bench (A8 item 7) before changing anything | A deeper cup or a launch gantry (changes the look and the cost); lift-off from a hand launch (changes the operation) |
| D7 | Store the CG trim in flash after landing and load it at the next take-off | Yes, with the estimator on (rate 0.3 /s) from the first flight. Cheap, firmware only: with the trim preloaded the CG 1 and 2 mm excursions fall from 0.74 and 1.35 m to 0.35 and 0.45 m and CG 3 mm flies (1.08 m) instead of tumbling (model, exact trim, `KGYRO_CMD = 0`, A5.2) | Leave the trim at zero and rely on the integrator (CG 3 mm is lost) |

## A11 Model fidelity (what the plant is, and is not)

* [sim] A MuJoCo whole robot, 80 bodies, 63 joints, 22 actuators, dt 0.2 ms, implicitfast. Servo, selector cam, lock bolt, ESC, supply and park pin models as listed in the stage 5 note section 2. Joint angles are never set by a script.
* The blade aero is blade-element with the plan polar of the flight study [assumed: never measured on these blades], dynamic inflow lag, coaxial wake factor 0.7 on rotor A [assumed], ground effect factor with floor 0.55 [assumed]. At rev 6 the blade pitch comes from the CAD frame of each segment, so 16.0 deg is geometry.
* Test status: `tests/test_plant.py` 21 of 22 pass. The failing line is an original one: AeroMJ thrust against `flight/aero.py` Pair at the rev 6 hover speeds, +7.4 % on rotor A and -0.8 % on B (limit 6 %). The same comparison with the study chord in AeroMJ (fixed 16.0 deg) gives +7.5 % and -0.8 %, so the CAD frames are not the cause; the rev 6 radii or the wake coupling may be (not isolated). I did NOT change the criterion. The passing hover-speed test compares with the rev 6 engineer's trim, which comes from the same blade-element code: a consistency check, not an independent validation. The polar and the thrust of the real blades are not validated by anything in this folder.
* The detent is a torque curve, not a ball plunger with friction and wear. The coupler lost motion is a slide joint; the 0.3 mm offset of the slot model is unexplained.
* Sensor models: IMU, flow (3 % scale error, 40 ms delay), range (4 mm, 30 ms), baro, from `flight/sim.py` [assumed]. No magnetometer, no GPS, no vibration beyond the rotor imbalance term.
* Contacts: friction cone, mu 0.6 on the floor; the cup and bowl are height fields. Soft floor and tether: not modelled (A6.4).
* Seeds change the sensor noise and the rotor imbalance phase only. The spread over seeds is the plant's noise spread, not a production spread: no mass, CG or stiffness tolerance was varied except the CG step cases.
* Not covered: structural flex of the arms (rigid segments with joint stops), temperature, battery sag during the transients beyond the 40 mohm pack, wind turbulence (uniform draught only).

## A12 Untested hardware / unproven (ranked)

1. The blade polar (lift slope, cd0, incidence 16.0 deg as printed) and the coaxial wake factor on the real blades: they decide the hover rpm (+-11 to 16 %), the torque (+-12 %), and whether the closed-loop take-off exists (5 of 10 aero cases lost) and whether the hover holds (incidence -3 deg and wake x0.7 fail). Bench 1 to 5.
2. The cup take-off itself: near-floor thrust (ground effect factor, kmin 0.55 [assumed]), optical flow valid height from 0.1 m, the blind band. The model drifts 0.76 to 2.85 m and loses one seed in five. Bench 7.
3. The gyroscopic cross-feed on hardware: the sign and size of Hz and of the cross-feed gain (+1 flies, -1 crashes in the model; the commanded-speed variant needs the speed command to be what the rotor really does). Bench 6; first tethered hover with the rates logged.
4. The ESC and motor at 3.6 N m: the 80 % hover rule, the supply at 29.6 V, thermal; the ESC-loss policy (cut both) on the real ESC firmware: detection time (0.09 to 0.10 s in the model, the 0.2 s dwell of the spec rule), coast command at speed, the real rotor inertia that cushions the fall. Bench 5, 8.
5. The coupler stiffness and the stand-up (S2): the model cannot say if a real cone-seat coupler passes; the 0.3 mm offset of the slot model is unexplained. Bench 9.
6. The integral gains (kith, kiv): chosen on one seed per cell; 0.35 / 0.14 scores one check better than the delivered 0.5 / 0.2 (A5.1). Tune in the tethered hover.
7. The sensor margins: flow delay (model 40 ms [assumed]) has a margin of 2 to 4; the optical flow and IMU of the real robot are not measured (A5.3).
8. The CG trim learned in flight and its stability between flights.
9. The stow detents (ball plunger torque, wear, break-out 0.3 to 0.6 N m): modelled as a curve.
10. First-flight conditions (tether, soft floor, height limit): not modelled, only estimated (A6.4).
11. Not re-run on rev 6 or not re-run with the delivered controller: draught 0.3, 1.5 and 2.0 m/s, the bowl landing, the sensor sweeps with the draught case, the F3 and F4 seeds with another gain set, the policies at 0.5 m for ESC B and for seeds 2 to 5, the CG trim and second-flight runs of A5.2 (first variant of the cross-feed), the aero closed-loop cases with the 0.35 / 0.14 gains.
12. The model: a rigid-segment plant; seeds change only the sensor noise and the rotor imbalance phase; no mass, CG or stiffness tolerance was varied except the CG step cases (A11).


---

# STAGE 5 (kept as it was written: rev 5 arms, 18 deg fixed-pitch blade model, controller v2)

Everything below this line is the stage 5 note. Its numbers belong to the rev 5 model and are NOT the rev 6 results. Where the two differ, the stage 6 section above is current.

# Cephalo-0 physics: the whole robot in MuJoCo, driven only by actuators and aero loads

Date 2026-12-06. Folder: `cephalo0/physics/`. Run instructions and file list: `README.md`. Plant interface: `plant_interface.json`. Flight controller v2: `flight2/`.

Principle (Forest, 2026-12-05): electronics and joints do what they would do in real life. A joint gets its degrees of freedom from real constraints (pins, stops, cord, gear, linkage). A part moves because an actuator pushes it through a real transmission against gravity, inertia, friction, centrifugal and aero loads, and it ends at a real stop. In this work no script ever sets a joint angle. The only things that go in are servo goals (through each servo's own position loop, torque register and speed), ESC commands, pin-puller commands, selector goals, steering goals, the supply voltages, a wind vector and fault flags. Scenario start states are either the rest state or a state that an earlier simulation produced (snapshot).

Provenance tags: [CAD] [calc] [repo] [datasheet] [web] [recall] [assumed] [sim]. A number without a tag in a table inherits the tag of its column or row heading. All numbers from this campaign are [sim] unless marked.

## 1. Result

Cephalo-0 (5.26 kg with the 0.25 kg body2 margin, 80 bodies, 63 joints, 22 actuators) now runs as one assembled model. It deploys to propeller mode, hovers under the retuned controller, lands, returns to ball mode and stands up on its legs. All of it is driven by actuators.

What works [sim]:
* S3 deploy: A arms swing by their crank servos, cord pays out at 200 rpm, every blade joint reaches its stop, bolts latch, spool to hover speed (1625 / 1878 rpm) in 3.1 s at 18 / 21 A bus current. Pin loads at hover are within -0.4 to +24 % of the rev 5 hand numbers (`rev5/loads.json`). The B body-hinge bolts carry 877 N each.
* S4 hover with the v2 controller: hold 0.043 / 0.019 m rms, tilt 0.8 deg, stage servos 31 % of travel, tap recovered in 2.6 s, 90 deg yaw step in 2.6 s, 1.0 m/s draught held (0.85 m excursion, tilt 2.3 deg), 2.0 m/s still flying (1.66 m excursion). The flight study had 0.15 m rms for hold. The exception is a CG error: the tilt is held at 1 to 3 mm, but the position is thrown out by 1.1 m (1 mm) to 2.2 m (2 mm) and returns slowly, and it is lost at 4 mm (15.6 m, tilt 12 deg), 5 to 10 times worse than the flight study at 2 mm.
* S5 landing from hover with the controller's land mode on a flat floor: touch-down 0.16 m/s, no blade strike, slide 0.02 m on mu 0.6. A landing bowl made it worse: 0.19 m off its centre the ball rolls, the vehicle turns 15 deg at touch-down and strikes a blade at 111 N.
* S6 return: brake and park pass; the stow ends 0.37 deg short of the criterion. S7 F1 (dead winch) and F2 (unlatched bolt) pass in what they test. S7 F3 (one ESC loses torque) and F4 as written fail.

The biggest problems [sim], ranked in section 6:
1. The 0.3 mm lost motion of the coupler pin (assumed) cuts the stand-up from 55.7 mm lift to 45.3 mm (needs 50 mm) and unloads the B legs. The two A legs carry the whole weight, at 75 % of the crank servo stall.
2. Losing one ESC for 1 s at hover drops the vehicle from 1 m to the floor (tilt up to 22 deg, the body spins up to 70 rad/s, about 6 turns in that second, 3 to 6 m of drift). Detection takes 0.1 s, but nothing can be done in that time.
3. Rotor A has only 15 % speed margin at the 3.6 N m torque limit (1873 rpm against 1625 at hover). With the rev 5 CAD incidence of 0 deg the robot makes 5 N of thrust at 1826 rpm: no lift.
4. A belly take-off from a bare floor rolls the ball 5 to 15 m while the rotors spin up (3 seeds, mu 0.6; also at mu 0.05). The CG stage has only 0.23 N m of authority. A launch cup is needed, and even with the cup the drift after lift-off is 0.70 m.
5. The attitude loop of the flight study (and its v1 ESC speed loop) is not stable on the assembled robot. Both had to be retuned (section 5). After the retune a CG error of 1 to 2 mm throws the position out by 1.1 to 2.2 m (section 4.4); doubling two integral gains about halves it, but this was not adopted.

## 2. What was built

### 2.1 Model

* `mjcf/cephalo0_phys.xml`, built by `build_phys.py` from the body2 fixed body (`body2/`), the rev 5 arm generator (`arm_gen.py`, a copy of `rev5/mjcf_gen.py` with the changes below), the flight-study ballast and the steering stage. 80 bodies, 63 joints, 22 actuators, 5010 g raw, 5.26 kg with the margin lumped at the CG [CAD]. Time step 0.2 ms, implicitfast, elliptic friction cones [sim].
* Arms: 4 arms of 10 segments each, real pin hinges with bush friction (mu 0.15 [assumed]), the STS3215 winch (slide joint on a 10 mm spool, cord is a spring tendon), the STS3250 crank and coupler, the SCS0009 cam selector that drives the lock bolts (A: L2 out at 90 deg; B: L1 out at 90 deg, L0 and L0n out at 170 deg), jaw contacts as the real stops.
* Rotors A and B on the mast, counter-rotating, with the park pins (A +0.5 mm engaged, pulled -9.5 mm; B -0.5 mm engaged, pulled +10.5 mm) and the notch and hole at hinge angle 0.
* Steering stage: two slides at 45 and 135 deg, 40 mm crank arm, STS3215 servos.
* Floor: plane with Coulomb friction mu (0.6 default [assumed, PETG feet on a hard floor 0.3 to 0.8]), solref 2 ms. Optional launch cup and landing bowl (`pads.py`).

### 2.2 Plant (`plant.py`, `RobotPlant`)

`reset(seed)` and `step(dt, commands) -> sensors`. Deterministic: same seed and same commands give bit-identical sensors (tests). Commands: servo goals (speed, acceleration, torque register, enable), selector goals, ESC commands (mode, speed, torque limit, arm), park pins, supply rails, wind, faults, a test disturbance. Sensors: IMU 2 kHz with noise, bias, random walk and rotor vibration, optical flow 50 Hz (40 ms delay), range 30 Hz (30 ms delay), baro, ESC telemetry frame (14 bit angle, speed, iq, vbus, ibus, temperature, faults), servo status (position, load, current, temperature), lock-sense switches, pack and rail currents. Full dictionaries: `plant_interface.json`.

Time step: 0.2 ms physics, 2 ms control chunk, aero every 1 ms, servos every 1 ms. The stiffest parts are the bolt-in-jaw and stop contacts (solref 2 ms on light bodies; the coupler slide carries a 0.3 kg armature so that it does not yield) and the 1 ms ESC speed filter. 0.5 ms or more brings back the coupler chatter and the cord jump. Not tested at 0.1 ms. Speed: 1.4 sim-s per wall-s in ball mode, 0.37 with aero [sim, 4 shared cores]. Tests: `tests/test_plant.py`, 18 of 18 pass (deterministic, reset repeatable, servo, ESC, watchdog, pins, aero against the flight study, interface file against the plant).

### 2.3 Servo, ESC and aero models

| item | value | provenance |
|---|---|---|
| STS3215 stall / speed | 2.94 N m, 270 deg/s at 12 V | [datasheet] |
| STS3250 (crank) stall | 4.9 N m | [datasheet] |
| SCS0009 (selector) | cam drive, force capped at the bolt | [datasheet] [assumed] |
| servo position loop | 1 kHz, 4096 counts per turn, trapezoid profile, torque register as fraction of stall | [assumed] |
| gear-train friction of unpowered servos, bush friction | as in `plant._friction_init` | [assumed] |
| motor and ESC | RO80 class, Kt 0.0788 N m/A, Ke 0.0525 V s/rad, R 0.0425 ohm, current limit 50 A, torque limit 3.6 N m commanded (3.9 peak), CMD watchdog 20 ms | [assumed] from `flight/params.py` |
| ESC speed loop | kp 1.0 N m/(rad/s), ki 25 N m/rad | [sim] retuned, see 5.2 |
| aero | `flight/aero.py` blade-segment loads, plan polar (cd0 0.114), ground effect, coaxial wake, dynamic inflow; blade incidence 18 deg | [repo] flight study |
| sensor noise and delay | as `flight/sim.py` | [assumed] |
| coupler pin lost motion | 0.3 mm total (slot), armature 0.3 kg | [assumed] |

### 2.4 What I changed in the rev 5 model and why

1. Added the coupler pin lost motion (slot, 0.15 mm each way). The rev 5 model had a rigid coupler. Every real pin has play. It matters (S2).
2. Winch servo control sign was positive feedback in the first version: fixed.
3. Contact modelling: capsule shortening on the feet, stiffer jaw contact (`JAW_SOLREF`), a second propeller jaw on the A exit hinge (the rev 5 model had no propeller stop on that hinge), armature on the light sliders.
4. B swing hinge stuck in the first assembly: fixed (bore play in the pin).
5. ESC speed loop retuned (section 5.2).
6. Aero exposure factor measured along the mast axis (thrust collapsed above 25 deg tilt before).
7. Park sequence: the pin must be released within about 8 deg of the index and the torque cut 0.15 deg before it, otherwise it jams on the B ring (`seq.park`).
8. A exit hinge was swung out to -68 deg by the cord during reel-in (S6): the crank now holds before the bolt retracts.
9. Foot geometry names `a{k}_foot_{k}_{i}` were parsed wrongly in the first recorder, so foot forces were empty: fixed.
10. Power-on calibration of the controller moved to ball mode (`controller.calibrate`), heading error wrapped (S7 finding), `reset()` made repeatable, `set_cg_error` keeps the state.
11. Launch cup and landing bowl as height-field pads for the ball spheres (`pads.py`).
Originals not changed: `rev5/*`, `body2/*`, `flight/*`, `electronics/design/avionics/hw_interface.json`.

## 3. Campaign table

Pass criteria are in the docstring of each script, written before the first run. Where I changed a criterion after seeing the result, the original verdict stays as FAIL and the changed one is a separate line (`P4r`, `D4r`, `F4r`).

| ID | scenario | verdict | the numbers [sim] | figure |
|---|---|---|---|---|
| S1 | unlock and stow, 20 mm drop, roll shock (`s1_stow.py`) | PARTIAL: 12 of 15 checks pass | stowed hold 0.14 deg; max radius 150.26 mm (criterion 150.15, B root hinge ears 153.86 mm by design); selector moves 0.35 s each, bolt states as the cam; drops: joints peak at 9.6 to 13.6 deg, pin load below 271 N, cord below 44 N, bolt contact below 77 N; y90 drop leaves 1.07 deg (limit 1.0); B body-hinge bolts out in an x90 drop: 8.14 deg open | |
| S2 | stand-up to leg mode and back, 5.26 kg, mu 0.6 (`s2_standup.py`) | FAIL on lift (P1), weight sharing (P9), slip (P4), sit-down (P7); pass on torque, tilt, sag, coupler load, time | belly lift 45.3 mm (needs 50), tilt 1.8 deg, crank torque 3.70 N m of 4.9 (A arms), winch 25 N, coupler pin 692 N (A) and 1414 N (B, B-lead case), foot slip 84 to 89 mm on the A legs, feet end at 24.6 / 1.1 / 24.7 / 1.2 N, unpowered sag 0.13 mm, sit-down leaves 0.88 deg, 24.3 s total | `figs/S2_standup.png` |
| S3 | propeller deploy with the ESC model (`s3_deploy.py`) | PASS on 26 of 29 checks; FAIL on D1 for arm 0 and arm 2 (A exit hinge -59.33 deg against -60.0 +-0.5, 0.17 deg outside the band) and on D4 as written (tail knuckles not at their stops at 200 rpm) | see 4.3 | `figs/S3_deploy.png` |
| S4 | hover, aero, steering, v2 controller (`s4_hover.py`) | PASS on hold, tap, yaw, draught 0.3, 1.0 and 1.5 m/s; CG error 1 and 2 mm PASS as written but FAIL on position (H5r at 2 mm); 2.0 m/s draught FAIL on the excursion limit only; incidence 0 deg: design failure | see 4.4 | `figs/S4_*.png` |
| S5 | take-off from the belly, landing, with and without cup and bowl | take-off: FAIL on a bare floor (rolls 5 to 15 m), FAIL on drift with the cup (0.70 m, limit 0.5); landing PASS on the bare floor and on a flat floor next to the cup; landing in a bowl 0.19 m off its centre FAIL, centred PASS (see 4.5) | see 4.5 | `figs/S4_takeoff_cup.png`, `figs/S5_landing.png` |
| S6 | return to ball mode (`s3_deploy.py return`) | PARTIAL: brake and park pass, stow fails by 0.37 deg | brake 2060 rpm to standstill in 1.10 s, regen -18.5 / -20.9 A; park pins in after 3.4 s, index error -0.18 / +0.13 deg; stowed within 0.87 deg (0.5 needed), radius 152.06 mm without ears | `figs/S6_return.png` |
| S7 | faults (`s7_faults.py`) | F1 PASS, F2 PASS, F3 FAIL (A and B), F4 FAIL as written and PASS after the fix of the window (F4r) | see 4.7 | `figs/S7_*.png` |

## 4. Scenarios

### 4.1 S1 unlock and stow

Rest on the floor with the servos holding: all joints within 0.14 deg. Selector moves: A to 90 deg retracts L2 (8.00 mm) in 0.35 s; B to 90 deg retracts L1 with L0 and L0n in; B to 170 deg retracts L0 and L0n and puts L1 back. With the bolts out and the servos holding or switched off, joints stay within 0.14 deg: the cord pulls the arms in. The pin and cord loads in the 20 mm drop (0.63 m/s impact on a rigid floor, a worst case) are small: pin below 271 N (design load 2.1 kN [repo]), cord below 44 N.

Findings [sim]:
* B body-hinge lock failure (L0 and L0n out, x90 drop): the hinge opens 8.14 deg and stays there. Only the cord holds it. Two checks of this type are in the table.
* A stowed arm sits up to 0.86 deg open (2 mm proud) with the crank servo off: jaw play plus the coupler lost motion (U1 and S6 R2).
* The B root hinge ears stand 3.865 mm proud of the 150 mm sphere (known). Without them the radius is 150.26 mm, 0.11 mm over.

### 4.2 S2 stand-up

Sequence found [sim], using only commands:
1. With the rotors parked (pins in), selectors to 90 deg (A, L2 out) and 170 deg (B, L0 and L0n out).
2. All four crank servos at 40 deg/s toward the leg end stops (A exit hinge 134 deg, B body hinge 156 deg [CAD]), 1.5 deg over-travel. The winch servos follow the measured crank angle through the firmware table with 0.2 mm cord slack.
3. The A feet touch first, at 6.1 to 6.2 s with the A swing at 104 to 107 deg; the B feet follow 0.8 s later at 142 to 146 deg.
4. The body rises while the A swing goes on to 130 deg. It ends 45.3 mm up, tilt 1.8 deg.
5. The locks stay retracted in leg mode. With the servos off for 3 s the body sags 0.13 mm: the over-centre toggle of the crank-rocker holds the weight.
6. Sit-down is the reverse; the bolts go in at the end. Touch-down 0.09 m/s.
Variants: B arms 1 s or 2 s ahead gives the same height and a 1414 N coupler load on B; A pair alone first flips the robot (tilt 88.8 deg): never raise the A pair alone.

Friction (mu 0.3 / 0.45 / 0.6 / 0.8): lift 45.6 / 45.0 / 45.3 / 45.4 mm, A feet 24.4 to 24.9 N, slip 90 to 103 mm, crank peak 3.28 / 3.53 / 3.70 / 3.99 N m. Friction changes the torque, not the lift. File `out/S2_mu_sweep.json`.

Can the legs lift the weight? Yes, but only just, and not in the intended way. The 51.6 N weight sits on the two A legs (24.6 N each) at 76 % of the crank stall. The B legs touch down but carry 1.1 N each. The reason is the coupler lost motion: with the pin play at 0 (rigid coupler) the lift is 55.7 mm and the four feet carry 15.1 / 10.6 / 15.2 / 10.7 N; at 0.1 mm total play 46.5 mm and 23.8 / 1.9 / 24.0 / 1.9 N; at 0.3 mm 45.3 mm (`out/S2_slot_play0_play0.1mm.json`). The play eats crank angle near the toggle. What fixes it: a preloaded coupler pin (zero lost motion), or a stop that takes the B load without the coupler.

### 4.3 S3 propeller deploy

Timeline [sim, `out/S3_deploy.json`]: A arms swing one at a time by crank and winch (2.4 s each, crank torque 0.37 N m, winch 39 N); L2 back in its jaw (0.35 s); B L1 retracted; pins out (A -9.50, B +10.50 mm); spool to 200 rpm, cord taut; payout 1.7 s; every driven joint at its stop; B L1 back in; spool to hover speed in 3.1 s.

| quantity | sim | hand number or limit | provenance |
|---|---|---|---|
| A exit hinge after crank | -59.33 deg | -60.0 +-0.5 | D1 FAIL by 0.17 deg |
| crank torque in swing | 0.37 N m | below 40 % of 4.9 | pass |
| 200 rpm cord tension (A / B arms) | 80 / 54 N | | [sim] |
| max joint excursion at 200 rpm, cord taut | 12.6 deg (A, j7) | 15 | pass |
| hover speed on the stand | A 1625 rpm, B 1878 rpm | body2 mass loop 1658 / 1900 | [sim] vs [calc], 2 % |
| rotor torque, iq at hover | 2.68 / 2.73 N m, 34.0 / 34.7 A | limit 3.6 N m | [sim] |
| bus current at hover | 18.2 + 21.1 A | pack 80 A | [sim] |
| winding temperature | 30 C | 130 C | [sim] |
| thrust A + B | 28.3 + 36.0 N = 64.3 N | weight 51.6 N | stand pulls down 12.4 N (ground effect on the floor, +10 %) |
| max speed at 3.6 N m | A 1873 rpm (torque limit), B 2060 rpm | | [sim] |
| pin loads A j2 / j3 / j4 / j5 | 1313 / 1190 / 1061 / 914 N | hand 1245 / 1128 / 998 / 852 | +5.5 / +5.5 / +6.3 / +7.3 % |
| pin loads A j6 / j7 / j8 / j9 | 754 / 583 / 404 / 192 N | hand 691 / 520 / 341 / 155 | +9 / +12 / +18 / +24 % |
| pin loads B j1 to j6 | 1259 / 1083 / 883 / 668 / 443 / 189 N | hand 1229 / 1054 / 856 / 641 / 418 / 188 | +2.4 to +6.1 %, j6 +0.4 % |
| B body-hinge bolts L0, L0n | 877 N each | hand 1047 / 807 N at 1805 rpm, scaled to 1878 rpm: 1133 / 873 | L0 -23 %, L0n +0.5 %; rev 5 sim was 8 to 10 % above the hand number |
| payout joint-limit load | 0.18 N | | the stops are the jaw contacts, not joint limits |

The sim pin loads run above the hand numbers by a few percent at the root and up to 24 % at the tip. The tip pins carry little, so the absolute difference is small (37 N). Tail knuckles (A j7 to j9, B j5 and j6) are held toward their flexion stop by a 0.5 N m/rad spring and are not fully open at 200 rpm; they open by about 1250 rpm. This is a design property, and my written criterion D4 did not allow for it (kept as FAIL; D4r is the version with the knuckles excluded).

### 4.4 S4 hover

Setup: snapshot of the deployed state at 200 rpm (`traces/snap_deployed_200rpm.pkl`), take-off from the launch cup under the v2 controller (500 Hz, plain floats), then 14 s cases from the hover state that the take-off leaves (`traces/snap_hover_cup.pkl`). Positions are relative to the controller's own origin. Noise, delay and bias are the flight-study values at the nominal level (not swept).

| case | criterion (written before) | result [sim] | verdict |
|---|---|---|---|
| H1 hold 10 s at 1.0 m | rms below 0.15 m, tilt below 6 deg, stage below 80 %, torque below 3.6 N m, bus below 80 A | 0.043 / 0.019 m rms, tilt 0.8 deg max, stage 31 %, torque 2.90 N m, bus 22.4 A max (hover rms: 39.7 A total) | PASS |
| H2 tap (q +0.6, p -0.4 rad/s, u +0.15 m/s) | tilt below 15 deg, back within 0.1 m in 8 s | tilt 2.9 deg, excursion 0.27 m, back in 2.6 s, stage 33 % | PASS |
| H3 draught 0.3 m/s | tilt below 20 deg, excursion below 1.5 m, stage below 90 % | tilt 1.4 deg, 0.28 m (end 0.17), stage 27 % | PASS |
| H3 draught 1.0 m/s | same without the stage limit | tilt 2.3 deg, 0.85 m (end 0.69), stage 39 % | PASS |
| H3 draught 1.5 m/s (edge) | same as above | tilt 3.5 deg, 1.23 m (end 1.02), stage 53 % | PASS |
| H3 draught 2.0 m/s (edge) | same as above | tilt 4.9 deg, 1.66 m (end 1.27), stage 69 %: still flying, not at its limit | FAIL on the 1.5 m excursion limit only |
| H4 yaw step 90 deg | within 5 deg in 6 s, tilt below 6 deg | 2.6 s, final 90.5 deg, tilt 0.9 deg, excursion 0.15 m | PASS |
| H5 CG error 1 mm (x 0.8, y -0.6) | tilt below 10 deg, stage below 95 % | tilt 1.4 deg (3.0 deg peak in the first second), stage 43 %. Position: out to 1.11 m at 4 s, then 0.33 to 0.98 m; rms 0.51 / 0.37 m and max 0.86 m in the window from 6 s | PASS as written |
| H5 CG error 2 mm (x 1.6, y -1.2) | same | tilt 2.0 deg (6.2 deg peak in the first seconds), stage 77 %. Position: out to 2.21 m at 4.7 s; rms 1.03 / 0.47 m and max 2.04 m in the window from 6 s | PASS as written |
| H5r position within 1 m (added after the run, because the written criteria did not look at position) | xy max below 1.0 m | 1 mm: 0.86 m; 2 mm: 2.04 m (window from 6 s; over the whole run 1.11 and 2.21 m) | 1 mm PASS, 2 mm FAIL |
| H5 CG error 3 mm (edge) | information | tilt 2.4 deg (8.6 deg peak), stage 89 %, position rms 2.06 / 2.01 m, max 3.65 m, still 2.05 m off at 16 s | position wander, tilt held |
| H5 CG error 4 mm (edge) | information | tilt 4.4 deg (12.1 deg peak, above the 10 deg limit), stage 89 % (saturated), position rms 11.1 / 5.7 m, 15.6 m and still going at 16 s | position lost |
| H6 blade incidence 0 deg (rev 5 CAD) | information | no lift: thrust 2.7 + 2.6 N peak against 51.6 N at 1826 rpm, torque 3.6 N m, 30 mm bounce, back on the floor | DESIGN FAILURE |
| H0 take-off from the cup | lifts, 0.9 m within 25 s, tilt below 12 deg, blades clear, drift below 0.5 m | lift at 8.06 s, 0.9 m at 12.6 s, tilt 7.2 deg, blade tip 47.6 mm above the floor, drift 0.70 m | FAIL on drift only |

Comparison with the flight study (`cephalo0/flight/cephalo0-flight.md`): hold 0.15 m rms there against 0.04 m here; hover speeds 1658 / 1900 rpm (body2 loop) against 1625 / 1878; take-off from the cup lifts at 9.5 s there against 8.1 s here, tilt max 7.6 against 7.2 deg, position max 1.35 against 0.70 m; draught: holds 1.0 m/s there, fails above 1.5. The close agreement is partly because the plant uses the same aero code. It is not an independent check of the aero.

### 4.5 S5 take-off and landing

| case | result [sim] |
|---|---|
| take-off, cup, mu 0.6 | see H0 above. Spool on the floor: the body yaws up to 33 deg while the ESC speed loops settle; the cup holds the ball (depth 16.4 mm, so the blade clearance drops from 48 to about 32 mm before lift-off) |
| take-off, bare floor, mu 0.6, seeds 1, 2, 3 | all lift and reach 1.0 m, but the ball first rolls away: 5.1, 4.3 and 7.7 m at the end; tilt up to 11.8, 10.0 and 14.4 deg at lift, drift 11.8, 9.9, 15.9 m in the first 3 s of flight |
| take-off, bare floor, mu 0.05 | lifts, tilt 13.1 deg, drift 10.0 m |
| landing, bare floor, mu 0.6 | touch-down 0.16 m/s, tilt 0.06 deg, blade force 0 N, slide 0.025 m, end tilt 1.2 deg: PASS |
| landing, bare floor, mu 0.05 | touch-down 0.16 m/s, slide 0.037 m, end tilt 2.1 deg |
| landing, cup, mu 0.6 (hover point 0.19 m from the cup centre, so the ball lands on the flat floor outside the 74 mm dish) | touch-down 0.17 m/s, tilt 0.06 deg, blade force 0 N, slide 0.024 m, end tilt 1.4 deg: PASS (the cup is not used) |
| landing, bowl, mu 0.6, hover point 0.19 m from the bowl centre | **FAIL**: touch-down on the slope at 0.05 m/s but tilt 14.9 deg at first contact. The ball rolls toward the bottom and the whole vehicle turns with it (0.19 m of rolling is 73 deg of rotation [calc]). Blade strike 111.5 N, it comes to rest at 22.6 deg on one blade, 38 mm below floor level |
| landing, bowl, mu 0.05, same offset | touch-down 0.02 m/s, tilt 8.3 deg at contact, slide 0.076 m, blade force 29.8 N, end tilt 1.0 deg (reported, not judged) |
| landing, bowl centred under the hover point (pad moved 0.19 m), mu 0.6 | PASS: touch-down 0.13 m/s, tilt 3.3 deg, blade force peak 15.1 N (limit 20), slide 0.016 m, end tilt 3.7 deg |

The bowl only works when the hover point is within about 0.05 m of its centre: the hover position error of the controller (0.04 m rms in hold, 0.19 m after the cup take-off here) is the same size as the bowl is useful for. The flat floor landing passed without it, so the bowl is not needed for this controller. (Cases `land_bowl`, `land_bowl_c`.)

The controller cuts the thrust when the belly is 0.08 m above the floor (land mode), so the ball touches down at low thrust. The flight study found the landing topples; in this model it does not, but the position error before touch-down was only 0.1 m, and landing was tried once per case. Take-off on a bare floor is not a case of toppling here, but of rolling: during the 7 s spool the thrust rises from 0 to the weight and the ball is a neutral roller. The stage can only shift the CG by 4.5 mm (0.23 N m at 51.6 N), so the controller cannot hold it. Take-off needs a cup or a floor stop.

### 4.6 S6 return

Brake from 2060 rpm to under 4 rad/s in 1.10 s with ESC braking; regen peaks of 18.5 / 20.9 A on the bus. Park: pins pulled, creep toward the index, pin released within 8 deg, torque cut 0.15 deg early, pins in after 3.4 s; index error A -0.18 deg, B +0.13 deg. Bolts out, cord reel-in (12.0 s), A exit hinges back by their cranks (2.46 s each). End: bolts in, max joint 0.87 deg from stowed, radius 152.06 mm without the root ears (153.86 with). The criterion (0.5 deg, 150.15 mm) is not met. The cause is the same as S1: the stowed arm sits proud by the jaw and coupler play.

### 4.7 S7 faults

| fault | what the sensors show | what happens [sim] | verdict |
|---|---|---|---|
| F1 winch servo of arm 1 dies 0.6 s into the payout (driver off, gear back-drivable) | servo current drops to idle (0.02 A) while the goal is 152 deg away: seen on the first tick (2 ms). A servo that loses its MCU stops answering on the bus: not modelled | The arm is NOT held back. The centrifugal load back-drives the winch (it moves 64 deg) and the arm reaches its stop 0.41 s after the fault (healthy arms 1.1 s). Stop load 0.30 N, pin 99 N, cord 69 N. Spin-down 0.3 s with 1.88 N m | PASS (3 of 3) |
| F2 bolt L2 of arm 0 does not latch | `a0.L2` x = 8.00 mm, in_jaw False with the selector at 0 deg | At 200 rpm the A exit hinge is at -63.4 deg, at hover speed -60.8 deg (arm 2 with its bolt in: -60.5 deg). Pin load 1326 N against 1313 N. The bolt carries no load at speed | PASS (2 of 2): the failure is invisible in the flight loads, only the lock-sense switch shows it |
| F3 ESC A loses all torque for 1 s at hover | rotor speed more than 10 % under its command after 0.10 s | Rotor A falls 1211 rpm in 1 s. The other rotor's reaction torque is no longer balanced, so the body spins up to 70 rad/s (about 6 turns in the second of the loss, yaw inertia 0.062 kg m2 [calc], 2.7 N m). The other rotor goes to the 3.6 N m limit. The belly falls from 1.0 m to the floor (0.00 m at 1.0 s), tilt up to 19.5 deg, drift 3.15 m. It flies again after the torque returns (belly 1.1 m at 4 s later), but 12 s after the torque returned it is still at tilt 10.9 deg and 1.07 m off | FAIL |
| F3 ESC B loses all torque for 1 s | after 0.09 s | rotor B falls 1315 rpm, body spin up to 67 rad/s (6 turns), tilt 21.9 deg, floor contact, drift 6.20 m, still at tilt 8.5 deg and 6.2 m off after 12 s | FAIL |
| F4 BMS cut-off at hover (pack, 12 V, 6 V, MCU gone) | none: everything is off | The rotors coast (1625 / 1862 rpm to 943 / 1062 rpm at impact), fall 1.16 s from 1.01 m, impact 2.8 m/s, tilt 4.9 deg, no blade strike. After impact: pin 454 N, bolt contact 287 N, bolt x 0.08 mm, driven joints within 1.2 deg, tail knuckles up to 8.6 deg (spring, by design). As written (window from the cut) the check FAILs because the hover loads of 1323 N and 869 N are inside the window | FAIL as written, PASS as F4r |

The F4 impact speed depends on the run (2.8 m/s here, 1.05 m/s with an earlier gain set). The rotor spin-down time of about 1.5 s is long, but it is not a reliable parachute. The F3 and F4 runs are single runs.

## 5. flight2: controller v2 and the retune

### 5.1 Deliverables

`flight2/controller.py` (reference, plain floats), `controller_spec.md` (for the C++ port), `test_vectors.json` (28 cases and 7 stage-angle cases, float32 tolerances, made by `make_test_vectors.py`; the reference passes all to 1e-9), `flight_params.json` (loop rates, rpm, torque and current envelope at 5.26 kg, bus current by phase, sensor requirements, steering actuator rates, sim envelope), `identify.py` and `identified.json` (mass 5.26 kg, inertia, hover speeds 170.18 / 196.63 rad/s, mixer from the Jacobian), `autopilot.py` (glue to the plant).

### 5.2 What the plant showed against the flight study

1. **The v1 ESC speed loop (kp 5.0, ki 150) is unstable on the free body.** The body yaw inertia couples the two rotors; the first take-off crashed on a 3.6 N m chatter. kp 1.0, ki 25 is stable. A real ESC needs vehicle-level tuning, not a bench tuning against a fixed rotor.
2. **Rate feedback is the problem in the attitude loop.** With kth 1.4 and kq 0.25 the hover sat in a 1.6 Hz limit cycle of 1 to 2.5 deg using 70 % of the stage stroke (rate gain times the servo lag). With kq 0.06 a 10 deg, 4 s oscillation developed in a full take-off. kth 0.8 and kq 0.12 gives tilt 0.36 deg rms and 30 % stage. A 7-point sweep is in the spec. This is a sweep, not a design: the margin to the real rotor damping and servo lag is unknown.
3. **The yaw loop couples to the speed loops.** The reaction torque of the accelerating rotor adds about 10 times to the yaw loop gain at high frequency. The flight-study yaw gains gave a 13.6 Hz limit cycle of +-1 N m. kr 0.05, kir 0.10, kpsi 1.0 are quiet.
4. **Heading drifted 4.7 deg/s** until the gyro calibration was moved to ball mode (the bias taken at 200 rpm was 0.089 rad/s wrong because the body yaws up to 0.9 rad/s while the loops settle). `controller.calibrate()` is now called once before the deployment.
5. **The heading error was not wrapped** (S7 F3): after two turns the controller took 7 s to unwind them. Fixed.
6. **CG authority.** The stage reaches 4.96 mm of CG shift in a pure x or y move; the controller uses 4.5 mm (0.23 N m). The hover already trims the plant's own imbalance with 31 % of the stroke.
7. **A CG error throws the position out and it returns only slowly.** The error is applied as a step at the start of the case. With 2 mm the vehicle drifts to 2.21 m in 4.7 s and is still 1.15 m off at 16 s (window from 6 s: rms 1.03 / 0.47 m; flight study: 0.07 / 0.15 m rms). `figs/S4_cg.png`. One gain sweep on the integral gains (`out/S4_cg_gain_sweep.json`, 2 mm case): kith 0.1 doubles the wander (1.94 / 0.90 m), kiv 0.03 likewise (1.73 / 1.08 m); kith 0.5 gives 0.66 / 0.48 m; kiv 0.2 gives 0.72 / 0.32 m; both together 0.59 / 0.36 m, max 0.94 m, clean hold unchanged (0.033 / 0.024 m, tilt 0.9 deg). I did not adopt them: the whole campaign (take-off, tap, draught, landing) would have to be re-run. The return time depends on the integral gains (sweep above) and the stage is not saturated at 1 and 2 mm (43 % and 77 % of its stroke), so this is a tuning problem of the controller, not of the stage. The cause was not isolated further.

### 5.3 Rates, envelope, requirements

See `flight_params.json`. Controller 500 Hz, IMU 2 kHz internal, flow 50 Hz (40 ms delay), range 30 Hz (30 ms delay), ESC CMD frame 500 Hz with a 20 ms watchdog, stage servo goal at 500 Hz (servo loop 1 kHz). Hover at 5.26 kg: 1625 / 1862 to 1878 rpm, torque 2.7 N m on each rotor (75 % of the 3.6 N m limit), iq 34 A, bus 40 A total, 22 A peak per ESC. At the 3.6 N m limit on the stand (1873 / 2060 rpm) the bus carries 58 A (pack 80 A) [sim]. Sensor requirements: gyro bias known to 5e-4 rad/s or better (the 1 s mean gives 1.8e-4 rad/s from the plant noise; heading drifts at the residual), flow valid above 0.10 m, calibration 1 s at rest in ball mode. Noise and delay sweeps were not run.

## 6. Ranked problems (design failures and model findings)

1. **Coupler lost motion** (S2): 0.3 mm gives 45.3 mm lift (needs 50) and puts the weight on two legs at 76 % of crank stall. 0.1 mm still gives 46.5 mm. Fix: zero lost motion by preload, or a separate stop for the B load.
2. **Loss of one ESC at hover** (S7 F3): the vehicle hits the floor within 1 s from 1 m. Rotor inertia is too low to ride through. Needs a fault policy and a soft floor on the first flights.
3. **Rotor A torque margin 15 %** (S3, S4): 3.6 N m limit, hover 2.7 N m. And the rev 5 CAD incidence 0 deg gives no lift (5 N at 1826 rpm). The 18 deg of the flight study is not in the CAD.
4. **Bare-floor take-off rolls the ball away** (S5): 5 to 15 m, three seeds. With a cup the drift is 0.70 m. Cup and bowl are not designed (16 mm dish, 25 mm slack) and cost 16 mm of the 48 mm blade clearance.
5. **ESC speed loop and attitude loop** need vehicle-level tuning (5.2).
6. **B body-hinge lock failure** (S1b): a 20 mm drop opens the hinge by 8 deg; only the cord holds it.
7. **Stowed arm sits 0.87 deg open** and the ball radius is 150.26 mm without the ears: the jaw and coupler play (S1, S6). Keep the crank servo powered or add a detent.
8. **A exit hinge reaches -59.33 deg, not -60** (S3 D1), and with L2 unlatched it sits at -63.4 deg at 200 rpm: the bore play is 2 to 3 deg.
9. **Tail knuckles stay partly folded to 1250 rpm** (S3, S7): by the 0.5 N m/rad spring. A bolt-free approach to the hover speed must pass it.
10. **A dead winch does not hold the arm back** (S7 F1): the cord pays out by the centrifugal load. Not a hazard in the sim (stop load 0.3 N), but the deployment is not controlled.
11. **BMS cut at hover** (S7 F4): 2.8 m/s impact, loads survive after the fix of the check window.
12. **Heading has no reference**: gyro only. Residual bias after the 1 s calibration 1.8e-4 rad/s plus the random walk: 1 to 2 deg per minute [calc]; 0.013 deg in a 12 s hold [sim]. Real gyro stability is unproven.
13. **A pair alone cannot be raised first** (S2): the robot flips (tilt 88.8 deg).
14. **CG error 1 to 4 mm** (S4 H5): tilt is held, position is thrown out by 1.1 m (1 mm), 2.2 m (2 mm), 3.7 m (3 mm) and runs away at 4 mm (15.6 m at 16 s, tilt 12 deg). The v2 controller is worse than the flight study inside its envelope, though the failure edge (3 to 4 mm) matches it.
15. **Landing bowl** (S5): 0.19 m off its centre the ball rolls, turns the vehicle 15 deg at first contact and a blade strikes at 111 N. The flat floor landing passed.

## 7. Decisions for Forest

See the structured result. Short: (1) make the coupler pin zero-play; (2) put 18 deg of blade incidence in the CAD; (3) adopt a launch cup for take-off, do not build the landing bowl (a flat floor landing passed, the bowl made it worse); (4) raise the ESC torque headroom of rotor A; (5) keep the crank servo powered in stow, or add a detent.

## 8. Untested hardware / unproven

Ranked, most important first.
1. Rotor aero at all: blade lift, drag, the 18 deg incidence, ground effect, the coaxial wake. The plant uses the flight-study model; its agreement with the flight study is not an independent check. Thrust at 0 deg incidence is zero in the plan polar by construction.
2. The coupler pin play (0.3 mm [assumed]) and the jaw and bore play (2 to 3 deg of A exit hinge bore play): measured on the printed part, not assumed.
3. ESC, motor and rotor inertia behaviour: the ESC model is RO80 class [assumed], the speed loop gains kp 1.0, ki 25 are from the plant, and the actual braking, the phase-loss behaviour (F3) and the BMS cut (F4) are modelled in a few lines.
4. Servo behaviour: stall torques at 12 V with a sagging supply, back-drive friction of the unpowered winch (F1), the real servo failure modes (bus time-out), thermal limits during the 25 s stand-up.
5. Friction: mu 0.6 [assumed]; the stand-up result did not depend on it (0.3 to 0.8), the landing slide and the bare-floor roll do.
6. Floor contact: rigid floor, solref 2 ms; real PETG shell and soft feet take part of every impact (S1 drop loads are a worst case).
7. Sensors: optical flow over a real floor at 0.1 to 1 m, its 3 % scale error [assumed], the range sensor near the floor, IMU vibration from the rotors, gyro noise. Noise and delay sweeps not run. The calibration at rest in ball mode.
8. Attitude loop margin: the tuned gains were found by sweep. The margin to real rotor damping (Mq), stage friction and backlash is unknown.
9. The launch cup and landing bowl: shapes, depth and friction are assumed; every landing is a single run (the bowl result depends on the 0.19 m offset, which came from the cup take-off drift).
10. Integration step: 0.2 ms; not tested at 0.1 ms. The coupler chatter returns at 1 ms.
11. Multi-run statistics: S7 F3 and F4 are single runs; S2 variants are single runs; seeds only for the bare-floor take-off.
12. The deployed pose with the rotor spinning under the real cord brake (payout rate 20 mm/s with a servo, not a brake).
13. Everything in leg mode on a real floor with a real tip angle and compliance.
