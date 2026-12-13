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
