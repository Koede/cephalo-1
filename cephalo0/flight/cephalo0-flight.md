# Cephalo-0 in propeller mode: how it flies

Date: 2026-12-05. Folder: `cephalo0/flight`. Run commands: `README.md`. Interface file: `flight_params.json`. Firmware reference: `controller.py`, `controller_spec.md`, `test_vectors.json`.

Tags: [CAD] from the CAD mockup, [calc] this study's models, [repo] an existing repo file, [recall] from memory (not checked), [assumed] chosen here, [sim] closed-loop simulation. No number here comes from a datasheet read this session.

## 0. The answer in ten lines

1. Cephalo-0 can hover in propeller mode, with the body and eye fixed on a mast and two counter-rotating rotors. The plan is credible on paper. Nothing here is tested on hardware.
2. The study's mass of 3.82 kg is too low. With drives sized from the torque the closed-loop mass is 4.75 kg [calc]. Each motor is about 365 g, not 86 g. The study's 173 g for both drives was far too small.
3. Hover needs 1575 rpm (rotor A) and 1805 rpm (rotor B), 2.51 N m on each rotor, 888 W at the shaft, 1234 W at the bus, 59 A at 21 V [calc, planning polar].
4. Honest hover time on a 60 Wh pack is 2.3 minutes [calc]. It would be 3.7 minutes if the blades were as clean as the study's own polar says. A 80 Wh pack gives 2.9 minutes at 4.93 kg.
5. Open loop it is not stable. There is a slow growing oscillation at 0.16 Hz that doubles in 1.6 s [calc]. Pitch and roll rates are strongly damped by the rotors (time constant 0.19 s).
6. Differential rpm only gives yaw and height. It cannot steer pitch or roll. The cyclic options have huge authority but need a feathering axis the arms do not have.
7. Pick: a moving mass. The 0.44 kg pack moves up to 30 mm on two axes. That is 0.13 N m [calc]. It costs 150 g, about 330 cm3, two servos, 3 W holding.
8. Closed loop in the simulation it holds hover to 0.15 m rms, takes a tap, holds against a 1.0 m/s draught, climbs and descends, and holds heading. It fails above about 1.5 m/s draught, and with a CG error above about 2 mm.
9. The belly take-off topples on a bare floor. It works with a launch cup. Landing on a bare floor topples while the rotors still turn. A landing bowl is needed.
10. The CG must be balanced to about 1.5 mm. That is the tightest requirement in the study.

## 1. What is real here and what is modelled

Forest's rule: electronics do what they will do in life, joints get their degrees of freedom from real constraints, and nothing is posed by script. In this study:

* No part is posed by a script. Every motion comes from torques acting on inertias. The rotors turn on bearings against the body, driven by a motor torque against the aerodynamic torque and the bearing drag. The pack slides against the body under a servo with a rate limit (0.25 m/s) and a lag (0.05 s). The ball touches the floor through a spring and a damper.
* The controller is `controller.py`: plain floats, fixed state, one call per 2 ms tick, written so it can be ported line by line. The ESC speed loops, the sensor noise, the sensor delays and the sensor rates are in the loop around it.
* Not real yet: the arm joints. In the plant the blades are rigid and held level at the exit hinge by a hard up-stop. The knuckle degrees of freedom (flap) are not modelled (see section 4). Circuit-level electronics are not in this study. `flight_params.json` gives the load profile for the electronics work.

## 2. aero.py: the blade-element model

`aero.py` is a vectorised blade-element model with annular momentum for a physics engine. It reuses the repo study's polars and layout.

Model (fidelity: quasi-steady, rigid blades):

* Each blade is a chain of segments, each cut into strips. Each strip has a local velocity (rotation, hub motion, wind, induced flow) and an angle of attack. Lift and drag come from a polar.
* Induced flow per ring: dT = 4 pi rho r dr F v sqrt(Vh^2 + (Vc + w + v)^2), with the Prandtl tip loss F and a Glauert correction for edgewise and climbing flow. Solved per ring with a fixed-point loop.
* Coaxial wake: the induced flow of rotor B contracts by an area ratio kappa (0.7) onto rotor A, as in the repo's `coax_bands.py` [repo]. The effect of A on B is ignored.
* Polars: `study` (lift slope 5.0, clmax 0.9, cd0 0.045, k 0.03 [repo]) and `full` (flat-plate blend after stall, for a stalled or standing rotor).
* Planning polar: profile drag raised (cd0 0.114) so that the shaft power at 3.82 kg is 630 W, the study's planning figure (ideal coaxial power over figure of merit 0.45) [calc]. The unmodified polar gives 433 W (figure of merit 0.66). The printed blade is not a clean airfoil, so the planning polar is the design basis. The truth is not known (open problem 2).
* Ground effect: Cheeseman-Bennett form with a floor value k_min of 0.55 [assumed]. Because the sections stall, the gain at fixed rpm is only about 10 % on the floor.
* Real-hinge tip scale 0.972 on the blade length [CAD, repo cephalo0-joints.md].

Tests (`test_aero.py`, 15 checks, all pass, about 10 s) [calc against repo]:

* Against `coax_bands_out.txt` (rpm, torque, thrust share, BEMT power at 2.5, 3.0, 3.82 and 4.0 kg, kappa 0.5, 0.7, 1.0): rpm within 0.05 % at kappa 0.7. Torque within 0.5 %. The kappa 0.5 rotor A rpm is 1.2 % off because the repo script itself is 1.7 % off its own converged value at its 120 stations. At 240 stations the repo script and `aero.py` agree to 0.5 % (plot_aero_agreement.png).
* Azimuth invariance of thrust and torque; the hub force and moment vanish in hover; mirror symmetry of the two rotors; the roll moments of counter-rotating rotors in edgewise flow have opposite signs; mean induced flow plausible (5.6 m/s); ground effect monotonic above 0.2 m; a stalled or standing rotor gives finite force with torque opposing the rotation; one call takes 0.3 ms.

## 3. Closing the mass loop

The study's 173 g for two drives was a guess. Here each motor is sized from the torque it must hold. The anchor is 8.6 N m per kg at a 180 s rating, from the text of a vendor listing for a 243 g outrunner (page not opened) [recall]. Hover uses 80 % of the rating [assumed]. Motor mass scales with torque [assumed]. Each ESC is 35 g, each drive coupling 30 g, the mass margin is 8 % [repo coax_bands.py]. The mass is iterated until it agrees with itself (`mass_loop.py`, `mass_loop_out.txt`, plot_mass_loop.png).

| case | mass kg | rpm A / B | torque each N m | shaft W | bus A | motor g each | hover min (60 Wh) |
|---|---|---|---|---|---|---|---|
| study as published (planning power, 173 g drives) | 3.82 | 1368 / 1574 | 2.04 | 629 | 41.6 | 86 | 3.30 |
| BEMT power, 173 g drives | 3.82 | 1377 / 1536 | 1.42 | 432 | 28.6 | 86 | 4.80 |
| BEMT power, motors sized | 4.27 | 1456 / 1624 | 1.59 | 511 | 33.8 | 230 | 4.06 |
| planning power, motors sized | 4.53 | 1491 / 1715 | 2.42 | 814 | 53.8 | 352 | 2.55 |
| plus real hinge tip scale | 4.52 | 1537 / 1761 | 2.39 | 825 | 54.6 | 347 | 2.51 |
| DESIGN: plus steering 150 g and ballast 25 g | 4.75 | 1575 / 1805 | 2.51 | 888 | 58.8 | 365 | 2.33 |
| design with an 80 Wh pack | 4.93 | 1606 / 1840 | 2.61 | 942 | 62.3 | 379 | 2.94 |

All [calc]. Bus current is shaft power over 0.72 (motors, ESC, wiring, slip rings [repo, assumed there]) over 21 V (6S loaded [assumed]). Hover time is pack energy times 0.8 over bus power. With the unmodified polar and the design additions the hover time is 3.7 minutes at 4.47 kg [calc]. So the study's 3.3 minutes at 3.82 kg is replaced by 2.3 minutes at 4.75 kg. The mass loop converges in six passes.

Envelope for mass 3.8 to 5.0 kg (`flight_params.json`, plot_envelope.png), planning polar [calc]:

| mass kg | rpm A | rpm B | torque each N m | shaft W | bus A |
|---|---|---|---|---|---|
| 3.8 | 1410 | 1615 | 2.01 | 637 | 42.1 |
| 4.0 | 1446 | 1657 | 2.12 | 687 | 45.5 |
| 4.25 | 1491 | 1708 | 2.25 | 753 | 49.8 |
| 4.5 | 1534 | 1757 | 2.38 | 820 | 54.3 |
| 4.75 | 1576 | 1806 | 2.51 | 890 | 58.8 |
| 5.0 | 1617 | 1853 | 2.64 | 961 | 63.5 |

Tip speeds are 54 to 64 m/s (Mach 0.18). Motor requirement at the design mass: 3.14 N m at the 180 s rating, 3.6 N m peak for about 10 s, 215 rad/s (2053 rpm) maximum speed, direct drive, about 365 g, KV about 120 on 6S or about 90 on 8S [calc]. No motor is chosen.

## 4. Rigid-body view

Fidelity: 14-state rigid body, rotors as spin inertias, rigid blades, quasi-steady aerodynamics. Code: `rigid.py`.

* Bodies: the fixed body (shell upper part, eye, pack, avionics, mast) and two rotors on bearings. Rotor A (bottom cap, arms 0 and 2, 10 segments) has spin inertia 0.0465 kg m2. Rotor B (band, arms 1 and 3, 7 segments) has 0.0413 kg m2 [calc from the repo mass list]. Total transverse inertia 0.0573 kg m2, total about the mast 0.0947 kg m2, body about the mast 0.0069 kg m2 [calc]. The CG is 58 mm below the ball centre. Rotor A's plane is 20 mm below the CG and rotor B's plane is 37 mm above it [calc].
* Rotor equation (each rotor, spin about the mast): I_i d(Om_i)/dt = motor torque - aerodynamic torque - bearing drag, with the reaction on the body. The body yaw torque is tau_B - tau_A. With the speed ratio held at 1.141 the two torques are equal in hover and the body feels no yaw torque.
* Gyroscopic effect: the net spin momentum is h = I_A Om_A - I_B Om_B. If h is not zero the whole vehicle behaves like a top and pitch and roll couple. A ballast on rotor B (25 g at 0.32 m radius) brings h to -0.08 N m s (1 % of one rotor's 7.7 N m s). 21 g would give zero. The sim uses the 25 g case.
* Thrust-axis offset: thrust acts on the mast axis. A CG offset c from the axis gives a moment T c: 0.047 N m per mm at 46.6 N [calc]. This is the dominant disturbance (section 6).
* Rotor damping: when the body pitches, the rotors see a changed inflow and make a restoring moment. Derivative M_q is -5.19 1/s (pitch-rate damping per unit inertia) and M_u is -0.70 rad/s2 per m/s [calc]. In effect the plant behaves like theta_dot = N / c with c = 0.297 N m s/rad (N the torque about the CG).
* Counter-rotating rotors cancel most of the 1P roll moment in edgewise flow. Only the mismatch of A and B remains: about 0.044 N m per m/s of wind [calc].
* Flapping and coning are not modelled. Reason: the exit hinge is held at its level angle by a hard up-stop. The lift moment on it is 1.77 N m (rotor A) and 1.61 N m (rotor B) per blade [calc, `blade_loads_out.txt`]. The repo's swing hinge has no back stop. The stop must be added (open problem 4). With a stop the blade cannot flap up. The knuckles beyond it are held straight by 1.8 to 2.1 kN of pull. If the exit hinge were free, the blade would cone 0.4 to 0.5 degrees and flap at about 1.3 to 1.5 per rev, and the rotor would transmit about half of the 1P moment to the hub. That would lower M_u and M_q to about half. So the rigid model is the higher-damping case. MuJoCo with the real joint stiffness should rerun this.
* Joint loads at the design mass: root centrifugal pull 2081 N (A) and 1822 N (B), 30 % above the study's mass [calc].

## 5. Open-loop stability about hover

Fidelity: linearised from the nonlinear plant by central differences (`stability.py`, `stability.json`, `stability_out.txt`, plot_stability.png). Design case, h = -0.08 N m s:

| eigenvalue (1/s) | mode | note |
|---|---|---|
| +0.445 +/- 0.992 j | horizontal translation and tilt | 0.16 Hz, doubling time 1.56 s. UNSTABLE |
| -0.421 +/- 1.211 j | horizontal, damped | 0.19 Hz, time constant 2.4 s |
| -5.33 +/- 1.50 j | pitch and roll rates | time constant 0.19 s |
| -0.22 | yaw and rotor speed | 4.5 s |
| -0.36, -0.76, -0.87 | height and rotor speeds | |
| -0.001 | heading | neutral, as it must be |

* The slow oscillation is the usual one: tilt gives horizontal speed, which gives a tilt moment in the same direction. It is slow enough for a loop at 1 to 3 Hz to hold.
* CG height has little effect. From 130 mm below the ball centre to the centre, the largest real part moves only from +0.48 to +0.50. At 30 mm above, +0.63. The design CG (58 mm below) is near the minimum, +0.445. Do not try to fix stability by moving the CG.
* Spin balance matters. At h = 0.25 N m s the pitch and roll modes turn into a 0.7 Hz nutation. At 0.5 N m s and more, the fast damping disappears (the modes join near -0.8). The ballast keeps h near zero.

## 6. Steering options

Need (section 4, `steering_out.txt`): 0.047 N m per mm of CG error, 0.02 to 0.04 N m per m/s of draught (a 1 m/s wind gives 0.04 N m about the CG), and a few degrees of tilt capture at 1 Hz. A budget of 0.06 to 0.13 N m is real. Fidelity of the numbers: blade-element [calc].

| option | authority | verdict |
|---|---|---|
| 1 differential rpm | yaw: 0.13 N m per 1 % differential. Pitch and roll: none, the rotors are axisymmetric | yaw and height only. Used for yaw |
| 2 moving mass | 0.44 kg x 30 mm = 0.13 N m per axis | builds now. PICK |
| 3 servo 1P cyclic | 0.88 N m per degree | no feathering axis (knuckles flap only; pitch comes from the cant of the exit hinge, dpitch/dflap = 0.32). A servo must follow 26 to 30 Hz with 2 degrees: 331 deg/s peak; the repo's STS3215 does 269 deg/s no load [repo servos.py]. Not credible |
| 4 swashplate per rotor | 5.3 N m at +-6 degrees | far more than needed, 5 Hz servos suffice. Needs a feathering bearing in every blade root that carries 2 kN, a pitch horn that folds into the slot, and the propeller moment of 1.42 N m per blade as hinge moment [calc]. Mass 0.35 to 0.5 kg [assumed]. The upgrade path, not now |
| 5 slipstream vanes | 0.13 N m per axis per 6 cm2 pair | needs a fixed tail under the cap, four vane servos, retraction for the belly take-off. Weak, 1 % thrust loss |
| 6 trailing-edge flaps | 3.0 N m at +-10 degrees | no actuator for 26 Hz in the repo parts. Research item |
| 7a knuckle bending as pitch | | axes lie along the chord, so it only flaps. Not credible |
| 7b tilt the rotor head on a gimbal | 0.09 N m for 3 degrees | same order as the moving mass, but the cap and band seams would have to open 8 mm |
| 7c move the whole pack (option 2) | | cheapest thing that works in still air |

Plot: plot_steering.png.

### The pick: a moving mass

* What moves: the 0.44 kg pack (60 Wh at 137 Wh/kg) on a two-axis mount [calc]. It hangs below a two-axis gimbal pivot, with its centre 0.10 m below the pivot. +-17.5 degrees gives +-30 mm [calc]. A cross slide is the alternative.
* Actuators: two STS3215-class servos [repo servos.py: 2.94 N m stall, 269 deg/s no load]. Needed speed 143 deg/s for 0.25 m/s, holding torque 0.13 N m, peak force 1.4 N for a bang-bang 50 mm move in 0.25 s [calc]. Update rate 100 Hz minimum.
* Mass 150 g for the mechanism (two servos at 55 g [repo], frame and bearings) [assumed]. The pack's own 0.44 kg is already in the mass list. Volume 330 cm3 swept inside the upper shell [calc]. Power 3 W holding, 12 W peak [assumed].
* Closed-loop mass with it: 4.75 kg. It is in the mass loop.
* Why it works: pure internal mass move, no aerodynamics, no parts in the rotating frame. Bandwidth is set by the slide (lag 0.05 s). The loop closes at 1 to 3 Hz.
* Weakness: the authority is small. 1 mm of CG error uses 11 mm of the 30 mm slide. Every metre per second of draught uses about 10 mm more. That is the envelope (section 7).
* Alternative for Forest's decision: no steering, a constrained test only. The rotors then run on a tether or a gimbal test frame.

## 7. Closed-loop simulation of the pick

### Controller (spec in `controller_spec.md`, vectors in `test_vectors.json`)

Cascade at 500 Hz. Position error to velocity command (limit 0.4 m/s), velocity error to tilt command (limit 6 degrees), tilt error to slide command, with a rate term and an integrator. A three-state observer per axis (tilt, velocity, gyro bias) runs on the gyro and the optical-flow velocity, because tilt cannot be seen by the accelerometer in hover. Height from a range sensor and an accelerometer observer, height loop to a collective speed scale. Yaw: heading to yaw rate to a differential speed through the inverse of the hover Jacobian. The ESCs run the speed loops. Mode machine: spool, lift, fly, land, landed. Near the floor (belly below 0.12 m) the flow sensor is unusable, so the velocity loops are off and the controller only holds level.

Gains (kp_pos 0.822, kv 0.763, kiv 0.219, kth 0.931 N m/rad, kith 0.198, kq 0.153, observer poles -4.9, -6.1, -7.35) were found with a one-axis linear model (`tune_lin.py`) and checked in the simulation. The test vectors cover 23 cases. The reference passes all of them; the port must too.

Simulation fidelity: the plant is `rigid.py` with blade-element forces, explicit Euler at 2 ms, motors with ESC speed loops (kp 2.5 N m per rad/s, torque limits +3.6 and -3.0 N m, 3 ms current lag, 10 ms speed filter) [assumed], a rate- and lag-limited slide, floor contact by spring (2e4 N/m) and damper (120 N s/m) with Coulomb friction [assumed]. Sensors: gyro noise 0.004 rad/s with a turn-on bias of 0.006 to 0.008 rad/s; flow 50 Hz, noise 0.03 m/s, delay 40 ms, 3 % scale error; range 30 Hz, noise 4 mm, delay 30 ms; speed noise 0.3 % [all assumed]. Build error: the CG is 1.5 mm and 1.0 mm off the mast axis in the standard runs [assumed].

### Results (plot_sim_hover_impulse.png, plot_sim_draught.png, plot_sim_takeoff.png, plot_sim_landing_climb_yaw.png, plot_sim_sweeps.png)

| scenario | result [sim] |
|---|---|
| hover hold, 5 to 20 s | position rms 0.15 m (x) and 0.13 m (y); tilt max 1.4 degrees; slide max 23 and 18 mm; height error rms 1.7 mm |
| start-up transient | when the observer starts in the air with no calibration the position swings 0.85 m in the first 3 s. The take-off path avoids it (calibrated on the floor) |
| tap at 4 s (q +0.6 rad/s, p -0.4 rad/s, u +0.15 m/s) | peak tilt 4.9 degrees, peak excursion 0.80 m, back within 6 cm by 15 s |
| steady draught 0.3 m/s | rms 0.09 / 0.13 m, slide mean -19 / +12 mm |
| steady draught 1.0 m/s | rms 0.07 / 0.13 m, slide mean -26 / +15 mm, max 29.6 mm |
| steady draught 1.5 m/s | slide saturates at 30 mm. The vehicle drifts downwind (x rms 3.1 m). FAILS |
| steady draught 2.0 m/s | drifts away (x rms 9 m), tilt 5.5 degrees. FAILS |
| climb 0.8 to 1.8 m at 0.25 m/s, then down to 0.5 m | position max 0.85 / 0.39 m, tilt max 3.4 degrees, final height 0.501 m |
| yaw, 90 degree step at 3 s | within 5 degrees at 2.05 s, overshoot 1.1 degrees; a 1 rad/s kick at 8 s is back within 5 degrees in 0.51 s. The heading has no absolute reference: it drifts about 0.2 degrees per second with a 0.004 rad/s residual gyro bias |
| CG error 0 mm | rms 0.01 m |
| CG error 2.0 mm (and 1.2 mm on y) | rms 0.07 / 0.15 m, slide mean -22 / +13 mm. OK |
| CG error 2.5 mm | slide mean -28 mm. Drifts (x rms 1.4 m). Marginal |
| CG error 3.0 mm | slide saturated. Drifts away (x rms 8.7 m). FAILS |
| CG error 4.5 mm | lost at 6 s. FAILS |
| sensor noise x3 | rms 0.15 / 0.12 m, slide max 28.5 mm. OK, but the slide margin is nearly gone |
| flow and range delay x2 | rms 0.12 / 0.13 m. OK |
| noise x3 and delay x2 | rms 0.15 / 0.13 m, tilt 1.9 degrees. OK |
| slow slide (lag 0.15 s, 0.10 m/s) | rms 0.12 / 0.14 m, tilt 2.2 degrees. OK |

### Envelope and where it fails

* The slide budget is 30 mm. Use about 11 mm per mm of CG error and about 10 mm per m/s of draught. Combined, 11 c + 10 u must stay below about 28 mm (c in mm, u in m/s).
* Practical envelope: CG error 1.5 mm or less and draught up to 1.0 m/s (simulated). The same rule predicts CG error 1 mm and draught up to 1.5 m/s [calc, not simulated].
* The first thing that fails is slide saturation. It does not look like a tilt problem: tilt stays under 6 degrees while the vehicle drifts downwind.
* Position hold is poor: 0.15 m rms. The position comes from integrated flow velocity with a 3 % scale error and a slow loop. This is enough to hover in a room and not enough to land on a 25 mm cup.
* Saturation of the motors: the torque limit is 3.6 N m. The climb at the controller limit (3 m/s2) needs 3.28 N m, which fits. The ESC speed loop has a torque ripple of 0.4 N m rms from the speed noise (a real ESC filters harder).
* Heading has no reference. Add a magnetometer or use the eye camera.

## 8. Take-off and landing

Fidelity: the floor contact is a spring-damper with friction [assumed]. The launch cup is a spherical dish (ball-centre constraint, 25 mm slack) [assumed].

Sequence (the controller does steps 1 to 6; `controller_spec.md`):

1. On the floor, motors off. Average the gyro and accelerometer for 1 s. This gives the gyro biases and the floor tilt. Do not move the vehicle.
2. Check that every exit hinge is at its up-stop and every lock is engaged. Spool only then. A blade that is only partly deployed is pulled level by the centrifugal moment and slams into its stop with the whole 1.4 to 1.6 kN pull [calc].
3. Spool both rotors together, speed ratio held, to 88 % of hover speed in 7 s. The rotors have 1375 J (0.38 Wh) of kinetic energy at hover speed [calc]. With 1.6 N m spare per motor the spool could take 4.9 s [calc]. The peak bus power during the spool is about 960 W shaft (64 A at the bus) with a 0.1 s average [sim]. Peak torque 3.1 N m.
4. Start-up torque reaction: the body feels tau_B - tau_A. With the speed ratio held at 1.141 and I_B/I_A = 0.886 (ballast makes I_A Om_A = I_B Om_B) the inertial parts cancel exactly. A 5 % mismatch in the ratio gives up to 0.055 N m for 7 s [calc]. The yaw loop holds it; the sim shows 4.9 degrees of body yaw.
5. Lift: raise the collective by 0.02 per s until the range sensor reads 0.03 m. In the sim the belly lifts at 9.5 s with rotor A at 1440 rpm (91 % of hover speed, because the floor adds about 10 % thrust).
6. Fly: the observer starts its velocity at the first flow sample. Between 0.03 and 0.15 m the controller only holds level.
7. Ground effect: thrust at hover speed is 1.10 x weight on the floor, 1.07 at 50 mm belly height, 1.03 at 0.2 m, 1.00 at 1 m [calc, `takeoff_calc_out.txt`]. The gradient (dT/dz of -64 N/m at 0.15 m plane height) is restoring in tilt, about 0.04 N m per degree.
8. Locks release only after the rotors have stopped. Below about 100 rpm a blade hangs on its exit hinge (33 degrees droop at 100 rpm, 3.7 degrees at 300 rpm [calc]), so the servo or lock must hold it. Do not fold until the rotor is below 20 rpm.

Ground needed: the ball stays within 25 mm in the cup until lift-off. After lift-off it moves up to 1.35 m horizontally (the dish force that held it vanishes and the tilt jumps to 6 to 8 degrees). Keep 2 m clear around the pad [sim].

Blade against the floor [CAD]: with the ball upright on its bottom pole, rotor A's lowest surface is 50 mm above the floor and rotor B's 108 mm. Tilting the ball by 7.6 degrees loses the rotor A clearance. That is 20 mm of rolling. The floor must be level to within 0.3 degrees, or use a cradle. Contact of the turning cap's pole with the floor costs 0.012 N m, negligible.

Results [sim]:

| case | result |
|---|---|
| take-off from a bare floor (friction 0.6) | LOST at 7.4 s: the ball topples as the thrust passes about 18 N. The tilt term T R theta (6.9 N m per rad at full thrust) beats the restoring term W h theta (2.7 N m per rad) and the slide only gives 0.13 N m |
| take-off from a slick floor (friction 0.05) | lifts at 9.7 s but slides 2.8 m before it lifts |
| take-off from the launch cup | lifts at 9.5 s, tilt max 7.6 degrees, position max 1.35 m, body yaw max 4.9 degrees |
| landing from 0.6 m on a bare floor | touch-down 0.44 m/s. The ball tilts to 19 degrees while the rotors are still above 100 rpm: the blades would hit the floor (clearance is lost at 7.6 degrees). FAILS |
| landing on a slick floor | tilt 9.4 degrees while the rotors turn. Marginal FAIL |
| landing on a cup | not simulated. The position at touch-down is 0.12 m from the target and the cup has 25 mm slack. A wide funnel is needed |

Landing procedure used: the controller descends at 0.3 m/s toward a target below the floor (so the ground cushion cannot stall the descent), and below 0.08 m it cuts the collective in 0.15 s and the ESCs brake the rotors with a dissipative short (peak 3.0 N m, 1374 J into the windings, not into the pack) [assumed]. The rotors take about 1.5 s to stop. The thrust is still above 18 N at touch-down because the rotor inertia keeps it up. Cutting earlier or later does not remove the topple (tilt while spinning stayed at 8 to 19 degrees for a cut at 0.08 to 0.45 m).

What this means: both the take-off and the landing pass through thrust between 18 N and the weight while the ball is on the floor. The ball is unstable there. The fix is a bowl: a shallow dish whose rim lifts the ball back to the centre and whose centre has a tight cup for the spool. The CG cannot be lowered enough (it would need to be one ball radius below the centre).

## 9. Interface for other work (`flight_params.json`)

* Rotor speed and torque envelope for rotors A and B against mass, 3.8 to 5.0 kg (section 3), plus a BEMT-only bound.
* Shaft power, bus current by flight phase: hover 59 A; take-off lift 47 A; climb at the 3 m/s2 limit 88 A; descent at -3 m/s2 34 A; spool about 64 A; idle 0.4 A. On a 60 Wh pack the hover current is 22 C [calc]. The pack must be a high-drain type. No cell is chosen.
* Loop rates: control 500 Hz, gyro sampled at 1 kHz, flow 50 Hz, range 30 Hz, ESC speed loop 2 kHz, ESC telemetry 500 Hz, slide command 100 Hz minimum [assumed].
* Sensor requirements and the noise used: gyro 0.004 rad/s rms, bias 0.008 rad/s; accelerometer 0.15 m/s2; flow 0.03 m/s with 40 ms delay, valid from 0.10 m; range 4 mm with 30 ms delay; speed 0.3 % [assumed]. The IMU sits on the fixed body. The flow and range sensors must look at the floor from the fixed mast axis through the pole hole of the turning cap, or from a fixed window. Rotor 1P and 2P are 26 to 30 Hz and 52 to 60 Hz [calc]: filter the gyro.
* Steering actuator list: two STS3215-class servos, +-30 mm travel, 0.25 m/s, 0.05 s lag, 0.44 kg moving mass, 150 g mechanism.
* Closed-loop mass: 4.746 kg. Rotor inertias 0.0465 and 0.0413 kg m2.

## 10. Decisions for Forest

1. Steering: moving mass (recommended). The alternative is no steering, a constrained test only. If you pick the moving mass, the shell upper part needs a 330 cm3 swept volume for the pack.
2. Take-off and landing: add a launch cup and a landing bowl to the test pad (recommended). Without them the ball topples. This changes what the robot needs to do a belly take-off.
3. Pack: 60 Wh gives 2.3 minutes at 4.75 kg; 80 Wh gives 2.9 minutes at 4.93 kg (recommended 80 Wh if the pack fits).
4. Accept 2.3 to 2.9 minutes of hover? It is a short flight. The study said 3.3 minutes.
5. Later upgrade: a swashplate on the exit hinge, with feathering bearings. It gives 5 N m of authority and removes the CG tolerance.

## Untested hardware / unproven

Ranked, most serious first.

1. Steering authority and CG balance. The slide covers only a 1.5 to 2 mm CG error with up to 1 m/s of draught. The real CG error, the real pack mount, and the real aero offsets are unknown. A build with a 3 mm CG error cannot hold position. A balance to 1.5 mm and trim screws are needed. Untested: the gimbal mount, the servos under load, the real slide lag.
2. Rotor aerodynamics. The planning polar is calibrated to the study's 630 W figure, not measured. Power could be 20 % off in either direction. Rotor damping (M_q about -5.2) could be half. Untested: a rotor stand test with torque and thrust.
3. Take-off and landing. The bare-floor topple is a physical result of the thrust range, and the cup and bowl are not designed. The landing position error (0.12 m) is bigger than a cup. Blade strike on the floor during a landing is a real risk. Untested: the cup, the bowl, the floor friction, the real rotor spin-down.
4. Exit hinge stop and locks. The 1.7 N m lift moment per blade needs a hard up-stop that the repo's swing hinge does not have. Joint loads are 30 % above the study's: 2081 N root pull on rotor A. Untested: the stop, the lock release timing, the knuckle play.
5. Motor and ESC. A 3.14 N m (180 s) and 3.6 N m (peak) direct-drive motor of about 365 g is not chosen. The 8.6 N m per kg anchor comes from the text of a vendor listing, not a datasheet [recall]. Dissipative braking at 3 N m in the ESC is assumed. The ESC torque ripple (0.4 N m rms) is a sim effect with assumed filters.
6. Power system. 59 A hover and 88 A peak on a 60 Wh pack is 22 C and 33 C. The slip rings or the bus across the turning joints must carry it. Voltage sag and heating are not modelled. Hover time of 2.3 minutes is short.
7. Sensor placement. The flow and range sensors must look at the floor through the turning cap's pole. The valid range below 0.10 m is assumed. The IMU vibration at 1P and 2P is not known.
8. Flapping and coning are not modelled. MuJoCo with the real joint stiffness should rerun the stability.
9. Position hold is only 0.15 m rms because of integrated flow with a 3 % scale error. Heading has no reference.
10. Ground effect for an annular disc with a ball in its middle is unmeasured (k_min 0.55 is a stand-in).
