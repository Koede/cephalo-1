# Trivet rotor: a belly propeller whose blades fold down into a tripod (proposed 2026-11-11)

Ask (Forest): dream up, create and implement a large propeller under the dome that can fold out to be a tripod.
Code: `claude/code/trivet.py` (**single source of truth**: geometry, kinematics, CAD, masses, loads, thrust/power, STL export), `trivet_checks.py` (fold/spin clearances, arm clearances, hand-over stand), `trivet_video.py`. Video: `cephalo1_trivet_rotor.mp4` (1920×1080, kinematic). STLs: `trivet_stl/` (7 printed/cut parts, all watertight).
Status: **proposed**. CAD, kinematics, statics and clearance checks are done. **Take-off from the tripod runs in a full-robot MuJoCo bench (`tripod4.py`, 2026-11-12, below)** with XL claw-props: it completes in the base, pessimistic and 60 % charge cases. Not yet a body4 skill, and landing onto the tripod is not simulated yet. Values marked (est.) are estimates.

## What it is
A 22 in (r 279 mm), 3-blade rotor under the mantle plate, in place of the 90 mm EDF. Stopped, its blades swing down 38° and become three legs. The robot then stands on its own propeller with all 8 arms free, using no thrust and no holding power.

The fold has no actuator of its own. **The main motor does it by turning backward 5.6 turns.**

## How it works
- **Static mast.** A fixed tube (thread Tr32×6 on its lower part) hangs from a cage under the plate. The 8 mm drive shaft runs down inside it on two 688ZZ bearings to the hub below.
- **Blades.** Each blade has a flap hinge at r 34 mm (M5 shoulder bolt) and a 36 mm upright horn. The inner 95 mm is a leg shank (it sits in the plate's shadow and makes no lift anyway); the airfoil runs from r 129 to r 279.
- **Runner.** A sleeve around the mast, spinning with the rotor. Three 26 mm links join it to the three horns.
- **Flight.** Centrifugal force and thrust both push each blade up onto its stop (1° droop), so the rotor is rigid. The runner floats 1 mm above the mast thread and touches nothing.
- **Fold.** Below about 270 rpm the blades droop 6° under gravity, which lowers the runner onto the thread start. The motor turns backward; the runner screws itself 34.4 mm down the mast; the links push the horns out; the blades come down to 38°.
- **Lock.** At the end the links lie flat (a toggle), 1.2 mm over centre, with the runner seated on a hub boss. Leg loads push the three links inward against each other and cancel inside the runner. Nothing is held by the thread, the motor or power.
- **Unfold.** The motor turns forward, the runner climbs and runs off the thread, and spin-up seats the blades.
- **Motor failure in flight:** the blades droop only to the thread start (6°); a windmilling rotor cannot screw itself down, because that needs backward rotation.

## Specification (`trivet.py`)
| Item | Value |
|---|---|
| Rotor | 3 blades, r 279 mm (22.0 in), 22×6.6 pitch, chord 50 → 28 mm, NACA 44xx 15 → 10 % thick, hinge plane 142 mm below the plate |
| Blade | printed PA-CF, 252 mm long (fits a 256 mm bed), 5×3 mm carbon tube spar, TPU toe at the tip; 66 g each |
| Fold linkage | horn 36 mm, link 26 mm, runner pin r 30.2 mm; droop 1° (flight) → 38° (legs); runner travel 34.4 mm |
| Thread | Tr32×6 single start, printed; lead angle 3.8° against an 11° friction angle (μ 0.2, est.): self-locking |
| Motor | T-Motor MN605-S KV320 (6S, 350 g, 1400 W for 180 s, 55 A, 20-22 in props). Light option: MN6007 KV320 (180 g, 936 W) |
| Controller | VESC-class FOC with an encoder, for the slow backward turns (a plain drone ESC cannot hold a few hundred rpm reliably) |
| Tripod | feet at r 230 mm, plate 295 mm above the floor (arm stand: 300 mm) |
| Mass | **904 g** (EDF: 450 g) → robot **10.61 kg** (+0.46 kg) |

Mass table (g): blades 187, toes 1, spars 9, links 10, runner 31, hub core 39, hub plate + clevises 45, mast 72, cage 72, shaft 43, motor 350, hardware 45 (est.).

## Thrust and power (est.)
Basis: T-Motor's published table for the P22×6.6 carbon prop on this motor class (1502 g, 0.34 N·m at 2832 rpm). Applied to it: ×1.45 thrust per rpm² for three wide blades, figure of merit 0.55 on the annulus outside the plate, 85 % motor + controller.

| | 90 mm EDF (rev 4) | Trivet rotor |
|---|---|---|
| Max thrust | 42.2 N at 3.1 kW | **58.6 N at 1.4 kW** (4690 rpm, tip 137 m/s) |
| Falls with pack sag? | yes | no: power-limited (no-load 6720 rpm at 21 V) |
| T/W, 8 claw-props (mid, ideal supply) | 1.44 | 1.53 |
| T/W, 6 claw-props | 1.18 | 1.29 |
| Hover power, whole robot | 4.13 kW | **2.57 kW** (rotor 46 N + 8 × 7.3 N) |
| Reaction torque | small | 1.9 N·m in hover: claw-props lean 5.2° tangentially |

With the light MN6007 the rotor gives 44.8 N (est.), about the EDF's thrust at under a third of its power.

## Loads
**As legs** (weight 104 N; link lever 27 mm; airfoil-root section modulus 214 mm³):
| Case | Foot force | Link force | Link pin shear (M3) | Blade stress, shank root / airfoil root | Runner pushed onto its seat |
|---|---|---|---|---|---|
| Static, 3 legs | 35 N | 249 N | 18 MPa | 16 / 20 MPa | 12 N |
| Landing at 2.5 g (est.) | 87 N | 623 N | 44 MPa | 39 / 49 MPa | 29 N |
| All weight on one leg | 104 N | 747 N | 53 MPa | 47 / 59 MPa | 35 N |

Printed PA-CF is taken at 80 MPa along the span (est.), so the one-leg case has a safety factor of 1.35 before counting the carbon spar. **The blade is the weakest part as a leg.**

**As a rotor** (proof speed 1.15 × 4690 rpm): centrifugal pull 2.42 kN per blade; M5 hinge bolt 62 MPa in double shear; lug bearing 25 MPa on a Ø7 brass bushing (60 MPa est. allowable); shank 17 MPa. Up-stop seating at full thrust: 2.6 N·m from centrifugal force + 3.4 N·m from thrust, both in the seating direction.

**Tripod stability:** inradius 115 mm; with all arms raised the CoM is 421 mm up, so it tips at 15°, or under a 12 N·m overturning moment (a 0.6 kg tool load held 0.6 m out is 3.5 N·m).

## Checks (`trivet_checks.py`)
- **Fold sweep** (36 steps): no collisions. Closest: blade to hub clevis 0.30 mm and blade root to hub plate notch 0.60 mm (print clearances), runner lug to hub 1.5 mm, link to runner sleeve 3.6 mm, blade to blade 39.8 mm. Runner seat gap 34.4 → 0.00 mm.
- **Spin**, rotating against stationary: runner to mast thread 1.0 mm, shaft to mast bore 1.0 mm, everything else ≥ 3 mm.
- **Arms against the surface the blades sweep:**
| Situation | Gap |
|---|---|
| Arms standing at 320 mm while the rotor folds or unfolds | 37 mm (toes 25 mm above the floor) |
| Walking at 300 mm, blades parked at 6° | 44 mm (toes 131 mm above the floor) |
| Flight, tulip pose | 136 mm |
| Quad-mode candle pose | 133 mm |
| On the tripod, arms raised / hanging | 192 / 106 mm |
- **Hand-over stand** (plate 320 mm, same feet): static servo load 0.28 × stall, the same as the 300 mm stand.

## How the robot uses it
1. **Land → tripod:** land on the arms as now; the arms hold the plate at 320 mm; the rotor stops and screws its legs down; the body lowers 25 mm onto the feet; the arms lift off.
2. **Tripod → take-off (simulated, below):** the arms unfurl from rest, the claw-props alone lift the robot off its legs, and the rotor unfolds and spins up in the air. Needs the XL claw-props.
3. **Walking:** blades parked at the thread start.
4. **Direct tripod landing** (arms never touch down) needs the claw-props to hover alone, so only with the XL claw-props.

## Take-off from the tripod on the claw-props (2026-11-12, `tripod4.py`)
Ask (Forest): the robot standing on the tripod and taking off with the other propellers.
Code: `claude/code/tripod4.py` (full-robot MuJoCo bench), `tripod_checks.py` (timing, rotor share, power, clearances), `tripod_video.py`. Video: `cephalo1_tripod_takeoff.mp4` (1920×1080, base case, from the sim states).

**The 6 in claw-props cannot do it.** The robot with the Trivet rotor weighs 10.61 kg (104 N). Eight 6 in claw-props make 101 N with an ideal supply (mid estimate), and 76 N at the 20.8 V a fresh pack sags to at that load. That is 137 % of their ceiling, so the take-off self-check refuses. **With XL claw-props** (+75 g per pod, robot 11.21 kg, 110 N) the claw-props alone need 49 % of their ceiling.

**Sequence (each step ends on a sensed condition):**
| Step | What happens | Time (base) |
|---|---|---|
| 1 Rest | Robot on its three blade-legs. Arm toes rest on the floor (1 mm pre-press), so the arms are not held up by their servos | 0-0.8 s |
| 2 Arms unfurl | Toes lift 70 mm, then each arm unfolds root to tip into the tulip pose, pairs 1+5 → 2+6 → 3+7 → 0+4, 0.3 s apart, 2.0 s swing (≤ 180°/s, 698°/s²). The v7 sideways curl is left out: on the tripod its yaw reaction has only three toes to push on, and the first try turned the robot 54° | 0.8-3.7 s |
| 3 Unload | Claw-props spin up and the collective ramps to 1.04 W over 2.2 s | 3.7-5.6 s |
| 4 Lift-off + climb | Lift-off sensed (toe force < 3 % W for 50 ms; real robot: IMU vertical speed + downward ToF), then a 40 cm minimum-jerk climb | 5.6-7.8 s |
| 5 Rotor unfolds | Motor turns forward 5.6 turns in 2.4 s (encoder position loop); the runner climbs the mast thread and the legs swing up 38° → 6°. Toes 384 mm above the floor when it starts | 7.8-10.2 s |
| 6 Spin-up | Off the thread, the speed loop ramps to 4144 rpm in 2.6 s; centrifugal force seats the blades (6° → 1°); the claw collective hands 46 N to the rotor | 10.2-12.8 s |
| 7 Hover, 8 climb 50 cm, hover | Rotor 45.7 N + claw-props 8.2 N each | 12.8-19.0 s |

**Yaw:** the rotor motor's reaction torque is held by leaning every claw axis tangentially through j7, which tilts the axis 1:1 and moves the hub only 36 mm/rad (FK). Feed-forward is the measured motor torque, plus a heading PID. Lean 4.5° in hover (statics said 5.2°), heading error ≤ 3.7° during spin-up, 0.2° in hover.

**Results:**
| Case | Claw-props for lift-off | Worst servo (rms / rated) | Clutch slip | Tilt | Yaw | Hover: rotor + claw-props | Hover power (claw-props alone) | Min pack V |
|---|---|---|---|---|---|---|---|---|
| Base | 52 % of ceiling | 0.51 × stall, arm unfurl (1.01) | 0.2° | 0.1° | 3.7° | 45.7 N + 8 × 8.2 N | 2.10 kW (2.37) | 22.8 V |
| Pessimistic (claw-props and rotor at 80 %) | 65 % | 0.51 (1.01) | 0.2° | 0.1° | 3.7° | 36.6 N + 8 × 9.3 N | 2.34 kW (2.37) | 22.7 V |
| 60 % charge | 56 % | 0.51 (1.01) | 0.2° | 0.1° | 3.7° | 45.7 N + 8 × 8.2 N | 2.10 kW (2.37) | 20.8 V |
All cases: altitude error ≤ 2.5 cm, no claw-prop saturated. The flap hinges carry 7.0-7.3 N·m standing on the tripod (link 267 N; statics: 6.8 N·m at 10.61 kg) and 2.5 N·m spinning.

**Clearances** (every arm, every frame): blade-swept surface to arms ≥ 97 mm; arm structure ≥ 144 mm above the floor during the unfurl and ≥ 310 mm after it; arms to body ≥ 19 mm.

**Findings:**
- **The motor's limit is phase current, not the 55 A rating.** Hover needs 1.9-2.0 N·m (64-66 A phase, ~39 A from the pack). Spin-up runs at the assumed 80 A phase limit of a VESC-class controller (2.39 N·m). The 55 A in T-Motor's table is battery-side current. A controller below ~70 A phase cannot hold hover rpm.
- **The aero drag torque must act on the air, not through the joint.** Applied as a joint force, it cancelled the motor's reaction in the first run and hid the yaw problem.
- **With XL claw-props the rotor saves 11 % of hover power (2.37 → 2.10 kW), not 38 %.** The 38 % was against the EDF + 6 in props. The XL props are already efficient (5.1 W/N^1.5 against the rotor's 2.9). The rotor's main value is now the tripod and the extra thrust margin.
- **Parked arms should rest their toes on the floor.** Holding the XL pods up in the tulip pose without thrust costs 0.40 × stall at j0 and 0.88-0.92 × rated rms.

**Model limits:** the screw/toggle linkage is rigid (the screw torque is not fed back into the spin joint); blades are seated by a stiff flap servo whose target follows the thread, then a 120-320 rpm centrifugal ramp; no ground effect, no downwash of the claw-props on the rotor; motor phase limit 80 A and the 0.92 drive efficiency are estimates; claw-prop lag 60 ms (est.).

## 8 concepts considered
| # | Concept | Extra actuators | What holds the legs | Verdict |
|---|---|---|---|---|
| T0 | Fixed prop + 3 separate fold-down legs | 1 servo | the legs | rejected: 300 mm legs are dead mass and the prop does nothing on the ground |
| T1 | Collar pushed by 3 servos through a thrust bearing (helicopter swashplate) | 3 servos | servos, ~250 N per link continuously | rejected: holding load |
| T2 | Umbrella runner below the hub | lead screw through a hollow shaft | the screw | rejected: needs a hollow-shaft motor, and the mast ends ~185 mm below the hub, at the floor (hand estimate) |
| T3 | Skewed hinge, blade lands edge-on ("keel legs") | latch | latch | rejected for now: edgewise is ~7× stiffer, but it still needs a latch. Worth revisiting if blade stress is a problem |
| T4 | Legs crossed past vertical, locked by weight | none | weight on a stop | rejected on physics: once the blade's CoM crosses the axis (past 115° here) centrifugal force holds it folded, so it never opens |
| T5 | Spring-folded blades + centrifugal pawls | none | pawls | rejected: stopped blades hang straight down; splaying them needs ~12 N·m springs per blade (hand estimate) |
| T6 | Cone/drum cam runner with roller horns | none (motor screw) | cam dwell | close second: 47-74 MPa contact stress on a printed track (hand estimate) |
| **T7** | **Screw runner + toggle links on a static mast** | **none** | **toggle; loads cancel** | **adopted as the proposal** |

## Bill of materials
- Printed: 3 × `trivet_blade` (PA-CF, flat, suction side up), 3 × `trivet_toe` (TPU), `trivet_runner`, `trivet_mast`, `trivet_cage` (PETG), hub core (PA-CF, part of `trivet_hub`).
- Cut from aluminium: hub plate 2.5 mm + 6 clevis cheeks 4 mm (in `trivet_hub`), 6 × `trivet_link` plates 2.5 mm.
- Bought: T-Motor MN605-S KV320; VESC-class controller + AS5047 encoder; 8 mm steel shaft 230 mm + 8 mm clamping hub; 2 × 688ZZ; 3 × M5 shoulder bolts + Ø7 brass bushings; 6 × M3 shoulder screws; 3 × carbon tube 5×3 × 150 mm; epoxy.

## Open items (ranked)
1. **Full-robot sim:** take-off from the tripod is done in `tripod4.py` (XL claw-props). Still to do: port it into `body4.py` as a `TripodUp` skill, simulate the landing onto the tripod (`TripodDown`: hover on 8 claw-props, stop and fold the rotor in the air, touch down on the legs), and run the rest of the body4 session with the rotor in place of the EDF. Until then this is a proposal.
1b. **Controller sizing:** pick a VESC-class FOC controller with ≥ 80 A phase current and an AS5047 encoder (hover needs ~65 A phase).
2. **Thrust bench:** the 58.6 N is scaled from a carbon 2-blade prop. Measure one printed rotor under a plate-sized disc.
3. **Thread pick-up:** print the mast and runner and test that the thread catches from the 6° droop on every try, and runs off cleanly at the top.
4. **Blade as a leg:** bend-test one blade to the one-leg load (104 N at the toe, 38°). If it is short, use the T3 skewed hinge or a thicker inboard section.
5. **Spin test** behind a shield to the proof speed (2.4 kN per hinge).
6. **In-flight chores:** the hand workspace under the plate (0.18-0.38 m out, 0.16-0.38 m down) crosses the rotor disc. In flight the hands must stay outside r ≈ 0.31 m; on the tripod there is no restriction.
7. **Falls:** the rotor is exposed under the body; `fall4.py` cases need re-running. The lie-down pose rested on the EDF can and needs a new rest.
8. Controller mass and the motor's real dimensions are not in the CAD (est.).

## Run it
`python3 trivet.py` (numbers + STLs, 1 s) → `python3 trivet_checks.py` (20 s) → `python3 trivet_video.py check`, `still <t>`, then `chunk <i> <n>` per core and `join <n>`. Needs `geom.py`, `render.py`, `cephalo4.py`, `viz4.py`.
Tripod take-off: `python3 tripod4.py base|pess|soc60|std` (~1.5 min each; `std` only prints the refused thrust check) → `python3 tripod_checks.py base pess soc60` → `python3 tripod_video.py still <t> base`, `chunk <i> <n> base`, `join <n> base`. Needs `power4.py`, `trivet.py`, `trivet_checks.py`, `cephalo4.py`, `geom.py`, `render.py`, `viz4.py` (meshes + font).
