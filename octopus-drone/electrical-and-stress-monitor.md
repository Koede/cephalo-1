# Electrical and mechanical overload monitor (2026-11-11)

Ask (Forest): monitor the electrical side (currents, voltages) through every chore cycle and collision cycle, and monitor torque, joint stress and the rest alongside it, so every overload shows up.
Code: `claude/code/stress4.py` (monitor + monitored runs), `stress_plot.py` (dashboard), `chores_elec.py` (flight-side load of the chore cycles). Figure: `cephalo1_overload_monitor.png`. Values marked (est.) are estimates.

## Merged: always on (2026-11-12)
Ask (Forest): always monitor this too, merge.

**How it runs**
- `claude/code/monitor4.py` is the monitor; `cephalo4.py` switches it on whenever it is imported. That covers every full-robot MuJoCo sim without changes to the scripts (sim4, body4, fall4, chores4, quad4, flip4, dock4, ...).
- `hop_core` copies run as `python3 monitor4.py run <script>`.
- It only reads the sim. At exit it prints an OVER / LIM / near / ok table and writes `monitor_out/*.json/.npz/.png`.
- How it is wired into setup and the done criteria: `environment-and-conventions.md` (Overload monitor section, Overload check convention).

**Fixes from 2026-11-11 merged in as the design.** The monitor checks the robot with them:
- one XT150 per pack;
- the EDF on an XT150 lead;
- four 12 V bucks, one per adjacent arm pair (15 A peak, 10 A over 1 s, est.);
- per-arm 18 AWG power trunks with taps at j0+j1, j2+j3, j4+j5, j6+j7;
- the STS3250s on their own 5 A leads.

**Newer hardware included**
- 7.4 V rail for the STS3032s (pod fold servos, eyestalks, dock release).
- 5 V logic with 12 camera nodes (25 W, est.).
- Hand connector: Pololu #2811 switch (2 A continuous) and Mill-Max pins (5.2 A derated), with `CEPH_HANDS`.
- Belly unit selectable: `CEPH_BELLY=edf|trivet|scabbard`, with the MN605-S rotor on a 60 A VESC (est.).
- Extra servo actuators in any model (eyes, hand winches, dock servos) are picked up by name.

**New channels:** thrust against the voltage ceiling (props, belly); servo heating (10 s rms against rated torque); spigot-pod coupler bending against a 5 N·m target (est.; the tip bay is not drawn yet).

**Re-check with the merged wiring (XL claw-props, STS3250 j1)**

| Run | OVER | At the limit |
|---|---|---|
| Mission, 2 packs | none | EDF and claw-props at their voltage ceilings in take-off/landing (saturation, not damage); servo stall moments in walk/hits (known); arm 4 j0 heating 1.00 × rated around hover |
| Mission, 1 pack | pack connector 176 A on one XT150 for 7.5 s (1.17×); pack at 35 C | as above |
| Drop 1.0 m and 1.5 m, TPU toe caps | root clutch past its stop (1.27-1.31 × travel for ~0.16 s); heating after the drop (1.06-1.10, servos near stall while settling) | servo stall at impact |

- **Electrically clean on 2 packs.** Worst margins: EDF controller 0.89, 12 V bus peak 0.84 (arms 6+7, radial hit), servo lead 0.80, claw-prop ESC 0.73.
- **Even a 1.0 m drop runs the j0 root clutch past its stop.** This answers the bench question below: more j0 travel or a j1 clutch is needed (open item in `falls-and-recovery.md`).
- **The spigot-pod coupler sees 3.5-3.8 N·m when the feet plant in the walk and 4.5 N·m in the drop.** The tip bay must be drawn for at least 5 N·m.

## What is monitored (every 2 ms)
| Channel | Model | Rating used |
|---|---|---|
| Servo current, each of 64 servos | DC motor fit to the Feetech 12 V datasheets. STS3215: 2.94 N·m at 2.7 A stall, 0.24 A no-load. STS3250: 3.6 A stall (est.). Copper loss + gear power (η 0.55, est.); back-driving returns power | 3 A per servo connector (Molex 5264 class) |
| Arm daisy-chain root | sum of the arm's 8 servos (one 3-pin chain per arm) | 3 A |
| 12 V servo bus | sum of 64 servos; 2 mF bus capacitance; a buck cannot sink current, so regeneration raises the bus voltage | one 15 A buck (as drawn, est.); 12.6 / 14 V |
| Claw-prop ESC | P/V_pack, power4 (XL: 5.1 W·T^1.5) | 45 A |
| EDF | P/V_pack, power4 (JP Hobby fit) | 130 A ESC; XT90 90 A continuous |
| Pack | power4 sag model; **thrust ceilings now follow the loaded voltage** (sim4 kept asking for nominal EDF thrust at 20 V) | 35 C sustained (est.), 3.3 V/cell |
| Servo torque, gear-train load, clutch slip | as sim4 | stall; 3 × stall (est.); clutch travel |
| Joint radial force and bending moment | MuJoCo `cfrc_int` at each joint axis | 6800 C0 0.84 kN; 623 C0 0.22 kN |
| Link bending stress | printed cradle as a 29 × 39 mm PETG tube, 2 mm wall (Z 2770 mm³, est.) | 20 MPa (printed PETG across layers, est.) |

**Runs:**
- **Mission:** the sim4 fixed timeline, from walking through the side and radial 6 m/s hits to landing. Run in the current build (XL claw-props, STS3250 at j1), mid case, with 1 and 2 packs.
- **Collision:** motors cut at 1.5 m. Arms braced in the stand pose, winch soft through the fall, then a soft → firm ramp. Run with hard toes and with TPU toe caps (10 ms contact).
- The drop is a simplified version of the fall4 `cut` case: only the toes touch the floor. Its result agrees with fall4's finding that the root clutches hit their stops.

## Results

**Mission (current build, mid, 1 pack):**

| Phase | Pack | EDF | ESC | 12 V bus | Arm root | Servo / gear | Clutch slip | Joint F / M |
|---|---|---|---|---|---|---|---|---|
| Walk | 6 A | 0 | 0 | 10.8 A | 3.7 A | 1.00 (j6) / 0.59 | 0 | 93 N / 3.4 N·m |
| Take-off | 174 A, 21.8 V | **110 A** | 31.5 A | **24 A** | 5.8 A | 1.00 / 0.34 | 0.01 | 42 N |
| Hover | 159 A | 103 A (falls to ~75 A at 80 %) | 7.7 A | 3.9 A | 0.5 A | 0.13 | 0 | 8 N |
| Side hit | 139 A | 75 A | 8.4 A | 11.5 A | 7.7 A | 1.00 / 0.61 | 0.22 | 39 N / 6.0 N·m |
| Radial hit | 143 A | 75 A | 9.3 A | 15.9 A | **11.7 A** | 1.00 / 0.65 | 0.28 | 37 N / 6.2 N·m |
| Landing | 173 A, 21.25 V | **106 A** | 32.7 A | **24 A** | 6.1 A | 1.00 / 0.36 | 0.06 | 43 N |

- **2 packs:** pack 185 A total (92 A per pack), 23.1 V minimum; everything else is the same.
- **j1 fix confirmed:** the STS3250 at j1 takes the side-hit gear load from 0.98 to 0.61.
- **No regeneration:** copper loss always exceeds the back-driven power, so the bus voltage never rises above 12 V.

**Collision (1.5 m cut, TPU caps):**
- **Total servo bus 53.7 A** at impact: all 64 servos brace at once.
- **Bus during the settle:** 36.8 A peak, 25.5 A mean over the 2.2 s settle, with servos at **0.9 × stall** the whole time.
- **Root (j0) clutch beyond its ±25° stop (1.31 × travel) for 150 ms.** fall4 reported the same: 16 of 56 clutches at their stops.
- **Joint force:** 566 N at the rigid j1 (848 N with hard toes, above the 6800's C0 for 2 ms). Above 623 C0 for 8 ms.
- Gear load 0.59; link stress ≤ 2 MPa.

**Chore cycles, flight side (`chores_elec.py`, documented thrusts):**

| Cycle | Pack | EDF | ESC | Thrust |
|---|---|---|---|---|
| 2-hand chores, 6 in props (as simulated in chores4) | 203 A, 41 C, 21.4 V | 100 A | 16 A | **needs 12.6 N, gets 9.8 N: not flyable** |
| 2-hand chores, XL, 1 pack | 174 A (35 C) | 103 A | 10 A | 12.5 of 27.6 N |
| Quad mode, XL, 2 packs, 100 % | 214 A (107 A/pack) | **110 A** | 24 A | 22.6 of 28 N (matches the 210 A in quad-mode-and-power.md) |
| Quad mode, 60 % / 40 % | 236 / 231 A | 98 / 95 A | **32 A** | short of thrust (known) |

The servo side of chores4 and quad4 is not time-resolved yet: those scripts were not restored this session. `Monitor(S)` plugs into any S4.Sim-based script (`mon.log(t, dt)` after `mj_step`), so they and fall4 can be run under it.

## Overloads found, and the fixes

| # | Overload | Peak / rating | Fix |
|---|---|---|---|
| 1 | **EDF lead and connector** | 110-116 A on XT90 (90 A cont.): 1.22×, ~5 s each take-off/landing; quad mode holds 110 A for the whole minute | XT150 / AS150 on the EDF and pack leads, 10 AWG EDF leads. The 130 A ESC is OK (0.85-0.89). |
| 2 | **Pack, 1 pack** | 174 A = 35 C, at the sustained limit for minutes of hover | Fly 2 packs for anything longer than a hop (92 A per pack, 0.53). Each pack gets its own XT90/XT150 into a distribution board; the board-to-ESC run carries 185-214 A (8 AWG, or split EDF / prop feeds). |
| 3 | **Arm daisy-chain power** | 11.7 A in the radial hit, 3.7 A walking, through one 3 A chain connector (3.9×). ~0.5 V ground shift on a 24 AWG chain also disturbs the half-duplex servo data | Keep the data daisy chain. Add a separate 18 AWG power trunk per arm with taps at j0+j1, j2+j3, j4+j5, j6+j7 (peak per tap 4.6 A). The STS3250s at j0/j1 (3.2 A peak each) get their own tap leads. |
| 4 | **12 V servo supply** | 24 A in take-off/landing, 54 A at fall impact, 36.5 A for 1 s while settling (3.6× a single 15 A buck). A buck in current limit sags the bus and the servos brown out mid-fall | **Four 12 V bucks, one per adjacent arm pair**, each ≥ 15 A peak / 10 A continuous (peak per pair 13.4 A, worst 1 s average 9.2 A), 1000 µF low-ESR per bus. Teensy and IMU on their own 5 V BEC. |
| 5 | **Servos held at 0.9 × stall after a fall** | 2.2 s at 2.8× rated torque (thermal) | Shorten the fall4 settle wait (0.5 s calm, max 3 s) or let the robot sink onto the EDF bumper before GetUp. |
| 6 | **Root (j0) clutch past its stop in a 1.5 m drop** | 1.31 × travel, 150 ms | Already in the falls doc: clutch at j1, more j0 travel, TPU bumper/caps. |
| 7 | **Rigid j1 joint force on impact** | 566 N with TPU caps (0.67 × 6800 C0); 848 N on hard toes (1.01×); above 623 C0 for 8 ms | TPU caps are mandatory. j1 clutch. The root joint bearing needs C0 ≥ 1 kN, and no 623-class bearing may be in the j0/j1 load path. |

**Within rating:**
- Claw-prop ESCs: 0.73 mission, 0.82 quad mode at the ceiling.
- 130 A EDF ESC: 0.85-0.89.
- Gear loads: ≤ 0.65 with the STS3250 at j1.
- Link bending stress: ≤ 0.11.
- Bus overvoltage from regeneration: none.

**Known and unchanged:** servo at stall for single frames in walk swings (j6), hits and landing; clutches take the rest.

## Next
- Restore chores4 / quad4 / fall4 and run them under `Monitor` (servo-side currents during digging and scrubbing; whole-arm floor contact in falls).
- Add the 4-bus split and per-tap ratings to `stress4.LIM` and put the overload bars in the video HUDs (viz4 / body_video).
- Bench: STS3250 stall current at 12 V; measure a chain's voltage drop at 10 A; check that the clutch stops are not reached in a 1 m drop.
