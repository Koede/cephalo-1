# Cephalo-0 co-simulation: real firmware, buses, power stage and plant together

Date 2026-12-06.  Folder `cephalo0/cosim/`.  Run commands: `README.md`.  Every number is tagged: [repo] read from the repository this session, [sim] measured by this harness, [calc] computed here, [assumed] an assumption written in the source or made here, [recall] from memory, [datasheet] / [web] only if a URL is given (none was used).  Nothing tagged [recall], [web] or [assumed] is presented as fact.

## Summary

**Outcome.**  The co-simulation runs and is deterministic (C6 PASS: the same seed gives the same trace hash 34440a4c02c1ec1b in one process and in a second one).  The unchanged Cephalo-0 firmware (flight, two ESC at 10 kHz, two rotor boards, one sensor board) runs as host-built instances at the real tick rates, through byte-level models of the rings, the servo buses, the CAN FD buses, the kill chain and the sensor link, into a dq motor model with an averaged inverter, a pack with BMS, and the MuJoCo plant.  Speed: 3.4 s wall per simulated second without aero and 5.8 s with aero (4 shared cores) [sim]; the ngspice back end alone runs 0.02 sim-s per wall-s, about 14 times slower than the whole world with the Python motor model, so the scenarios use the Python model and ngspice is a reference (X1).

**Biggest problem.  With the shipped firmware Cephalo-0 does not fly in this loop.**  (1) The take-off from the launch cup is aborted 11 ms after CMD_TAKEOFF because the fault matrix lands on `RANGE_LOSS` and `FLOW_LOSS` while the belly range is below the sensor minimum (D4); patch P2 fixes it.  (2) With P2 it lifts off but drifts 2.28 m in 3 s (D14), then the hover does not hold: tilt 18.8 deg, rms position error 5.6 m, and the landing tumbles, so the park never completes (C3 FAIL; C3-8 and C3-9 not met).  (3) Causes found: the sensor board scales the range with a raw accelerometer sample that carries 8 m/s2 of lateral noise in the plant (D6), the horizontal loop grows an oscillation even with clean range (D7, cause open), and one flow count is 1.05 m/s at 1 m height (D8).  The same unstable hover is why nine of the thirteen in-flight fault rows say FAIL.

**What agrees with the physics folder and the design.**  Stand-up lift 44.6 mm against 45.3 mm of S2, feet loads 24.3/1.3/24.4/1.5 N against 24.6/1.1/24.7/1.2 N, crank torque 3.48 against 3.70 N m (C2-3 to C2-5).  The hardware-path faults behave as designed: FAULT_N low turns the ESC outputs off in 0.6 ms and opens the pack in 20.6 ms, CAN bus A open kills both rotors in 21 ms (free fall from hover by policy), a flight-board hang switches the ESC outputs off in 5.6 ms and a 135 C FET reading kills within 21 ms, ring and CAN timing and load are in range (C1, C5).  C5 passes: an ESC task cost of 5.7 to 11.5 us plus jitter and an encoder latency of 100 us do not change the current loop at 200 rpm; the ring tolerates about 200 us of one-way delay and fails at 300 us.  Five of six deploy-phase faults (dead servos, stuck bolt, ring cut) end in HOLD_FAULT with a logged reason.

**Disagreements.**  16 rows (section 5).  The firmware-side ones that need a decision: the 11 A budget serialises the arm swings so the stand-up tilts 16 deg and slips 145 mm instead of 1.8 deg and under 30 mm (D1); the leg end angles of the sequence table are never reached (D2); the lock-sense hardware is not defined (D3); the open-loop climb has no limit (D5); the self test does not cover the sensor board (D9).  Two small patches are in `patches/` (P2 used in C3 and C4, P3 built and not run in a scenario); `firmware/` was not edited.

**Verdicts.**  C1 FAIL (only C1-8, a criterion that is ill-posed; kept as written), C2 FAIL (C2-2, C2-6, C2-7, C2-10, C2-11), C3 FAIL, C4 9 PASS and 10 FAIL of 19 cases, C5 PASS, C6 PASS, X1 FAIL (bus voltage agrees within 0.06 V; the motor torque agrees to 0.044 N m rms, 14 % of its peak against the 10 % criterion, only after an angle offset of 118 electrical degrees whose origin is not known, D16).

**Not done or not proven** (section 8): a blocked servo (stall current), link loss, `range_dead`, a repeat of the C3 flight with patch P3, the cause of D7, the real flow resolution, real MCU timing, and the physical layer of the rings.  Everything tagged [assumed] is a stand-in, not a measurement.


## 1  Architecture

The harness runs the shipped firmware C source, unchanged, as six host-built instances (frozen copy in `snap/firmware`, host HAL `hal_host.c`, harness API `csrc/cosim_api.c`, one shared library per role): flight (G474), ESC A and ESC B (G431, 10 kHz FOC), rotor board A and B (G071, ring address 33 and 34), sensor board (G031).  Each instance has its own memory block and is stepped by the world.  The firmware sees only the HAL: bytes, frames, GPIO levels, ADC codes, timer registers.  The harness fills and drains the HAL; no firmware variable is written by the harness.

Time base [sim, `cs/world.py`]:

| tick | what runs |
|---|---|
| 50 us | flight, both rotor boards and the sensor board MCU; every byte and frame model (ring, servo bus, CAN FD, sensor link, kill chain) |
| 100 us | both ESC firmware loops (the 10 kHz current loop), computed twice per 200 us superstep; the new duty takes effect 50 us after the ADC sample (the timer update), plus the execution time of the FOC task when C5 sets one |
| 200 us | one superstep = one MuJoCo physics step; the mean motor torque of the two ESC windows drives the rotor hinge; pack, servo supplies and park pins are updated |
| 0.5 ms | IMU sample from the plant (the plant's 2 kHz clock), 1 kHz to the flight board over the sensor link |
| 1 ms | plant servos and aero (inside the plant) |

Signal flow:

    firmware flight --UART ring A/B (RS-485, CRC-16, DE)--> rotor boards --Feetech bus--> servo register files --> plant servo goal, speed, torque limit
    firmware flight --CAN FD A/B--> ESC firmware --TIM1 CCR words--> averaged inverter (duty x Vbus) --> PM motor (dq) --> torque on the MuJoCo rotor hinge
    plant truth --> IMU (flight and sensor board), range, flow (counts), battery monitor, ADC codes (currents with offset and noise, bus voltage, NTC), encoder angle (14 bit per electrical turn)
    pack (8S, BMS, ESC bus) <-- branch currents of both ESC + servos + logic;   FAULT_N / ESTOP_OK / ARMSW_OK as levels --> TIM1 break --> bridge off

What is never done: no script rotates a CAD part or sets a joint angle.  The servo goals come from the firmware's own packets through the bus model; the plant servo (STS3215, STS3250, SCS0009 models of the physics folder) pushes through its transmission against the load.  The plant's own ESC model is bypassed: the rotor torque comes from the firmware PWM through the motor model.

Determinism: no wall-clock input anywhere; sensor noise and ADC offsets come from seeded generators; the trace hash covers the float32 trace and the time-stamped bytes of every bus (C6).

### 1.1  Fork-based checkpoints

`scen/cp_server.py` builds a world to a stage once (armed, deployed, or hovering at 0.9 m belly height) and forks one child per experiment.  Every C4 fault case therefore starts from the identical state and costs only its own seconds.

## 2  Fidelity table

"byte-exact" = the firmware's real bytes or register values cross the model, with the timing of the real link where the 50 us tick allows; "modelled" = a physical model with stated simplifications; "stubbed" = a value-level stand-in or a made-up definition.

| item | fidelity | what is and is not in it |
|---|---|---|
| firmware (6 instances) | byte-exact source | the shipped C, `-O2 -ffp-contract=off`, host build.  Not the STM32 object code: no flash wait states, no interrupt latency, no cache.  The instruction cost is added as delay in C5 |
| ring A / B (RS-485 through the slip rings) | byte-exact, modelled timing | 0x7E frames with CRC-16/CCITT-FALSE and sequence numbers as the firmware sends them; 10 us per byte at 1 Mbit/s 8N1 [repo]; bytes are time-stamped at release inside the 50 us tick and delivered rounded up to the next 50 us tick; BER (flip or drop), cut windows, one-way propagation delay, two drivers on the line = collision.  DE switching is the firmware's GPIO; turnaround is the firmware's own.  No analogue ring (reflection, common mode) |
| servo bus (Feetech STS / SCS) | byte-exact, modelled timing | the firmware's real PING / READ / WRITE / SYNC WRITE packets are parsed; checksum, error byte, return delay (a model parameter [assumed]), no reply from an unpowered servo, register files map onto the plant servo (goal, speed, acceleration, torque limit, enable, position, speed, load, voltage, temperature).  SCS big-endian registers.  The servo's own firmware (its internal PID, stall protection, overload shut-off) is the plant's `Servo` class, not Feetech code |
| CAN FD A / B | frame level | frame length from the bit counts (1 Mbit/s nominal, 4 Mbit/s data), arbitration by identifier, BER, error frame and retransmission, TEC and bus-off, bus load.  No bit timing, no transceiver |
| FAULT_N, ESTOP_OK, ARMSW_OK, DFETOFF, external watchdog | modelled levels | levels with pull-down, delays, flight-board-dead = pull-down wins; TIM1 break switches the bridges off at the next window (up to 100 us; the real break is hardware, 1 clock).  DFETOFF after 20 ms of FAULT_N low [assumed] |
| sensor link (sensor board to flight) | byte-exact | UART frames with CRC at 1 kHz |
| IMU of the flight board, baro, battery monitor (I2C), GPIO of the flight board | stubbed at the HAL value level | the HAL returns the sample set by the harness; no SPI or I2C bytes.  The IMU sample is the plant's own noisy reading |
| range (ToF) and optical flow | register-level device models, modelled signals | the ToF and the flow sensor are register models in the host HAL (model id, status, data ready, motion burst), read by the real sensor-board firmware over its own I2C and SPI calls; the harness gives the plant range (4 mm noise, one sample delay [repo plant]) in mm and the flow as integer counts from true velocity, height and gyro at 0.0209 rad per count [repo] with the residual carried over; the sensor board itself applies its minimum range of 20 mm and its tilt compensation; the plant makes the flow valid only for belly heights above 0.10 m [repo plant] |
| ADC (ESC) | modelled | 12 bit, 0.0403 A per code, per-channel offset and noise [assumed], sampled at the start of each 100 us window; bus voltage 0.0089 V per code; NTC divider codes [repo], winding and FET temperature from a two-node thermal model [assumed R and C] |
| encoder | modelled | 14 bit per electrical turn, read `enc_latency_us` before the ADC sample (10 us [assumed], swept to 100 us in C5) |
| motor | modelled | star PM machine in dq, sine EMF, R 0.0425 ohm, L 60 uH, Ke 0.0525 V s/rad, 14 pole pairs [repo `body_spec.json`; R and L assumed there].  No cogging, saturation, iron loss, temperature drift of R and Ke |
| inverter | modelled (averaged) | duty x Vbus per phase with the half-period update delay and the dead-time voltage error (0.5 us [assumed], 20 kHz).  No switching ripple, no shoot-through, no diode recovery |
| pack, BMS, ESC bus | modelled, reduced | 8S, OCV table, R0 plus one RC pair per cell (3.5 + 1.5 mohm per cell [assumed], 1500 F, 2.7 Ah), BMS UV trip 22.4 V for 0.1 s [assumed], OC trip 90 A for 50 ms [assumed].  Quasi-static bus: the harness inductance and the bus capacitors form a 14 kHz LC that this model does not have (X1 compares with the circuit) |
| 12 V and 6 V rails, eFuses, ring feeds | stubbed | 12 V rail = pack voltage minus 1 V, clamped to 12 V; rotor board VIN = pack minus 0.25 x 0.06 ohm x pack current; servo current drawn from the plant servo model and converted by fixed buck efficiencies (0.88, 0.85 [assumed]); no eFuse trip, no buck start-up, no brown-out of a buck |
| brown-out | modelled | an ESC with bus below 8 V (logic rail) is reset for 15 ms (re-init keeps flash); the flight IWDG (100 ms [assumed in the HAL]) resets the flight firmware |
| lock-sense inputs (6 bits per rotor board) | stubbed definition | the firmware reads stow / prop / leg pose bits; the repo proposes one switch per bolt and does not define the pose bits.  The harness derives the bits from the plant bolt positions plus joint angles with tolerances (section 5, D3).  This is an invented definition |
| radio, command link | not modelled | operator commands are injected as firmware events at stated times.  Radio loss and link loss are therefore not tested |
| servo power-up state | stubbed | servos start torque-enabled holding the position they are in; the real power-up torque state of the Feetech servos is [recall] "off" and is not modelled (disagreement D10) |
| MuJoCo plant | the physics folder's plant, snapshot | rev5 arms, 18 deg incidence [assumed there], aero model of the physics folder, launch cup.  One extra method `phys(tau)` takes the rotor torque from outside |

## 3  Scenarios and verdicts

Command scripts and pass criteria are written at the top of each scenario file before the run (`scen/c1_boot.py` ... `scen/c6_repro.py`, `scen/c4_*.py`, `scen/x1_circuit.py`).  A verdict is PASS only if every non-informational criterion passes.

| scenario | command script (operator events only, everything else is the firmware's own sequencing) | firmware build |
|---|---|---|
| C1 | power on, CMD_ARM at 3.5 s, CMD_DISARM at 8.0 s, end 9.0 s | frozen snapshot |
| C2 | CMD_ARM 1.5 s, CMD_LEGS 2.0 s (stand-up by the sequencer through the servo buses), CMD_STOW 8 s after LEGS (sit-down), 5.26 kg, floor friction 0.6 | frozen snapshot |
| C3 | CMD_ARM 1.5 s, CMD_PROP 2.0 s, CMD_TAKEOFF 1 s after PROP_READY, tap (+0.15 m/s, body rates -0.4, 0.6, 0 rad/s) 10 s after the 0.9 m belly height, draught 0.3 m/s after 20 s, CMD_LAND after 28 s, CMD_STOW 2 s after the park; launch cup, SoC 0.90, seed 1 | snapshot + patch P2 |
| C4 in flight | one fault injected into a hovering machine at the checkpoint (nominal take-off to 0.9 m belly height), 12 s observation; cases listed in section 4.4 | snapshot + patch P2 |
| C4 deploy | one fault injected at CMD_PROP or 3 s later, during the propeller deploy, from an armed machine at rest (six cases run, see section 4.4) | snapshot + patch P2 |
| C5 | seven ESC variants of the deploy spool-up 0 to 200 rpm; ring one-way delays of 1, 50, 100, 150, 200 us during the leg deploy, and 250, 300, 400 us added afterwards (labelled extra) | frozen snapshot |
| C6 | seed 1 twice in one process, seed 1 in a second process, seed 2; 8 s of stand-up each | frozen snapshot |
| X1 | the duty words and rotor angles of 12.0 to 12.2 s at 200 rpm are replayed into the ngspice power train of `electronics/design/sims/plant.py` | frozen snapshot |

Defects of this harness found while running the scenarios, all fixed before the numbers below, listed so that nobody trusts an older trace:

- the sensor board's flow sensor and ToF did not exist when its firmware probed them at boot, so no range or flow ever reached the flight board (found through C3; C1-11 now checks it);
- the pack voltage formula (8 times too much sag), the winding NTC never updated, and a trace hash that did not depend on the seed;
- the lock-sense bits (section 2) and the leg end angles (D2) were first set from the tables of the documents and then from the measured plant stops.

Figures (PNG, `figs/`, made by `python3 scen/plots.py c2 c4` and `plots.c3("C3_cycle_p2")`): `figs/C2_standup.png` (lift, tilt, feet loads, servo torque and FSM bands of the stand-up and sit-down), `figs/C3_cycle_p2.png` (belly height, tilt, rotor speed, bus voltage and current, FSM bands of the full cycle), `figs/C4_faults.png` (table of the fault cases: faults seen, FSM history, impact).


## 4  Results

| scenario | verdict | gated criteria | file |
|---|---|---|---|
| C1 boot, self test, arm, ball-mode buses | FAIL | 9 of 10 gated criteria pass | `traces/C1_boot.json` |
| C2 stand-up and sit-down through the servo bus | FAIL | 6 of 11 gated criteria pass | `traces/C2_standup.json` |
| C3 full cycle (firmware + patch P2) | FAIL | 3 of 11 gated criteria pass | `traces/C3_cycle_p2.json` |
| C5 execution delay, jitter, link latency | PASS | 5 of 5 gated criteria pass | `traces/C5_timing.json` |
| C6 reproducibility and speed | PASS | 3 of 3 gated criteria pass | `traces/C6_repro.json` |
| X1 circuit-level replay and speed of both back ends | FAIL | 1 of 2 gated criteria pass | `traces/X1_circuit.json` |
| C4 faults, 19 cases run | 9 PASS, 10 FAIL | see section 4.4 | `traces/C4_*.json` |

### 4.1  C1 boot

Verdict FAIL, wall 30 s.

| id | criterion | value | verdict | detail |
|---|---|---|---|---|
| C1-1 | self test all required bits, DISARMED before 3.0 s | 0.3088 | pass | selftest bits 0xfef |
| C1-2 | CMD_ARM -> BALL < 0.5 s, FAULT_N high, ESCs armed, bridges off | 0.0002 | pass | ESC ['COAST', 'COAST'] armed [1.0, 1.0] pwm_en [0, 0] FAULT_N 1 |
| C1-3 | ring: all answered, no retry, no bad CRC, first byte < 400 us, load < 20 % | 110 | pass | [(407, 407, 110.0, 550.0, 0.024, 0.0, 0.0), (407, 407, 110.0, 550.0, 0.024, 0.0, 0.0)] |
| C1-4 | CAN: no bus-off, no overflow, latency < 500 us, load < 25 %, 500 Hz +-2 % | 500 | pass | [([4051, 4049], 0.069, 100.0), ([4051, 4049], 0.069, 100.0)] |
| C1-5 | servo buses: no bad checksum, all answered, load < 80 % | 0.1249 | pass | {'(0, 0)': (4599, 4599, 0.12), '(0, 1)': (4599, 4599, 0.12), '(1, 0)': (4599, 4599, 0.12), '(1, 1)': (4599, 4599, 0.12), 'steer': (810, 810, 0.04)} |
| C1-6 | stow lock bit of 4 arms seen by flight | [9, 9] | pass | lock bits [9, 9], flight arms_at 1.0 |
| C1-7 | sensor link 1 kHz +-2 %, no bad CRC, IMU ok | 1000 | pass | 8099 frames, bad 0, imu_ok 1.0 |
| C1-8 | flight control loop gap < 1.2 ms in BALL | 2000 | FAIL | max gap 2000.0 us, n_ctrl 0.0 |
| C1-8b | (ADDED after the result) control task gap at most 2.1 ms: the task period is 2 ms, so C1-8 at 1.2 ms was ill-posed (info) | 2000 | info | max gap 2000.0 us against the 2 ms task period; recorded as a separate labelled line, C1-8 keeps its original verdict |
| C1-9 | DISARM -> DISARMED < 0.2 s, FAULT_N low | 0.0002 | pass | ESC ['INIT', 'INIT'], FAULT_N 0 |
| C1-10 | idle current < 1.0 A (info), pack 31.0 to 33.6 V | 1.466 | info | I 1.466 A, V 32.75 V |
| C1-11 | sensor board found IMU, flow sensor and ToF at boot (flags 15), flow and ToF samples taken (ADDED after the first run, see changed) | 15 | pass | sensor board flags 15 (1 IMU, 2 flow, 4 ToF, 8 stream), n_flow 435, n_flow_bad 0, n_tof 137, n_tof_bad 137 |

Criteria and definitions changed after a result was seen (each is a separate labelled line, none turned a FAIL into a PASS):
- C1-8 (gap < 1.2 ms) was written against a 2 ms task period and cannot pass; the verdict FAIL stays.  C1-8b (info only, gap <= 2.1 ms) added after the result.
- C1-11 added after the first run: in the first runs the sensor board never found its flow sensor and ToF at boot (the harness created the devices after the firmware init), so no range or flow ever reached the flight board; found in C3 debugging, fixed in csrc/cosim_api.c

### 4.2  C2 stand-up and sit-down

Verdict FAIL, wall 106 s.

| id | criterion | value | verdict | detail |
|---|---|---|---|---|
| C2-1 | FSM reaches LEGS within 40 s, no fault | 12.71 | pass | state LEGS, seq fail NONE step 0 |
| C2-2 | belly lift >= 50 mm (S2 P1) | 44.57 | FAIL | S2 reference 45.3 |
| C2-3 | lift within 3 mm of S2 45.3 mm | 44.57 | pass | delta -0.73 mm |
| C2-4 | feet carry >= 90 % of weight and each within 3 N of S2 | 51.6 | pass | feet [24.3, 1.3, 24.4, 1.5] weight 51.6 |
| C2-5 | crank torque peak < 3.92 N m and within 0.4 of 3.70 | 3.478 | pass | {0: 0.41, 1: 0.37, 2: 3.48, 3: 0.43} |
| C2-6 | tilt during rise < 8 deg (S2 P3) | 16.1 | FAIL | S2 1.8 deg |
| C2-7 | foot slip < 30 mm (S2 P4) | 145.6 | FAIL | {0: 121.5, 1: 7.0, 2: 145.6, 3: 12.4} |
| C2-8 | unpowered sag < 2 mm in 3 s (S2 P5) | -0.3099 | pass | servos still enabled: 0 of 8 |
| C2-9 | coupler pin load < 2.1 kN (S2 P6) | 658.6 | pass |  |
| C2-10 | sit-down: BALL < 40 s, arms within 0.5 deg, stow bits, touch-down < 0.3 m/s | 12.47 | FAIL | state BALL, swing [-0.83, -0.14, -0.89, -0.14], lock [9, 9], peak down speed -0.049 m/s, belly -0.0 mm |
| C2-11 | servo buses clean, no busy denial, no servo fault | 6 | FAIL | bad 0, unanswered 0, move_denied 6, fault_active 0 |

### 4.3  C3 full cycle

Verdict FAIL, wall 923 s.

| id | criterion | value | verdict | detail |
|---|---|---|---|---|
| C3-1 | deploy to PROP_READY < 60 s, pins out, prop lock bits | 12.92 | pass | state PROP_READY, lock bits [18, 18], pin_in (False, False) (False = pin out), faults 0 |
| C3-2 | take-off: belly > 0.9 m within 25 s of CMD_TAKEOFF | 14.17 | pass | state PROP_FLY, belly 0.90 m after 14.2 s |
| C3-3 | lift tilt < 12 deg, drift < 0.5 m in 3 s | 8.8 | FAIL | lift-off at 6.8 s after CMD_TAKEOFF, drift 2.28 m |
| C3-4 | hover 10 s: rms < 0.15 m, tilt < 6, stage < 80 %, torque < 3.6, bus < 80 A | 5.617 | FAIL | rms 5.617 m, tilt 18.8, stage 88 %, torque 3.57, bus 55.5 A, z 1.14 |
| C3-5 | tap: tilt < 15, back within 0.1 m in 8 s | 81.77 | FAIL | peak tilt 81.8, back within 0.1 m at None, excursion 9.76 m |
| C3-6 | draught 0.3: tilt < 20, excursion < 1.5, stage < 90 % | 15.46 | FAIL | tilt 15.5, excursion 2.78 m, stage 0 % |
| C3-7 | landing: v < 0.5, tilt < 10, slide < 0.3, foot < 20 N | None | FAIL | no touch-down detected |
| C3-8 | spin-down and park: PROP_READY < 60 s, stopped, pins in | 62 | FAIL | state PARK, pins in (True, False), w 0.16 0.22 |
| C3-9 | retract: BALL < 60 s, arms within 0.5 deg, stow bits | None | FAIL | not parked: state PARK |
| C3-10 | pack > 27 V, no BMS trip, no board reset | 30.11 | pass | Vmin 30.11 V, Imax 59.9 A, SoC end 0.770, ESC resets [0, 0], energy 8.94 Wh |
| C3-11 | no unlisted fault, control loop 500 Hz +-2 %, gap < 4 ms | 500 | FAIL | rate 500.0 Hz, max gap 2000.0 us, fault masks [['TILT'], ['LOCK_MISMATCH'], ['TILT', 'LOCK_MISMATCH']] |
| C3-12 | hover rpm within 10 % of S3 (info) | 1626 | info | A 1626 B 1874 rpm |

Notes:
- [  14.92] phase deploy: ok after 12.92 s, state PROP_READY, z -16 mm, pack 32.73 V 1.7 A, seq fail NONE, wall 105 s
- [  23.92] phase spool: ok after 8.00 s, state PROP_FLY, z 13 mm, pack 31.65 V 35.1 A, seq fail NONE, wall 171 s
- [  30.09] phase lift: ok after 6.17 s, state PROP_FLY, z 900 mm, pack 30.78 V 56.5 A, seq fail NONE, wall 205 s
- [  98.09] phase land->spindown: TIMEOUT after 40.00 s, state PARK, wall 575 s
- [ 158.09] phase park: TIMEOUT after 60.00 s, state PARK, z -60 mm, pack 31.91 V 1.4 A, seq fail NONE, wall 911 s

### 4.4  C4 fault cases

Every in-flight case starts from the same forked checkpoint (nominal take-off to 0.9 m belly height, firmware + patch P2, t = 30.09 s).  The deploy-phase cases (winch_dead, crank_dead, sel_dead, no_latch, servo_silent, ring_cut_deploy) start from the armed checkpoint (BALL mode, t = 2.0 s, firmware + P2) and give CMD_PROP after the injection; their columns 1, 2, 3 mean stop in HOLD_FAULT, sequencer logs the failure, rotors stopped and servo safe; their times are seconds after CMD_PROP and their "FSM history" column is empty (the verdict text is in the details).  Times are seconds after the injection.  Criteria 1 detect, 2 react, 3 outcome, 4 hardware (text at the top of `scen/c4_hover_fault.py` and `scen/c4_deploy_fault.py`).

| case | verdict | 1 detect | 2 react | 3 outcome | 4 hw | faults seen (s) | FSM history | impact |
|---|---|---|---|---|---|---|---|---|
| batt_27V | FAIL | pass | pass | FAIL | pass | BATT_WARN 0.06, BATT_CRIT 0.54, TILT 3.88, LOCK_MISMATCH 5.13 | PROP_FLY 0.00 > PROP_LAND 0.06 > SPINDOWN 3.70 > PARK 4.95 | - |
| bms_uv_trip | FAIL | FAIL | pass | FAIL | pass | BATT_WARN 0.04, BATT_CRIT 0.12, RANGE_LOSS 1.32, FLOW_LOSS 1.32, TILT 2.12, LOCK_MISMATCH 3.21 | PROP_FLY 0.00 > PROP_LAND 0.04 > SPINDOWN 1.54 > PARK 2.90 | - |
| can_A_drop | PASS | pass | pass | pass | pass | ESC_LINK 0.02, BATT_WARN 0.06, BATT_CRIT 0.08, LOCK_MISMATCH 0.63 | PROP_FLY 0.00 > KILLED 0.02 | - |
| crank_dead | PASS | pass | pass | pass | - | none | DEPLOY_PROP 0.00 | - |
| faultn_estop | PASS | pass | pass | pass | pass | KILL_LINE 0.01, BATT_WARN 0.04, BATT_CRIT 0.06, LOCK_MISMATCH 0.61 | PROP_FLY 0.00 > KILLED 0.01 | - |
| imu_fail | FAIL | pass | pass | FAIL | pass | IMU_FAIL 0.01, TILT 3.68, LOCK_MISMATCH 5.51 | PROP_FLY 0.00 > PROP_LAND 0.01 > SPINDOWN 3.67 > PARK 5.09 | - |
| no_latch | PASS | pass | pass | pass | - | none | DEPLOY_PROP 0.00 | - |
| none | FAIL | pass | pass | FAIL | pass | none | PROP_FLY 0.00 | - |
| ntc_fet_125 | FAIL | FAIL | FAIL | pass | pass | LOCK_MISMATCH 2.55, TILT 2.82 | PROP_FLY 0.00 > PROP_LAND 2.55 > SPINDOWN 2.81 > PARK 4.18 | - |
| ntc_fet_135 | PASS | pass | pass | pass | pass | ESC_FAULT 0.02, BATT_WARN 0.06, BATT_CRIT 0.08, LOCK_MISMATCH 0.61 | PROP_FLY 0.00 > KILLED 0.02 | - |
| ring_A_cut | FAIL | pass | pass | FAIL | pass | RING_LINK 0.10, TILT 4.07, LOCK_MISMATCH 4.93 | PROP_FLY 0.00 > PROP_LAND 0.10 > SPINDOWN 3.90 > PARK 4.86 | - |
| ring_ber1e-3 | FAIL | pass | pass | FAIL | pass | none | PROP_FLY 0.00 | - |
| ring_ber1e-4 | FAIL | pass | pass | FAIL | pass | none | PROP_FLY 0.00 | - |
| ring_cut_100ms | FAIL | FAIL | FAIL | FAIL | pass | RING_LINK 0.10, TILT 4.07, LOCK_MISMATCH 5.29 | PROP_FLY 0.00 > PROP_LAND 0.10 > SPINDOWN 3.90 > PARK 5.04 | - |
| ring_cut_deploy | PASS | pass | pass | pass | - | none | DEPLOY_PROP 0.00 | - |
| sel_dead | PASS | pass | pass | pass | - | none | DEPLOY_PROP 0.00 | - |
| servo_silent | FAIL | pass | FAIL | pass | - | none | DEPLOY_PROP 0.00 | - |
| watchdog | PASS | pass | pass | pass | pass | WDG_RESET 0.12, LOCK_MISMATCH 0.45 | PROP_FLY 0.00 > BOOT 0.11 > KILLED 0.12 | - |
| winch_dead | PASS | pass | pass | pass | - | none | DEPLOY_PROP 0.00 | - |

Details per case:

- batt_27V: [1] fault bits seen {'BATT_WARN': 0.060600000000000875, 'BATT_CRIT': 0.5406000000000013, 'TILT': 3.8805999999999976, 'LOCK_MISMATCH': 5.130599999999998} / [2] state history [(0.0, 'PROP_FLY'), (0.061, 'PROP_LAND'), (3.701, 'SPINDOWN'), (4.951, 'PARK')] / [3] touch-down None / [4] first ESC output disable at 8.588599999999996 s after injection, FAULT_N low at None, pack open at None
- bms_uv_trip: [1] pack opened at None s (UV delay 0.1 s) / [2] ESC resets [0, 0], flight reset 0 / [3] free fall: impact None, tilt max 180, vz min -2.52 / [4] 
- can_A_drop: [1] fault bits seen {'ESC_LINK': 0.020599999999998175, 'BATT_WARN': 0.060600000000000875, 'BATT_CRIT': 0.08060000000000045, 'LOCK_MISMATCH': 0.6306000000000012} / [2] state history [(0.0, 'PROP_FLY'), (0.021, 'KILLED')] / [3] no gate; impact None, tilt max 7, z min -0.06 / [4] first ESC output disable at 0.018599999999999284 s after injection, FAULT_N low at 0.020599999999998175, pack open at 0.0406000000000013
- crank_dead: [1] final HOLD_FAULT after 4.3 s; state history [(0.0, 'DEPLOY_PROP')] / [2] sequencer failure DEAD; sequence [(0.0009999999999998899, 1, 'NONE', 0), (4.329, 3, 'DEAD', 5)] / [3] omega max 0.0 rad/s, resets [0, 0] / 0, servo current max 0.02 A, servo temp max 25.0 C
- faultn_estop: [1] fault bits seen {'KILL_LINE': 0.010600000000000165, 'BATT_WARN': 0.0406000000000013, 'BATT_CRIT': 0.060600000000000875, 'LOCK_MISMATCH': 0.610599999999998} / [2] state history [(0.0, 'PROP_FLY'), (0.011, 'KILLED')] / [3] no gate; impact None, tilt max 6, z min -0.06 / [4] first ESC output disable at 0.0005999999999986017 s after injection, FAULT_N low at 0.0005999999999986017, pack open at 0.020599999999998175
- imu_fail: [1] fault bits seen {'IMU_FAIL': 0.010600000000000165, 'TILT': 3.680600000000002, 'LOCK_MISMATCH': 5.5106} / [2] state history [(0.0, 'PROP_FLY'), (0.011, 'PROP_LAND'), (3.671, 'SPINDOWN'), (5.091, 'PARK')] / [3] touch-down None / [4] first ESC output disable at None s after injection, FAULT_N low at None, pack open at None
- no_latch: [1] final HOLD_FAULT after 0.9 s; state history [(0.0, 'DEPLOY_PROP')] / [2] sequencer failure LOCK; sequence [(0.0009999999999998899, 1, 'NONE', 0), (0.8889999999999998, 3, 'LOCK', 0)] / [3] omega max 0.0 rad/s, resets [0, 0] / 0, servo current max 0.00 A, servo temp max 0.0 C
- none: [1] fault bits seen {} / [2] state history [(0.0, 'PROP_FLY')] / [3] tilt max 24.1, z deviation 0.39 m / [4] first ESC output disable at None s after injection, FAULT_N low at None, pack open at None
- ntc_fet_125: [1] fault bits seen {'LOCK_MISMATCH': 2.5505999999999993, 'TILT': 2.8206000000000024} / [2] state history [(0.0, 'PROP_FLY'), (2.551, 'PROP_LAND'), (2.811, 'SPINDOWN'), (4.181, 'PARK')] / [3] no gate; impact None, tilt max 135, z min -0.06 / [4] first ESC output disable at None s after injection, FAULT_N low at None, pack open at None
- ntc_fet_135: [1] fault bits seen {'ESC_FAULT': 0.020599999999998175, 'BATT_WARN': 0.060600000000000875, 'BATT_CRIT': 0.08060000000000045, 'LOCK_MISMATCH': 0.610599999999998} / [2] state history [(0.0, 'PROP_FLY'), (0.021, 'KILLED')] / [3] no gate; impact None, tilt max 14, z min -0.06 / [4] first ESC output disable at 0.0146000000000015 s after injection, FAULT_N low at 0.020599999999998175, pack open at 0.0406000000000013
- ring_A_cut: [1] fault bits seen {'RING_LINK': 0.10060000000000002, 'TILT': 4.070600000000002, 'LOCK_MISMATCH': 4.930600000000002} / [2] state history [(0.0, 'PROP_FLY'), (0.101, 'PROP_LAND'), (3.901, 'SPINDOWN'), (4.861, 'PARK')] / [3] touch-down None / [4] first ESC output disable at None s after injection, FAULT_N low at None, pack open at None
- ring_ber1e-3: [1] fault bits seen {} / [2] state history [(0.0, 'PROP_FLY')] / [3] tilt max 24.1, z deviation 0.39 m / [4] first ESC output disable at None s after injection, FAULT_N low at None, pack open at None
- ring_ber1e-4: [1] fault bits seen {} / [2] state history [(0.0, 'PROP_FLY')] / [3] tilt max 24.1, z deviation 0.39 m / [4] first ESC output disable at None s after injection, FAULT_N low at None, pack open at None
- ring_cut_100ms: [1] fault bits seen {'RING_LINK': 0.10060000000000002, 'TILT': 4.070600000000002, 'LOCK_MISMATCH': 5.290600000000001} / [2] state history [(0.0, 'PROP_FLY'), (0.101, 'PROP_LAND'), (3.901, 'SPINDOWN'), (5.041, 'PARK')] / [3] tilt max 88.4, z deviation 0.96 m / [4] first ESC output disable at None s after injection, FAULT_N low at None, pack open at None
- ring_cut_deploy: [1] final HOLD_FAULT after 3.1 s; state history [(0.0, 'DEPLOY_PROP')] / [2] sequencer failure LINK; sequence [(0.0009999999999998899, 1, 'NONE', 0), (3.0999999999999996, 3, 'LINK', 2)] / [3] omega max 0.0 rad/s, resets [0, 0] / 0, servo current max 0.00 A, servo temp max 0.0 C
- sel_dead: [1] final HOLD_FAULT after 0.3 s; state history [(0.0, 'DEPLOY_PROP')] / [2] sequencer failure DEAD; sequence [(0.0009999999999998899, 1, 'NONE', 0), (0.3009999999999997, 3, 'DEAD', 0)] / [3] omega max 0.0 rad/s, resets [0, 0] / 0, servo current max 0.02 A, servo temp max 25.0 C
- servo_silent: [1] final HOLD_FAULT after 3.3 s; state history [(0.0, 'DEPLOY_PROP')] / [2] sequencer failure NONE; sequence [(0.0009999999999998899, 1, 'NONE', 0)] / [3] omega max 0.0 rad/s, resets [0, 0] / 0, servo current max 0.00 A, servo temp max 0.0 C
- watchdog: [1] fault bits seen {'WDG_RESET': 0.11659999999999826, 'LOCK_MISMATCH': 0.4455999999999989} / [2] state history [(0.0, 'PROP_FLY'), (0.109, 'BOOT'), (0.117, 'KILLED')] / [3] no gate; impact None, tilt max 12, z min -0.06 / [4] first ESC output disable at 0.00560000000000116 s after injection, FAULT_N low at 0.00560000000000116, pack open at 0.025600000000000733
- winch_dead: [1] final HOLD_FAULT after 16.0 s; state history [(0.0, 'DEPLOY_PROP')] / [2] sequencer failure DEAD; sequence [(0.0009999999999998899, 1, 'NONE', 0), (15.959, 3, 'DEAD', 13)] / [3] omega max 0.0 rad/s, resets [0, 0] / 0, servo current max 0.02 A, servo temp max 25.0 C


### 4.5  C5 timing

Verdict PASS, wall 302 s.

| id | criterion | value | verdict | detail |
|---|---|---|---|---|
| C5-1 | real cost CPI 2: loop unchanged | 1.518 | pass | A1: iq ripple 1.518 A (A0 1.504), rpm 199.9/199.8, faults [0, 0], state DEPLOY_PROP |
| C5-2 | CPI 4: loop unchanged | 1.505 | pass | A2: iq ripple 1.505 A (A0 1.504), rpm 199.9/199.8, faults [0, 0], state DEPLOY_PROP |
| C5-3 | encoder latency 50 / 100 us: no fault, reaches 200 rpm | 1.505 | pass | A3 ripple 1.506 A, A4 1.505 A (A0 1.504); rpm A4 199.9; id std A0/A3/A4 0.44/0.44/0.44 |
| C5-4 | worst case: no fault, reaches 200 rpm | 1.517 | pass | A6 ripple 1.517 A, rpm 199.9, faults [0, 0]; A5 (apply 100 us): ripple 1.498 |
| C5-5 | ring up to 100 us one-way: no retry | 0 | pass | {'1': ([0.0, 0.0], [0, 0], [110.0, 110.0]), '50': ([0.0, 0.0], [0, 0], [110.0, 110.0]), '100': ([0.0, 0.0], [0, 0], [160.0, 160.0]), '150': ([0.0, 0.0], [0, 0], [210.0, 2 |
| C5-6 | ring delay of first retry / link down (info) | None | info | first retry at None us one-way, link down / fault at None us; states {'1': 'DEPLOY_LEGS', '50': 'DEPLOY_LEGS', '100': 'DEPLOY_LEGS', '150': 'DEPLOY_LEGS', '200': 'DEPLOY_ |

Part A, ESC variants (rotors 0 to 200 rpm, window 12 to 13 s):

| variant | rpm A / B | iq mean A | iq std A | id std A | ESC faults | t to 192 rpm | state |
|---|---|---|---|---|---|---|---|
| A0 | 199.9 / 199.8 | 5.13 | 1.504 | 0.44 | [0, 0] | 10.806 | DEPLOY_PROP |
| A1 | 199.9 / 199.8 | 5.14 | 1.518 | 0.44 | [0, 0] | 10.805 | DEPLOY_PROP |
| A2 | 199.9 / 199.8 | 5.14 | 1.505 | 0.45 | [0, 0] | 10.805 | DEPLOY_PROP |
| A3 | 199.9 / 199.8 | 5.14 | 1.506 | 0.44 | [0, 0] | 10.805 | DEPLOY_PROP |
| A4 | 199.9 / 199.8 | 5.14 | 1.505 | 0.44 | [0, 0] | 10.805 | DEPLOY_PROP |
| A5 | 199.9 / 199.8 | 5.13 | 1.498 | 0.46 | [0, 0] | 10.806 | DEPLOY_PROP |
| A6 | 199.9 / 199.8 | 5.14 | 1.517 | 0.46 | [0, 0] | 10.806 | DEPLOY_PROP |

Part B, ring one-way delay:

| delay us | retries | failed | max first-byte latency us | state |
|---|---|---|---|---|
| 1 | [0.0, 0.0] | [0, 0] | [110.0, 110.0] | DEPLOY_LEGS |
| 50 | [0.0, 0.0] | [0, 0] | [110.0, 110.0] | DEPLOY_LEGS |
| 100 | [0.0, 0.0] | [0, 0] | [160.0, 160.0] | DEPLOY_LEGS |
| 150 | [0.0, 0.0] | [0, 0] | [210.0, 210.0] | DEPLOY_LEGS |
| 200 | [0.0, 0.0] | [0, 0] | [260.0, 260.0] | DEPLOY_LEGS |

Notes to C5 (written after the run; they do not change a verdict).

- **Part A is at 200 rpm only.**  All seven variants (A0 to A6) give the same iq ripple (1.50 to 1.52 A rms) and no ESC fault.  A whole-loop encoder latency (100 us) is 0.7 electrical degree at 200 rpm [calc] and about 6 degrees at 1700 rpm [calc, the hover speed range]; the hover speed was not tested here.  The ripple is the same in A0, so it does not come from the delays.  What drives it was not isolated.
- **Part B: the criterion C5-5 passed, but the first version of the test was too weak.**  The ring delay was tried at 1 to 200 us one-way and no retry appeared.  The reported `lat_first` is taken at the instant the rotor board starts to send (so it holds the delay once, in 50 us steps), not at the master; at the master the first reply byte comes after about 110 + 2 x delay [calc], i.e. 510 us at 200 us, which is more than the 400 us in `cx_ring.c` line 110.  There was no retry because the master tests the budget only when its ring task polls, after the bytes have been read.  Three more points were therefore run (labelled extra, not part of the pass criteria): 250 us one-way gives retries on 94 and 87 of about 480 transactions (about 19 percent) and no failure, link stays up; 300 us and 400 us give a retry on every transaction, about 298 failed transactions per ring, the link goes down and the machine ends in KILLED (`traces/C5_b250.log`, `C5_b300.log`, `C5_b400.log`).  So the ring tolerates about 200 us of one-way delay in this harness; the limit is between 200 and 250 us for the first retry and between 250 and 300 us for the link-down.  A real RS-485 transceiver and cable add well under 1 us [calc: 5 ns per m, 1 m, plus about 100 ns of transceiver, both [assumed]], so the margin is large.
- **What C5 does not contain:** flash wait states, interrupt entry, DMA or ADC timing of the real MCUs, and the cost of the flight board's tasks.  Only the 487-instruction ESC task and its two neighbours are charged.


### 4.6  C6 reproducibility

Verdict PASS, wall 172 s.

| id | criterion | value | verdict | detail |
|---|---|---|---|---|
| C6-1 | same seed, same hash (same and other process) | 34440a4c02c1ec1b | pass | A 34440a4c02c1ec1b B 34440a4c02c1ec1b C 34440a4c02c1ec1b |
| C6-2 | other seed, other hash | d45968a25382e292 | pass | D d45968a25382e292 |
| C6-3 | same message counts | [[5001, 4999], [5001, 4999]] | pass | CAN [[5001, 4999], [5001, 4999]] ring [[8076, 22798], [7868, 22694]] |
| C6-4 | speed (info) | 0.1311 | info | sim-s per wall-s: [0.131, 0.221, 0.203] (two to three jobs on 4 shared cores), final state DEPLOY_LEGS |

| run | seed | hash | sim s | wall s | sim-s per wall-s |
|---|---|---|---|---|---|
| A | 1 | 34440a4c02c1ec1b | 10.0 | 76.3 | 0.131 |
| B | 1 | 34440a4c02c1ec1b | 10.0 | 76.8 | 0.130 |
| C | 1 | 34440a4c02c1ec1b | 10.0 | 45.3 | 0.221 |
| D | 2 | d45968a25382e292 | 10.0 | 49.2 | 0.203 |

### 4.7  X1 circuit replay

Verdict FAIL, wall 155 s.

| id | criterion | value | verdict | detail |
|---|---|---|---|---|
| X1-1 | torque: circuit vs numba within 10 % of peak | 0.138 | FAIL | corr 0.417, peak numba 0.319 circuit 0.364 N m, rms diff 0.044 N m over 1700 windows (segment 12.0 to 12.2 s, 200 rpm) |
| X1-2 | bus voltage within 0.5 V rms, 1.0 V peak | 0.04794 | pass | mean bus 32.65 V circuit vs 32.70 V pack model; rms 0.048, peak 0.059 V |
| X1-3 | speed of both back ends (info) | 0.01881 | info | circuit back end 0.0188 sim-s per wall-s (replay, 2 ESC + BMS + pack, 2000 windows in 11 s, machine shared); Python model 0.31 sim-s per wall-s (whole cosim, ball mode) |

Criteria and definitions changed after a result was seen (each is a separate labelled line, none turned a FAIL into a PASS):
- replay window changed after the first run: was the first 2 s of the spool-up (windows 0 to 20000), now 12.0 to 12.2 s at 200 rpm (windows 20000 to 22000), because ngspice stopped with a convergence failure at 0.4696 s of the first window after about 6 min wall.  Criteria X1-1 to X1-3 unchanged.
- third change after the third run (torque mismatch): the rotor electrical angle fed to the circuit's BLDC_EXT is offset by X1_OFF_DEG = 118 deg with sign X1_SIGN = 1, chosen from the convention scan (scen/x1_scan.py, traces/x1_scan*.log: rms torque difference 4.42 N m at 0 deg, 1.08 at 90, 0.47 at 135, 0.75 at 160, 0.62 at 180, 2.75 at 270, 2.61 with sign -1 at 0).  A convention of the replay, not a criterion: X1-1 to X1-3 unchanged
- second change after the second run: a 0.2 s power-up pre-roll with the bridges off was added before the segment, because the first replay of the segment started with the BMS main switch still open (circuit bus -0.95 V).  Criteria unchanged.

Notes to X1 (written after the run).

- The first run (electrical angle offset 0) gave X1-1 FAIL with a circuit torque of -4.17 N m mean against +0.25 N m of the model (corr -0.68).  The result is kept in `traces/X1_circuit_off0.json`.
- The angle convention was then scanned (`scen/x1_scan.py`, 0.1 s of the same segment, rms difference of the torque in N m): offset 0 deg 4.42, 90 deg 1.08, 110 deg 0.27, 120 deg 0.087, 135 deg 0.47, 160 deg 0.75, 180 deg 0.62, 270 deg 2.75; sign -1 at 0 deg 2.61 (`traces/x1_scan*.log`).  The circuit torque is smooth in this offset (ripple std 0.04 N m), so the difference is a mean-torque difference, not ripple.
- The run above (the one in the table) uses **118 electrical degrees (8.4 mechanical degrees) of offset**, sign +1, found from that scan (the mean torque of the circuit crosses the model's 0.25 N m between 110 and 120 deg).  It is a convention of the replay, labelled in the "changed" list; the criteria are unchanged.  With it X1-1 still FAILS, narrowly: rms torque difference 0.044 N m against 0.032 N m allowed (10 % of the 0.32 N m peak), corr 0.42.  The bus voltage agrees better (rms 0.048 V, peak 0.059 V).
- **What this means.**  Circuit and model agree on the mean and size of the torque at 200 rpm to within about 14 % of its peak once the zero of the electrical angle is shifted by 118 deg.  The origin of the 118 deg is not identified: the zero of the angle in the circuit's `BLDC_EXT` (in `electronics/design/sims/plant.py`) and the zero of the harness motor model are two different definitions, and the real firmware's encoder-zero (what the real ESC finds at start-up) is not established by either (D16).  Only one operating point (200 rpm, steady, 0.1 s) was compared; hover speed, start-up from rest (the first replay of the spool-up failed to converge at 0.47 s) and fault transients were not.




## 5  Disagreements table

Each row is a place where the firmware assumed something the plant or the circuit does not do (or where two repository documents disagree).  "Fix" is the smallest change that removes it.  Owner: F firmware, P plant (physics folder), C circuit, M mechanical.  Rows D1 to D16 were measured here; the trace is a file in `traces/`.  Rows marked (H) were first caused by a defect of this harness, were fixed here, and are listed because the firmware did not notice either.

| no | what the firmware assumed | what the plant or circuit does | number and trace | owner | smallest fix |
|---|---|---|---|---|---|
| D1 | physics S2: all four arms swing together, lift 45.3 mm, tilt 1.8 deg | the sequencer serialises the swing of arms per rotor board by a current budget of 11 A; two arms need 13.8 A [sim], so arms 0 and 1 move first and arms 2 and 3 later; six `BUSY` denials | tilt 16.1 deg, foot slip 121.5 and 145.6 mm (S2 criterion 30 mm); lift 44.6 mm (S2 45.3), feet 24.3/1.3/24.4/1.5 N (S2 24.6/1.1/24.7/1.2), crank 3.48 N m (S2 3.70): `traces/C2_standup.json` | F (sequence budget) with C (servo supply) | raise the budget to 14 A if the 6 V / 12 V bucks and eFuses carry it, or move one arm of each board at a time and keep the feet on the ground in between |
| D2 | leg end angles of the sequence table -134 deg (A) and -156 deg (B) | the plant stops are at -130.6 deg (A) and -149.8 to -152.2 deg (B) [sim S2 and C2]; the lock-sense leg bit at the table angle never sets, so the stand-up faults `LOCK` in every run (every run tried with a window of +-3 deg and of 6 deg around the table angles; the harness then used the measured stops) | `scratch/try_legs.log` (fail=LOCK at step 9, t = 15.0 s); harness `lock_bits` now uses the measured stops: a labelled harness definition change, not a pass criterion | M (lost motion 0.3 mm) and F (table) | take the end angles from the CAD stops and give the leg bit a window of +-5 deg |
| D3 | six pose-resolved lock bits per rotor board (stow, prop, leg for each arm) | the repository proposes one switch per bolt (rev 5 E5) and defines no pose bits; the harness had to invent the definition (section 2) | `cs/world.py lock_bits` | C and M | decide the switch set: one sensed bolt per pose, or pose from the servo encoders; write it in `hw_interface.json` |
| D4 | take-off from the ground with the belly range and the flow sensor valid | the belly range reads below the 20 mm minimum of the sensor board while the machine sits in the launch cup (belly -16 mm) and the plant flow is valid only above 0.10 m belly; the fault matrix lands on `RANGE_LOSS` and `FLOW_LOSS` in PROP_SPOOL | 10 ms after CMD_TAKEOFF both faults are raised, SPINDOWN after 11 ms, rotors never leave 0 rpm: `traces/D4_takeoff_base.log`.  With patch P2 the spool and lift run: `traces/D4_takeoff_p2.log` | F | patch P2 (`patches/p2_range_flow_judged_in_height_control.diff`): judge the two losses only when the controller is in height control |
| D5 | the open-loop LIFT ends when the range turns valid | with no valid range the controller stays in LIFT and raises the thrust factor by 0.02 per second without a limit; no fault is raised | thrust factor 1.15 at 21 s, climb to 15.8 m in 14 s with the horizontal loop open: `traces/diag_climb.log` (the first C3 run, sensor board without ToF) | F | patch P3 (`patches/p3_lift_timeout.diff`): raise `RANGE_LOSS` after 10 s of LIFT.  Not run in a full C3 (time box) |
| D6 | the sensor board scales the range by the ratio of the accelerometer z axis to the accelerometer norm (tilt compensation) and the comment says the accelerometer reads gravity when hovering | the plant IMU in hover has lateral acceleration rms 8.6 and 7.8 m/s2 (max 114 m/s2) on x and y, against 0.5 on z; the ratio swings between 0.35 and 1.0, so the range reads 0.46 to 1.2 m at a true 0.9 to 1.3 m | `traces/diag_acc.log`, `traces/diag_rng.log`; with the lateral components removed (harness experiment in a forked child) the altitude holds 0.84 to 1.04 m instead of 0.71 to 1.29 m (C4 control): `traces/diag_clean.log` | P (is the lateral level real? [assumed] vibration in the plant is 0.25 m/s2, the rest comes from the MuJoCo model) and F (compensation uses a raw sample) | filter the accelerometer (20 ms or more) or use the flight attitude for the compensation; and find where the plant's lateral 8 m/s2 comes from |
| D7 | the horizontal loop holds a hover with the flow velocity | in the harness the hover is not stable: with clean range the lateral velocity grows to 1.7 m/s and the tilt to 14.5 deg in 12 s (no fault); with the noisy range tilt 24 deg and z error 0.39 m in the control case.  Cause not isolated: candidates are the flow resolution (D8), the flow delay (40 ms plant + 20 ms task), plant IMU vibration | `traces/diag_clean.log`, `traces/C4_none.json` | F or P (unknown) | run the same loop with a finer flow count (D8) in the harness first; then the delay |
| D8 | flow sensor 0.0209 rad per count [repo `cx_sboard.c`] | at 50 Hz one count is 0.0209 / 0.02 x height = 1.05 m/s at 1 m height [calc]; the velocity seen by the loop is a pulse train of 0 and 1.05 m/s per sample.  Whether the real sensor has this resolution is [recall] unknown to this author | `cs/world.py` carries the residual so that the mean is right | F or C | check the sensor's real counts per radian; integrate counts over 100 ms before converting |
| D9 | the self test covers the boot (bits 0xfef) | with the sensor board missing its flow sensor and ToF (flags 9) the self test passes in the same way as with flags 15; the first symptom is the take-off abort (D4) or the runaway climb (D5) (H) | C1-1 `selftest bits 0xfef` with both | F | add the sensor board flags to the self-test bits and to `RANGE_LOSS` on the ground in BALL |
| D10 | idle current under 1.0 A in ball mode | 1.47 A: the servos stay torque-enabled holding position (plant idle current 0.24 to 0.3 A each); Feetech power-up torque state is [recall] off | `traces/C1_boot.json` C1-10 | P and F | release the torque of the arm servos after the sequence (the plant model of a released servo holds only by friction, check S2 sag) |
| D11 | physics S2 numbers in `cephalo0-physics.md` | `out/S2_standup.json` "sync" gives 47.6 mm and 6.0 deg, the document 45.3 mm and 1.8 deg; the sit-down leaves 0.83 to 0.89 deg against the 0.5 deg criterion (S2 itself 0.88) | C2-2, C2-10 | P | state which run is the reference; the sit-down residual is a mechanical lost motion of the SCS0009 cam (check) |
| D12 | servo bus use | the flight board reads the servos about 1 kHz per bus: 12 % bus load per rotor bus in ball mode | C1-5: 4599 packets in 8 s per bus | F | none needed; slow the idle status read to 20 Hz if the servo return delay grows |
| D13 | winding NTC (`ESC_WINDING` fault) | `ESC_ADC_NTC2` (channel 90) has no pin in `hw_interface.json`; the harness fills it as a channel number [repo reading from the earlier session, not re-checked] | | C | assign a pin |
| D14 | the lift-off from the launch cup is straight up (flow and range hold the position) | the controller switches the horizontal loop off below a belly height of 0.15 m (`near_exit`) and the plant flow is valid only above 0.10 m belly, so for the first 0.1 to 0.15 m of the climb nothing holds the position; any lateral velocity at that point is kept | C3-3: lift-off 6.75 s after CMD_TAKEOFF, tilt 8.8 deg, drift 2.28 m in 3 s: `traces/C3_cycle_p2.json` | F and P | check the real flow sensor's minimum range (if it is below 0.10 m, make the plant flow valid there); if not, the take-off needs a launch cup that fixes the tilt until 0.15 m, or an attitude hold in the loop below `near_exit` |
| D15 | the ring master retries after 400 us without a reply byte (comment in `cx_ring.c`, 200 us reply budget in the interface file) | in the harness the first retry appears between 200 and 250 us of one-way delay, i.e. at 510 to 610 us after the request [calc]; the master tests its budget only when the ring task polls, after the bytes have been read.  Link down at 300 us | `traces/C5_b250.log`, `C5_b300.log`, `C5_b400.log` | F | state the real budget (the poll period) in the comment, or move the test into the UART receive interrupt; no change needed for any realistic cable |
| D16 | the electrical angle of the encoder and the zero of the motor's back-EMF are the same in the firmware, in the harness motor model and in the circuit model | in the replay of X1 the circuit's `BLDC_EXT` needs an offset of 118 electrical degrees (8.4 mechanical) against the harness motor model to give the same torque (rms difference 4.42 N m at 0 deg, 0.044 N m at 118 deg; the scan is in `traces/x1_scan*.log`).  The origin of the 118 deg is not known; the harness gives the firmware the angle of its own model, so the firmware never had to find the zero | `traces/X1_circuit.json` (118 deg), `traces/X1_circuit_off0.json` (0 deg) | C and F | define the angle zero in `plant.py` the same way as the firmware's encoder offset constant; test the ESC start-up from rest with the real zero error (the unproven item on ESC start-up) |

### 5.1  Notes to the C4 table (section 4.4)

What ran, what did not, and what the verdicts mean.  The task asked for these C4 cases: servo stall mid-deploy, no latch, ring BER 1e-4 and 1e-3, ring cut, one ESC CAN bus dropping, FAULT_N asserted, battery at 27 V, BMS UV trip in flight, NTC over-temperature, IMU fault, link loss, watchdog.

**Ran in flight (from the hover checkpoint, 12 cases plus the control):** ring BER 1e-4 and 1e-3, ring A cut, both rings cut for 100 ms, CAN A drop, FAULT_N low, battery at 27 V, BMS UV, FET NTC at 125 C and 135 C, IMU fault, watchdog, and the control case `none`.

**Ran in the deploy phase (from the armed checkpoint, `scen/c4_deploy_fault.py`, 6 cases):** five pass, one fails.

| case | injection | result | verdict |
|---|---|---|---|
| sel_dead | selector servo of arm 0 has no torque | sequencer failure DEAD at 0.3 s, HOLD_FAULT | pass |
| no_latch | lock bolt L2 of arm 0 stuck (plant fault `bolt_stuck`) | sequencer failure LOCK at 0.9 s, HOLD_FAULT | pass |
| crank_dead | crank servo of arm 2 has no torque | DEAD at 4.3 s (sequence step 5), HOLD_FAULT | pass |
| winch_dead | winch servo of arm 1 has no torque | DEAD at 16.0 s (step 13: the step runs until its own time-out), HOLD_FAULT | pass |
| ring_cut_deploy | ring A open from CMD_PROP + 3 s | LINK failure at 3.1 s, HOLD_FAULT | pass |
| servo_silent | servo id 1 on rotor A bus 0 stops answering at CMD_PROP + 3 s | HOLD_FAULT 0.27 s later, but the sequencer failure reads NONE | FAIL, criterion 2 (the stop reason is not in the sequencer log; the fault path that caused the stop was not traced) |

Rotors never turned, no board reset, no pack trip in any of them.  Limits of these six: (a) "dead" is the plant servo with no torque, it is not a jam.  The current and temperature part of criterion 3 is vacuous for it (0.02 A, 25 C).  A servo that is blocked and draws its stall current (the "servo stall" of the task list) was **not** run; the harness has no jam hook for the servos.  (b) The no-latch case is detected through the lock-sense bits, whose definition the harness had to invent (D3); the pass is only as good as that definition.

**Not run (gaps):**

1. **A blocked servo mid-deploy** (stall current, stall protection, temperature), and `ring_ber1e-3_deploy` (written, not sent).  Treat the servo stall protection as untested.
2. **Link loss (radio).**  There is no radio model.  Operator commands are events.  The firmware's `RADIO_LOSS` path was never exercised.
3. **`range_dead`** (ToF answers a bad status).  The hook `w.tof_fail` is in `cs/world.py`, but the running hover server was started before the hook existed and its forked children use the old class.  It needs a new `cp_server.py hover p2` (3.5 min) and is not in the table.
4. Only one injection time (the hover checkpoint, or CMD_PROP + 0 or 3 s) and one seed per case.  No sweeps.

**How to read the verdicts.**  Nine of the thirteen in-flight rows say FAIL (four pass: CAN A drop, FAULT_N, FET NTC at 135 C, watchdog).  Two causes are mixed in them, and the table does not separate them by itself.

- Cases with outcome criterion "hold hover" (control, ring BER 1e-4, 1e-3): the machine does not hold the hover, with no fault injected.  The control case `none` gives the same tilt (24.1 deg) and height error (0.39 m) as both BER cases.  This is D6 / D7, not a ring effect.  The BER numbers are under "Details" below.
- Cases with outcome criterion "land softly" (ring A cut, ring cut 100 ms, battery 27 V, IMU fail): the fault is detected and the FSM does what the fault matrix says (PROP_LAND within 0.1 s, in the IMU case within 11 ms).  The landing then tumbles (tilt 80 to 180 deg), so criterion 3 fails.  The tumble comes from the same unstable hover (D6, D7), not from the fault.  Whether the landing law itself works cannot be said from these runs.

**Details that matter.**

- Ring BER 1e-4: both rings together flipped or dropped 23 + 27 and 10 + 4 bytes, and 2 and 3 of about 2300 transactions failed, `RING_LINK` never set.  BER 1e-3: 170 of 2501 (6.8 percent) and 192 of 2322 (8.3 percent) transactions failed, still no `RING_LINK`.  The trajectory is the same as in the control, because in flight the flight loop's data comes over CAN and the sensor link, and the ring only carries servo traffic and status.  In ball mode and deploy the ring matters more (C1, C5 part B).
- Ring A cut: `RING_LINK` at 100.6 ms, PROP_LAND at 101 ms, SPINDOWN at 3.9 s.  The threshold is the firmware's link-down time of about 100 ms, so a 100 ms cut is exactly on the edge: the cut of 100 ms also set `RING_LINK` (criterion 1 and 2 of that case were written to expect no fault: FAIL as written, kept).
- CAN bus A open: ESC command timeout, outputs off at 18.6 ms, `ESC_LINK` 20.6 ms, KILLED at 21 ms, pack open at 40.6 ms.  With both rotors on one bus each, losing one bus kills both (policy D4 of the firmware document).  At 0.9 m this is a free fall of about 0.43 s [calc, g t^2/2 = 0.9 m].  Decision for the owner of the fault policy (see the decisions list).
- FAULT_N low: ESC outputs off 0.6 ms after, `KILL_LINE` 10.6 ms, KILLED 11 ms, pack open 20.6 ms (the DFETOFF of 20 ms [assumed]).
- Watchdog: the flight board hangs, the IWDG (100 ms) resets it after 109 ms, FAULT_N goes low and the ESC outputs go off 5.6 ms after the hang (the external watchdog toggle stops), the flight board is back in BOOT at 109 ms and KILLED at 117 ms.  This one passes all four criteria.
- BMS under-voltage: the pack did not open.  The flight firmware raised `BATT_WARN` at 40 ms and went into PROP_LAND at once, `BATT_CRIT` at 120 ms, SPINDOWN at 1.54 s, and probably the load fell before the 0.1 s trip delay of the BMS ended (not isolated).  The criterion (pack opens) fails as written.  The machine then flipped (tilt 180 deg).  The BMS trip itself is therefore not exercised in flight by this case.
- FET NTC at 125 C: no ESC fault (the limit is 130 C [repo]) and the case's expectation (KILLED) was written wrong; the verdict stays FAIL.  The run is not clean, though: LOCK_MISMATCH at 2.55 s and PROP_LAND after a loss of the hover.  The derate starts at 100 C [repo], so the 125 C reading may have reduced the motor current and thrust.  This was not isolated, only noted.  A 135 C case was added as a separate labelled line after this result and it passes: `ESC_FAULT` at 20.6 ms, KILLED at 21 ms, the ESC outputs off at 14.6 ms, pack open at 40.6 ms.

**Criteria and cases changed or added after a result was seen (each is a separate line, no criterion was changed to pass):**

| what | when | why |
|---|---|---|
| C1-11 added (sensor board flags 15, flow and ToF packets counted) | after C3 showed no range or flow | harness defect: the sensor board never found its sensors |
| C1-8b added as an information line (max gap <= 2.1 ms) | after C1 | C1-8 (gap under 1.2 ms) is ill-posed because the task period is 2 ms; C1-8 stays FAIL |
| C4 control case `none` added | after the first C4 results | to separate what comes from the injection from what comes from the hover |
| C4 `ntc_fet_135` added | after `ntc_fet_125` | the 125 C case was written wrong (limit 130 C); the 125 C verdict stays FAIL |
| harness lock-sense definition and leg end angles set from the measured plant stops | during C2 | D2 and D3; labelled in `S.changed` of C2 and C3 |
| X1 power-up pre-roll of 0.2 s and a convention scan of the angle offset and sign | after the first X1 replay | the replay started with the BMS switch open; labelled in `S.changed` of X1; X1-1 is still FAIL |


## 6  Speed and the choice of the electrical back end

Speed [sim], 4 shared cores with two to four other jobs running all the time (the numbers are therefore worst case, not best):

| what | speed | source |
|---|---|---|
| whole co-simulation, aero off (stand-up, deploy, ball mode) | 3.4 s wall per sim-s (0.29 sim-s per wall-s) with one job; 0.13 to 0.22 sim-s per wall-s in C6 with two to three jobs | C2 `wall_s_per_sim_s`, C6 |
| whole co-simulation, aero on (spool, flight) | 5.8 s wall per sim-s (0.17 sim-s per wall-s) | C3 `wall_s_per_sim_s` (160 s of simulated time in 923 s) |
| Python / numba electrical model (motor, inverter, pack), inside the numbers above | no separate cost worth measuring: the whole world with it runs at the speeds above | X1-3 |
| ngspice back end (`electronics/design/sims/plant.py` PowerTrain, lite netlist, 2 ESC, BMS board, pack, 20 us step cap), replay only | 0.0199 to 0.0215 sim-s per wall-s (2000 windows of 20 us in 9 to 10 s wall, 0.2 s of circuit time per replay, two replays measured), i.e. about 47 s wall per sim-s | X1 |

Choice: **the scenarios use the Python / numba model** (averaged inverter, dq motor, reduced pack).  The circuit back end alone is slower than the whole co-simulation with the Python model by a factor of about 14 (0.0199 against 0.29 sim-s per wall-s of the whole world without aero, [calc]), so a 160 s flight would take about 2.2 (160 s / 0.0199 = 8040 s [calc]) hours with it, and it stopped with a convergence failure at 0.47 s into the first replay (spool-up from 0 rpm).  The circuit is used as a reference in X1: bus voltage of the pack model against the circuit (criterion X1-2) and the motor torque (X1-1, see the result and its limits in 4.7 and D16).  What the Python model leaves out and the circuit has: bus LC resonance, precharge, switching loss, eFuse and buck behaviour, BMS transients.  The scenario results above therefore say nothing about those.

Wall time per scenario on this machine: C1 30 s, C2 106 s, C3 923 s (background), each C4 case about 1.5 min after a 3.5 min checkpoint, C6 about 3 min (three runs), X1 about 1 min (the replay is 10 s wall for 0.2 s of circuit time).


## 7  Ranked problems

Ranked by how much each one changes whether Cephalo-0 flies, most severe first.  "Found" = measured by this harness; the cause column says how sure it is.

1. **The hover does not hold in the loop with the real firmware and the plant sensors** (C3-4 to C3-9 FAIL; C4 control case: tilt 24 deg, height error 0.39 m, no fault).  Two causes are separated, a third is open.  (a) The sensor board scales the range with the ratio of the accelerometer z axis to its norm; the plant IMU has lateral acceleration rms 8.6 m/s2 in hover, so the range reads 0.46 to 1.2 m at a true 0.9 to 1.3 m (D6; with the lateral part removed the height holds 0.84 to 1.04 m).  (b) With clean range the horizontal loop still grows an oscillation: lateral velocity to 1.7 m/s and tilt to 14.5 deg in 12 s (D7).  The cause of (b) is open: flow resolution (1.05 m/s per count at 1 m, D8), flow delay, or the plant.  After that the landing tumbles (tilt 80 deg at touch-down in C3, 134 to 180 deg in most C4 landing cases), so the landing and park results say little about the landing law itself.
2. **Take-off from the launch cup is aborted by the fault matrix** (D4: RANGE_LOSS and FLOW_LOSS 10 ms after CMD_TAKEOFF, SPINDOWN at 11 ms).  Patch P2 is needed for any flight.  Even with P2 the lift-off drifts 2.28 m in the first 3 s (C3-3) because the horizontal loop is off below a belly height of 0.15 m (`near_exit`), and the plant flow is invalid below 0.10 m.
3. **An open-loop climb has no limit** (D5): if the range never turns valid the thrust factor rises 0.02 per s for ever and no fault is raised.  Patch P3 is a proposal.
4. **Stand-up through the real sequencer is not the physics S2 stand-up** (D1, D2): tilt 16 deg and foot slip 145 mm instead of 1.8 deg and under 30 mm, because the 11 A per-board budget serialises the arm swings; and the sequence table's leg end angles are never reached, so the stand-up faults `LOCK` unless the sense window is set from the plant stops.
5. **The lock-sense hardware is undefined** (D3): six pose bits per rotor board cannot come from one switch per bolt.  The firmware logic depends on it (guards of 300 ms and 500 ms, `LOCK_MISMATCH` lands the machine in flight: C3 and C4 show LOCK_MISMATCH after every landing tumble).
6. **The self test does not cover the sensor board** (D9): a machine with no range and no flow sensor passes it.
7. **Single-bus faults kill both rotors.**  CAN bus A open: ESC output off at 18.6 ms (ESC command timeout), `ESC_LINK` at 20.6 ms, KILLED at 21 ms, the pack opens at 40.6 ms (C4 can_A_drop): free fall from the hover height by policy D4 of the firmware document.  Ring A open or a 100 ms ring outage: `RING_LINK` at 100.6 ms and a landing (the link-down threshold is about 100 ms, so a 100 ms outage is on the edge).  These are as designed; the consequence for a 5.3 kg machine is a decision for the owner of the fault policy.
8. **Faults the matrix does not see at the level tried**: FET NTC at 125 C gave no fault (limit 130 C [repo cx_esc.c]; the case was written wrong, see 5.1), at 135 C `ESC_FAULT` and KILLED in 21 ms (pass); BMS under-voltage did not trip in flight because the firmware shed the load first (see 5.1).  A silent servo during the deploy stops the deploy in HOLD_FAULT 0.27 s later, but the sequencer log says no failure (C4 servo_silent, criterion 2 FAIL): the reason of the stop is not recorded where the operator would look.
9. **Idle current 1.47 A** in ball mode (D10).

Things that agree with the physics folder and the firmware documents: stand-up lift 44.6 mm against 45.3 mm of S2, feet 24.3/1.3/24.4/1.5 N against 24.6/1.1/24.7/1.2 N, crank 3.48 N m against 3.70 N m (C2-3 to C2-5); ring, CAN and servo bus timing and load in ball mode (C1-3 to C1-5); the kill chain (C4 faultn_estop, ESC outputs off in 0.6 ms); determinism (C6).


## 8  Untested hardware and unproven

Ranked: what most needs hardware (or a better model) before anyone should believe a flight result.

1. **Sensor behaviour in hover.**  The plant's lateral IMU acceleration (rms 8 m/s2), the flow sensor's counts per radian (0.0209 [repo], real value unknown to me), the ToF status codes ("status 0 = valid ... UNPROVEN" in the firmware's own comment), the flow delay and the quality threshold.  The two loops that failed here (D6, D7) both depend on them.
2. **Real MCU timing.**  The firmware runs as host code.  C5 adds the instruction cost of the ESC loop (487 instructions, 5.73 us at CPI 2 [assumed in the firmware document], 170 MHz [recall]) as delay and jitter (at 200 rpm only; the hover speed range 1700 to 2000 rpm was not run with a delay), but flash wait states, interrupt latency, DMA and ADC timing of the real G431, G474, G071 and G031 are not in it.  The 10 us encoder read time and the 50 us timer update of the duty are [assumed].
3. **Lock-sense switches** (D3): which sensor gives the six pose bits per rotor board, and with what hysteresis.  Without it the stand-up, the deploy guards and `LOCK_MISMATCH` in flight are untested in any real sense.
4. **Servo behaviour on the bus**: Feetech power-up torque state [recall: off], overload and stall protection, the return delay and the status error bits (the plant `Servo` model has its own stall model, not the vendor firmware), the SCS0009 selector scale (1024 counts per 300 deg, "D3 web scale" of the firmware document).  The servo bus in the harness is byte-exact on the firmware side only.  The "dead servo" cases of C4 use a plant servo with no torque, not a jam: no case with a blocked servo drawing stall current was run, so the stall protection, the current limit and the winch and crank thermal path are untested.
5. **Ring and CAN physical layers**: RS-485 through the slip rings (reflection, common mode, contact noise, the real BER), DE switching and turnaround at 1 Mbit/s, CAN FD bit timing and transceiver delay.  The BER 1e-4 and 1e-3 cases use independent bit errors, real slip rings produce bursts.
6. **Pack, BMS and rails**: cell resistances (3.5 + 1.5 mohm per cell [assumed]), BMS trip levels and delays [assumed], eFuse and buck behaviour under the 1.5 s start of the rotors (the 12 V and 6 V rails are stubbed), the bus LC resonance (only X1 touches it, in steady state), brown-out thresholds, ESC start-up from rest (the harness starts the ESC with the rotor stopped and a valid encoder; a real start has to find the angle offset).
7. **Motor and rotor**: R 0.0425 ohm, L 60 uH are [assumed in the repository]; no cogging, saturation, temperature drift; rotor inertia and the aero loads are the physics folder's, not checked here.
8. **Radio and link loss**: no radio model exists; `RADIO_LOSS` is never exercised.
9. **Thermal**: two-node model with assumed thermal resistances; the FET and winding limits of the ESC (130 C and 150 C [repo]) were not reached in any run.
10. **Anything after a tumble**: the park with the pin out (C3-8: pin B stays out, rotors creeping) happens on a machine that has fallen over in this harness; it is not evidence about the park mechanism.


## 9  Patches (not applied to `firmware/`)

| file | what | status |
|---|---|---|
| `patches/p1_spool_range_flow_inhibit.diff` | first try: RANGE_LOSS and FLOW_LOSS = N in PROP_SPOOL | superseded.  Written while the sensor board had no ToF and flow (harness defect), so its diagnosis (also an abort on entry to PROP_FLY) was wrong; kept for the record |
| `patches/p2_range_flow_judged_in_height_control.diff` | the two losses are judged only when the controller is in height control (`cs.mode >= CTRL_FLY`) | used for C3 and C4.  Does not change the fault matrix |
| `patches/p3_lift_timeout.diff` | P2 plus: judge them also when the open-loop LIFT has lasted 10 s | built, not run in a full scenario |

Build: `python3 build.py --tag p2 --patch patches/p2_range_flow_judged_in_height_control.diff`.
