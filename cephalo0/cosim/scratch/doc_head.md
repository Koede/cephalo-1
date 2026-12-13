# Cephalo-0 co-simulation: real firmware, buses, power stage and plant together

Date 2026-12-06.  Folder `cephalo0/cosim/`.  Run commands: `README.md`.  Every number is tagged: [repo] read from the repository this session, [sim] measured by this harness, [calc] computed here, [assumed] an assumption written in the source or made here, [recall] from memory, [datasheet] / [web] only if a URL is given (none was used).  Nothing tagged [recall], [web] or [assumed] is presented as fact.

@@SUMMARY@@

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

@@SCENARIOS@@
