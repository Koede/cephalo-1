# Cephalo-0 avionics: requirements

Written first, before the circuits.  Every number has a tag: [repo] (file named), [CAD], [calc], [assumed], [recall] (from memory, unverified), [kicad-lib] (read from the KiCad symbol library on this machine, which is generated from ST data but is not a datasheet), [sim].
No datasheet was opened in this work.  No part number here is a fact: each is a class of part I would look at first.  The needed spec is given next to it.

## 1. What the avionics must do

Cephalo-0 flies as a coaxial pair of counter-rotating rotors.  The body and the eye stay still.  The avionics sit on the fixed upper body and talk to everything that spins through slip rings and to two ESCs under the deck.
The flight controller (`flight/controller_spec.md`) needs gyro, flow, range and accel, and it commands two rotor speeds and two moving-mass slide positions.  The avionics must also run the deploy and stow sequence of the 12 arm servos (`rev5/changes_for_others.md` E1 to E8), the two park locks, the power switches and the safety chain.

## 2. Loops and rates

| loop | rate | where it runs | source |
|---|---|---|---|
| ESC current loop (Id = 0 FOC) | 10 kHz or faster; PWM 20 kHz | each ESC MCU | [repo `electronics/design/cephalo0-power.md` S3: unstable at 5 kHz above 160 rad/s] |
| ESC speed loop | 2 kHz | each ESC MCU | [repo `hw_interface_power.json` rates] |
| ESC telemetry to flight | 500 Hz | CAN FD | [repo `flight_params.json` loop_rates] |
| IMU read | 2 kHz data-ready, DMA | flight MCU | [assumed] twice the 1 kHz the study asks for, so the notch filter has margin |
| gyro filter chain, attitude filter (Madgwick or complementary) | 1 kHz | flight MCU | [repo flight_params.json: gyro sample 1 kHz, low-pass 250 Hz, notch at 1P and 2P] |
| attitude, position, height, yaw controller (`controller.py` port) | 500 Hz (dt 2 ms) | flight MCU | [repo controller_spec.md] |
| steering slide command (two STS3215 on one bus) | 100 Hz now, 500 Hz target | flight MCU, servo bus | [repo flight_params.json: slide_command_Hz 100, target 500] |
| optical flow | 50 Hz, delay 40 ms | sensor board | [repo flight_params.json] |
| range (time of flight) | 30 Hz, delay 30 ms | sensor board | [repo flight_params.json] |
| BMS poll | 20 Hz, I2C 100 kHz | flight MCU | [repo hw_interface_power.json] |
| rotor-board status and commands | 50 Hz | RS-485 through the rings | [repo hw_interface_power.json] |
| host set-points (compute to flight) | 10 Hz | UART | [repo flight_params.json] |
| safety watchdog kick | 1 kHz from the control tick, window 0.5 to 4 ms | GPIO | [assumed] |

Safety limits that the firmware must meet [repo controller_spec.md section 4]: no gyro sample for 4 ms, or no ESC telemetry for 20 ms, then collective to zero and slide to zero.  Tilt over 0.5 rad for 0.2 s, then collective to zero.

## 3. Sensors the flight controller needs

| sensor | requirement | where | why there |
|---|---|---|---|
| IMU 1 (primary) | 3-axis gyro, +-2000 dps, noise at most 0.004 rad/s rms at 500 Hz bandwidth [repo], 3-axis accel +-8 g, SPI, data-ready line, internal anti-alias filter, sampling at least 1 kHz | flight board, on a soft mount | on the fixed body; 120 mm above the CG, so the estimator needs the lever arm [repo body note] |
| IMU 2 (secondary) | same class; its gyro rotation-compensates the optical flow on the sensor board | sensor board at the mast end | see section 4; it sits 108 mm below the CG [CAD] |
| barometer | pressure 300 to 1100 hPa, 0.1 m resolution or better, I2C or SPI | flight board | slow height reference and a sanity check on the range sensor [assumed]; the shell needs a static port or the sealed sphere pressure drifts (unproven) |
| optical flow, down-looking | 50 Hz, 0.03 m/s noise [repo], range 0.1 to 4 m [repo], must see the floor | sensor board, mast end z = -141 | the cap spins, so the sensor must be on the mast or behind a fixed window |
| time-of-flight range, down-looking | 30 Hz, 4 mm noise, 0.02 to 4 m [repo] | sensor board | same |
| pack and bus monitors | pack voltage, pack current, cell voltages, FET temperature (BMS over I2C); bus voltage (own divider); power-board input current, 12 V and 5 V rails (J6 analog) | flight board | [repo hw_interface_power.json] |
| rotor speed and angle | each ESC reads a 14-bit magnetic encoder at 20 kHz and sends speed and angle in telemetry; an index pulse of each rotor also goes to the flight board as an independent speed check | ESC, flight board | the notch filter needs the speed to 0.3 % [calc] |
| lock sensing | 2 contacts per park lock (pin in, pin out) on the flight board; 6 contacts per rotor board on the rings (8 needed: 2 on rotor A, 6 on rotor B [repo changes_for_others.md E5]) | flight board, rotor boards | a bolt that is not seen home must keep the spool-up blocked [repo controller_spec.md section 4] |
| temperature | NTC on the flight board, BMS FET NTC, ESC NTC, rotor-board NTC, IMU die temperature | all | thermal limit of the motor winding is the flight limit [repo body note] |

### Vibration and the IMU mount

Rotor 1P is 26 to 30 Hz (hover 1575 to 1805 rpm [repo flight_params.json]) and 2P is 52 to 60 Hz (two blades per rotor).  At the 2060 rpm limit 1P is 34 Hz.  Motor electrical frequency is 14 pole pairs x 27 to 33 Hz = 390 to 460 Hz [calc].
A soft mount cannot remove 26 to 30 Hz: a 1-degree-of-freedom mount with 20 percent damping passes 30 percent of 28 Hz even at a 12 Hz resonance, and a 12 Hz resonance needs 1.7 mm static sag [calc, `sims/s_imu_mount.py`].
So the requirement is two layers: (1) a soft mount that cuts everything above about 100 Hz (ESC PWM harmonics, motor 390 to 460 Hz, cogging) and (2) a rotor-speed tracking notch at 1P and 2P in firmware, centred from the ESC speed telemetry (500 Hz update).  The IMU internal filter must be set below the sample rate to avoid aliasing the 390 to 460 Hz band.

## 4. Where the sensors go

The cap (rotor A) and the band (rotor B) spin.  Nothing that looks at the floor may be on them.  The mast is fixed and hollow (OD 30, ID 24 mm [CAD]).  The body CAD has a 20 x 20 x 4 mm flow and range board at z = -143 to -139 inside the bore.  A 20 mm square has a 28.3 mm diagonal and does not fit a 24 mm bore: the board must be round, at most 22 mm across [calc].  It looks down through the pole disc hole.
The sensor board has an MCU because the flight spec says flow is "rotation-compensated by the sensor board" and range is "corrected for tilt on the sensor board" [repo controller_spec.md section 1].  That needs a gyro with a fixed delay: IMU 2 is that gyro.  It also gives the second attitude source.
The link from the sensor board to the flight board runs 300 mm up the mast bore, next to the 12 AWG phase leads that carry 50 A at 20 kHz [CAD body note: 6 phase leads share the bore].  It must be differential: RS-485 at 1 Mbit/s, 4 wires (A, B, 5 V, GND).

## 5. Actuators and buses

| interface | what | protocol | source |
|---|---|---|---|
| ESC A, ESC B | speed set-point and telemetry | CAN FD, one bus each, 1 Mbit/s nominal, 4 Mbit/s data [assumed]; CRC in hardware | decision D1 in the note |
| rotor board A, rotor board B | arm servo moves, status, lock contacts, servo enables | RS-485, 1 Mbit/s, through 2 data rings each, CRC-16 and retry | [repo hw_interface_power.json bus_pins; sim S7: a 2 us open of the data rings costs 2 bit errors] |
| steering servos (2 x STS3215 class) | moving-mass cross slide | single-wire half-duplex TTL, 1 Mbit/s, Feetech packet (0xFF 0xFF, ID, length, instruction, parameters, checksum) [recall] | [repo flight_params.json steering; actuators.json] |
| 12 arm servos | per arm: winch (STS3215, id 1, 4, 7, 10), crank (STS3250, id 2, 5, 8, 11), lock selector (SCS0009, id 3, 6, 9, 12) | via the rotor boards, one servo bus per arm | [repo rev5/arms_actuators.json] |
| park lock A | 8 mm push-pull solenoid, pulse only, via the power board FET | EN_SOL | [repo hw_interface_power.json] |
| park lock B | micro servo with linear arm, 5 V from the power-board eFuse, PWM signal from the flight MCU | EN_LOCKB and a timer PWM | [repo body_spec.json park B] |
| steering servo power | two 12 V eFuses on the power board | EN_S1, EN_S2, FLT_S1, FLT_S2 | [repo hw_interface_power.json] |
| rotor-board power feed | switch in front of the slip rings, one per rotor, enable from the flight board | EN_RING_A, EN_RING_B, FLT_RING_A, FLT_RING_B | request to the power board, see decision D3; [repo cephalo0-power.md decision 9] |

Only one servo above 1 A moves at a time on a rotor [repo hw_interface_power.json serialisation_rule].  The flight MCU owns the serialisation (it issues the moves); the rotor MCU and the eFuses enforce it.

## 6. Radio, camera, compute

- Primary control and failsafe link: a 2.4 GHz long-range receiver with a UART protocol (CRSF class, 416 kbaud) [recall].  The flight MCU decodes it.  It works without the compute board.  Loss of link for 250 ms: land command.  Loss for 2 s: motors off [assumed policy].
- Compute and video: a Linux-class compute board (Wi-Fi, 1 A at 5 V [repo power board loads]) on the stack at z 95 to 103 mm, 50 x 50 x 8 mm [CAD].  UART link to the flight MCU at 921600 baud with CRC.  The compute board sends set-points at 10 Hz and logs telemetry.
- Eye camera: 10 x 18 x 18 mm at x 112 to 122, z 24 to 42 [CAD], 0.4 A at 5 V [repo].  MIPI CSI-2 goes directly to the compute board by a flat cable of about 100 mm [calc from CAD positions].  The flight board only switches the camera power and sees its fault.
- The compute board is a Linux machine: its power can be cycled by the flight MCU, and the flight MCU must keep flying if it hangs or reboots.

## 7. Hardware kill, watchdog, arming

1. Kill must stop the rotors even when the flight MCU hangs, is in reset or is unpowered.  The path that exists in the ESC design is the timer break input: FAULT_N goes to the ESC MCU break pin, which forces all six gate signals low in hardware, and the 10 k pull-downs hold them low when the ESC MCU is in reset [repo hw_interface_power.json].  The flight board drives FAULT_N from a push-pull gate that depends on no firmware.  The ESC board must hold FAULT_N low with a 10 k pull-DOWN (the repo ESC has a pull-up and an open-drain output, which would let a dead flight board look like "run"; this is changed here, see changes for other boards).
2. Second stage: if the first stage was asserted for more than 20 ms [assumed], the same logic raises BMS DFETOFF and the pack opens.  The ESC logic dies in 3.2 ms and the rotors coast [repo S9].  Everything on the bus, including the avionics, loses power; on return the machine boots disarmed.
3. Sources of kill, all hardware: (a) an external watchdog supervisor that the flight MCU must toggle at 1 kHz (the window is open after the first kick, so boot does not trip it), (b) an emergency-stop loop (normally closed contact: opening it kills), (c) the flight MCU's own request line, (d) the arm switch not closed.
4. Arming: the machine is disarmed at power-up.  Arm needs (a) the arm switch closed (hardware), (b) the e-stop loop closed, (c) the watchdog healthy, (d) all four lock states and all servo states read back by the flight MCU, (e) an arm request from the radio and a second confirmation.  The hardware gate (a to c, plus MCU enable) drives FAULT_N high.  The ESC firmware also needs an arm command on CAN.
5. ESC firmware must treat a low FAULT_N as "break held", release when it rises, and report it in telemetry.  The ESC does not drive FAULT_N; it reports its own faults by CAN.

## 8. Power and protection

Avionics rail inputs from the power board J6 [repo hw_interface_power.json]: V5 (3 A class), V3V3 (500 mA class, not for compute), enables and fault flags for four switched loads, input current and rail sense.
Loads at 5 V: compute 1.0 A, camera 0.4 A, flight controller with IMU and barometer 0.15 A, flow and range 0.12 A, park servo B pulse 0.7 A [repo].  Sum 1.67 A plus the pulse, within the 3 A class.
Protection on the flight board: reverse-polarity and over-voltage on V5, TVS on every connector, current-limited 5 V switches for compute and camera, series resistors and filters on analog inputs.  Ground is shared with the pack negative (system ground) [repo hw_interface_power.json bms GND].
Boot modes: BOOT0 pulled low through a jumper; SWD on a 5-pin header on all boards; the compute board can reflash the flight MCU over the UART bootloader [assumed].

## 9. Volume asked for

Flight board 50 x 50 x 8 mm at z 84 to 92 mm, 12 g [CAD].  The existing volume holds if the design below fits (checked in `boards/fit_report.json`).  The sensor board must change from 20 x 20 x 4 mm square to round 22 mm.

## 10. Items from the power findings that the avionics must absorb

| finding | what the avionics do |
|---|---|
| ESC needs 51 x 44 x 12 mm | not an avionics item; noted for the body engineer |
| rotor-board 3.3 V from its own buck on the ring input | avionics assume the rotor MCU can boot with only the rings powered |
| rotor boards need an enable from the avionics | EN_RING_A and EN_RING_B outputs and a request for two ring-feed switches on the power board |
| no BMS under-voltage cut-off in flight; land at about 27 V | flight firmware monitors pack voltage (BMS, ESC telemetry, own divider) and lands at 27 V; the BMS UV trip is set below 26 V by the BMS configuration, not by the avionics |
| climb acceleration is 1.8 m/s2 at the 2060 rpm limit, not 3.0 | `az_max` in the controller must be 1.8: listed in the hand-off |
| current loop 10 kHz or faster with Id = 0 FOC | bench: FOC kernel on the ESC core |
| servo bus through the rings at 1 Mbit/s with CRC and retry | RS-485 link, CRC-16, retry, sim S-A3 |
| only one servo above 1 A moves at a time | serialisation in the flight firmware |
