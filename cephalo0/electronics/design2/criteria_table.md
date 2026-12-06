| sim | criterion | stage 3/4 | now | verdict |
|---|---|---|---|---|
| s1_powerup | precharge peak current <= 2 A | pass (1.41 A) | pass (1.46 A) | pass, unchanged |
| s1_powerup | main switch closed within 150 ms | pass (82.5 ms) | pass (92.8 ms) | pass, unchanged |
| s1_powerup | peak current after close <= 15 A | pass (4.4 A) | pass (7.5 A) | pass, unchanged |
| s1_powerup | ESC 12 V rail <= 13.5 V | pass (12.58 V) | pass (12.58 V) | pass, unchanged |
| s1_powerup | ESC 3.3 V rail <= 3.6 V | pass (3.39 V) | pass (3.38 V) | pass, unchanged |
| s1_powerup | energy per precharge resistor <= 0.3 J | pass (0.283 J) | pass (0.189 J) | pass, unchanged |
| s2_hover | rotor speeds within 0.5 % of hover | pass | pass | pass, unchanged |
| s2_hover | torque within 3 % of the hover torque | pass | pass | pass, unchanged |
| s2_hover | duty headroom: modulation index <= 0.95 of the SVPWM limit | pass (mod 0.843) | pass (mod 0.845) | pass, unchanged |
| s2_hover | bus >= 26.4 V (flight cut-off) | pass (28.89 V) | pass (28.89 V) | pass, unchanged |
| s2_hover | pack current within 8 % of the sizing estimate | pass (42.3 A) | pass (42.8 A) | pass, unchanged |
| s3_spoolup | soc90: pack current peak <= 65 A (flight study peak 68 A at 27 V on 8S) | pass | pass | pass, unchanged |
| s3_spoolup | soc90: bus never below 26.4 V | pass | pass | pass, unchanged |
| s3_spoolup | soc90: modulation <= 1.0 (current loop not voltage-starved) | pass | pass | pass, unchanged |
| s3_spoolup | soc90: both rotors reach 95 % of hover speed within 4 s | pass | pass | pass, unchanged |
| s3_spoolup | soc15: pack current peak <= 65 A (flight study peak 68 A at 27 V on 8S) | pass | pass | pass, unchanged |
| s3_spoolup | soc15: bus never below 26.4 V | FAIL | pass | FIXED by design2 |
| s3_spoolup | soc15: modulation <= 1.0 (current loop not voltage-starved) | pass | pass | pass, unchanged |
| s3_spoolup | soc15: both rotors reach 95 % of hover speed within 4 s | pass | pass | pass, unchanged |
| s4_decel | a_bms_closed: bus peak <= 36 V (TVS stand-off, below its 40 V breakdown) | pass | pass | pass, unchanged |
| s4_decel | a_bms_closed: bus peak <= 45 V (hard limit: 50 V bank capacitors with 10 percent margin, 80 V FETs) | pass | pass | pass, unchanged |
| s4_decel | b_bms_charge_oc_trip_at_25A: bus peak <= 36 V (TVS stand-off, below its 40 V breakdown) | FAIL (43.3 V) | FAIL (43.3 V) | FAIL, unchanged |
| s4_decel | b_bms_charge_oc_trip_at_25A: bus peak <= 45 V (hard limit: 50 V bank capacitors with 10 percent margin, 80 V FETs) | pass | pass | pass, unchanged |
| s5_servo_stall | idle: V12 within 11.4 to 12.6 V and 3.3 V rail within 3.2 to 3.4 V | pass (3.3 V min 3.299 V) | pass (3.3 V min 3.328 V) | pass, unchanged |
| s5_servo_stall | power-up: hot-swap inrush per ring <= 2 A (stiff source, 5 ms ring ramp, hot-swap limit 10 A) | FAIL (3.36 A per ring (peak)) | FAIL (2.15 A per ring (peak)) | FAIL, unchanged |
| s5_servo_stall | one big stall: V12 >= 11.4 V | pass (11.82 V) | pass (11.82 V) | pass, unchanged |
| s5_servo_stall | one big stall: 3.3 V >= 3.2 V | pass (3.299 V) | pass (3.328 V) | pass, unchanged |
| s5_servo_stall | one big stall: current per ring <= 2 A | pass | pass | pass, unchanged |
| s5_servo_stall | six stalled: 3.3 V >= 3.0 V for the whole run (MCU stays up) | FAIL (-0.002 V min) | pass (3.328 V min) | FIXED by design2 |
| s5_servo_stall | six stalled: current per ring <= 2 A | pass | pass | pass, unchanged |
| s5_servo_stall | six stalled: at least one eFuse trips within 40 ms | FAIL | FAIL | FAIL, unchanged |
| s5_servo_stall | CRITERION CHANGED AFTER SEEING THE RESULT (the line above fails on a turn-on spike of the behavioural eFuse): power-up 1 ms mean inrush per ring <= 2 A | - | pass (0.25 A per ring (1 ms mean)) | LABELLED CHANGE: criterion added after seeing a result: pass |
| s6_ring_dropout | 1ms_idle_noshed: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 1ms_idle_noshed: inrush after the contact returns <= 11 A | pass | pass | pass, unchanged |
| s6_ring_dropout | 1ms_idle_noshed: 12 V stays >= 11.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 1ms_idle_shed: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 1ms_idle_shed: inrush after the contact returns <= 11 A | pass | pass | pass, unchanged |
| s6_ring_dropout | 1ms_idle_shed: 12 V stays >= 11.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 1ms_one_noshed: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 1ms_one_noshed: inrush after the contact returns <= 11 A | pass | pass | pass, unchanged |
| s6_ring_dropout | 1ms_one_noshed: 12 V stays >= 11.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 1ms_one_shed: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 1ms_one_shed: inrush after the contact returns <= 11 A | pass | pass | pass, unchanged |
| s6_ring_dropout | 1ms_one_shed: 12 V stays >= 11.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 10ms_idle_noshed: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 10ms_idle_noshed: inrush after the contact returns <= 11 A | pass | pass | pass, unchanged |
| s6_ring_dropout | 10ms_idle_shed: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 10ms_idle_shed: inrush after the contact returns <= 11 A | pass | pass | pass, unchanged |
| s6_ring_dropout | 10ms_one_noshed: 3.3 V stays >= 3.0 V | FAIL | pass | FIXED by design2 |
| s6_ring_dropout | 10ms_one_noshed: inrush after the contact returns <= 11 A | pass | pass | pass, unchanged |
| s6_ring_dropout | 10ms_one_shed: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 10ms_one_shed: inrush after the contact returns <= 11 A | pass | pass | pass, unchanged |
| s7_signal_integrity | RS-485 through the ring: 0 bit errors with ring noise and 2 A in the neighbouring power ring | pass | pass | pass, unchanged |
| s7_signal_integrity | RS-485 eye opening >= 400 mV at the receiver (2 x the 200 mV threshold) | pass | pass | pass, unchanged |
| s7_signal_integrity | TTL servo bus: high level at the far servo >= 0.7 Vcc (2.31 V) | pass | pass | pass, unchanged (but the v2 bus is open drain: see s7b) |
| s7_signal_integrity | TTL servo bus: low level at the far servo <= 0.3 Vcc (0.99 V) | pass | pass | pass, unchanged (but the v2 bus is open drain: see s7b) |
| s7_signal_integrity | TTL servo bus: 10-90 percent rise time <= 40 percent of a bit (400 ns) | pass | pass | pass, unchanged (but the v2 bus is open drain: see s7b) |
| s7_signal_integrity | TTL servo bus: 0 bit errors | pass | pass | pass, unchanged (but the v2 bus is open drain: see s7b) |
| s8_short | a_12V_connector: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s8_short | a_12V_connector: the eFuse latches within 25 ms | pass | pass | pass, unchanged |
| s8_short | a_12V_connector: current per ring <= 2 A after the latch | pass | pass | pass, unchanged |
| s8_short | b_6V_connector: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s8_short | b_6V_connector: the eFuse latches within 25 ms | pass | pass | pass, unchanged |
| s8_short | b_6V_connector: current per ring <= 2 A after the latch | pass | pass | pass, unchanged |
| s8_short | c_12V_rail: 3.3 V stays >= 3.0 V (short in front of the eFuses) | FAIL (-1.224 V min) | pass (3.328 V min) | FIXED by design2 |
| s8_short | c_12V_rail: current per ring <= 2 A | pass | pass | pass, unchanged |
| s9_bms_cutoff | the BMS trips and opens the discharge switch | pass | pass | pass, unchanged |
| s9_bms_cutoff | bus never above 40 V (regeneration into the open switch) | pass | pass | pass, unchanged |
| s9_bms_cutoff | ESC 12 V rail never above 14 V after the trip | pass | pass | pass, unchanged |
| s9_bms_cutoff | after the trip the ESC logic keeps running or comes back (control is regained) | FAIL (logic down 3.2 ms after the trip) | FAIL (logic down 3.1 ms after the trip) | FAIL, unchanged |
| s9_bms_cutoff | after the restart of the MCU the current stays <= 50 A (flying start does not spike)  [NOT EVALUATED: no restart happened, so this counts as not met] | FAIL | FAIL | FAIL, unchanged |
| s_a1_power | power-up order: 12 V rail first, then 5 V (3.5 V), then the LDO output, then 3V3D | pass | pass | pass, unchanged |
| s_a1_power | 3V3D never above 3.6 V during power-up (MCU absolute maximum margin) | pass | pass | pass, unchanged |
| s_a1_power | after 3V3D first crosses 3.0 V it never falls back below 3.0 V (one clean rise, no restart loop of the MCU) | pass | pass | pass, unchanged |
| s_a1_power | 3V3D steady value between 3.1 and 3.4 V | pass | pass | pass, unchanged |
| s_a1_power | FAULT_N (ESC A) stays below 0.5 V through power-up, sag and collapse (MCU stub is not driving MOTOR_EN here, so this is the default state) | pass | pass | pass, unchanged |
| s_a1_power | 2.8 A servo move: 5 V rail moves by less than 50 mV | pass | pass | pass, unchanged |
| s_a1_power | 2.8 A servo move: 3V3D moves by less than 30 mV | pass | pass | pass, unchanged |
| s_a1_power | bus sag to 14.5 V for 20 ms: 12 V rail stays above 11.5 V | pass | pass | pass, unchanged |
| s_a1_power | bus sag to 14.5 V for 20 ms: 3V3D stays above the MCU brown-out level | pass | pass | pass, unchanged |
| s_a1_power | 12 V buck turn-off by the enable divider: 12 V rail falls below 11 V within 10 ms of an 8 V bus | pass | pass | pass, unchanged |
| s_a1_power | brownout (8 V bus, 20 ms): the hold-up of 3V3D above the MCU brown-out level is MEASURED and recorded (it is short; the MCU resets and re-boots disarmed, that is the designed response) | pass | pass | pass, unchanged |
| s_a1_power | after the bus returns, 3V3D is back above 3.0 V within 30 ms | pass | pass | pass, unchanged |
| s_a1_power | through the collapse FAULT_N never goes high (motors stay disabled) | pass | pass | pass, unchanged |
| s_a2_adc | static charge-sharing error of the multiplexed sampling capacitor under 0.5 LSB on every channel (worst order: low and high alternating) | pass | not rerun | unchanged by design2 (not rerun: flight board only, nothing in design2 changes it) |
| s_a2_adc | pack voltage channel reaches 1.5 LSB within 10 ms of a full-scale step (time constant 0.43 ms) | pass | not rerun | unchanged by design2 (not rerun: flight board only, nothing in design2 changes it) |
| s_a2_adc | current, 12 V, 5 V, temperature channels within 1.5 LSB in 2 scans or less (2 ms) | pass | not rerun | unchanged by design2 (not rerun: flight board only, nothing in design2 changes it) |
| s_a2_adc | bus collapse (33 V to 8 V in 0.5 ms) is seen at the ADC pin below 20 V within 2 ms, so the worst-case detection with a 1 kHz scan is under 3 ms | pass | not rerun | unchanged by design2 (not rerun: flight board only, nothing in design2 changes it) |
| s_a2_adc | 100 mV pk-pk of 20 kHz ripple on the current sense is attenuated by the 1.6 kHz low-pass to under 20 mV pk-pk at the pin | pass | not rerun | unchanged by design2 (not rerun: flight board only, nothing in design2 changes it) |
| s_a3_buses | ring link: 0 bit errors at 1 Mbit/s through the slip ring model (flight master end as on the board) | pass | not rerun | unchanged by design2 (not rerun: flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | ring link: eye at the rotor board at least 400 mV | pass | not rerun | unchanged by design2 (not rerun: flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | ring link: idle bus (no driver) above +200 mV differential: fail-safe bias works | pass | not rerun | unchanged by design2 (not rerun: flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | sensor link: 0 bit errors and eye >= 400 mV without noise | pass | not rerun | unchanged by design2 (not rerun: flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | sensor link with injected 20 kHz inverter noise (0.5 V common mode, 50 mV differential, 20 ns edges): 0 bit errors | pass | not rerun | unchanged by design2 (not rerun: flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | sensor link idle (no driver) above +200 mV: the flight-end bias works with the sensor end terminated and unbiased | pass | not rerun | unchanged by design2 (not rerun: flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | steering bus: high level at the far servo >= 0.7 Vcc (2.31 V) | pass | not rerun | unchanged by design2 (not rerun: flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | steering bus: low level <= 0.3 Vcc (0.99 V) | pass | not rerun | unchanged by design2 (not rerun: flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | steering bus: 10-90 % rise <= 400 ns | pass | not rerun | unchanged by design2 (not rerun: flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | steering bus: 0 bit errors | pass | not rerun | unchanged by design2 (not rerun: flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a4_kill | power-up, MCU not booted: FAULT_N (ESC A) is low (motors disabled) at 20 ms [push-pull output, the 10 k pull-down of the ESC side is in the testbench] | pass | pass | pass, unchanged |
| s_a4_kill | power-up: BMS DFETOFF stays low (pack stays closed) before the firmware runs | pass | pass | pass, unchanged |
| s_a4_kill | MOTOR_EN with e-stop and arm closed releases FAULT_N within 1 ms | pass | pass | pass, unchanged |
| s_a4_kill | e-stop loop opened: FAULT_N low within 1 ms, no MCU involved | pass | pass | pass, unchanged |
| s_a4_kill | MCU hang: FAULT_N low within 15 ms of the last kick (10 ms watchdog + chain) | pass | pass | pass, unchanged |
| s_a4_kill | MCU hang: DFETOFF high (pack opened) within 50 ms of the last kick | pass | pass | pass, unchanged |
| s_a4_kill | after the MCU kicks again at 200 ms the kill stays latched: FAULT_N still low at 240 ms | pass | pass | pass, unchanged |
| s_a4_kill | ... and DFETOFF still high at 240 ms | pass | pass | pass, unchanged |
| s_a4_kill | software KILL_REQ: FAULT_N low within 1 ms and DFETOFF within 50 ms, latched | pass | pass | pass, unchanged |
| s_a4_kill | MCU never boots: FAULT_N stays low (motors off) and DFETOFF stays low (the pack is NOT killed by a dead MCU: the watchdog is armed by firmware) | pass | pass | pass, unchanged |
| s_a4_kill | flight 3.3 V lost with the motors running: FAULT_N goes low within 1 ms with no firmware (dead flight board = fault) | pass | pass | pass, unchanged |
| s_a4_kill | ... and the pack is NOT opened by that (DFETOFF stays below 0.3 V; the 100 k pull-down holds it) | pass | pass | pass, unchanged |
| s_a4_kill | design2: ESC BRK_N (TIM1_BKIN input) is low at 20 ms while FAULT_N is low (real ESC AND gate and pull-downs on the net) | - | pass | LABELLED CHANGE: criterion added after seeing a result: pass |
| s_a5_imu_noise | attenuation from V3V3_IN to the IMU supply 3V3S at 10 kHz is at least 40 dB | pass | not rerun | unchanged by design2 (not rerun: flight and sensor boards only) |
| s_a5_imu_noise | 50 mV pk-pk 10 kHz noise with 50 ns edges on V3V3_IN leaves under 1 mV pk-pk at the IMU supply | pass | not rerun | unchanged by design2 (not rerun: flight and sensor boards only) |
| s_a5_imu_noise | the 10 kHz spectral line at the IMU supply is under 500 uV amplitude (assumed target, half of 1 mV pk-pk) | pass | not rerun | unchanged by design2 (not rerun: flight and sensor boards only) |
| s_imu_mount | chosen mount (20 Hz, damping ratio 0.3): transmissibility at 100 Hz under 0.15 and at 430 Hz under 0.03 | pass | not rerun | unchanged by design2 (not rerun: sensor board only) |
| s_imu_mount | chosen mount: static sag under 1.5 mm (room in the 8 mm slot) | pass | not rerun | unchanged by design2 (not rerun: sensor board only) |
| s_imu_mount | chosen mount does NOT remove 1P by itself (transmissibility at 28 Hz above 0.5): the firmware notch is required, as in the requirements | pass | not rerun | unchanged by design2 (not rerun: sensor board only) |
| s_imu_mount | chosen mount: phase lag at 8 Hz of the IMU motion relative to the body under 40 degrees (attitude loop margin must be checked with the real loop) | pass | not rerun | unchanged by design2 (not rerun: sensor board only) |
| s1_powerup_soc100 | precharge peak current <= 2 A | - | pass | new, pass |
| s1_powerup_soc100 | main switch closed within 150 ms | - | pass | new, pass |
| s1_powerup_soc100 | peak current after close <= 15 A | - | pass | new, pass |
| s1_powerup_soc100 | ESC 12 V rail <= 13.5 V | - | pass | new, pass |
| s1_powerup_soc100 | ESC 3.3 V rail <= 3.6 V | - | pass | new, pass |
| s1_powerup_soc100 | energy per precharge resistor <= 0.3 J | - | pass | new, pass |
| s1b_precharge_exit | VPRE_1.5: peak current after close <= 15 A and closed within 150 ms | - | FAIL | new, FAIL |
| s1b_precharge_exit | VPRE_1.0: peak current after close <= 15 A and closed within 150 ms | - | pass | new, pass |
| s1b_precharge_exit | VPRE_0.5: peak current after close <= 15 A and closed within 150 ms | - | pass | new, pass |
| s_ocbrk | a: flight board running: BRK_N high (>= 3.0 V) before it dies | - | pass | new, pass |
| s_ocbrk | a: dead flight board: BRK_N below 1.0 V within 10 us | - | pass | new, pass |
| s_ocbrk | d: before the flight board drives FAULT_N high (3 ms) BRK_N never above 0.5 V | - | pass | new, pass |
| s_ocbrk | b_pos: BRK_N goes low and the current at that moment is within +-3 A of 60 A | - | pass | new, pass |
| s_ocbrk | b_neg: BRK_N goes low and the current at that moment is within +-3 A of 60 A | - | pass | new, pass |
| s_ocbrk | c: 55 A peak (below the 60 A trip) does not pull BRK_N low | - | pass | new, pass |
| s_ocbrk | window accuracy (1 % resistors, 5 mV offset, 0.5 % gain, 1 % shunt, V3V3 +-3 %): trip between 50 A and 75 A on both sides | - | pass | new, pass |
| s_ringfeed | ring-feed inrush per ring <= 2 A at 3 kV/s (stiff source, three V+ rings in parallel) | - | FAIL | new, FAIL |
| s_ringfeed | ring reaches its final voltage within 25 ms at 3 kV/s | - | pass | new, pass |
| s_ringfeed | CRITERION CHANGED AFTER SEEING THE RESULT (the first line fails on a turn-on spike of the behavioural eFuse): 1 ms mean inrush per ring <= 2 A at 3 kV/s | - | pass | labelled sensitivity or changed line: pass |
| s7b_servo_bus_od | R 4700 ohm: far servo high level at the bit centre >= 0.7 Vcc (2.31 V) | - | FAIL | new, FAIL |
| s7b_servo_bus_od | R 4700 ohm: 10-90 percent rise time <= 400 ns (40 percent of a bit) | - | FAIL | new, FAIL |
| s7b_servo_bus_od | R 4700 ohm: 0 bit errors | - | pass | new, pass |
| s7b_servo_bus_od | R 2200 ohm: far servo high level at the bit centre >= 0.7 Vcc (2.31 V) | - | pass | new, pass |
| s7b_servo_bus_od | R 2200 ohm: 10-90 percent rise time <= 400 ns (40 percent of a bit) | - | FAIL | new, FAIL |
| s7b_servo_bus_od | R 2200 ohm: 0 bit errors | - | pass | new, pass |
| s7b_servo_bus_od | R 1000 ohm: far servo high level at the bit centre >= 0.7 Vcc (2.31 V) | - | pass | new, pass |
| s7b_servo_bus_od | R 1000 ohm: 10-90 percent rise time <= 400 ns (40 percent of a bit) | - | pass | new, pass |
| s7b_servo_bus_od | R 1000 ohm: 0 bit errors | - | pass | new, pass |
| s_logic_sag | bus sag to the 27 V warning: 12 V rail >= 11.4 V and 3.3 V rail >= 3.2 V | - | pass | new, pass |
| s_logic_sag | bus sag to the BMS trip level 22.4 V (2.8 V per cell loaded): 12 V >= 11.4 V and 3.3 V >= 3.2 V | - | pass | new, pass |
| s_logic_sag | bus cut at 24 V with no regeneration: the 3.3 V rail holds above 2.7 V for at least 10 ms (time for a safe state write [assumed]) | - | pass | new, pass |
| s_pack | R 30 mohm: the warning (27.04 V falling) comes BEFORE the BMS trip or the empty pack at hover | - | pass | new, pass |
| s_pack | R 30 mohm: warning to trip at least 60 s at hover (landing time [assumed]) | - | FAIL | new, FAIL |
| s_pack | R 30 mohm: a 58 A climb transient does not re-arm the warning (hysteresis 1.0 V larger than the extra sag) | - | pass | new, pass |
| s_pack | R 30 mohm: loaded pack voltage at 58 A and full charge above the 8 x 3.0 V = 24 V logic-supply floor | - | pass | new, pass |
| s_pack | R 40 mohm: the warning (27.04 V falling) comes BEFORE the BMS trip or the empty pack at hover | - | pass | new, pass |
| s_pack | R 40 mohm: warning to trip at least 60 s at hover (landing time [assumed]) | - | FAIL | new, FAIL |
| s_pack | R 40 mohm: a 58 A climb transient does not re-arm the warning (hysteresis 1.0 V larger than the extra sag) | - | pass | new, pass |
| s_pack | R 40 mohm: loaded pack voltage at 58 A and full charge above the 8 x 3.0 V = 24 V logic-supply floor | - | pass | new, pass |
| s_pack | R 50 mohm: the warning (27.04 V falling) comes BEFORE the BMS trip or the empty pack at hover | - | pass | new, pass |
| s_pack | R 50 mohm: warning to trip at least 60 s at hover (landing time [assumed]) | - | FAIL | new, FAIL |
| s_pack | R 50 mohm: a 58 A climb transient does not re-arm the warning (hysteresis 1.0 V larger than the extra sag) | - | pass | new, pass |
| s_pack | R 50 mohm: loaded pack voltage at 58 A and full charge above the 8 x 3.0 V = 24 V logic-supply floor | - | pass | new, pass |
| s_pack | R 60 mohm: the warning (27.04 V falling) comes BEFORE the BMS trip or the empty pack at hover | - | pass | new, pass |
| s_pack | R 60 mohm: warning to trip at least 60 s at hover (landing time [assumed]) | - | pass | new, pass |
| s_pack | R 60 mohm: a 58 A climb transient does not re-arm the warning (hysteresis 1.0 V larger than the extra sag) | - | pass | new, pass |
| s_pack | R 60 mohm: loaded pack voltage at 58 A and full charge above the 8 x 3.0 V = 24 V logic-supply floor | - | pass | new, pass |
| s_sol | pull-in reaches 90 percent of V/R within 20 ms | - | pass | new, pass |
| s_sol | hold current mean within 0.20 to 0.30 A (set 0.25 A) [GAIN 1e4] | - | pass | new, pass |
| s_sol | hold heating at most 10 percent of the continuous full-voltage heating | - | pass | new, pass |
| s_sol | chopping frequency between 1 kHz and 20 kHz (audible and EMI limits [assumed]) [GAIN 1e4] | - | FAIL | new, FAIL |
| s_sol | Q1 hold dissipation at most 0.5 W (SOT-223, no heat sink [assumed limit]) [GAIN 1e4] | - | FAIL | new, FAIL |
| s_sol | coil current is zero 10 ms after EN_SOL falls | - | pass | new, pass |
| s_sol | SENSITIVITY with the soft default comparator (GAIN 100): chopping frequency between 1 kHz and 20 kHz | - | FAIL | labelled sensitivity or changed line: FAIL |
| s_sol | SENSITIVITY with the soft default comparator (GAIN 100): Q1 hold dissipation at most 0.5 W | - | FAIL | labelled sensitivity or changed line: FAIL |
| s_sol | REPORTED, not a pass criterion of the driver: the repo solenoid (8 x 5 mm, 6 g) can pull in over 9 mm: ampere-turns needed <= 100 (heating-limited) | - | FAIL | new, FAIL |
| s_thermal | hover: housing at 184 s at most 60 C (PLA class limit [assumed]) | - | pass | new, pass |
| s_thermal | hover: FET junction at 184 s at most 125 C | - | pass | new, pass |
| s_thermal | max thrust held for 184 s: housing at most 60 C | - | FAIL | new, FAIL |
| s_thermal | max thrust held for 184 s: FET junction at most 125 C | - | pass | new, pass |
| s_thermal | hover steady state (if it were held for ever): housing at most 60 C | - | FAIL | new, FAIL |
| pin_crosscheck | firmware pins against the schematic nets, 221 checks | - | 214 ok, 7 documented changes, 0 fail | new, pass |
| fitcheck | esc board area and height against the body2 volume (box 51.5 x 44 x 12 mm minus 1.5 mm wall all round (wall [assumed]): board 48.5 x 41, 9 mm inside) | - | area fill 1.059, tallest 10.0 + 1.6 mm vs 9.0 | new, FAIL |
| fitcheck | power board area and height against the body2 volume (50 x 50 mm, 8 mm high) | - | area fill 0.535, tallest 5.8 + 1.6 mm vs 8.0 | new, pass |
| fitcheck | rotor board area and height against the body2 volume (ring OD 71.2 mm, ID 52 mm; slot 6 mm, needed 5.6 mm (board 1.6 mm + parts 4.0 mm)) | - | area fill 0.849, tallest 4.0 + 1.6 mm vs 5.6 | new, pass |
| fitcheck | bms board area and height against the body2 volume (62 x 30 x 8 mm) | - | area fill 0.467, tallest 2.7 + 1.6 mm vs 8.0 | new, pass |
| fit_body2 (body_housings copy) | lock-bolt housings of all four arms are at least 10 mm from the ESC box body2_now_51.5x44x12; box far top corner at least 1 mm inside the shell | - | 31.04 mm to the closest housing part; 7.99 mm to the shell; 6.5 mm to the tray | new, pass (10 mm and 1 mm are my own limits [assumed]) |
| fit_body2 (body_housings copy) | lock-bolt housings of all four arms are at least 10 mm from the ESC box v2_needed_58.5x49.9x14.6; box far top corner at least 1 mm inside the shell | - | 29.07 mm to the closest housing part; 1.17 mm to the shell; 3.9 mm to the tray | new, pass (10 mm and 1 mm are my own limits [assumed]) |
| esc pcb (pcbnew) | ESC placement fits the reserved outline [48.5, 41.0] | - | needs [55.5, 46.9]; own DRC 0 violations | new, FAIL |
| boards | esc: own ERC errors 0 and KiCad netlist equals the SPICE netlist | - | ERC 0 errors, consistent True | new, pass |
| boards | rotor: own ERC errors 0 and KiCad netlist equals the SPICE netlist | - | ERC 0 errors, consistent True | new, pass |
| boards | power: own ERC errors 0 and KiCad netlist equals the SPICE netlist | - | ERC 0 errors, consistent True | new, pass |
| boards | bms: own ERC errors 0 and KiCad netlist equals the SPICE netlist | - | ERC 0 errors, consistent True | new, pass |
| s1_powerup | PARAMETER CHANGED: BMS precharge-exit threshold VPRE | 1.5 V | 1.0 V | CHANGED by design2 after s1b: at 1.5 V the current after the switch closes is 24.8 A, at 1.0 V 2.9 A, at 0.5 V 6.7 A [sim]; close time 82.5 -> 92.8 ms in S1 |
| s7_signal_integrity | PARAMETER CHANGED: servo bus pull-up and type | push-pull, 4.7 k [repo v1] | open drain, 1 k | CHANGED by design2 after s7b: 4.7 k and 2.2 k fail the 400 ns rise criterion, 1 k passes; the S7 TTL lines still pass but model the old push-pull bus |
| s9_bms_cutoff | PARAMETER CHANGED: scenario start SOC and trip level (not the BMS design level) | SOC 0.12, 3.45 V per cell | SOC 0.3, 3.55 V per cell | CHANGED by design2: the co-sim stops at the BMS close for the first scenario; the trip level is a scenario knob that forces a hard trip at hover, the BMS design level is 2.8 V per cell loaded |
| s_pack / power board | PARAMETER (proposal, not built): UV warning threshold | 27.04 V falling [v2 as built] | 28.0 V falling proposed | NOT CHANGED: decision for Forest, a voltage-only warning at 28 V fires on a 58 A climb at 50 percent charge for packs of 50 mohm and more [calc from s_pack.json] |
