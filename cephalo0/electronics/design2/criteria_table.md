| sim | criterion | stage 6 | now (v3) | verdict |
|---|---|---|---|---|
| s1_powerup | precharge peak current <= 2 A | pass (1.46 A) | pass (1.46 A) | pass, unchanged |
| s1_powerup | main switch closed within 150 ms | pass (92.8 ms) | pass (129.9 ms) | pass, unchanged: still inside 150 ms [assumed]: the two 200 uF hold-up banks slow the precharge, 20 ms of margin are left |
| s1_powerup | peak current after close <= 15 A | pass (7.5 A) | pass (2.0 A) | pass, unchanged |
| s1_powerup | ESC 12 V rail <= 13.5 V | pass (12.58 V) | pass (12.61 V) | pass, unchanged |
| s1_powerup | ESC 3.3 V rail <= 3.6 V | pass (3.38 V) | pass (3.39 V) | pass, unchanged |
| s1_powerup | energy per precharge resistor <= 0.3 J | pass (0.189 J) | pass (0.259 J) | pass, unchanged: still inside 0.3 J [assumed pulse rating]: the hold-up banks add energy, 0.26 J of 0.3 J |
| s1_powerup_soc100 | precharge peak current <= 2 A | pass | pass | pass, unchanged |
| s1_powerup_soc100 | main switch closed within 150 ms | pass (93.2 ms) | pass (130.5 ms) | pass, unchanged: same cause as S1 |
| s1_powerup_soc100 | peak current after close <= 15 A | pass (2.9 A) | pass (7.9 A) | pass, unchanged |
| s1_powerup_soc100 | ESC 12 V rail <= 13.5 V | pass | pass | pass, unchanged |
| s1_powerup_soc100 | ESC 3.3 V rail <= 3.6 V | pass | pass | pass, unchanged |
| s1_powerup_soc100 | energy per precharge resistor <= 0.3 J | pass (0.198 J) | pass (0.272 J) | pass, unchanged: same cause as S1: 0.27 J of 0.3 J |
| s1b_precharge_exit | VPRE_1.5: peak current after close <= 15 A and closed within 150 ms | FAIL | FAIL | FAIL, unchanged |
| s1b_precharge_exit | VPRE_1.0: peak current after close <= 15 A and closed within 150 ms | pass | pass | pass, unchanged |
| s1b_precharge_exit | VPRE_0.5: peak current after close <= 15 A and closed within 150 ms | pass | FAIL | REGRESSED in v3 |
| s2_hover | rotor speeds within 0.5 % of hover | pass | pass | pass, unchanged |
| s2_hover | torque within 3 % of the hover torque | pass | pass | pass, unchanged |
| s2_hover | duty headroom: modulation index <= 0.95 of the SVPWM limit | pass (mod 0.845) | pass (mod 0.845) | pass, unchanged |
| s2_hover | bus >= 26.4 V (flight cut-off) | pass (28.89 V) | pass (28.89 V) | pass, unchanged |
| s2_hover | pack current within 8 % of the sizing estimate | pass (42.8 A) | pass (42.8 A) | pass, unchanged |
| s3_spoolup | soc90: pack current peak <= 65 A (flight study peak 68 A at 27 V on 8S) | pass | pass | pass, unchanged |
| s3_spoolup | soc90: bus never below 26.4 V | pass | pass | pass, unchanged |
| s3_spoolup | soc90: modulation <= 1.0 (current loop not voltage-starved) | pass | pass | pass, unchanged |
| s3_spoolup | soc90: both rotors reach 95 % of hover speed within 4 s | pass | pass | pass, unchanged |
| s3_spoolup | soc15: pack current peak <= 65 A (flight study peak 68 A at 27 V on 8S) | pass | pass | pass, unchanged |
| s3_spoolup | soc15: bus never below 26.4 V | pass | pass | pass, unchanged |
| s3_spoolup | soc15: modulation <= 1.0 (current loop not voltage-starved) | pass | pass | pass, unchanged |
| s3_spoolup | soc15: both rotors reach 95 % of hover speed within 4 s | pass | pass | pass, unchanged |
| s4_decel | a_bms_closed: bus peak <= 36 V (TVS stand-off, below its 40 V breakdown) | pass | pass | pass, unchanged |
| s4_decel | a_bms_closed: bus peak <= 45 V (hard limit: 50 V bank capacitors with 10 percent margin, 80 V FETs) | pass | pass | pass, unchanged |
| s4_decel | b_bms_charge_oc_trip_at_25A: bus peak <= 36 V (TVS stand-off, below its 40 V breakdown) | FAIL (43.3 V) | FAIL (43.3 V) | FAIL, unchanged |
| s4_decel | b_bms_charge_oc_trip_at_25A: bus peak <= 45 V (hard limit: 50 V bank capacitors with 10 percent margin, 80 V FETs) | pass | pass | pass, unchanged |
| s5_servo_stall | idle: V12 within 11.4 to 12.6 V and 3.3 V rail within 3.2 to 3.4 V | pass (3.3 V min 3.328 V) | pass (3.3 V min 3.328 V) | pass, unchanged |
| s5_servo_stall | power-up: hot-swap inrush per ring <= 2 A (stiff source, 5 ms ring ramp, hot-swap limit 5.5 A in v3, 10 A in stage 6) | FAIL (2.15 A per ring (peak)) | pass (1.83 A per ring (peak)) | FIXED in v3 (condition text changed: (stiff source, 5 ms ring ramp, hot-swap limit 5.5 A in v3, 10 A in stage 6)): FIXED only as a side effect: hot-swap limit now 5.5 A (was 10 A) clips the same model spike; the 1 ms mean (0.25 A) did not change |
| s5_servo_stall | CRITERION CHANGED AFTER SEEING THE RESULT (the line above fails on a turn-on spike of the behavioural eFuse): power-up 1 ms mean inrush per ring <= 2 A | pass (0.25 A per ring (1 ms mean)) | pass (0.25 A per ring (1 ms mean)) | pass, unchanged |
| s5_servo_stall | one big stall: V12 >= 11.4 V | pass (11.82 V) | pass (11.92 V) | pass, unchanged |
| s5_servo_stall | one big stall: 3.3 V >= 3.2 V | pass (3.328 V) | pass (3.328 V) | pass, unchanged |
| s5_servo_stall | one big stall: current per ring <= 2 A | pass | pass | pass, unchanged |
| s5_servo_stall | six stalled: 3.3 V >= 3.0 V for the whole run (MCU stays up) | pass (3.328 V min) | pass (3.328 V min) | pass, unchanged |
| s5_servo_stall | six stalled: current per ring <= 2 A | pass | pass | pass, unchanged |
| s5_servo_stall | six stalled: at least one eFuse trips within 40 ms | FAIL | FAIL | FAIL, unchanged |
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
| s6_ring_dropout | 10ms_one_noshed: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 10ms_one_noshed: inrush after the contact returns <= 11 A | pass | pass | pass, unchanged |
| s6_ring_dropout | 10ms_one_shed: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 10ms_one_shed: inrush after the contact returns <= 11 A | pass | pass | pass, unchanged |
| s7_signal_integrity | RS-485 through the ring: 0 bit errors with ring noise and 2 A in the neighbouring power ring | pass | pass | pass, unchanged |
| s7_signal_integrity | RS-485 eye opening >= 400 mV at the receiver (2 x the 200 mV threshold) | pass | pass | pass, unchanged |
| s7_signal_integrity | TTL servo bus: high level at the far servo >= 0.7 Vcc (2.31 V) | pass | pass | pass, unchanged |
| s7_signal_integrity | TTL servo bus: low level at the far servo <= 0.3 Vcc (0.99 V) | pass | pass | pass, unchanged |
| s7_signal_integrity | TTL servo bus: 10-90 percent rise time <= 40 percent of a bit (400 ns) | pass | pass | pass, unchanged |
| s7_signal_integrity | TTL servo bus: 0 bit errors | pass | pass | pass, unchanged |
| s7b_servo_bus_od | R 4700 ohm: far servo high level at the bit centre >= 0.7 Vcc (2.31 V) | FAIL | FAIL | FAIL, unchanged |
| s7b_servo_bus_od | R 4700 ohm: 10-90 percent rise time <= 400 ns (40 percent of a bit) | FAIL | FAIL | FAIL, unchanged |
| s7b_servo_bus_od | R 4700 ohm: 0 bit errors | pass | pass | pass, unchanged |
| s7b_servo_bus_od | R 2200 ohm: far servo high level at the bit centre >= 0.7 Vcc (2.31 V) | pass | pass | pass, unchanged |
| s7b_servo_bus_od | R 2200 ohm: 10-90 percent rise time <= 400 ns (40 percent of a bit) | FAIL | FAIL | FAIL, unchanged |
| s7b_servo_bus_od | R 2200 ohm: 0 bit errors | pass | pass | pass, unchanged |
| s7b_servo_bus_od | R 1000 ohm: far servo high level at the bit centre >= 0.7 Vcc (2.31 V) | pass | pass | pass, unchanged |
| s7b_servo_bus_od | R 1000 ohm: 10-90 percent rise time <= 400 ns (40 percent of a bit) | pass | pass | pass, unchanged |
| s7b_servo_bus_od | R 1000 ohm: 0 bit errors | pass | pass | pass, unchanged |
| s8_short | a_12V_connector: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s8_short | a_12V_connector: the eFuse latches within 25 ms | pass | pass | pass, unchanged |
| s8_short | a_12V_connector: current per ring <= 2 A after the latch | pass | pass | pass, unchanged |
| s8_short | b_6V_connector: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s8_short | b_6V_connector: the eFuse latches within 25 ms | pass | pass | pass, unchanged |
| s8_short | b_6V_connector: current per ring <= 2 A after the latch | pass | pass | pass, unchanged |
| s8_short | c_12V_rail: 3.3 V stays >= 3.0 V (short in front of the eFuses) | pass (3.328 V min) | pass (3.328 V min) | pass, unchanged |
| s8_short | c_12V_rail: current per ring <= 2 A | pass | pass | pass, unchanged |
| s9_bms_cutoff | the BMS trips and opens the discharge switch | pass | pass | pass, unchanged |
| s9_bms_cutoff | bus never above 40 V (regeneration into the open switch) | pass | pass | pass, unchanged |
| s9_bms_cutoff | ESC 12 V rail never above 14 V after the trip | pass | pass | pass, unchanged |
| s9_bms_cutoff | after the trip the ESC logic keeps running or comes back (control is regained) | FAIL (logic outage 3.1 ms) | pass (logic outage 0.0 ms) | FIXED in v3: FIXED by the hold-up path (200 uF behind a diode); S9 itself runs a start SOC of 0.25 and a trip level of 3.5 V per cell as scenario knobs (see the parameter row) |
| s9_bms_cutoff | after the restart of the MCU the current stays <= 50 A (flying start does not spike)  [NOT EVALUATED: no restart happened, so this counts as not met] | FAIL | FAIL | FAIL, unchanged |
| s9_bms_cutoff | [new in v3, after the hold-up capacitors] no MCU reset after the trip (mcu_resets_* counts the power-up reset at t = 0 as one) | - | pass | new line in v3 (labelled, added after seeing a result): pass |
| s_ocbrk | a: flight board running: BRK_N high (>= 3.0 V) before it dies | pass | pass | pass, unchanged |
| s_ocbrk | a: dead flight board: BRK_N below 1.0 V within 10 us | pass | pass | pass, unchanged |
| s_ocbrk | d: before the flight board drives FAULT_N high (3 ms) BRK_N never above 0.5 V | pass | pass | pass, unchanged |
| s_ocbrk | b_pos: BRK_N goes low and the current at that moment is within +-3 A of 60 A | pass | pass | pass, unchanged |
| s_ocbrk | b_neg: BRK_N goes low and the current at that moment is within +-3 A of 60 A | pass | pass | pass, unchanged |
| s_ocbrk | c: 55 A peak (below the 60 A trip) does not pull BRK_N low | pass | pass | pass, unchanged |
| s_ocbrk | window accuracy (1 % resistors, 5 mV offset, 0.5 % gain, 1 % shunt, V3V3 +-3 %): trip between 50 A and 75 A on both sides | pass | pass | pass, unchanged |
| s_ringfeed | ring-feed inrush per ring <= 2 A at 3 kV/s (stiff source, three V+ rings in parallel) | FAIL (2.40 A per ring (peak)) | pass (1.84 A per ring (peak)) | FIXED in v3: FIXED only as a side effect: the ring-feed limit is now 5.5 A (was 10 A) and it clips the 10 to 20 us turn-on spike of the behavioural eFuse (7.2 A); the 1 ms mean (0.25 A per ring) did not change |
| s_ringfeed | ring reaches its final voltage within 25 ms at 3 kV/s | pass | pass | pass, unchanged |
| s_ringfeed | CRITERION CHANGED AFTER SEEING THE RESULT (the first line fails on a turn-on spike of the behavioural eFuse): 1 ms mean inrush per ring <= 2 A at 3 kV/s | pass (0.25 A per ring (1 ms mean)) | pass (0.25 A per ring (1 ms mean)) | pass, unchanged |
| s_logic_sag | bus sag to the 27 V warning: 12 V rail >= 11.4 V and 3.3 V rail >= 3.2 V | pass | pass | pass, unchanged |
| s_logic_sag | bus sag to the BMS trip level 22.4 V (2.8 V per cell loaded): 12 V >= 11.4 V and 3.3 V >= 3.2 V | pass | pass | pass, unchanged |
| s_logic_sag | bus cut at 24 V with no regeneration: the 3.3 V rail holds above 2.7 V for at least 10 ms (time for a safe state write [assumed]) | pass | pass | pass, unchanged |
| s_pack | R 30 mohm: the warning (27.04 V falling) comes BEFORE the BMS trip or the empty pack at hover | pass | pass | pass, unchanged |
| s_pack | R 30 mohm: warning to trip at least 60 s at hover (landing time [assumed]) | FAIL | FAIL | FAIL, unchanged |
| s_pack | R 30 mohm: a 58 A climb transient does not re-arm the warning (hysteresis 1.0 V larger than the extra sag) | pass | pass | pass, unchanged |
| s_pack | R 30 mohm: loaded pack voltage at 58 A and full charge above the 8 x 3.0 V = 24 V logic-supply floor | pass | pass | pass, unchanged |
| s_pack | R 40 mohm: the warning (27.04 V falling) comes BEFORE the BMS trip or the empty pack at hover | pass | pass | pass, unchanged |
| s_pack | R 40 mohm: warning to trip at least 60 s at hover (landing time [assumed]) | FAIL | FAIL | FAIL, unchanged |
| s_pack | R 40 mohm: a 58 A climb transient does not re-arm the warning (hysteresis 1.0 V larger than the extra sag) | pass | pass | pass, unchanged |
| s_pack | R 40 mohm: loaded pack voltage at 58 A and full charge above the 8 x 3.0 V = 24 V logic-supply floor | pass | pass | pass, unchanged |
| s_pack | R 50 mohm: the warning (27.04 V falling) comes BEFORE the BMS trip or the empty pack at hover | pass | pass | pass, unchanged |
| s_pack | R 50 mohm: warning to trip at least 60 s at hover (landing time [assumed]) | FAIL | FAIL | FAIL, unchanged |
| s_pack | R 50 mohm: a 58 A climb transient does not re-arm the warning (hysteresis 1.0 V larger than the extra sag) | pass | pass | pass, unchanged |
| s_pack | R 50 mohm: loaded pack voltage at 58 A and full charge above the 8 x 3.0 V = 24 V logic-supply floor | pass | pass | pass, unchanged |
| s_pack | R 60 mohm: the warning (27.04 V falling) comes BEFORE the BMS trip or the empty pack at hover | pass | pass | pass, unchanged |
| s_pack | R 60 mohm: warning to trip at least 60 s at hover (landing time [assumed]) | pass | pass | pass, unchanged |
| s_pack | R 60 mohm: a 58 A climb transient does not re-arm the warning (hysteresis 1.0 V larger than the extra sag) | pass | pass | pass, unchanged |
| s_pack | R 60 mohm: loaded pack voltage at 58 A and full charge above the 8 x 3.0 V = 24 V logic-supply floor | pass | pass | pass, unchanged |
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
| s_a4_kill | power-up, MCU not booted: FAULT_N (ESC A) is low (motors disabled) at 20 ms [push-pull output, the 10 k pull-down of the ESC side is in the testbench] | pass | pass | pass, unchanged |
| s_a4_kill | power-up: BMS DFETOFF stays low (pack stays closed) before the firmware runs | pass | pass | pass, unchanged |
| s_a4_kill | design2: ESC BRK_N (TIM1_BKIN input) is low at 20 ms while FAULT_N is low (real ESC AND gate and pull-downs on the net) | pass | pass | pass, unchanged |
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
| s_a2_adc | static charge-sharing error of the multiplexed sampling capacitor under 0.5 LSB on every channel (worst order: low and high alternating) | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board only, nothing in design2 changes it) |
| s_a2_adc | pack voltage channel reaches 1.5 LSB within 10 ms of a full-scale step (time constant 0.43 ms) | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board only, nothing in design2 changes it) |
| s_a2_adc | current, 12 V, 5 V, temperature channels within 1.5 LSB in 2 scans or less (2 ms) | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board only, nothing in design2 changes it) |
| s_a2_adc | bus collapse (33 V to 8 V in 0.5 ms) is seen at the ADC pin below 20 V within 2 ms, so the worst-case detection with a 1 kHz scan is under 3 ms | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board only, nothing in design2 changes it) |
| s_a2_adc | 100 mV pk-pk of 20 kHz ripple on the current sense is attenuated by the 1.6 kHz low-pass to under 20 mV pk-pk at the pin | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board only, nothing in design2 changes it) |
| s_a3_buses | ring link: 0 bit errors at 1 Mbit/s through the slip ring model (flight master end as on the board) | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | ring link: eye at the rotor board at least 400 mV | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | ring link: idle bus (no driver) above +200 mV differential: fail-safe bias works | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | sensor link: 0 bit errors and eye >= 400 mV without noise | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | sensor link with injected 20 kHz inverter noise (0.5 V common mode, 50 mV differential, 20 ns edges): 0 bit errors | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | sensor link idle (no driver) above +200 mV: the flight-end bias works with the sensor end terminated and unbiased | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | steering bus: high level at the far servo >= 0.7 Vcc (2.31 V) | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | steering bus: low level <= 0.3 Vcc (0.99 V) | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | steering bus: 10-90 % rise <= 400 ns | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | steering bus: 0 bit errors | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a5_imu_noise | attenuation from V3V3_IN to the IMU supply 3V3S at 10 kHz is at least 40 dB | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight and sensor boards only) |
| s_a5_imu_noise | 50 mV pk-pk 10 kHz noise with 50 ns edges on V3V3_IN leaves under 1 mV pk-pk at the IMU supply | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight and sensor boards only) |
| s_a5_imu_noise | the 10 kHz spectral line at the IMU supply is under 500 uV amplitude (assumed target, half of 1 mV pk-pk) | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight and sensor boards only) |
| s_imu_mount | chosen mount (20 Hz, damping ratio 0.3): transmissibility at 100 Hz under 0.15 and at 430 Hz under 0.03 | pass (stage 3/4 value) | not rerun | unchanged by v3 (sensor board only) |
| s_imu_mount | chosen mount: static sag under 1.5 mm (room in the 8 mm slot) | pass (stage 3/4 value) | not rerun | unchanged by v3 (sensor board only) |
| s_imu_mount | chosen mount does NOT remove 1P by itself (transmissibility at 28 Hz above 0.5): the firmware notch is required, as in the requirements | pass (stage 3/4 value) | not rerun | unchanged by v3 (sensor board only) |
| s_imu_mount | chosen mount: phase lag at 8 Hz of the IMU motion relative to the body under 40 degrees (attitude loop margin must be checked with the real loop) | pass (stage 3/4 value) | not rerun | unchanged by v3 (sensor board only) |
| s_thermal (stage 6) -> s_thermal3 | hover: housing at 184 s at most 60 C (PLA class limit [assumed]) | pass | see s_thermal3 rows | superseded: s_thermal3 reproduces the stage 6 value and adds the body3 heat path |
| s_thermal (stage 6) -> s_thermal3 | hover: FET junction at 184 s at most 125 C | pass | see s_thermal3 rows | superseded: s_thermal3 reproduces the stage 6 value and adds the body3 heat path |
| s_thermal (stage 6) -> s_thermal3 | max thrust held for 184 s: housing at most 60 C | FAIL | see s_thermal3 rows | superseded: s_thermal3 reproduces the stage 6 value and adds the body3 heat path |
| s_thermal (stage 6) -> s_thermal3 | max thrust held for 184 s: FET junction at most 125 C | pass | see s_thermal3 rows | superseded: s_thermal3 reproduces the stage 6 value and adds the body3 heat path |
| s_thermal (stage 6) -> s_thermal3 | hover steady state (if it were held for ever): housing at most 60 C | FAIL | FAIL (same line kept in s_thermal3) | superseded: s_thermal3 reproduces the stage 6 value and adds the body3 heat path |
| s_sol (retired) | pull-in reaches 90 percent of V/R within 20 ms | pass | retired | RETIRED: body3 has no A solenoid, so there is nothing to simulate; this is NOT a pass (script and results are in baseline/) |
| s_sol (retired) | hold current mean within 0.20 to 0.30 A (set 0.25 A) [GAIN 1e4] | pass | retired | RETIRED: body3 has no A solenoid, so there is nothing to simulate; this is NOT a pass (script and results are in baseline/) |
| s_sol (retired) | hold heating at most 10 percent of the continuous full-voltage heating | pass | retired | RETIRED: body3 has no A solenoid, so there is nothing to simulate; this is NOT a pass (script and results are in baseline/) |
| s_sol (retired) | chopping frequency between 1 kHz and 20 kHz (audible and EMI limits [assumed]) [GAIN 1e4] | FAIL | retired | RETIRED: body3 has no A solenoid, so there is nothing to simulate; this is NOT a pass (script and results are in baseline/) |
| s_sol (retired) | Q1 hold dissipation at most 0.5 W (SOT-223, no heat sink [assumed limit]) [GAIN 1e4] | FAIL | retired | RETIRED: body3 has no A solenoid, so there is nothing to simulate; this is NOT a pass (script and results are in baseline/) |
| s_sol (retired) | coil current is zero 10 ms after EN_SOL falls | pass | retired | RETIRED: body3 has no A solenoid, so there is nothing to simulate; this is NOT a pass (script and results are in baseline/) |
| s_sol (retired) | SENSITIVITY with the soft default comparator (GAIN 100): chopping frequency between 1 kHz and 20 kHz | FAIL | retired | RETIRED: body3 has no A solenoid, so there is nothing to simulate; this is NOT a pass (script and results are in baseline/) |
| s_sol (retired) | SENSITIVITY with the soft default comparator (GAIN 100): Q1 hold dissipation at most 0.5 W | FAIL | retired | RETIRED: body3 has no A solenoid, so there is nothing to simulate; this is NOT a pass (script and results are in baseline/) |
| s_sol (retired) | REPORTED, not a pass criterion of the driver: the repo solenoid (8 x 5 mm, 6 g) can pull in over 9 mm: ampere-turns needed <= 100 (heating-limited) | FAIL | retired | RETIRED: body3 has no A solenoid, so there is nothing to simulate; this is NOT a pass (script and results are in baseline/) |
| s_standup_supply | budget_29.6V: V12 >= 11.4 V | - | pass | new: pass |
| s_standup_supply | budget_29.6V: 3.3 V rail >= 3.2 V | - | pass | new: pass |
| s_standup_supply | budget_29.6V: VIN_P >= 22 V (hardware shed does not act) | - | pass | new: pass |
| s_standup_supply | budget_29.6V: no arm eFuse fault | - | pass | new: pass |
| s_standup_supply | budget_29.6V: ring current <= 1.6 A per V+ ring (80 percent of the 2 A rating [assumed]) | - | pass | new: pass |
| s_standup_supply | plant_peak_29.6V: V12 >= 11.4 V | - | pass | new: pass |
| s_standup_supply | plant_peak_29.6V: 3.3 V rail >= 3.2 V | - | pass | new: pass |
| s_standup_supply | plant_peak_29.6V: VIN_P >= 22 V (hardware shed does not act) | - | pass | new: pass |
| s_standup_supply | plant_peak_29.6V: no arm eFuse fault | - | pass | new: pass |
| s_standup_supply | plant_peak_29.6V: ring current <= 1.6 A per V+ ring (80 percent of the 2 A rating [assumed]) | - | pass | new: pass |
| s_standup_supply | budget_26.4V: V12 >= 11.4 V | - | pass | new: pass |
| s_standup_supply | budget_26.4V: 3.3 V rail >= 3.2 V | - | pass | new: pass |
| s_standup_supply | budget_26.4V: VIN_P >= 22 V (hardware shed does not act) | - | pass | new: pass |
| s_standup_supply | budget_26.4V: no arm eFuse fault | - | pass | new: pass |
| s_standup_supply | budget_26.4V: ring current <= 1.6 A per V+ ring (80 percent of the 2 A rating [assumed]) | - | pass | new: pass |
| s_standup_supply | plant_peak_26.4V: V12 >= 11.4 V | - | pass | new: pass |
| s_standup_supply | plant_peak_26.4V: 3.3 V rail >= 3.2 V | - | pass | new: pass |
| s_standup_supply | plant_peak_26.4V: VIN_P >= 22 V (hardware shed does not act) | - | pass | new: pass |
| s_standup_supply | plant_peak_26.4V: no arm eFuse fault | - | pass | new: pass |
| s_standup_supply | plant_peak_26.4V: ring current <= 1.6 A per V+ ring (80 percent of the 2 A rating [assumed]) | - | pass | new: pass |
| s_uv_estimator | P0 (hardware only): at least 60 s from warning to trip in 99 percent of the packs | - | FAIL | new, comparison row: the policy is expected to FAIL (it is the reason for the estimator): FAIL |
| s_uv_estimator | P1 (fixed IR compensation 45 mohm): at least 60 s in 99 percent | - | FAIL | new, comparison row: the policy is expected to FAIL (it is the reason for the estimator): FAIL |
| s_uv_estimator | P2 (coulomb counter + R from the take-off step + table), T_WARN 110 s: at least 60 s in 99 percent | - | pass | new: pass |
| s_lockin | bolt in: pin below 0.3 Vdd within 100 us of the last chatter edge | - | pass | new: pass |
| s_lockin | bolt out: pin above 0.7 Vdd within 3 ms | - | pass | new: pass |
| s_lockin | 20 kHz noise through 5 pF: pin peak-to-peak under 0.2 Vdd | - | pass | new: pass |
| s_lockin | cut pigtail reads high (bolt NOT in): pin above 0.7 Vdd | - | pass | new: pass |
| s_lockin | signal wire shorted to ground reads LOW (bolt in): the bolt-out check of the firmware must catch it (reported, not judged as safe) | - | pass | new: pass |
| s_lockin | Hall supply wire shorted to ground: current under 40 mA | - | pass | new: pass |
| s_holdup | H1 replay of the stage 6 hard trip: the 3.3 V rail never below 2.7 V (no MCU reset) [reset level assumed] | - | pass | new: pass |
| s_holdup | H1 replay: the 12 V rail never below 8 V [assumed] | - | pass | new: pass |
| s_holdup | H2 bus collapses to 0 V: with the fitted 200 uF the 3.3 V rail holds above 2.7 V for at least 15 ms (safe-state write [assumed]) | - | pass | new: pass |
| s_holdup | H2: without the hold-up (0 uF, the stage 6 behaviour) the rail does NOT hold 15 ms: this shows the bench can detect the difference | - | pass | new: pass |
| s_holdup | hold-up charge current (peak through the 4.7 ohm at a 30 V step) at most 8 A, the Schottky surge class [assumed] | - | pass | new: pass |
| s_holdup | hold-up cans at the S4 TVS peak 43.3 V: at most 90 percent of the 50 V rating [assumed derating] | - | pass | new: pass |
| s_holdup | fitted 200 uF at least the sizing minimum (calc) | - | pass | new: pass |
| s_thermal3 | reproduction: design2 box with its own constants gives 63.2 C at max thrust held 184 s (stage 6 value) | - | pass | new: pass |
| s_thermal3 | reproduction: body3 one-node value 53.9 C for the v3 housing | - | pass | new: pass |
| s_thermal3 | reproduction: body3 two-node value 43.8 C for the v3 housing | - | pass | new: pass |
| s_thermal3 | max thrust held 184 s, v3 housing, one node: housing at most 60 C (the stage 6 criterion, kept) | - | pass | new: pass |
| s_thermal3 | max thrust held 184 s, v3 housing, two nodes: housing at most 60 C | - | pass | new: pass |
| s_thermal3 | [new in v3, stricter air rise] max thrust held 184 s, one node, robot loss scaled to max thrust: housing at most 60 C | - | pass | new, labelled (added in v3 after the first result or a bound, not a stage 6 line): pass |
| s_thermal3 | [new in v3, bound] max thrust held 184 s with NO heat path (adiabatic box): housing at most 75 C PETG class [recall] | - | pass | new, labelled (added in v3 after the first result or a bound, not a stage 6 line): pass |
| s_thermal3 | hover for the body3 length (164 s), v3 housing: housing at most 60 C | - | pass | new: pass |
| s_thermal3 | max thrust held 184 s: FET junction at most 125 C | - | pass | new: pass |
| s_thermal3 | hover held for ever (not a flight case): housing at most 60 C (stage 6 fail, kept) | - | FAIL | new: FAIL |
| s_thermal3 | reproduction: winding at the end of hover 101.5 C with R12 0.25 K/W (body3 thermal_v2) | - | pass | new: pass |
| s_thermal3 | winding at the end of hover below the 130 C NTC abort at R12 0.25 K/W [assumed] | - | pass | new: pass |
| s_thermal3 | [new in v3, margin] R12 that would reach 130 C at the end of hover is at least 4 x the assumed 0.25 K/W (1.0 K/W) | - | pass | new, labelled (added in v3 after the first result or a bound, not a stage 6 line): pass |
| s_thermal3 | [new in v3] max thrust held for the whole usable pack energy (about 145 s): winding below 130 C at R12 0.25 K/W [assumed] | - | pass | new, labelled (added in v3 after the first result or a bound, not a stage 6 line): pass |
| s_thermal3 | rotor board: 10 s at the 8.5 A budget then hover: board at most 85 C at the end of hover [assumed constants] | - | pass | new: pass |
| s_thermal3 | rotor board: burst of 30 s at the budget adds at most 20 K adiabatic [assumed mass] | - | pass | new: pass |
| s_thermal3 | BMS box at the end of hover at most 85 C [assumed constants] | - | pass | new: pass |
| s_thermal3 | BMS FET junction at the end of hover at most 125 C (FET to box 40 K/W [assumed]) | - | pass | new: pass |
| s_standup_current | plant peak 12 V current of rotor board A and B in the stand-up (reported, not judged; sync variant) | - | board A 7.00 A, board B 3.20 A peak (up) | new, information |
| s_budget | torque-limited budget 8.5 A against the two-arm sum at the limits (8.29 A), the buck (12 A), the ring (5.5 A hot-swap) | stall sum 13.8 A (stage 6: 11 A budget) | budget 8.5 A, margin over the sum at the limits only 2.5 % | new, information: the budget has almost no slack over two arms at their torque limit |
| pin_crosscheck | firmware pins against the schematic nets, 221 checks, 0 undocumented differences | 221 checks: 214 ok, 7 documented changes, 0 fail | 221 checks: 211 ok, 10 documented changes, 0 fail | pass: 3 more documented changes (EN_SOL, PARK_A_IN, PARK_A_OUT removed) |
| fitcheck | esc board area fits the volume: fill <= 1.0 (stage 6 pad rule) | FAIL (fill 1.059) | pass (fill 0.892) | FIXED in v3 by the larger box: body3 housing 58.5 x 49.9 x 14.6 mm minus 1.5 mm wall all round: board 55.5 x 46.9, 11.6 mm inside |
| fitcheck | esc board area, REFINED pad rule (28 AWG pigtails counted by their wire, not by a 1.27 mm pitch pad): fill <= 1.0 | - | pass (fill 0.878) | LABELLED CHANGE (method changed after seeing the result of the stage 6 rule; both numbers are shown above and here) |
| fitcheck | esc height: parts on both sides + 1.6 mm board <= inside height | FAIL (needs 11.6 of 9.0 mm) | FAIL (needs 13.35 of 11.6 mm) | FAIL, unchanged: body3 inside height 11.6 mm; bank cans on top + parts on the bottom need 13.35 mm; a 16.4 mm housing (13.4 mm inside) fits with 0.05 mm to spare |
| fitcheck | power board area fits the volume: fill <= 1.0 (stage 6 pad rule) | pass (fill 0.535) | pass (fill 0.447) | pass, unchanged |
| fitcheck | power board area, REFINED pad rule (28 AWG pigtails counted by their wire, not by a 1.27 mm pitch pad): fill <= 1.0 | - | pass (fill 0.387) | LABELLED CHANGE (method changed after seeing the result of the stage 6 rule; both numbers are shown above and here) |
| fitcheck | power height: parts on both sides + 1.6 mm board <= inside height | pass (needs 7.4 of 8.0 mm) | pass (needs 7.4 of 8.0 mm) | pass, unchanged |
| fitcheck | rotor board area fits the volume: fill <= 1.0 (stage 6 pad rule) | pass (fill 0.849) | FAIL (fill 1.104) | FAIL in v3: ring OD 71.2 mm, ID 52 mm; slot 8 mm in body3 (6 mm in body2), needed 5.6 mm (board 1.6 mm + parts 4.0 mm) |
| fitcheck | rotor board area, REFINED pad rule (28 AWG pigtails counted by their wire, not by a 1.27 mm pitch pad): fill <= 1.0 | - | pass (fill 0.942) | LABELLED CHANGE (method changed after seeing the result of the stage 6 rule; both numbers are shown above and here) |
| fitcheck | rotor height: parts on both sides + 1.6 mm board <= inside height | pass (needs 5.6 of 5.6 mm) | pass (needs 5.6 of 8.0 mm) | pass, unchanged |
| fitcheck | bms board area fits the volume: fill <= 1.0 (stage 6 pad rule) | pass (fill 0.467) | pass (fill 0.467) | pass, unchanged |
| fitcheck | bms height: parts on both sides + 1.6 mm board <= inside height | pass (needs 4.300000000000001 of 8.0 mm) | pass (needs 4.3 of 8.0 mm) | pass, unchanged |
| fit_body2 (body_housings copy) | lock-bolt housings of all four arms at least 10 mm from the ESC box; box far top corner at least 1 mm inside the shell 148.8 mm (body3); limits are my own [assumed] | pass at 14.6 mm (29.07 mm; 1.67 mm to the shell; 3.9 mm to the tray) | pass at 16.4 mm (29.07 mm; 1.35 mm to the shell; 2.1 mm to the tray) | pass, unchanged: the taller box eats 0.3 mm of the shell margin and 1.8 mm of the tray gap |
| fit_body2 (body_housings copy) | same, against the inner shell radius 148.3 mm that cephalo0-power2.md stage 6 used (info line, shell number of body2) | margin 1.17 mm | margin 0.85 mm | info: does NOT meet the 1 mm limit against 148.3 mm; body3 says 148.8 mm, the line above uses it |
| esc pcb (pcbnew) | ESC placement fits the reserved outline and has no own-DRC violations | FAIL (reserved outline too small: needed 55.5 x 46.9; 0 violations; shelf packer, one side, no tracks) | pass ([55.5, 46.9] mm, 167 parts, both sides, 0 violations) | FIXED in v3 by a placement on the real outline with keep-outs, in the 16.4 mm housing; in the 14.6 mm housing it does NOT fit (cases in drc_report.json); NO signal routing, the kicad DRC engine was not run |
| boards | esc: own ERC errors 0 and KiCad netlist equals the SPICE netlist | pass (0 errors, consistent) | pass (ERC 0 errors, consistent True, 167 parts) | pass, unchanged |
| boards | rotor: own ERC errors 0 and KiCad netlist equals the SPICE netlist | pass (0 errors, consistent) | pass (ERC 0 errors, consistent True, 146 parts) | pass, unchanged |
| boards | power: own ERC errors 0 and KiCad netlist equals the SPICE netlist | pass (0 errors, consistent) | pass (ERC 0 errors, consistent True, 73 parts) | pass, unchanged |
| boards | bms: own ERC errors 0 and KiCad netlist equals the SPICE netlist | pass (0 errors, consistent) | pass (ERC 0 errors, consistent True, 60 parts) | pass, unchanged |
| s1_powerup | PARAMETER (unchanged): BMS precharge-exit threshold VPRE 1.0 V | 1.0 V | 1.0 V | NOT CHANGED, but the close time moved: 130 ms (was 92.8) because of the 2 x 200 uF hold-up banks; at VPRE 1.0 V the close inrush at SOC 100 is 7.9 A; VPRE 0.5 V no longer closes within the 150 ms run (S1b FAIL); VPRE 1.5 V gives 25.0 A [sim] |
| s7_signal_integrity | PARAMETER (unchanged): servo bus pull-up and type | open drain, 1 k | open drain, 1 k | unchanged; 4.7 k and 2.2 k still fail the rise time (S7b) |
| s9_bms_cutoff | PARAMETER (scenario, not the BMS design level): start SOC and trip level per cell | SOC 0.3, 3.55 V | SOC 0.25, 3.5 V | scenario knob: the co-simulation stops at the BMS close for the first scenarios (ngspice); the trip level forces a hard trip at hover; the BMS design level is 2.8 V per cell loaded |
| s_pack / power board / flight board | DECISION (not a criterion): the UV warning | 27.04 V falling at the power board; proposal 28.0 V not built | 27.04 V hardware stays; flight-board estimate with T_WARN 110 s (first percentile 70 s) | CHANGED in v3: the 28 V proposal is dropped (a voltage-only threshold cannot give 60 s for every pack: s_uv_estimator P0 and P1 rows); the estimate gives up 94 s of flight on average [sim, sigmas assumed] |
