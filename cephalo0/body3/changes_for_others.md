# Cephalo-0 body3: what the other engineers must change

Date: 2026-12-06. Nothing outside `body3/` was edited. Tags: [CAD] [calc] [repo] [assumed] [sim] as in `cephalo0-body3.md`. The numbers are in `body_spec.json`, `park_spec.json` and `pose_sense.json`.

## Electronics (design2 boards)

1. **Rotor boards, LOCK1..6 become bolt-in inputs.** One Hall switch per bolt (8 in all). Active low (open drain, low = bolt in the jaw); 40 kohm internal pull-up on the MCU pin [recall, G0 class] plus 100 kohm on the housing flex, 10 nF at the pin. Pins [repo pinmap_v2.json, read here]:
   - Rotor A: arm 0 `L2_in` on PA11 (LOCK1), arm 2 `L2_in` on PB0 (LOCK4). PA12, PB7, PA15, PB1 unused.
   - Rotor B: arm 1 `L0_in` PA11, `L0n_in` PA12, `L1_in` PB7; arm 3 `L0_in` PB0, `L0n_in` PA15, `L1_in` PB1.
   The STM32G071KB has 30 of 30 pins used; this reuses pins, it adds none. Hall part: omnipolar open-drain switch, TI DRV5032 class [recall, not checked].
2. **3V3 pigtails to the arms.** Per arm: GND, 3V3 and one signal per bolt, 28 AWG: 3 conductors per A arm, 5 per B arm. Current 0.5 uA per Hall at 5 Hz [recall]. Nothing crosses a hinge or a slip ring. The 3V3 comes from the rotor board. The bend radius at the housing exits is 4 mm [assumed]; the wire needs 2.4 to 3.2 mm. [calc]
3. **Park servos.** Three small servos (14 g class, 0.23 N m [recall]): two seam servos on rotor B (they ride the rotor B servo bus, so two more IDs on bus B, and more current through the same ring pair; serialise the servo moves as before), and one B pin servo on the fixed body.
   - The design2 board has `LOCKB_PWM` (PE2, 50 Hz), `EN_LOCKB` (PD13), `FLT_LOCKB` (PE14) for a PWM servo on park lock B. Keep them for the B pin servo if it is a PWM micro servo with about 0.2 N m. If it is a bus servo instead, one more ID on the flight computer's bus.
   - `PARK_A_IN` (PE9) and `PARK_A_OUT` (PF10) are freed: there is no A pole pin any more. Suggested reuse: pin-in and pin-out inputs for the B pin (a Hall on the bracket and a magnet in the pin). That sensor is NOT drawn in body3. [assumed]
   - The A solenoid wires (2) in the mast bore are gone. The B servo wires (3) stay. Bore fill is 34 % (limit 40 %) in `calcs_out.txt` section 4, which still counts the two removed solenoid wires (conservative); the Hall wires do not use the bore. [calc]
4. **Hold-up capacitors.** 2 x 100 uF 50 V radial 8 x 12 mm beside each ESC housing (200 uF against the 84 uF needed in power2 s8). Ripple and ESR are not checked. [assumed]
5. **ESC board in its housing.** Housing 58.5 x 49.9 x 14.6 mm PETG (board 55.5 x 46.9 x 11.6 plus 2 x 1.5 mm walls), on a 2 mm Al plate; far corner 1.67 mm from the inner skin (power2 says 1.17 mm). Phase lead exit on the mast side (12 x 8 mm notch, not drawn). [CAD]
6. **Sensor board** O22 x 8 mm at the mast end (z -148 to -140) in a PETG sleeve; FFC bend radius at least 1 mm. [CAD]
7. **Rotor board height 5.6 mm** in an 8 mm slot. No mezzanine fits (8.6 mm needed). [calc]
8. **Thermal.** design2's box at max thrust held 184 s is 63.2 C against the 60 C PLA-class limit. The body3 housing gives 53.9 C one-node and 43.8 C two-node (lumped, assumed constants). A closed-ball heat run is still needed. [calc]

## Firmware

1. **Pose bits.** Compute the six bits in the rotor firmware from the bolt-in inputs and the servo position feedback (crank and winch counts, 4096 per turn) using the windows in `pose_sense.json` (from `rev6/pose_table.json`). The masks 0x09, 0x12, 0x24 and the flight firmware do not change. Debounce 5 ms (repo value); filter the servo position over 3 reads. An open Hall wire must read "bolt not in". The leg bit has no bolt and its A window is 328.7 counts wide near dead centre: do not use it as a position measurement. B propeller window: not available yet (arm engineer).
2. **Park sequence** (`park_spec.json`): ESC brake with the ESC alive to below 2 rad/s (B) or 4 rad/s (A) (the pin catches a released rotor only up to 4 and 8 rad/s at yield; these have a factor 1.5); index search at about 1 rad/s (at most 6.3 s per turn); B first, creep 0.1 to 0.3 rad/s with the pin pressed about 5 N; cut the torque 0.15 deg before the bush (`cx_esc.c`); pin drops in; then A against B with the two seam pins. Order is fixed: B pinned, then A. Unpark: command the pin out before any torque. Creep for A must stay powered (an A rotor released at 0.3 rad/s stalls 2.5 deg short on the pin friction). Keep the torque caps 0.47 N m (creep) and 1.0 N m (plant). [sim, calc]
3. **Telemetry.** New field `theta_mech`: u16, 0.00549 deg per LSB, zero at the index pellet, 500 Hz; frame grows from 16 to 20 bytes with `idx_count` (u8) and `flags` (u8: pin_in bits, index seen). `angle14` stays the electrical angle (14 pole pairs). [assumed layout]
4. **Landing rule.** Unchanged: land by 27 V pack voltage and keep the ESC alive until both pins are in. Add a winding NTC abort at 130 C. [calc]
5. **Pins are retracted in flight.** If the BMS cuts and the rotors coast down, the pins must stay out. The bistable detent holds the last state with no power. [calc]

## Physics and cosim

1. **Use `body_spec.json` version 3** and the MJCF files in `body3/mjcf/`. Closed-loop mass 5.421 kg (body2 5.260 kg), hover 1770 / 2076 rpm, Q 2.827 N m, ballast 24.0 g on rotor A (body2: 7.4 g), hover 2.73 min on 63.9 Wh. [calc]
2. **MJCF park joints.** `slideLB` is the B pin (child of the fixed body F); `slideLA` is both seam pins (child of rotor B). q = 0 engaged, q = stroke retracted (8.5 mm and 18 mm); actuators `pullA`, `pullB`: -1 engage, +1 retract, about -0.25 pressed with 5 N through the compliant link. The bistable detent (8 N) is not modelled (friction 0.5 N): add it if the park hold matters.
3. **Replace `cosim/cs/world.py` `lock_bits`** by the pose function of `pose_sense.json`. The plant has the bolt positions and the servo positions. The cosim D2 stops (A leg -130.6, B leg -149.8 to -152.2 from the rev 5 plant) are superseded by the table: A leg loaded -134.2, B j0 leg -155.1 deg.
4. **F4 (physics A6.2, BMS cut-off).** The 0.34 to 6.5 kN "pin" loads are the arm lock bolts. The park pins are retracted in flight; if one were engaged in a drop, 6.5 kN is 2.5 times (B) and 4.9 times (seam) its yield load.
5. **Coast catch.** A rotor with the motor off is caught only up to 4 rad/s (B) and 8 rad/s (A); the plant must brake first. A released at 0.3 rad/s without powered creep stalls short.
6. **Assembled robot.** `mjcf/cephalo0_robot.xml` has the rev 6.1 arms. Three settle FAIL lines belong to the rev 6.1 A exit hinge (same in `rev6/mjcf/cephalo0_phys.xml`); one slide drift (slideX 0.1135 mm against 0.1 mm) is the body.

## Arm engineer (rev 6.1)

1. Add to `pose_table.json`: the B propeller winch window, and the stowed windows in counts.
2. Draw a magnet pocket (2 x 1 mm disc) in each bolt tail, and place the Hall switch in each lock housing. The places in `pose_sense.json` are assumed.
3. Keep the layering in r 110 to 134 mm: A hardware up to about z -57, B hardware down to about z -58. The seam pin tip clears by 2 mm. Do not move lock housings inward. Do not move arm hardware up at r 110 to 134 on the A arms or down on the B arms.
4. Retracted bolt tails are 0.29 mm (L1) and 0.49 mm (L2) inside the inner skin (r 148.8): close.
5. Canted rev 6.1 crank and coupler STL files are not in the repo; the body interface check used the uncanted rev 5 solids.
6. The rev 6.1 A exit hinge drifts 0.21 deg (0.43 mm at the tip) at rest in `rev6/mjcf/cephalo0_phys.xml` after 4 s.

## Forest

Decisions are in `cephalo0-body3.md` section 11.
