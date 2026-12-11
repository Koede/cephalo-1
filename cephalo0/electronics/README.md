# Cephalo-0 electronics: real circuit, real parts, driven like firmware

Forest asked for the electronics to do what they will do in real life, and for the motors and joints to be built so they work
in real life, not by a CAD script rotating things. This folder is the electrical half of that. It holds:

1. One Python circuit description. From it the code writes a KiCad 7 schematic (with an electrical rules check and a PNG), a SPICE netlist, and a BOM. It then checks that the KiCad netlist and the SPICE netlist describe the same connections.
2. A co-simulation bridge to libngspice. Python calls `sim.advance(dt, inputs)` and gets the circuit outputs back. Firmware-like code in Python sits on the other side.
3. A model library (battery, protection, capacitor, buck, gate driver, inverter, motors, sensing, ADC, UART, slip ring, LDO) checked against closed-form results in `tests/`.
4. `parts_candidates.md`: 2 or 3 candidates per part class. No final choice.

Read "What is not done" and "Untested hardware / unproven" before relying on any number here.

## Toolchain (what actually ran)

| Tool | Version | Use |
| --- | --- | --- |
| ngspice (shared library `libngspice`, plus the `ngspice` batch program) | 42 | circuit simulation, co-simulation |
| kicad-cli | 7.0.11 | netlist export, PDF export of the schematic |
| kiutils (Python) | installed, version not recorded | writes the `.kicad_sch` file |
| Python | 3.13 | everything else |
| numpy, scipy, matplotlib, pytest | as installed | tests and plots |
| pdftoppm (poppler) and ImageMagick `convert` | as installed | PDF to PNG |
| `pcbnew` Python module | 7.0.11, importable by system `python3` | available for a PCB step, **not used** |

Machine for all timing numbers: Intel Xeon 2.30 GHz, 4 cores, Python 3.13.18. Some runs shared the box with another co-simulation (the files say so).

## Run commands

All from this folder (`cephalo0/electronics`).

```
python3 -m pytest -q tests                  # model library and framework tests (about 10 s)
python3 examples/run_example.py             # schematic, PNG, ERC report, netlists, BOM, consistency report, precharge plot (about 1 min)
python3 cosim/run_spinup.py                 # switching co-simulation with Python six-step firmware (about 3 min, run in background)
python3 cosim/run_spinup_avg.py             # full-inertia spin-up with the averaged inverter (about 15 s)
python3 cosim/bench.py                      # speed benchmark (about 1 min); args: sw50 sw200 batch avg
python3 examples/plot_cosim.py              # plots from the CSV files
python3 lib/slipring.py                     # regenerates lib/models/slipring{4,8,12}.lib
```

Outputs go to `examples/out/`. Nothing outside this folder is written.

## Layout

```
lib/circuit.py       Circuit, Part: one description -> SPICE, BOM, JSON
lib/partdefs.py      part types: KiCad symbol, pin numbers, SPICE model
lib/kicad_sym.py     generates lib/Cephalo0.kicad_sym (block symbols for drivers, amplifier, LDO, buck, pack, slip rings)
lib/kicad_gen.py     writes the schematic, exports netlist/PDF/PNG with kicad-cli, compares KiCad and SPICE connectivity
lib/erc.py           electrical rules check (own implementation, see below)
lib/simrun.py        ngspice batch runner used by tests and plots
lib/models/*.lib     SPICE models (battery, passives, devices, drivers, converters, motors, sensing, comms, slip rings)
cosim/ngspice_bridge.py   libngspice co-simulation: NgSim
cosim/firmware.py         firmware-like state machine (Hall decode, six-step table, PI loop, ADC codes)
cosim/run_spinup.py, run_spinup_avg.py, bench.py
examples/rotor_drive_circuit.py   the worked example: 54-part rotor drive board
tests/               66 tests, see below
parts_candidates.md
```

## The worked example circuit

`examples/rotor_drive_circuit.py` describes one rotor drive board: pack connector, 40 A fuse, 10 ohm precharge resistor, P-MOSFET main switch
with its gate network, 3 x 100 uF bulk capacitors plus 3 x 4.7 uF, three half-bridge gate drivers with bootstrap, six power MOSFETs,
a 1 mohm shunt with a x20 current-sense amplifier, bus and back-EMF dividers, a 12 V to 3.3 V LDO, and the connectors. 54 parts, 39 nets, 151 pins.

- ERC: 0 errors, 0 warnings (`examples/out/erc_report.txt`).
- KiCad versus SPICE: consistent on all 151 pins, 39 nets, by pin partition and by net name (`examples/out/consistency_report.txt`). This check caught a real fault during development: a layout stub collision had merged two nets in KiCad while the SPICE netlist stayed right.
- Schematic image: `examples/out/rotor_drive.png`. Netlist from KiCad: `examples/out/rotor_drive_netlist.xml`.
- BOM: `examples/out/bom.csv`. Every row says "no (generic part)" under "MPN verified". The "Spec the real part must meet" column holds the electrical class (for example "N-MOSFET, Vds >= 60 V, Rds(on) <= 3 mohm").

## Fidelity table

"Closed form" means a test in `tests/` compares the simulation with a formula or an independent solution, with a stated tolerance.
"Not modeled" lists the things that will differ on the bench.

| Model (file) | What it contains | Checked against | Not modeled |
| --- | --- | --- | --- |
| Li-ion cell and pack `LIPACK` (battery.lib) | Open-circuit voltage table versus state of charge, coulomb counter, series resistance R0, one RC pair (R1, C1), soft current limit at IMAXC, NS series, NP parallel | OCV table points; step-load sag (instant R0 drop plus RC relaxation); resistance rise at the limit | Temperature, ageing, cell-to-cell spread, voltage hysteresis, balancing. Parameters (R0 12 mohm per cell, R1 8 mohm, C1 1500 F, 3 Ah) are assumed, not fitted to a cell. |
| Fuse `FUSE` | I-squared-t latch; carries the rated current indefinitely; opens when the integral passes the limit | Blow time = I2T / (I^2 - IR^2) at about 50 A (1 % tolerance); carries 26.6 A of a 30 A rating for 2 s | Arc, cold/hot resistance, temperature. |
| Pre-charge and main switch (in the example board) | 10 ohm resistor, P-MOSFET, zener-clamped gate network | Bus RC charge curve (tau = R x C) | Switch SOA, gate turn-on slew detail. |
| Bulk capacitor `CAP_ESR` | C, ESR, ESL | ESR step response | Voltage and temperature derating, ripple-current life. |
| Power MOSFET `NMOS_60V3M`, `PMOS_40V10M` (VDMOS) | Rds(on) from Kp and Vto, capacitances, body diode | On resistance = Rd + Rs + 1/(Kp (Vgs - Vto)); blocks below threshold | Parameters are generic fits to the class "60 V, 3 mohm", not a vendor part. Avalanche, thermal, package inductance not modeled. |
| Half bridge with gate driver `HBDRV` | Interlock, RC-delay dead time, under-voltage lockout, push-pull output stages drawing from VB and VCC | Dead time equals TDEAD; no shoot-through; UVLO blocks output | Propagation delay mismatch, driver supply current detail, dV/dt immunity, negative-voltage clamp. Valid for input pulses longer than about 5 x TDEAD. |
| MCU timer `MCU_TIM3` | Centre-aligned PWM, 3 complementary channels, dead band, enable per channel | Used by the board tests and the co-simulation | ADC trigger timing, fault inputs. |
| Synchronous buck `BUCK_SW` (switching), `BUCK_AVG`, `BUCK_CTRL`, `BUCK_AVG_CL` | LC stage with switches, averaged model, voltage-mode PI controller with anti-windup | Steady state D = Vout/Vin; inductor ripple dI = (Vin - Vout) D / (L f); output voltage ripple; averaged agrees with switching; closed loop regulates and rejects a line step | **Closed-loop switching version wanders about +-0.4 V** on its 7 kHz LC resonance (the averaged version holds 12.00 V). Test tolerance is set to 0.4 V for that reason. No vendor controller (compensation, soft start, current limit). |
| LDO `LDO` | Dropout, current limit, output impedance | Regulation and dropout; current limit | Noise, PSRR versus frequency, thermal shutdown. |
| MCU supply with decoupling | Decoupling capacitor and trace inductance | Droop under a current step, dI x ESR + dI x t / C, accepted between 0.5 and 1.05 of the formula (loose, because the supply also helps) | Real board layout. |
| 3-phase inverter, switching (board netlist) | 6 MOSFETs, 3 `HBDRV`, bootstrap diodes and caps, gate resistors, shunt | Mean phase voltage = duty x Vbus (test on the real board netlist, 4 % tolerance); dead time and no shoot-through at driver level | Loop inductance, layout parasitics, bootstrap refresh with a floating phase beyond the model, EMI. |
| 3-phase inverter, averaged `INV3_AVG` | Phase voltage = duty x Vbus minus conduction drop; bus current = sum of duty x phase current | Used inside the BLDC tests (no-load speed = V/KE through it, power balance in the motor). No separate closed-form test of the averaged inverter alone. | No ripple, no dead time, **no floating-phase (six-step) mode**. |
| BLDC motor `BLDC` | Star winding R, L, back-EMF with clipped-sine (120 degree flat top) or sine shape, torque = KE x sum(f x i), rotor inertia J, viscous B, Coulomb TC, angle node | No-load speed = V/KE; stall current = V/R; back-EMF amplitude and phase; power balance; regeneration | Cogging, saturation, iron loss, temperature, winding asymmetry. **SHAPE=1 (sine) did not converge at the DC operating point in the co-simulation library** (batch runs are fine). Use SHAPE=0 in co-simulation. |
| Brushed DC motor `DCM` and `HBRIDGE_DC` | R, L, KE, J, B, TC; H bridge with switches and body diodes | No-load speed = V/KE; stall current = V/R; through the H bridge as well | Brush drop, commutation ripple. |
| Regeneration | Bus capacitor plus pack resistance receiving motor energy | Steady-state bus rise = I x R and peak versus an independent ODE (scipy) | Charge acceptance limits of a real cell. |
| Current-sense amplifier `CSA` | Gain, offset, bias, clamp to the supply, one pole | DC gain and offset; time constant 1/(2 pi BW); clamp | CMRR, common-mode range, PWM-edge settling spikes of a real part, input bias. |
| ADC `ADC_SAR` | Sampling switch RSW into CS, floor quantizer | Code = floor(v/VREF x 2^bits); sample-time settling vs 1 - exp(-t/tau) | Conversion time, INL, DNL, noise, reference error. The firmware demo does its own 12-bit quantization in Python (same law). |
| Half-duplex UART bus `UART_NODE`, `BUS_SEG` | Open-drain or push-pull node with Rout and Cin, lumped RC wire | 10 to 90 % rise time = 2.2 R C; a byte decodes at 1 Mbit and fails when RC is 30 x the bit time | Reflections, termination, EMI, framing logic (the bytes are decoded by the test, not by a UART block). |
| Slip ring `SLIPRING4/8/12` | Contact resistance RC per brush, NB brushes in parallel, resistance noise, ring-ring capacitance CX, ring-ground CG | DC drop = I RC/NB; noise rms = I SIGR/NB at the sample instants; crosstalk step = CX/(2 CX + CG) | **Noise is linearly interpolated between samples** (ngspice TRNOISE, measured): rms is SIGR/sqrt(2) between samples and the spectrum is not white. No wear, no temperature, no bounce, no current-dependent contact resistance. |

Contact and slip-ring values (30 mohm per brush, 10 mohm rms noise) are placeholders, not measured.

## Tests

`python3 -m pytest -q tests` result at the time of writing: **66 passed in 8 s** (26 power, 9 motor and board stage, 13 sensing/comms/slip ring, 4 co-simulation, 14 framework). The files:

| File | What it checks |
| --- | --- |
| `tests/test_models_power.py` | pack, fuse, capacitor, precharge, MOSFET, driver, buck, LDO, MCU supply |
| `tests/test_models_motor.py` | DC motor, H bridge, BLDC, back-EMF phase, power balance, regeneration, the real board's 3-phase stage mean voltage |
| `tests/test_models_sense_comm.py` | current-sense amplifier, ADC, UART bus, slip ring |
| `tests/test_cosim.py` | the bridge: external sources, window end times, two simulations in one process, windowed run equals plain ngspice run, mechanics in Python equals the closed form |
| `tests/test_framework.py` | value parsing, SPICE and BOM, error detection, KiCad round trip, ERC, consistency check, the example circuit |

## Co-simulation bridge

`cosim/ngspice_bridge.py`, class `NgSim(netlist, outputs, inputs, tmax, tstep, ...)`.

```python
sim = NgSim(netlist_text, ["v(vbus)", "i(vpa)"], {"vda": 0.0, "iload": 0.0}, tmax=2e-6)
out = sim.advance(50e-6, {"vda": 0.3, "iload": 0.1})   # hold inputs, run 50 us, return outputs at the end of the window
sim.close()
```

How it works: the circuit runs in ngspice's own thread. External sources (`V... n 0 DC 0 external`, `I...`) call back into Python. At each
window end the sync callback blocks until the next `advance`. `ngSpice_SetBkpt` makes ngspice land exactly on the window end. Gear integration
is added automatically (`.options method=gear`).

Things that bit during development (all handled in the code, listed so nobody trips again):

- **An external source ADDS its callback value to its DC value.** Write `DC 0 external` and let Python supply the whole value. With `DC 0.5 external` the duty was 1.0 and a motor model ran backwards (found by checking torque against phase).
- libngspice is a process singleton: one `NgSim` open at a time per process.
- With the default trapezoidal integration a switching stage with inductors rings numerically and some windows took 100 x longer. Gear fixes it.
- Brace parameters: in B-source expressions write `({X})`, in R/C/L values write plain `{X}`. The other way fails silently ("can't find model").
- Tiny steps near window ends ("timestep too small") are avoided by breakpoints and a 2 ns arrival tolerance.
- `advance` raises with the ngspice log tail if no window end arrives within `stall_timeout` (600 s default). A DC operating point that does not converge looks like a hang otherwise.

## Co-simulation speed (measured)

3-phase inverter and BLDC motor. Simulated seconds per wall second.

| Case | Window | Points per window | Simulated s per wall s | Source |
| --- | --- | --- | --- | --- |
| Full 54-part board, switching at 20 kHz, six-step, Python called each window | 50 us | 603 | **2.45e-4** | `examples/out/bench.json` |
| Same | 200 us | 2329 | 2.55e-4 | same |
| Same circuit, plain ngspice batch process (no Python) | whole run | 36077 points in 3 ms | 6.4e-4 | `examples/out/bench_batch_avg.json` |
| Switching spin-up run with firmware, 65 ms incl. precharge | 50 to 200 us | | 3.9e-4 overall (167 s wall) | `examples/out/cosim_spinup_stats.json` |
| Averaged inverter (`INV3_AVG`) with BLDC, Python called each window | 100 us | 8 | 0.168 | `bench_batch_avg.json` |
| Averaged full-inertia spin-up, 5 s, with Python speed loop | 200 us | 7 | 0.336 (14.9 s wall) | `cosim_spinup_avg_stats.json` |

Reading it:

- One simulated second of the switching board costs about 4000 wall seconds (about 68 minutes). A full-inertia spin-up of about 3 s would take about 3.4 hours [calc from the 2.45e-4 figure, not run].
- The cost is the solver (about 600 points per PWM period), not the bridge: 50 us and 200 us windows give the same speed. The Python callbacks add a factor of about 2.6 over plain batch ngspice for the same circuit.
- The averaged inverter is about 1400 x faster than switching. Use it for anything longer than a few tens of milliseconds. Use the switching board for segments that need the real edges (dead time, current-sense settling, bootstrap, shoot-through).
- The numbers depend on this CPU and on another job sharing the box in some runs.
- Loosening the solver tolerance (reltol 0.01) made it hang, so it is not used.

## Worked results

All are in `examples/out/`. They show that the chain runs end to end. They are not predictions of the real machine.

1. **Precharge** (`spice_precharge.png`, batch): bus starts empty, charges through the 10 ohm resistor with peak 2.43 A, reaches 24.2 V in 14.5 ms, then Q1 turns on at 15 ms.
2. **Switching co-simulation** (`cosim_spinup.png`, `cosim_zoom.png`, `cosim_spinup.csv`). The Python firmware (`cosim/firmware.py`) runs this sequence: precharge until the bus stops rising (switch closed at 19.2 ms), charge the bootstrap capacitors (0.6 ms), then six-step commutation from Hall codes with a feed-forward plus PI speed loop and a software current limit of 30 A. It reads only Hall bits and 12-bit ADC codes, as an MCU would. Rotor inertia is scaled by 0.02 to fit the run time. Result (simulation time; the run phase starts at 20.4 ms): speed crosses the 144.3 rad/s reference at 53.5 ms, then overshoots to 157 rad/s (gains are untuned). Peak sampled phase current 36.5 A against the 30 A limit (the limit acts on ADC samples, so peaks pass it). Bus minimum 22.3 V under load. The commissioning table (Hall code to phase pair) is found by the script from the motor's back-EMF shape, as a commissioning procedure would.
3. **Averaged full-inertia spin-up** (`cosim_spinup_avg.png`). With J = 0.02 kg m^2 and the propeller law Q = KQ w^2 (KQ from 1.42 N m at 1378 rpm), the rotor follows a 2 s ramp to about 100 rad/s and then **saturates at 121.5 rad/s (1160 rpm, 84 % of the 144.3 rad/s hover speed)** with the modulation at its 0.95 clamp, 24 V pack under 29 A. The six-step run reached 157 rad/s with the same motor constants and the same battery model, so sinusoidal drive into this trapezoidal motor loses voltage headroom. Whether a real motor of this size has headroom depends on KE and the pack voltage, which are placeholders (see open problems).

## What is not done

- **PCB step: not done.** The `pcbnew` module (KiCad 7.0.11) imports in system Python, and KiCad's footprint libraries are installed, so a netlist-to-PCB step with `WriteDRCReport` is possible. It was not attempted. No placement, routing, or DRC.
- **KiCad ERC is a re-implementation.** kicad-cli 7.0.11 has no `sch erc` (it arrived in KiCad 8, which could not be installed here). `lib/erc.py` runs the rules on the connectivity that kicad-cli itself computed, plus a geometric check of the written file. Its pin-conflict matrix is from my memory of KiCad's defaults and is unverified. It does not cover off-grid, hierarchy, or bus rules. Treat "0 errors" as "passes this checker", not as "passes KiCad's ERC".
- **Firmware-in-the-loop is not done.** The firmware is Python written as a state machine with the same inputs and outputs a C version would have. Compiling real C for an ARM core and running it against the simulation (for example in QEMU) was not attempted. Interrupt latency, fixed-point math, ADC conversion time, and PWM-to-ADC trigger alignment are therefore untested.
- **No datasheets were opened.** `parts_candidates.md` carries `[web-search]` and `[recall]` tags only. No model uses a vendor SPICE model.
- **No thermal model**, no EMI, no layout parasitics, no sensorless back-EMF detection run (the dividers exist in the circuit but nothing reads them).
- **No joint or servo-bus simulation** at system level: the UART bus and slip ring models are validated alone, not with servos or with the bus through a ring with noise.
- Part values in the example board are first estimates, not a sized design (no loss, ripple-current, or thermal budget was computed).

## Untested hardware / unproven

Ranked, most important first.

1. The motor. KE = 0.064 V s/rad, R = 0.03 ohm, L = 60 uH, 7 pole pairs, J = 0.02 kg m^2 are placeholders from the rotor study numbers. Nothing here shows a real motor of these constants exists at the needed size and cost. The averaged run saturated at 84 % of hover speed, which hints that the voltage headroom of 6S is thin.
2. Slip ring current. Candidate 2 A rings cannot carry a 30 A pole. About 15 parallel 2 A rings per polarity would be needed (more with unequal sharing). Contact noise, resistance change with speed, and bounce are not modeled. Whether the servo bus survives a ring at 1 Mbit is a bench question.
3. The switching edges. `cosim_zoom.png` shows the active phase at about 97 % duty: bootstrap gate at 35 V, a -0.5 V body-diode dip in each 100 ns dead time, 1.5 us of low-side conduction per cycle, current ripple. It has no layout loop inductance, so overshoot, gate ringing, and dead-time needs on a real board will differ. Switching loss was not extracted.
4. Current sensing in the PWM. The amplifier model has no CMRR or edge settling. The ADC sample point inside the PWM period was never varied, so the 20 kHz, 1 mohm, x20 choice is unproven.
5. Battery behavior. One RC pair, assumed parameters, no temperature. Sag at 30 A (bus minimum 22.3 V in the run) is an estimate. The cell datasheet current conditions were not read.
6. Firmware timing and numerics (see "What is not done").
7. Bootstrap refresh when a phase floats or runs at 98 % duty, and start-up from an arbitrary rotor angle with a real, unaligned Hall sensor. The Hall alignment error input exists (`hall_err_deg`) but no error sweep was run.
8. The averaged and the switching inverter were only compared on simple cases, not across the full speed range.
9. The ERC substitute (see above).

## Open problems (ranked)

1. Choose the motor constants and pack voltage together with the mechanical team. Re-run the averaged and the six-step spin-up with the real KE, R, L, J. Decide on 6S versus a higher pack voltage.
2. Decide what goes through the slip ring (see `decisions_for_forest` in the report that came with this folder) and size the rings.
3. Get real datasheets for the shortlisted parts and replace the generic models: FET, driver, current-sense amplifier, one cell.
4. Run the co-simulation with the full servo bus (several nodes, rings, 1 Mbit) and a servo-side load, using the existing `UART_NODE`, `BUS_SEG`, `SLIPRING12`, and `HBRIDGE_DC`.
5. Speed: make a switching co-simulation of the whole mission possible. Options are a cheaper switching model (ideal switches with lumped parasitics), event-driven windows, or a cycle-averaged model with a switching-ripple correction.
6. Fix the buck closed-loop wander in the switching model (+-0.4 V) and the BLDC `SHAPE=1` DC operating-point problem in the shared library.
7. PCB step with `pcbnew` and a real DRC; a real KiCad 8 ERC run.
8. Firmware-in-the-loop with compiled C.
9. Tune the speed loop (the demo overshoots to 157 rad/s) and add a real current loop.

## Check results

`python3 -m pytest -q tests`: 66 passed. `python3 examples/run_example.py`: 54 parts, ERC 0 errors and 0 warnings, KiCad and SPICE consistent (151 pins, 39 nets), 0 layout problems.
