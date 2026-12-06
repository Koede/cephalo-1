# Cephalo-0 power electronics: design folder

Stage 2 of the Cephalo-0 electronics.  Everything here is under `cephalo0/electronics/design/`.  The stage 1 files (`cephalo0/electronics/lib`, `cosim`, `tests`) are not touched;
the framework was copied into `design/lib` and `design/cosim` and extended there (new models in `lib/models/power_ext.lib`).

Read first: `cephalo0-power.md` (decisions, results with plots, ranked problems, "Untested hardware / unproven", fidelity of each model).
The interface for the next engineer (avionics board and firmware): `hw_interface_power.json`.

Principle (Forest, 2026-12-05): the electronics do in simulation what they do in real life.  Joints and motors get their freedom from real constraints and actuators.  Here the ESCs, the BMS,
the buck converters and the eFuses are circuits simulated in ngspice.  The motors are circuit models driven by the rotor mechanics.  No part is turned by a script.
The firmware in the sims is Python that does what the MCU would do: it reads the sampled shunt currents and the encoder code and writes duty cycles.

## Layout

| path | what |
|---|---|
| `cephalo0-power.md` | the note.  Written by `make_note.py` from the result files |
| `power_budget.json` | power and energy by phase, hover time, sensitivities (`power_budget.py`) |
| `hw_interface_power.json` | INTERFACE FILE: every control and sense signal between MCU and power boards (`hw_interface.py`) |
| `sizing.py`, `sizing.json` | all sizing numbers (loads, ESC loss, harness, precharge, rotor board, slip ring), each tagged |
| `common.py` | constants (motor, rotor, pack) with their source |
| `boards/bms`, `boards/esc`, `boards/power`, `boards/rotor` | one folder per board: `circuit.py`, `.kicad_sch`, `.png`, `.pdf`, `erc_report.txt`, `consistency_report.txt`, `bom.csv`, `*_board_only.cir` |
| `boards/esc/esc.kicad_pcb` | pcbnew board with footprints, outline and own DRC (`drc_report.json`, `make_pcb.py`) |
| `boards/fit_report.json` | numeric outline-fit check of all four boards (`boards/fitcheck.py`) |
| `sims/` | simulation scripts; `sims/out/` holds the plots (`.png`), results (`.json`) and traces (`.csv`) |
| `sims/plant.py` | the reusable ESC electrical sim: `PowerTrain.advance(dt, inputs)` (circuit only) and `System.step(commands)` (circuit + firmware + rotor mechanics) |
| `lib/`, `cosim/` | the stage 1 framework (copy) with the additions of this stage |
| `tests/` | pytest suite (see below) |

Provenance tags used everywhere: [CAD], [calc], [repo] (with the file), [datasheet] (none: no datasheet was read), [web] (none), [recall] (from memory, not checked), [assumed], [sim].

## Run commands

Run from `cephalo0/electronics/design/`.  The machine has 4 cores; run at most 2 heavy jobs at once.  Times are wall clock on this machine.

```
python3 sizing.py                        # sizing.json                                    (1 s)
for b in bms esc power rotor; do python3 boards/$b/build.py; done   # schematic, PNG, ERC, consistency, BOM  (about 5 s each, needs kicad-cli)
python3 boards/fitcheck.py               # boards/fit_report.json                          (5 s)
python3 boards/esc/make_pcb.py           # esc.kicad_pcb and drc_report.json               (3 s)
python3 hw_interface.py                  # hw_interface_power.json                         (1 s)
```

Simulations (`cd sims`):

```
python3 s1_powerup.py                    # S1 power-up and precharge                       (10 s)
python3 flight_sims.py s2                # S2 hover steady state                           (80 s)
python3 s2_loss_audit.py 0.5             # in-circuit energy audit of S2                   (25 s)
python3 flight_sims.py s3a               # S3 spool-up, SOC 90 percent                     (about 4.5 min)
python3 flight_sims.py s3b               # S3 spool-up, SOC 15 percent (run in parallel with s3a)  (about 4.5 min)
python3 flight_sims.py s3report          # S3 plot and judgement                           (1 s)
python3 flight_sims.py s4a               # S4 hard stop, BMS closed                        (30 s)
python3 flight_sims.py s4b               # S4 hard stop, BMS opens on charge over-current  (5.3 min: slightly over the 5 min target, the solver slows down at the TVS knee)
python3 flight_sims.py s4report          # S4 plot and judgement                           (1 s)
python3 s5_servo_stall.py                # S5 servo stall (idle, one, six, one with a hard step)   (10 s)
python3 s6_ring_dropout.py               # S6 slip ring dropout, 8 runs                    (10 s)
python3 s7_signal_integrity.py           # S7 RS-485 and servo bus through a ring          (5 s)
python3 s8_short.py                      # S8 short on a servo supply                      (10 s)
python3 flight_sims.py s9                # S9 BMS cut-off at hover speed                   (60 s)
python3 switching.py 14                  # S2b switching-level ESC.  FAILS at the DC operating point (15 min stall timeout); no result, see the note
```

Then:

```
python3 power_budget.py                  # power_budget.json                               (2 s)  needs the S2 loss audit
python3 make_note.py                     # cephalo0-power.md from all the result files     (1 s)
python3 -m pytest tests -q               # all tests
```

`python3 flight_sims.py all` runs S2, S3 (both cases), S4 (both cases) and S9 in sequence (about 20 min).

## Tests

`python3 -m pytest tests -q` from this folder.  Result at the time of writing: **45 passed** (23 boards, 9 models, 10 sizing and budget, 3 rotor bench), about 6 s.

| file | what it checks |
|---|---|
| `tests/test_models_ext.py` | the behavioural models against closed forms: averaged inverter (gain, switching loss linear in bus voltage), eFuse limit and trip, eFuse closing into a capacitor from a slow enable (regression), buck regulation and limit, BMS monitor, TVS, BLDC |
| `tests/test_boards.py` | each of the four boards builds, ERC 0 errors, KiCad netlist = SPICE netlist, every part number tagged and unverified, part counts, fit report, ESC DRC |
| `tests/test_sizing_budget.py` | sizing closed forms, pack state, precharge time constant, ring rating flagged, power budget bounds, interface nets exist on the boards, ADC scaling |
| `tests/test_rotor_bench.py` | the rotor board bench powers up from a slow ring ramp, holds one stalled servo, rides through a 1 ms dropout |

## Known limits of the folder (details in the note)

- Everything marked [assumed] must be replaced by a measurement before it is believed.  The largest are the pack resistance (40 mohm) and the slip ring (15 mohm per ring, 2 A per ring).
- The ESC does not fit its 40 x 34 x 12 mm box.  The rotor board does not fit 4 mm of height.
- ngspice's step control is not repeatable with the stiff behavioural models.  `sims/rotor_deck.py` retries with other step limits and records which attempt finished.
- The label overlap on a few GND pins of connectors in the rotor and power schematics is cosmetic.
- The `INV3_AVG2` averaged inverter had a bug (an extra bus-voltage factor in its switching loss, about 30 W too much per ESC).  Fixed; a test guards it; all inverter sims were re-run.
- `lib/models/converters.lib`: the LDO output is now clamped at 0 V (it went to -0.3 V with no input).  `lib/models/power_ext.lib`: the eFuse pass resistance now falls log-linearly (see the test).  These are the only edits to the copied stage 1 models.
