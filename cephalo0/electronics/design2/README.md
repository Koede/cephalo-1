# Cephalo-0 power electronics, design2: how to run (v3, stage 7, 2026-12-06)

Folder: `/home/user/cephalo-1/cephalo0/electronics/design2`. Report: `cephalo0-power2.md` (the v3 section is on top, the stage 6 text follows). Needs Python 3, kiutils, ngspice 42 (batch and libngspice), pcbnew and kicad-cli 7.
Originals are not edited. `baseline/` holds the stage 3/4 and stage 6 results and scripts that v3 replaced; `lib/` is a copy of the electronics library plus `lib/models/power2.lib`.
Rules: at most 2 heavy jobs at once (4 cores shared); a script under 5 minutes, longer ones in the background. S9, `s1b` and the flight co-sims are the slow ones.

## Baseline folders
- `baseline/sims_out/`: stage 3/4 results. `baseline/sims_out_v2/`: stage 6 results (unchanged copies, made before the v3 re-runs; `make_table.py` reads them).
- `baseline/pcb_v2/`: stage 6 ESC placement, DRC and fit report. `baseline/*_circuit_v2.py`: stage 6 ESC, rotor and power circuits.
- `baseline/s_sol_v2.py` and `baseline/sims_out_v2/s_sol.*`: the park solenoid sim, RETIRED (body3 has no A solenoid). It is not a pass.
- `baseline/hw_interface_power_v2.json`: the stage 6 interface file. The stage 6 `hw_interface_changes_avionics.json` was overwritten by the v3 file (its list of items is in the stage 6 text of `cephalo0-power2.md`).

## Boards (schematic, SPICE, BOM, ERC, consistency)
    cd /home/user/cephalo-1/cephalo0/electronics/design2
    python3 pinmap_check.py            # pin plan against the MCU data: 62 checks
    python3 make_pinmap_v2.py          # writes pinmap_v2.json (v3: EN_SOL, PARK_A_IN, PARK_A_OUT removed)
    for b in esc rotor power bms; do (cd boards/$b && python3 build.py); done
    # each writes <b>.kicad_sch, <b>_netlist.xml, <b>_board_only.cir, bom.csv, erc_report.txt, consistency_report.txt, build_summary.json
    python3 sizing.py                  # sizing.json (needed by S2 and S3)
    python3 boards/esc/make_pcb.py     # esc.kicad_pcb, placement.json, drc_report.json (pcbnew, 7 s): both sides, body3 outline minus keep-outs, two housing cases
    python3 boards/esc/plot_pcb.py     # figures/pcb_esc_placement.png
    python3 boards/fitcheck.py         # boards/fit_report.json (area with the stage 6 pad rule AND the refined rule; height with both board sides)
    (cd fit_body2 && python3 housing_vs_esc.py)   # runs the unchanged copy of body2/body_housings.py against the ESC box (14.6 and 16.4 mm)

## Simulations (each writes sims/out/<name>.json and a png)
    cd sims
    # stage 6 sims, re-run for v3
    python3 s1_powerup.py; python3 s1b_precharge_exit.py
    python3 s5_servo_stall.py; python3 s6_ring_dropout.py; python3 s7_signal_integrity.py; python3 s7b_servo_bus_od.py; python3 s8_short.py
    python3 s_ocbrk.py; python3 s_ringfeed.py; python3 s_logic_sag.py; python3 s_pack.py; python3 s2_loss_audit.py
    for s in s2 s3a s3b s3report s4a s4b s4report s9; do python3 flight_sims.py $s; done   # S2, S3, S4, S9 co-sims; S9 takes about 4 minutes: run it in the background
    # new in v3
    python3 s_standup_current.py       # plant stand-up: servo currents on rotor boards A and B (about 2 minutes, co-simulation)
    python3 s_budget.py                # torque-limited current budget and the ring chain (Python only)
    python3 s_standup_supply.py        # rotor board v3 netlist, 8.5 A budget, plant peak, stall sum at 29.6 V and 26.4 V
    python3 s_uv_estimator.py          # landing warning policies P0, P1, P2 (Python only, about 1 minute)
    python3 s_lockin.py                # bolt-in Hall inputs: filter, chatter, noise, cut and shorted wires
    python3 s_holdup.py                # hold-up capacitor: replay of the stage 6 S9 bus, collapse to 0 V, sizing
    python3 s_thermal3.py              # ESC housing with the body3 heat path, winding R12 sensitivity, rotor board, BMS
    # s_thermal.py (stage 6 thermal) is kept; s_thermal3.py reproduces its 63.2 C inside.

## Avionics sims (copy in avionics_sims, pointed at the design2 power netlist and the real ESC FAULT_N network)
    cd avionics_sims && python3 make_esc_fault_subckt.py && python3 s_a4_kill.py && python3 s_a1_power.py
    # s_a2, s_a3, s_a5, s_imu_mount were not rerun (flight and sensor boards only)

## Cross-check, interfaces, table
    python3 pin_crosscheck.py          # firmware pins and avionics pinmap.json against the schematic nets -> pin_crosscheck.json (221 checks)
    python3 make_interfaces.py         # hw_interface_power_v3.json (answers to firmware/hw_interface_changes.json), hw_interface_changes_avionics.json (reads sims/out)
    python3 make_table.py              # criteria_table.md (all rows), criteria_table_changed.md (changed rows), and both tables inside cephalo0-power2.md
Run `make_interfaces.py` and `make_table.py` last, after every sim.

## Gotchas
- ngspice batch can stop early without an error (a short result). The sims retry with other `tmax` and options and record the attempt in the json.
- v3: the ESC hold-up diode D7 uses the model `D_SCHOTTKY_HU` (same DC curve as `D_SCHOTTKY`, no junction capacitance, no transit time) and `sims/plant.py` writes it as a model local to the ESC subcircuit (`localise_hu_diode`). With the global model or with the 300 pF terms ngspice stops with "timestep too small" in S1 at SOC 100 percent (40.9 ms) in every solver setting that was tried. The circuit is the same; the failure is numerical. If you change the ESC netlist, expect to re-try the step limits again. `s1_powerup.py` also has Gear integration attempts now (recorded in the json as `ngspice_attempt`).
- "1M" in a value means 1 megohm in this framework (`lib/circuit.py spice_value`); SPICE itself reads it as 1 milli.
- S9 uses a scenario trip level per cell (3.5 V) and start SOC (0.25) to force a trip at hover. The BMS design level is 2.8 V per cell loaded. The plant firmware model of S9 has no 21 V under-voltage trip of its own (the real `cx_esc.c` has).
- `s_holdup.py` is a replay of the stage 6 S9 bus voltage into the new ESC netlist plus a collapse-to-0 V test; the full S9 co-simulation now runs too (`s9_bms_cutoff.json`).
- The DRC of the ESC placement is an own geometric check (`make_pcb.py` docstring says what it does not cover); the KiCad DRC engine of kicad-cli 7 was not available. There is no signal routing.
