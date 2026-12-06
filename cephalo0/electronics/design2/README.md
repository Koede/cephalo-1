# Cephalo-0 power electronics, design2: how to run

Folder: `/home/user/cephalo-1/cephalo0/electronics/design2`. Report: `cephalo0-power2.md`. Needs Python 3, kiutils, ngspice 42 (batch and libngspice), pcbnew and kicad-cli 7.
Originals are not edited. `baseline/` holds the stage 3/4 results; `lib/` is a copy of the electronics library plus `lib/models/power2.lib`.
Rules: at most 2 heavy jobs at once (4 cores shared). S9, `s_sol` and `s1b` are the slow ones; run them in the background.

## Boards (schematic, SPICE, BOM, ERC, consistency)
    cd /home/user/cephalo-1/cephalo0/electronics/design2
    python3 pinmap_check.py            # pin plan against the MCU data: 62 checks
    for b in esc rotor power bms; do (cd boards/$b && python3 build.py); done
    # each writes <b>.kicad_sch, <b>_netlist.xml, <b>_board_only.cir, bom.csv, erc_report.txt, consistency_report.txt, build_summary.json
    python3 sizing.py                  # sizing.json (needed by S2 and S3)
    python3 boards/esc/make_pcb.py     # esc.kicad_pcb, placement.json, drc_report.json (pcbnew)
    python3 boards/esc/plot_pcb.py     # figures/pcb_esc_placement.png
    python3 boards/fitcheck.py         # boards/fit_report.json
    (cd fit_body2 && python3 housing_vs_esc.py)   # runs the unchanged copy of body2/body_housings.py against the ESC box

## Simulations (each writes sims/out/<name>.json and a png)
    cd sims
    python3 s1_powerup.py; python3 s1b_precharge_exit.py
    python3 s5_servo_stall.py; python3 s6_ring_dropout.py; python3 s7_signal_integrity.py; python3 s7b_servo_bus_od.py; python3 s8_short.py
    python3 s_ocbrk.py; python3 s_ringfeed.py; python3 s_logic_sag.py; python3 s_pack.py; python3 s_sol.py; python3 s_thermal.py
    python3 s2_loss_audit.py           # S2b loss audit (no criteria)
    for s in s2 s3a s3b s3report s4a s4b s4report s9; do python3 flight_sims.py $s; done   # S2, S3, S4, S9 co-sims; S9 is slow: run it in the background

## Avionics sims (copy in avionics_sims, pointed at the design2 power netlist and the real ESC FAULT_N network)
    cd avionics_sims && python3 make_esc_fault_subckt.py && python3 s_a4_kill.py && python3 s_a1_power.py
    # s_a2, s_a3, s_a5, s_imu_mount were not rerun (flight and sensor boards only)

## Cross-check, interfaces, table
    python3 pin_crosscheck.py          # firmware pins and avionics pinmap.json against the schematic nets -> pin_crosscheck.json
    python3 make_interfaces.py         # hw_interface_power_v2.json, hw_interface_changes_avionics.json (reads sims/out)
    python3 make_table.py              # criteria_table.md and the table inside cephalo0-power2.md
Run `make_interfaces.py` and `make_table.py` last, after every sim.

## Gotchas
- ngspice batch can stop early without an error (a short result). The sims retry with other `tmax` and options and record the attempt in the json.
- "1M" in a value means 1 megohm in this framework (`lib/circuit.py spice_value`); SPICE itself reads it as 1 milli.
- S9 uses a scenario trip level per cell (3.55 V) to force a trip at hover. The BMS design level is 2.8 V per cell loaded.
