# Cephalo-0 avionics

Flight board, sensor board, MCU choice and pin map, circuit sims, and firmware compute budget for Cephalo-0.
The design note is `cephalo0-avionics.md`.  The requirements are in `requirements.md`.
The file the other boards read is `hw_interface.json`.

Everything runs from this folder.  Python 3 with numpy and matplotlib, the `ngspice` binary (called through `lib/simrun.py`), KiCad 7 symbol libraries, `kicad-cli` 7.0.11, `g++`, `arm-none-eabi-gcc` and `qemu-system-arm` are needed.

## Run order

| step | command | what it gives | time |
|---|---|---|---|
| 1 pins | `python3 pinalloc.py` | writes `pinmap.json` (allocator over the KiCad MCU symbols) | seconds |
| 2 pin check | `python3 pinmap_check.py` | independent check of `pinmap.json`, 59 checks, exit 1 on any FAIL | seconds |
| 3 interface | `python3 hw_interface.py` | writes `hw_interface.json`, checks that all 77 power-board interface rows are covered | seconds |
| 4 boards | `python3 boards/flight/build.py` and `python3 boards/sensor/build.py` | `.kicad_sch`, `.png`, `.pdf`, `bom.csv`, `*_netlist.xml`, `*_board_only.cir`, `erc_report.txt`, `consistency_report.txt`, `build_summary.json` | about 7 s each |
| 5 fit | `python3 fitcheck.py` | `boards/fit_report.json`: area and stack height against the CAD volume | seconds |
| 6 sims | `bash sims/run_all.sh` | six sims, JSON and PNG in `sims/out/` | about 30 s |
| 7 firmware | `bench/build_fw.sh`, then `python3 bench/cycle_estimate.py` | cross-compile, code size, QEMU instruction counts, CPU load | about 1 min |
| 8 host test | `cd bench; python3 make_vectors_txt.py; g++ -O2 -std=c++17 -Isrc src/controller.cpp src/foc.cpp src/imu_filter.cpp src/host_test.cpp -o out/host_test; ./out/host_test out/vectors.txt` | 23 flight-controller vectors, FOC step, filters | seconds |
| all | `python3 -m pytest tests -q` | 28 tests (pin map, boards, sims, bench) | about 2 s when outputs exist, a few minutes if the bench is rebuilt |

The tests read the generated outputs and re-run the cheap builds.  Run steps 1 to 7 first on a fresh checkout.

## Layout

| path | content |
|---|---|
| `requirements.md` | what the avionics must do, with sources |
| `cephalo0-avionics.md` | decisions, results, findings, fidelity of each model, ranked list of what is unproven |
| `mcu_db.py`, `pinalloc.py`, `pinmap.json`, `pinmap_check.py` | MCU families and the pin map, with the script that verifies it |
| `hw_interface.py`, `hw_interface.json` | interface file for the ESC, rotor, power and sensor boards, the compute board and the firmware |
| `boards/flight/`, `boards/sensor/` | circuit definition (`circuit.py`), build script, KiCad schematic, PNG, PDF, BOM, netlist, ERC and consistency reports |
| `boards/fit_report.json`, `fitcheck.py` | outline, placement area and stack height against `body_spec.json` |
| `sims/` | `s_a1_power`, `s_a2_adc`, `s_a3_buses`, `s_a4_kill`, `s_a5_imu_noise`, `s_imu_mount`; `common.py`; outputs in `sims/out/` |
| `bench/` | C++ kernels (`src/`), host tests, cross-compile and QEMU scripts (`fw/`, `build_fw.sh`, `cycle_estimate.py`), results in `bench/out/` |
| `lib/` | the circuit framework copied from `design/lib` (original not edited), the avionics part library and the behavioural SPICE models |
| `tests/` | pytest suite |

## Model fidelity in one line each

See `cephalo0-avionics.md` section 8 for the full list.
The kill chain and the rail sims use behavioural gates and an averaged buck, not vendor models.
The cycle counts are QEMU instruction counts times a static cycles-per-instruction table from memory of the Cortex-M4 manual, not hardware cycles.
No part number in the BOM is verified.
