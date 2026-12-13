# Cephalo-0 co-simulation harness

The real Cephalo-0 firmware (flight, two ESC, two rotor boards, sensor board), byte-exact buses, a circuit-level-derived power stage and the MuJoCo plant run together, deterministic, at the real tick rates.
The full write-up is `cephalo0-cosim.md` (architecture, fidelity table, scenario verdicts, disagreements, speed, ranked problems, unproven list).  This file is how to run it.

Nothing in `firmware/`, `physics/`, `electronics/` or `design2/` is edited.  The harness works on frozen copies in `snap/` (firmware, physics plant, flight tables).  Firmware changes that the
co-simulation needs are diff files in `patches/`, built into a separate tagged library (`build/libcs_<role>_<tag>.so`), never applied to the snapshot.

## Layout

| path | content |
|---|---|
| `cs/fw.py` | ctypes wrapper of the firmware libraries (one `Inst` = one MCU memory block, host HAL filled and drained by the harness) |
| `cs/buses.py` | byte-level models: RS-485 ring (`ByteLink`, CRC-16 frame tracker, BER, cut, collision), Feetech servo bus (`ServoBus`), CAN FD (`CanFdBus`), kill chain (`KillChain`) |
| `cs/power.py` | PM motor (dq, numba), averaged inverter, ADC, encoder, pack + BMS + bus (reduced Python model), execution-delay and jitter model of the ESC task |
| `cs/world.py` | the world: 6 firmware instances, buses, power, MuJoCo plant, lock-sense definition, recorder, trace hash |
| `csrc/cosim_api.c` | the harness API compiled with the firmware (a copy-then-change of `cx_api.c`) |
| `build.py` | builds `build/libcs_<role>[_tag].so` from `snap/firmware`, optional `--patch <diff> --tag <t>` |
| `scen/` | scenarios C1 to C6 and X1, the checkpoint server for the fault cases, plots |
| `tests/test_cosim.py` | unit and integration tests of the bus and power models and the firmware boot |
| `patches/` | firmware diffs (not applied to `firmware/`) |
| `snap/` | frozen copies of `firmware/`, the physics plant and the flight tables the harness runs on (copy-then-change; the originals are never edited) |
| `cephalo3/` | copy of `cephalo3_mockup.json`, read by `snap/flight/aero.py` through a relative path |
| `scratch/` | the sources of the report (`doc_head.md`, `doc_tail.md`, `txt_*.md`, `make_doc.py`; rebuild with `python3 scratch/assemble.py`) and the diagnostic scripts and logs quoted as evidence in it (`diag_*`, `dbg_*`, `try_legs*`) |
| `traces/` | recorded traces, JSON verdicts and logs (git-ignored) |
| `figs/` | PNG figures |
| `cephalo0-cosim.md` | the report |

## Setup

    cd cephalo0/cosim
    python3 build.py                                                                   # frozen firmware, 4 libraries, a few seconds
    python3 build.py --tag p2 --patch patches/p2_range_flow_judged_in_height_control.diff   # firmware + patch P2, needed for take-off (disagreement D4)

Needs gcc, python3 with numpy, numba, mujoco and matplotlib (the plant uses MuJoCo 3).  Cores: 4 shared; do not run more than two heavy jobs at a time.

## Run commands

Times are wall times measured on the shared 4-core machine with other jobs running; "background" means start it with `nohup ... &` and poll the log.

| what | command | wall time |
|---|---|---|
| tests (17) | `python3 -m pytest -q tests` | 0.5 min |
| C1 boot, self test, arm, ball-mode buses | `python3 scen/c1_boot.py` | 0.5 min |
| C2 stand-up and sit-down (legs) | `python3 scen/c2_standup.py` | 2 min |
| C3 full cycle (deploy, take-off, hover, tap, draught, land, park, stow); `FWTAG=` (empty) runs the frozen firmware, which aborts the take-off (D4) | `FWTAG=p2 python3 scen/c3_cycle.py` (background) | 15 min (923 s measured) |
| C4 in-flight faults: start the server, then send the cases (all of them by default, or the names given) | `python3 scen/cp_server.py hover p2` (background, 4 min to the checkpoint), then `FWTAG=p2 python3 scen/c4_run.py [none ring_ber1e-4 ring_ber1e-3 ring_A_cut ring_cut_100ms can_A_drop faultn_estop batt_27V bms_uv_trip ntc_fet_125 ntc_fet_135 imu_fail watchdog range_dead]` (`range_dead` needs a server started after the `tof_fail` hook, i.e. a fresh one) | 1.5 min per case, 14 cases; one runner at a time (it handles the case list it was started with) |
| C4 deploy-phase faults | `python3 scen/cp_server.py armed p2` (background), then `FWTAG=p2 python3 scen/c4_run.py winch_dead crank_dead sel_dead no_latch servo_silent ring_cut_deploy ring_ber1e-3_deploy` | 1 min per case |
| take-off diagnosis (state history and firmware log of the ground take-off for a firmware tag; no criteria) | `python3 scen/d4_takeoff.py p2` (no argument: the frozen firmware) | 1 min |
| stop a checkpoint server | `echo quit > traces/cp_hover_p2.fifo` | |
| C5 timing (execution delay, jitter, latency, ring delay) | `python3 scen/c5_timing.py` (background) | 6 min |
| C6 reproducibility and speed | `python3 scen/c6_repro.py` | 2 min |
| X1 circuit-level replay (ngspice) and speed of both back ends | `python3 scen/x1_circuit.py` (background) | 1 min |
| X1 convention scan (sign and angle offset of the replayed rotor angle; writes `traces/X1_scan*.json` and `traces/X1_scan_<sign>_<off>.npz`, each point is printed to the log as it finishes) | `python3 scen/x1_scan.py [sgn:off ...]` (background; e.g. `1:110 1:120`; no argument = the 8 default points) | 1.5 to 3 min per point |
| X1 with the electrical angle offset found by the scan | `X1_OFF_DEG=118 python3 scen/x1_circuit.py` (background) | 3 min |
| figures | `python3 scen/plots.py c2 c3 c4` | seconds |

Every scenario writes `traces/<name>.json` (verdict, criteria with values, data, notes, the list of criteria changed after a result) and `traces/<name>.npz` (the trace).
The criteria are written at the top of each scenario file before the run.  A criterion changed after a result is in the `changed` list of the JSON and in the report as a separate labelled line.

## Determinism

The same seed gives the same trace hash (SHA-256 of the float32 trace plus the hashes of every bus byte stream).  The checkpoint server forks one child per experiment, so every fault case starts
from the identical state.  C6 shows it.
