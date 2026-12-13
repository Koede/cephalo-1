# Cephalo-0 physics: the whole robot in MuJoCo, driven only by actuators and aero loads (stage 6: rev 6 arms)

Principle (Forest, 2026-12-05): electronics and joints do what they would do in real life. No joint angle is ever set by a script. A part moves because an actuator pushes it through a real transmission against gravity, inertia, friction, centrifugal and aero loads, and it ends at a real stop.

Stage 6 (2026-12-06) points the model at the rev 6 arms (canted exit hinges, 16.0 deg blade incidence from the CAD frames, stow detents, B lock L1 on the -y face, cone-seat coupler), re-runs S1 to S7, adds the aero sensitivity, the controller gain choice with sensor sweeps, the ESC-loss policies and the rotor A torque headroom study. The stage 5 files are kept in `archive_stage5/` (scripts, flight2 v2, results, note, old figures); old traces are in `traces/stage5/` (git-ignored).

Main note with the verdict table, numbers and the ranked problem list: `cephalo0-physics.md`. Read that first. The stage 6 section is at the top, the stage 5 note follows below it, labelled stage 5.

## Run it

Python 3.13, MuJoCo 4.1.0, numpy, numba, scipy, matplotlib. Four shared cores. Run at most two heavy jobs at once. Every script is under 5 minutes of wall time on 4 shared cores (the campaign sets `run_set.sh` take about 9 minutes because they run 8 scripts in a row).

```
cd /home/user/cephalo-1/cephalo0/physics
python3 build_phys.py                 # builds mjcf/cephalo0_phys.xml from body2 and rev6 (about 1 min).  "noslot" = rigid coupler, "slot <mm>" / "slotstiff <mm>" = coupler lost motion
python3 pads.py                       # launch cup and landing bowl variants of the model
python3 flight2/identify.py           # mass, inertia, hover speeds, Jacobian (rev 6 CAD frames, 16 deg) -> flight2/identified.json (20 s)
python3 s1_stow.py                    # S1  unlock and stow, 20 mm drop, roll shock (4 min).  Detent set DETENTS_DA is the default
python3 s2_standup.py                 # S2  stand-up to leg mode and back, 4 variants (8 min).  s2_play.py 0.3,0.1,0.05,0.02,0.0 = coupler lost-motion sweep
python3 s3_deploy.py all              # S3  propeller deploy with the ESC model to hover speed on a stand (5 min).  "return" = S6
python3 s3_deploy.py return           # S6  spin down, park, bolts out, arms back
python3 aero_tables.py                # static trim for 12 aero cases, thrust-vs-rpm table (out/aero_trim_sens.json, out/thrust_table.json)
python3 torque_headroom.py            # rotor torque headroom and the options (incidence, chord, Kt, mass)  -> out/torque_headroom.json
./run_set.sh NAME 'CX_CFG json' [skip]   # one controller set: take-off from the cup, hold, tap, yaw, draught 1 m/s, CG 1/2/3 mm, landing.  Results in out/ctl/NAME, traces in traces/ctl/NAME
./run_cases.sh NAME SNAPSET 'CX_CFG json' "hold,impulse,..."   # scenario cases on the hover snapshot of another set (sensor sweeps, trim runs, seeds)
./run_s7.sh NAME SNAPSET 'CX_CFG json' s7_faults.py f3_seeds    # S7 on the hover snapshot of a set; also  s7_policy.py a,b A 1.0 1,2,3,4,5
python3 run_sens.py CASE '{ctrl json}'  # aero sensitivity: closed-loop take-off and hold with one aero perturbation (CASE in aero_tables.CASES)
python3 summarize_ctl.py ref,prop,cmdnom,refcmd,midcmd     # table of the sets -> out/ctl_summary.json
python3 s7_faults.py f1,f2            # S7 F1 (dead winch), F2 (stuck bolt)  - no controller; f3,f4 and f3_seeds,f4_seeds need a hover snapshot (run_s7.sh)
python3 s7_policy.py a,b,b2,c1,c2,d A,B 1.0 1  # ESC-loss policies at hover (policy list, rotor list, hover height m, seeds, optional delay s from detection to the policy)
python3 plots6.py                     # stage 6 figures in figs/ (S6_*.png)
python3 plots.py                      # S2, S3, S5, S6 return and S7 figures from the traces in traces/ (rev 6).  PLOT_TR=ctl/cmdnom python3 plots.py redraws the S4 and S5 figures from the delivered controller set; PLOT_TR=ctl/final_s7 python3 plots.py the S7 F3 and F4 figures
python3 summarize_sens.py             # out/aero_sens.json: static trim + closed-loop aero sensitivity
python3 tally_ctl.py ref,prop,cmdnom,refcmd,midcmd         # pass/fail tally of the written checks per controller set -> out/ctl_tally.json
python3 make_note.py                  # builds cephalo0-physics.md from note_stage6.in (text), report_tables.py (tables from the result files) and the stage 5 note
python3 flight2/make_test_vectors.py  # flight2/test_vectors.json (v3, 41 cases + 7 stage-angle cases, float32 emulation of the tolerances)
python3 flight2/make_params.py cmdnom  # flight2/flight_params.json (v3), reads the set "cmdnom" (the delivered controller) in out/ctl
python3 write_interface.py            # plant_interface.json (30 s)
python3 tests/test_plant.py           # plant tests (about 30 s): 21 of 22 pass; the failing one is the AeroMJ against flight/aero.py thrust comparison on rotor A (+7.4 %, limit 6 %), criterion not changed, see the note A11
```

Study switches (environment variable `CX_CFG`, one JSON dict, read by `campaign_cfg.py`):

| key | what | example |
|---|---|---|
| `aero` | `a_scale`, `cd0_scale`, `clmax_scale`, `kappa`, `enable_ground`, `inc_offset_deg`, `inc_offset_rotor`, `inflow` (`dynamic`, `static`, `none`) | `{"aero":{"a_scale":0.8}}` |
| `sensor` | `gyro_noise`, `accel_noise` (scale), `flow_delay_n` (samples of 20 ms), `flow_noise`, `flow_scale`, `range_drop` (probability per sample), `range_burst` ([period, duration] s: range invalid for `duration` at the start of every `period`) | `{"sensor":{"flow_delay_n":4}}` |
| `ctrl` | any constant of `flight2/controller.py`, `GAINS` entries | `{"ctrl":{"KGYRO":1.0,"GAINS":{"kith":0.5}}}` |
| `trim0` | CG trim (mm) loaded at the start of the CG cases, keys "0.001", "0.002", "0.003" | second-flight test |
| `esc_limit` | torque limit (N m) that the autopilot commands to both ESCs, default 3.6 (the ESC model peak is 3.9). Added late; not used for a reported result | `{"esc_limit": 3.9}` |

`CX_OUTDIR` (sub-folder of `out/` and `traces/`) and `CX_TAG` (name suffix) keep the sets apart.

## Files

| file | what it is |
|---|---|
| `plant.py` | `RobotPlant`: `reset(seed)`, `step(dt, commands) -> sensors`. Servos, selector cams, locks, ESCs, park pins, aero, sensors with noise and delay, ball-plunger detents. New in stage 6: `aero_opts`, `sensor_opts` (`plant.sopt`), `range.valid` flag. `plant_interface.json` documents the commands and sensors |
| `arm_gen.py`, `build_phys.py` | model generator and the assembly of the whole robot, pointed at rev 6 (`rev6/` modules) |
| `esc.py` | ESC and motor model (RO80 class, speed loop kp 1.0 / ki 25, torque limit 3.6 N m, watchdog) |
| `aero_mj.py` | blade-segment aero from `flight/aero.py` applied as forces in MuJoCo (CAD segment frames, ground effect, coaxial wake, dynamic inflow); sensitivity options |
| `fwtables.py`, `seq.py` | firmware-style tables and sequences (swing, spool, park); issue commands and read sensors only |
| `campaign_cfg.py` | the study switches above |
| `scen_common.py` | recorder, pass/fail lines, JSON writer |
| `s1_stow.py` ... `s7_faults.py`, `s7_policy.py` | scenarios. The pass criteria are in each docstring, written before the first run |
| `aero_tables.py`, `torque_headroom.py`, `run_sens.py`, `summarize_sens.py` | stage 6 aero studies (`SENS_TAG=_cmd python3 run_sens.py CASE '{"KGYRO_CMD":1}'` writes `out/sens_cmd`) |
| `summarize_ctl.py`, `tally_ctl.py`, `run_set.sh`, `run_cases.sh`, `run_s7.sh`, `run_sweeps.sh`, `lane*.sh` | stage 6 campaign drivers. The `lane*e.sh` and `lane*f.sh` scripts are the last queue I ran with the delivered controller (set cmdnom): seeds, S7 seeds, aero cases with `KGYRO_CMD 1`, policies, sensor sweeps, the v2 and 0.35 / 0.14 gain sets with the same cross-feed. The older `lane*.sh`, `lane*b/c/d.sh` are earlier queues, kept as a record |
| `plots6.py`, `make_note.py`, `report_tables.py`, `note_stage6.in` | stage 6 figures, and the note builder (`note_stage6.in` is the text of the stage 6 section; the tables in it come from the result files) |
| `pads.py` | launch cup and landing bowl height fields |
| `flight2/` | controller v3 (`controller.py`), spec (`controller_spec.md`), test vectors v3, flight parameters v3, glue to the plant (`autopilot.py`), calibration (`identify.py`) |
| `tests/test_plant.py` | determinism, rest, servo, ESC, watchdog, pin, speed, aero, interface and stage 6 option checks |
| `archive_stage5/` | the stage 5 deliverables as they were (scripts, flight2 v2, note, README, interface, results, figures) |

Originals that were not changed: `rev5/*`, `rev6/*`, `body2/*`, `flight/*`, `firmware/*`, `electronics/*`.
