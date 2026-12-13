# Cephalo-0 physics: the whole robot in MuJoCo, driven only by actuators and aero loads

Principle (Forest, 2026-12-05): electronics and joints do what they would do in real life. No joint angle is ever set by a script. A part moves because an actuator pushes it through a real transmission against gravity, inertia, friction, centrifugal and aero loads, and it ends at a real stop.

Main note with the campaign table, verdicts, numbers and the ranked problem list: `cephalo0-physics.md`. Read that first.

## Run it

Python 3.13, MuJoCo 4.1.0, numpy, numba, scipy, matplotlib. Four cores. Run at most two heavy jobs at once. Every script is under 5 minutes of wall time on 4 shared cores.

```
cd /home/user/cephalo-1/cephalo0/physics
python3 build_phys.py                 # builds mjcf/cephalo0_phys.xml from body2 and rev5 (about 1 min).  "noslot" builds the rigid-coupler variant
python3 pads.py                       # builds the launch cup and landing bowl variants of the model
python3 flight2/identify.py           # mass, inertia, hover speeds, Jacobian of the assembled robot (20 s) -> flight2/identified.json
python3 s1_stow.py                    # S1  unlock and stow, 20 mm drop, roll shock (60 s)
python3 s2_standup.py                 # S2  stand-up to leg mode and back (2.5 min).  s2_slot.py: coupler play; s2_mu.py: floor friction
python3 s3_deploy.py all              # S3  propeller deploy with the ESC model, to hover speed on a stand (80 s).  "return": S6
python3 s3_deploy.py return           # S6  spin down, park, bolts out, arms back (75 s)
python3 s4_hover.py takeoff           # S4/S5 take-off (with PAD=cup TAG=_cup SNAP_HOV=snap_hover_cup.pkl for the launch cup) and the hover snapshot
PAD=cup SNAP_HOV=snap_hover_cup.pkl python3 s4_hover.py hold,impulse,yaw,draught,draught_hi,cg,cg_hi,incid0
PAD=cup SNAP_HOV=snap_hover_cup.pkl python3 s4_hover.py landing,slick,land_cup,land_bowl,land_bowl_slick,land_bowl_c,bare,bare_slick   # land_bowl_c: bowl centred under the hover point
python3 s7_faults.py f1,f2            # S7 faults (F3 and F4 need the hover snapshot: PAD=cup SNAP_HOV=snap_hover_cup.pkl python3 s7_faults.py f3,f4)
python3 plots.py                      # figures in figs/
python3 flight2/make_test_vectors.py  # flight2/test_vectors.json
python3 flight2/make_params.py        # flight2/flight_params.json
python3 write_interface.py            # plant_interface.json
python3 tests/test_plant.py           # plant tests (90 s)
```

Scenario results: `out/*.json` (checks with the pass criteria, numbers) and `out/*.log`. Traces (100 Hz arrays): `traces/*.npz`. Figures: `figs/*.png`.

## Files

| file | what it is |
|---|---|
| `plant.py` | `RobotPlant`: `reset(seed)`, `step(dt, commands) -> sensors`. Servos, selector cams, locks, ESCs, park pins, aero, sensors with noise and delay. `plant_interface.json` documents the commands and sensors |
| `arm_gen.py`, `build_phys.py` | model generator (copy of the rev5 generator with the physics additions) and the assembly of the whole robot |
| `esc.py` | ESC and motor model (RO80 class, speed loop kp 1.0 / ki 25, torque limit 3.6 N m, watchdog) |
| `aero_mj.py` | blade-segment aero from `flight/aero.py` applied as forces in MuJoCo (ground effect, coaxial wake, dynamic inflow) |
| `fwtables.py`, `seq.py` | firmware-style tables and sequences (swing, spool, park) used by the scenario scripts. They issue commands and read sensors only |
| `scen_common.py` | recorder, pass/fail lines, JSON writer |
| `s1_stow.py` ... `s7_faults.py` | scenarios. The pass criteria are in each docstring, written before the first run |
| `pads.py` | launch cup and landing bowl height fields |
| `flight2/` | retuned controller (`controller.py`), spec, test vectors v2, flight parameters v2, glue to the plant (`autopilot.py`), calibration (`identify.py`) |
| `tests/test_plant.py` | determinism, rest, servo, ESC, watchdog, pin, speed, aero checks |

Originals that were not changed: `rev5/*`, `body2/*`, `flight/*`, `electronics/design/avionics/hw_interface.json`.
