# Cephalo-0 rev 5: arm geometry of record, features, MuJoCo arm models

Read `cephalo0-rev5.md` (choice, reasons, numbers, ranked unproven list) and `changes_for_others.md` (numbered requests to the flight, body and electronics engineers) first. This file only says what is where and how to run it.

Needs Python 3 with `numpy`, `scipy`, `trimesh`, `manifold3d`, `matplotlib`, `mujoco` (4.1.0 used; numpy 2.5.3, trimesh 5.2.2). Imports (never edits) `../../cephalo3/cephalo3_mockup.py`, `../cephalo0_joints.py` (rev 4, for the comparison numbers only), `../flight/*.py`, `../body/*` (the body suite copy in `body_check/`). Everything written goes inside this folder (`rev5/`). The originals in `../`, `../arms/`, `../body/` were copied, not edited.

Run from this folder. Times are on the machine that made the files.

## Run, in order

```bash
cd /home/user/cephalo-1/cephalo0/rev5
python3 rev5_joints.py                 # geometry of record -> cephalo0_joints.json, cephalo0_stl/*.stl (30 STLs, features cut)   (about 4 s)
cp cephalo0_joints.json rev5_joints.json   # the joint json under its rev 5 name (identical)
python3 rev5_features.py               # smoke: linkage and one-piece check for A and B segments
python3 export_body_cutters.py         # body_cutters/body_cutter_{A,B}_arm_frame.stl and body_cutters.json (for the body engineer)
python3 blade_radii.py rev4            # blade radii and rotor-plane z, rev 4 and rev 5 (output saved in blade_radii_out.txt)
python3 blade_radii.py rev5
python3 rev5_checks.py                 # CAD check suite -> rev5_checks.json, rev5_checks_out.txt   (2 to 3 min)  expected: 153 of 154 pass, 1 OPEN
python3 arms_loads.py                  # load cases -> loads.json, loads_out.txt
python3 arms_cad.py                    # cord channel solids and paths -> stl/*.stl, cord_paths.json, cad_out.txt
python3 mjcf_gen.py                    # MuJoCo models -> mjcf/arm_{A,B}_{prop,leg}.xml, *_stance.xml, *_tendon_check.xml, mjcf/meshes/
python3 mjcf/smoke_test.py             # models compile, stowed state is quiet, cord length is the stowed length   expected: PASS
python3 arms_tendon_check.py           # cord length versus lever x angle -> tendon_check.json (sets angles by hand on purpose)
python3 arms_sim.py all                # propeller cycle, leg swing, stand-up, lock-gap and backlash runs -> sim_results.json, sim_traces/*.npz   (about 35 s)
python3 arms_deliver.py                # actuators.json, parts_list.csv, parts_spec.json, stl/parts/*.stl, mass_table.md
cp actuators.json arms_actuators.json  # INTERFACE FILE
python3 rev5_sim_checks.py             # model-versus-calculation and design checks on the sim -> rev5_sim_checks.json, rev5_sim_checks_out.txt   expected: 45 of 45 lines PASS (44 checks plus one INFO line)
python3 arms_figs.py                   # figures/fig1..fig4 from the sim traces
python3 rev5_figs.py                   # figures/rev5_fig_* from the CAD solids
cd body_check && python3 body_checks.py   # the body engineer's suite on the rev 5 pocket parts -> out/checks_out.txt   expected: BODY 53 PASS, 0 FAIL; ARMS-IF 4 PASS, 0 FAIL   (a few s)
```

`arms_sim.py` also takes one name: `python3 arms_sim.py cycle` (propeller cycles), `leg`, `stance`, `all`. A partial run keeps the other results in `sim_results.json`.

Logs of the last full run: `joints_run.log`, `checks_run.log`, `sim_all.log`, `sim_cycle.log`, `body_check_run.log`.

## What each file is

| file | what |
|---|---|
| `cephalo0-rev5.md` | the note: choice, reasons, numbers, figures, model fidelity, ranked unproven list |
| `changes_for_others.md` | numbered changes for flight (F), body (B) and electronics (E) |
| `rev5_joints.py` | CAD module, geometry of record: joint kinds (`fixed`, `knuckle`, `swing`, `body`, new `exit`), stance change, poses by rotation about the real pin axes, exports |
| `rev5_features.py` | every feature cut into the segments and the body: cord channels and guides, coupler lug slot and floor slit, lock bores, bolt bores, spring seats, pin retention, stop insert; `body_cutter()` |
| `cephalo0_joints.json`, `rev5_joints.json` | joint table (identical copies): kind, pin depth, barrel radius, wall, deltas for ball, propeller, leg, loads |
| `cephalo0_stl/` | 30 STLs of the geometry of record: segments, pins, bushes, lever pins, stop pads (x2 = two arms per group) |
| `stl/`, `stl/parts/` | segment STLs with cord channels; pocket parts (servos, crank, coupler, bolts) used by the body suite |
| `body_cutters/` | what the body shells need cut for the arm hardware, in the arm frame (for the body engineer) |
| `rev5_checks.py` and outputs | the CAD suite (154 lines; the old suite had 112); never weakened |
| `arms_linkage.py` | crank-rocker synthesis, sweep, advantage, transmission angle (unchanged from rev 4) |
| `arms_common.py`, `arms_cad.py`, `arms_loads.py` | shared data, cord paths and loads |
| `mjcf_gen.py`, `mjcf/` | MuJoCo model generator and the generated models, meshes and smoke test |
| `arms_sim.py` | the MuJoCo runs; joints move only from actuator commands, loads and stops |
| `arms_tendon_check.py` | cord length versus angle check of the tendon geometry |
| `rev5_sim_checks.py` and outputs | checks on the sim results |
| `arms_deliver.py`, `arms_actuators.json`, `actuators.json`, `parts_list.csv`, `parts_spec.json`, `mass_table.md` | interface files and masses |
| `arms_checks.py` | rev 4 sim checks, NOT adapted and NOT run for rev 5 (replaced by `rev5_sim_checks.py`); kept only so the copy is complete |
| `rev5_figs.py`, `arms_figs.py`, `figures/` | figures |
| `body_check/` | copy of the body engineer's suite with two path edits; its `README.md` is the body engineer's own |
| `blade_radii.py`, `blade_radii_out.txt` | blade inner and outer radius and rotor-plane z, rev 4 against rev 5 |

## The one thing to know before trusting the sim

Joints are real pins. Poses in the CAD are made by rotating a segment about its real pin axis (`poses_from`), never placed by hand. In MuJoCo nothing is posed after the start: the winch, the crank servo, the lock bolts and the rotor speed are actuators with the repo servo torque-speed lines; the stops are joint ranges measured on the solids; the cord is a one-sided elastic tendon. The model is rigid-body: no flex, no aero beyond lift applied at the segment centres, ideal bolts and jaws, assumed cord stiffness, assumed bush friction. The full list, with what is assumed, is in section 9 of `cephalo0-rev5.md`.

The CAD suite has one OPEN line (A coupler lug slot breaks the 1.2 mm skin rule by 66 mm3 at the hinge-end rim). It is in `rev5_checks_out.txt` as `OPEN`, and in the note as the first item of the unproven list.
