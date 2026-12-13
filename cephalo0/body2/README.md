# Cephalo-0 body2 (version 2, folder `body2/`)

Read `cephalo0-body2.md` first. It is the main note. `changes_since_v1.md` says what changed from `../body`. This file only says how to run things.

Needs: Python 3, `numpy`, `scipy`, `trimesh`, `manifold3d`, `matplotlib`, `mujoco` (4.1.0 was used). Reads (never edits) `../rev5/` (arm CAD of record: `stl/parts`, `arms_actuators.json`, `cephalo0_joints.json`, `mjcf_gen.py`, `parts_spec.json`, `loads.json`), `../cephalo0_joints.py`, `../electronics/design/` (power design numbers, copied into `body_params.py` with tags).

## Run

```bash
cd /home/user/cephalo-1/cephalo0/body2
./run_all.sh                    # everything below, in order, about 2 minutes; prints the last line of every step
```

or one step at a time, in this order:

```bash
python3 body_design.py          # CAD: 248 parts and lumps -> stl/*.stl, out/parts_list.csv, out/parts_table.json
python3 body_mass_loop.py       # real masses, ESC loss, 8S pack with 40 mohm -> out/body_mass_loop.json, out/body_mass_loop_out.txt
python3 body_mjcf.py            # body MJCF (arm lumps welded) -> mjcf/cephalo0_body.xml, _fixed.xml
python3 body_calcs.py           # park chain, bearings, slip rings, wiring, thermal, lock load path, mast slots, retention, CG trim, avionics room -> out/calcs_out.txt, out/calcs.json
python3 body_checks.py          # PASS / FAIL lines: fits, collisions, sweeps, pockets, mass and CG, ARMS-IF -> out/checks_out.txt, out/checks.json
python3 mjcf/smoke_test.py      # body MJCF: 16 checks
python3 body_physics.py         # MuJoCo T0 to T4 -> out/physics_out.txt, out/physics.json, figs/physics_*.png   (about 1 minute)
python3 robot_mjcf.py           # assembled robot -> mjcf/cephalo0_robot.xml, mjcf/ROBOT_NAMES.md, mjcf/robot_cad_list.json, mjcf/arm_meshes/
python3 mjcf/robot_smoke_test.py  # assembled robot at rest in ball mode on a floor: loads, stable, flush, mass and CG equal the CAD list
python3 body_figs.py            # figs/section_y0.png, section_x_diag.png, sections_z.png, sweep_zones.png, lock_sections.png, upper_body_plans.png
python3 body_spec.py            # body_spec.json (INTERFACE FILE, version 2)
```

Expected: `body_checks.py` 60 PASS 0 FAIL for the body and 8 PASS 2 FAIL for the `ARMS-IF` lines (the 2 FAIL lines are findings for the arm engineer: retracted bolt tails L2 and L1 poke through the skin). `body_physics.py` 27 PASS 0 FAIL. `mjcf/robot_smoke_test.py` all PASS.

## Files

| File | What |
|---|---|
| `cephalo0-body2.md` | main note: outcome, rev 5 adoption, power findings, closed items, mass loop, MuJoCo v2, decisions, ranked unproven list |
| `changes_since_v1.md` | what changed from v1, with numbers |
| `body_spec.json` | INTERFACE FILE version 2: mass table (every part and arm lump with provenance and inertia), rotors, motor, pack, steering, park, sweep zones, slip rings, rev 5 interface findings, power block, lock load path, bearings, thermal, avionics, MJCF names |
| `body_params.py` | every constant with its provenance tag |
| `arm_masses.py` | the rev 5 arms as lumps (mass, centre, inertia tensor) in ball and propeller mode |
| `body_housings.py` | lock cam housings, bushes, doublers, A drive, B cross torque tube, bolt skin margin |
| `tube_search.py` | search for a free path for the B cross torque tube (-> out/tube_search.json) |
| `body_design.py` | the CAD: all solids (manifold3d), mass properties, STL export |
| `body_checks.py` | the check script (PASS / FAIL / INFO lines) |
| `body_mass_loop.py` | mass loop with real motor, ESC loss, pack and CAD masses |
| `body_calcs.py` | hand calculations |
| `body_mjcf.py` | body MuJoCo model from the CAD (`arms="lumps"` or `"none"`) |
| `body_physics.py` | MuJoCo tests T0 to T4 |
| `robot_mjcf.py` | the assembled robot: body + four rev 5 arm models |
| `body_figs.py`, `figs/` | section figures and test plots |
| `body_spec.py` | writes `body_spec.json` |
| `mjcf/` | `cephalo0_body.xml`, `cephalo0_body_fixed.xml`, `cephalo0_robot.xml`, `ROBOT_NAMES.md`, `robot_cad_list.json`, `smoke_test.py`, `robot_smoke_test.py`, `arm_meshes/`, `contact/` |
| `stl/` | one STL per drawn part (169), in mm |
| `out/` | `parts_list.csv`, `parts_table.json`, `checks_out.txt`, `calcs_out.txt`, `body_mass_loop_out.txt`, `physics_out.txt`, `robot_smoke_out.txt` and the JSON files |

## Using the assembled robot

```python
import mujoco
m = mujoco.MjModel.from_xml_path("mjcf/cephalo0_robot.xml")   # SI units, rad; free body F at z = 0.150 m on a floor
d = mujoco.MjData(m)
# body: motorA, motorB (duty -1..1), servoX, servoY (rad), pullA, pullB
# arm k: a{k}_winch_motor (V), a{k}_crank_motor (V, arms 0 and 2), a{k}_bolt_*_act (m, 0 = locked)
# all arm joints are at q = 0 = stowed ball pose; names and meaning in mjcf/ROBOT_NAMES.md
```

Aero torque is not in the MJCF: apply it from outside (see `body_spec.json`, section `mjcf`).

## Rules this folder follows

- No joint is posed by script. Joints move only from actuator commands and loads.
- Electronics are real parts (boxes with mass) and firmware-like code in the tests.
- Every number has a tag. The assumed ones are listed in `body_params.py`.
