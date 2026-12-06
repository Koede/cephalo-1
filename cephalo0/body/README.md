# Cephalo-0 body (folder `body/`)

Read `cephalo0-body.md` first. It is the main note. This file only says how to run things.

Needs: Python 3, `numpy`, `scipy`, `trimesh`, `manifold3d`, `matplotlib`, `mujoco` (4.1.0 was used). Imports (never edits) `../cephalo0_joints.py`, `../cephalo0_joints.json`, `../../cephalo3/cephalo3_mockup.py`, `../flight/*.py`, and reads `../arms/stl/parts/*.stl` and `../arms/actuators.json`. Writes only inside this folder.

## Run

```bash
cd /home/user/cephalo-1/cephalo0/body
./run_all.sh                    # everything below, in order, about 70 s
```

or one step at a time, in this order:

```bash
python3 body_design.py          # builds the 98 solids + 8 lumped masses: stl/*.stl, out/parts_list.csv, out/parts_table.json   (a few s)
python3 body_mass_loop.py       # real motors, 8S pack, CAD masses -> out/body_mass_loop.json, out/body_mass_loop_out.txt   (a few s)
python3 body_mjcf.py            # mjcf/cephalo0_body.xml, cephalo0_body_fixed.xml, mjcf/contact/*.stl   (a few s)
python3 body_calcs.py           # park tolerance chain, bearings, slip rings, wiring fill, thermal -> out/calcs.json, out/calcs_out.txt
python3 body_checks.py          # PASS / FAIL lines: fits, collisions, sweeps, pockets, mass and CG, arm interface -> out/checks_out.txt, out/checks.json   (about 2 s)
python3 mjcf/smoke_test.py      # the MJCF compiles, 14 DOF, no mocap, mass and CG equal the CAD list, locks hold   (1 s)
python3 body_physics.py         # MuJoCo tests T0 to T3 -> out/physics_out.txt, out/physics.json, figs/physics_*.png   (about 40 s)
python3 body_figs.py            # sections of the sphere -> figs/section_y0.png, section_x_diag.png, sections_z.png, sweep_zones.png
python3 body_spec.py            # body_spec.json (INTERFACE FILE)
```

Expected: `body_checks.py` 53 PASS 0 FAIL for the body, and 2 PASS 2 FAIL for the `ARMS-IF` lines. Those 2 FAIL lines are findings for the arm engineer (their A servos and B lock servo sweep through body parts), not script errors. `smoke_test.py` 16 PASS. `body_physics.py` 24 PASS.

## Files

| File | What |
|---|---|
| `cephalo0-body.md` | main note: outcome, drive, park, steering, slip rings, mass table, MuJoCo tests, decisions, unproven list |
| `body_spec.json` | INTERFACE FILE: mass table with provenance and inertia, rotor kQ and speeds, motor and pack constants, lock and stage geometry, sweep zones, slip ring plan, MJCF names |
| `body_params.py` | every constant with its provenance tag |
| `body_design.py` | the CAD: all solids (manifold3d), mass properties, STL export |
| `body_checks.py` | the check script (PASS / FAIL lines) |
| `body_mass_loop.py` | copy of `flight/mass_loop.py` with real motor, pack and CAD masses |
| `body_mjcf.py` | writes the MuJoCo fragment from the CAD |
| `body_physics.py` | MuJoCo tests: spin-up against aero torque and reaction on the free body, steering, park lock |
| `body_calcs.py` | hand calculations |
| `body_figs.py`, `figs/` | section figures and test plots |
| `body_spec.py` | writes `body_spec.json` |
| `mjcf/` | `cephalo0_body.xml` (free), `cephalo0_body_fixed.xml` (welded), `cephalo0_body_noballast.xml`, `contact/` convex contact meshes, `smoke_test.py` |
| `stl/` | one STL per drawn part (98), in mm |
| `out/` | `parts_list.csv`, `parts_table.json`, `checks_out.txt`, `checks.json`, `body_mass_loop_out.txt`, `body_mass_loop.json`, `calcs_out.txt`, `calcs.json`, `physics_out.txt`, `physics.json` |

## Using the MJCF

```python
import mujoco
m = mujoco.MjModel.from_xml_path("mjcf/cephalo0_body.xml")   # SI units, free body F
d = mujoco.MjData(m)
# actuators: motorA, motorB (duty -1..1), servoX, servoY (rad), pullA, pullB (1 = pull the lock pin back)
# apply the air torque from outside: d.xfrc_applied[body_id, 5] = -kQ * w_abs * abs(w_abs)   (see body_spec.json, mjcf.aero)
```

## Rules this folder follows

- Joints move only from actuator commands, spin and contact. No script poses a joint.
- Tags in the note: [CAD], [calc], [repo], [web] (search-result text only), [recall], [assumed], [sim]. No datasheet was read.
- Nothing outside this folder was edited.
