# Cephalo-0 body3 (version 3, folder `body3/`)

Read `cephalo0-body3.md` first. It is the main note: what changed from body2 and why, numbers with provenance, figures, failed checks, ranked open problems. `changes_for_others.md` says what electronics, firmware, physics and the arm engineer must change. This file only says how to run things.

Needs: Python 3, `numpy`, `scipy`, `trimesh`, `manifold3d`, `matplotlib`, `mujoco` (4.1.0 was used). Reads (never edits) `../rev6/` (arm CAD of record, rev 6.1: `stl`, `arms_actuators.json`, `pose_table.json`, `phys6/arm_gen.py`, `mjcf/INTERFACE.md`), `../electronics/design2/` (`pinmap_v2.json`, `sizing.json`, `sims/s_thermal.py`, `cephalo0-power2.md`), `../flight/`, `../cosim/` and `../physics/` (read only). Nothing outside `body3/` is written. The rev 6 cutters and pockets are cached in `cache/` on the first run (a few minutes).

## Run

```bash
cd /home/user/cephalo-1/cephalo0/body3
./run_all.sh                    # everything below, in order; prints the last line of every step
```

or one step at a time, in this order:

```bash
python3 body_design.py          # CAD: 284 parts and lumps (206 drawn) -> stl/*.stl, out/parts_list.csv, out/parts_table.json
python3 body_mass_loop.py       # real masses, 16 deg incidence, ESC loss, 8S pack with 40 mohm -> out/body_mass_loop.json, out/body_mass_loop_out.txt
python3 body_mjcf.py            # body MJCF with the new park -> mjcf/cephalo0_body.xml, _fixed.xml, mjcf/contact/
python3 pose_sense.py           # pose_sense.json (from ../rev6/pose_table.json)
python3 body_calcs.py           # park chain, pin loads, servo, bearings, slip rings, wiring, thermal, ESC box, lock path, pose -> out/calcs_out.txt, out/calcs.json
python3 body_checks.py          # PASS / FAIL lines -> out/checks_out.txt, out/checks.json
python3 mjcf/smoke_test.py      # body MJCF: 16 checks
python3 body_physics.py         # MuJoCo T0 to T4 -> out/physics_out.txt, out/physics.json, figs/physics_*.png   (about 1 minute)
python3 robot_mjcf.py           # assembled robot (rev 6.1 arms) -> mjcf/cephalo0_robot.xml, mjcf/ROBOT_NAMES.md, mjcf/robot_cad_list.json
python3 mjcf/robot_smoke_test.py  # assembled robot at rest in ball mode on a floor
python3 park_spec.py            # park_spec.json
python3 body_spec.py            # body_spec.json (INTERFACE FILE, version 3)
python3 body_figs.py            # figs/*.png
```

Expected results (2026-12-06):
- `body_checks.py`: 61 PASS, 1 FAIL for the body (the FAIL is the generic pocket envelope; the real-pocket check next to it PASSES), 10 PASS 0 FAIL for ARMS-IF.
- `mjcf/smoke_test.py`: 16 PASS 0 FAIL.
- `body_physics.py`: 27 PASS 0 FAIL.
- `mjcf/robot_smoke_test.py`: 22 PASS 4 FAIL. Three FAIL lines are the rev 6.1 A exit hinge settling (the same number appears in `../rev6/mjcf/cephalo0_phys.xml`); one is the X' stage slide drift 0.1135 mm against 0.1 mm. See `cephalo0-body3.md` section 8. The criteria were not loosened.

## Files

| File | What |
|---|---|
| `cephalo0-body3.md` | main note |
| `changes_for_others.md` | what electronics, firmware, physics and the arm engineer must change |
| `body_spec.json` | INTERFACE FILE version 3: mass table (every part and arm lump with provenance and inertia), rotors, motor, pack, steering, park, sweep zones, slip rings, rev 6.1 interface findings, power, locks, pose sensing, thermal, MJCF names |
| `park_spec.json` | the park mechanism: pins, bush, strokes, servos, alignment budget, sequence, coast catch, loads, telemetry field, simulation limits |
| `pose_sense.json` | pose sensing: Hall bolt-in switches (places, wires, pins), logic of every pose bit, servo windows from the pose table, risks, open items |
| `body_params.py` | every constant with its provenance tag |
| `park_parts.py` | park solids: pin, bush, bracket, servo, horn, lug (B park and the two seam units) |
| `park_mjcf.py` | park contact meshes and geoms for the MJCF |
| `arm_masses.py` | the rev 6.1 arms as lumps (mass, centre, inertia tensor) in ball and propeller mode |
| `body_housings.py` | lock cam housings, bushes, doublers, CFRP straps, A drive, B cross torque tube, bolt skin margin |
| `rev6_cache.py` | cache of rev 6 cutters and swing pockets (`cache/`) |
| `tube_search.py` | free path for the B cross torque tube (used by `body_checks.py`) |
| `body_design.py` | the CAD: all solids (manifold3d), pocket cuts, trims, mass properties, STL export |
| `body_checks.py` | the check script (PASS / FAIL / INFO lines) |
| `body_mass_loop.py` | mass loop with real motor, ESC loss, pack and CAD masses |
| `body_calcs.py` | hand calculations (sections 1 to 18) |
| `body_mjcf.py` | body MuJoCo model from the CAD |
| `body_physics.py` | MuJoCo tests T0 to T4 |
| `robot_mjcf.py` | the assembled robot: body + four rev 6.1 arm models |
| `pose_sense.py` | writes `pose_sense.json` |
| `park_spec.py`, `body_spec.py` | write `park_spec.json`, `body_spec.json` |
| `body_figs.py`, `figs/` | section figures (park pin, ESC box, pose sensors, lock sections, plans) and test plots |
| `mjcf/` | `cephalo0_body.xml`, `cephalo0_body_fixed.xml`, `cephalo0_robot.xml`, `ROBOT_NAMES.md`, `robot_cad_list.json`, `smoke_test.py`, `robot_smoke_test.py`, `arm_meshes/`, `contact/` |
| `stl/` | one STL per drawn part (206), in mm |
| `out/` | `parts_list.csv`, `parts_table.json`, `checks_out.txt`, `calcs_out.txt`, `body_mass_loop_out.txt`, `physics_out.txt`, `robot_smoke_out.txt`, `probe.py` (occupancy probe used for the layering finding) and the JSON files |

## Using the assembled robot

```python
import mujoco
m = mujoco.MjModel.from_xml_path("mjcf/cephalo0_robot.xml")   # SI units, rad; free body F at z = 0.150 m on a floor
d = mujoco.MjData(m)
# body: motorA, motorB (duty -1..1), servoX, servoY (rad)
# park: pullB (B pin on the fixed body, joint slideLB), pullA (the two A seam pins on rotor B, joint slideLA): -1 engage, +1 retract, about -0.25 pressed 5 N
# arm k: a{k}_winch_motor (V), a{k}_crank_motor (V, arms 0 and 2), a{k}_bolt_*_act (m, 0 = locked)
# all arm joints are at q = 0 = stowed ball pose; names and meaning in mjcf/ROBOT_NAMES.md
```

Aero torque is not in the MJCF: apply it from outside (see `body_spec.json`, section `mjcf`). The bistable detent of the park pins is not modelled.

## Rules this folder follows

- No joint is posed by script. Joints move only from actuator commands and loads.
- Electronics are real parts (boxes with mass) and firmware-like code in the tests.
- Every number has a tag. The assumed ones are listed in `body_params.py`.
- A check that fails is reported as a FAIL with its cause. A changed criterion is labelled where it is changed.
