# Cephalo-0 arm drives, locks and MuJoCo proof (folder `arms/`)

Read `cephalo0-arms.md` first. It is the main note. This file only says how to run things.

Needs: Python 3, `numpy`, `trimesh`, `manifold3d`, `matplotlib`, `mujoco` (4.1.0 was used). Reads (never edits) `../cephalo0_joints.py` and `../../cephalo3`.

Run from this folder, in this order. Each step takes under a minute. The full MuJoCo run takes about 30 s.

```bash
cd /home/user/cephalo-1/cephalo0/arms
python3 arms_cad.py            # cord channels cut into segment copies, wall checks, stl/arm_*_cord.stl, cord_paths.json, cad_out.txt
python3 arms_loads.py          # load cases (stance, stand-up, propeller, spin), pocket layout -> loads.json, loads_out.txt
python3 arms_tendon_check.py   # cord length vs angle: MuJoCo tendon vs hand calc -> tendon_check.json
python3 arms_deliver.py        # actuators.json, parts_list.csv, parts_spec.json, stl/parts/*.stl (run BEFORE mjcf/gen.py)
python3 mjcf/gen.py            # writes mjcf/arm_{A,B}_{prop,leg,leg_stance,tendon_check}.xml and meshes (uses parts_spec.json)
python3 mjcf/smoke_test.py     # each MJCF loads and steps
python3 arms_sim.py all        # demos 1 to 5 -> sim_results.json, sim_traces/*.npz   (or: cycle | leg | stance | sens)
python3 arms_figs.py           # figures/fig1..fig4
python3 arms_checks.py         # PASS / FAIL lines -> arms_checks_out.txt, arms_checks.json
```

Expected result of `arms_checks.py`: `MODEL checks: 34/34 pass`. `DESIGN verdicts: 23/29 pass, 6 FAIL`. The 6 FAIL lines are design findings, not script errors. They are listed in section 1 of the note.

## Files

| File | What |
|---|---|
| `cephalo0-arms.md` | main note |
| `actuators.json` | INTERFACE FILE: 12 actuator instances (servo model, motor constants, mount, command and sense signals, loads) for the electronics engineer |
| `parts_list.csv` | 74 rows: part, material, count, mass |
| `parts_spec.json` | oriented pocket part solids (servo boxes, crank, coupler, bolts) for the body engineer, with zone and overlap check |
| `mjcf/` | MuJoCo models, `gen.py`, `smoke_test.py`, `meshes/` |
| `stl/` | segment copies with cord channels, `stl/parts/` pocket parts |
| `figures/` | four figures: propeller cycle, pin loads (sim vs hand), stance and stand-up, linkage |
| `arms_common.py` | shared set-up: CAD segments, masses, servo table, pocket zone |
| `arms_cad.py`, `arms_loads.py`, `arms_linkage.py`, `mjcf_gen.py`, `arms_tendon_check.py`, `arms_sim.py`, `arms_figs.py`, `arms_deliver.py`, `arms_checks.py` | the pipeline above |
| `loads.json`, `cord_paths.json`, `tendon_check.json`, `sim_results.json`, `sim_traces/` | numbers behind the note |

## Rules this folder follows

- Joints in MuJoCo move only from actuator commands (winch, crank servo, lock servo) and from spin, gravity and contact. No script poses a joint, except the `tendon_check` model, which is a pure cross-check of cord length.
- Tags in the note: [CAD], [calc], [repo], [assumed], [recall], [sim]. [datasheet] and [web] are not used: no datasheet was read and no web page was fetched.
- Nothing outside this folder was edited.
