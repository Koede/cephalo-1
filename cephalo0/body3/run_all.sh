#!/bin/bash
# Cephalo-0 body3 (version 3): rebuild everything in order.  Run from any folder.  Every step prints PASS / FAIL lines or numbers; outputs go to out/, figs/, mjcf/.
# The first run builds cache/ (rev 6 cutters and pockets, a few minutes); later runs reuse it.  Needs python3 with numpy, trimesh, manifold3d, mujoco, matplotlib.
set -e
cd "$(dirname "$0")"
mkdir -p out figs mjcf stl cache
python3 body_design.py          > out/design_out.txt          # CAD solids -> stl/*.stl, out/parts_list.csv, out/parts_table.json (rev 6 cutters, housings, ESC boxes, park hardware, sensor board)
python3 body_mass_loop.py       > out/body_mass_loop_stdout.txt   # real masses, pitch 16, ESC losses, 8S pack 40 mohm -> out/body_mass_loop.json
python3 body_mjcf.py            > out/body_mjcf_out.txt       # mjcf/cephalo0_body.xml, _fixed.xml, contact meshes (new park)
python3 pose_sense.py           > out/pose_sense_out.txt      # pose_sense.json from rev6/pose_table.json
python3 body_calcs.py           > out/calcs_out.txt           # park chain, pin loads, servo, bearings, slip rings, wiring, thermal, lock load path, ESC box, strap, pose
set +e
python3 body_checks.py          > out/checks_out.txt; tail -1 out/checks_out.txt     # fits, collisions, sweeps, pockets (1 FAIL expected: generic pocket envelope, see cephalo0-body3.md), ARMS-IF
python3 mjcf/smoke_test.py      > out/smoke_out.txt;  tail -1 out/smoke_out.txt      # body MJCF compiles, DOFs, mass and CG
python3 body_physics.py         > out/physics_out.txt; tail -1 out/physics_out.txt   # T0..T4 MuJoCo tests (about 1 to 2 minutes)
python3 robot_mjcf.py           > out/robot_mjcf_out.txt; tail -3 out/robot_mjcf_out.txt   # assembled robot: body + 4 rev 6.1 arms -> mjcf/cephalo0_robot.xml, mjcf/ROBOT_NAMES.md
python3 mjcf/robot_smoke_test.py > out/robot_smoke_out.txt; tail -1 out/robot_smoke_out.txt   # 4 FAIL expected: see cephalo0-body3.md section 7
set -e
python3 park_spec.py            # park_spec.json
python3 body_spec.py            # body_spec.json (INTERFACE FILE, version 3)
python3 body_figs.py            # figs/: section_y0, section_x_diag, sections_z, sweep_zones, lock_sections, upper_body_plans, park_pin, esc_box, pose_sensors
