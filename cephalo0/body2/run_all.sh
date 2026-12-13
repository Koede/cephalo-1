#!/bin/bash
# Cephalo-0 body2 (version 2): rebuild everything in order.  About 3 minutes.  Run from any folder.  Every step prints PASS / FAIL lines or numbers; outputs go to out/ and figs/.
set -e
cd "$(dirname "$0")"
mkdir -p out figs mjcf stl
python3 body_design.py          > out/design_out.txt          # CAD solids -> stl/*.stl, out/parts_list.csv, out/parts_table.json   (rev 5 cutters, housings, lumps)
python3 body_mass_loop.py       > out/body_mass_loop_stdout.txt   # real masses, ESC losses, 8S pack 40 mohm -> out/body_mass_loop.json, out/body_mass_loop_out.txt
python3 body_mjcf.py            > out/body_mjcf_out.txt       # mjcf/cephalo0_body.xml, _fixed.xml (arm lumps welded, propeller pose), contact meshes
python3 body_calcs.py           > out/calcs_out.txt           # park chain, bearings, slip rings, wiring, thermal, lock load path, mast slots, retention, avionics room
set +e
python3 body_checks.py          > out/checks_out.txt; tail -1 out/checks_out.txt     # fits, collisions, sweeps, pockets, ARMS-IF (2 FAIL are findings for the arm engineer)
python3 mjcf/smoke_test.py      > out/smoke_out.txt;  tail -1 out/smoke_out.txt      # body MJCF compiles, DOFs, mass and CG
python3 body_physics.py         > out/physics_out.txt; tail -1 out/physics_out.txt   # T0..T4 MuJoCo tests (about 1 minute)
python3 robot_mjcf.py           > out/robot_mjcf_out.txt; tail -3 out/robot_mjcf_out.txt   # assembled robot: body + 4 real rev 5 arms -> mjcf/cephalo0_robot.xml
python3 mjcf/robot_smoke_test.py > out/robot_smoke_out.txt; tail -1 out/robot_smoke_out.txt
set -e
python3 body_figs.py            # figs/section_y0.png, section_x_diag.png, sections_z.png, sweep_zones.png, lock_sections.png, upper_body_plans.png
python3 body_spec.py            # body_spec.json (INTERFACE FILE, version 2)
