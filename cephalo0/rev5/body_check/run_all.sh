#!/bin/bash
# Cephalo-0 body: rebuild everything in order.  Total about 2 minutes.  Run from any folder.
set -e
cd "$(dirname "$0")"
python3 body_design.py          # CAD solids -> stl/*.stl, out/parts_list.csv, out/parts_table.json
python3 body_mass_loop.py       # real masses and motors -> out/body_mass_loop.json (ballast, kQ, speeds)
python3 body_mjcf.py            # mjcf/cephalo0_body.xml, _fixed.xml, contact meshes
python3 body_calcs.py           # park chain, bearings, slip rings, wiring, thermal -> out/calcs.json
python3 body_checks.py          # fits, collisions, pockets, mass/CG, arm interface -> out/checks_out.txt
python3 mjcf/smoke_test.py      # MJCF compiles, DOFs, mass and CG
python3 body_physics.py         # T0..T3 MuJoCo tests -> out/physics_out.txt, figs/physics_*.png
python3 body_figs.py            # section figures -> figs/
python3 body_spec.py            # body_spec.json (interface file)
