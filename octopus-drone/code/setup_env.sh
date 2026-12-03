#!/usr/bin/env bash
# Octopus Drone (Cephalo-1) workspace setup. Run once at the start of every session:
#   bash setup_env.sh
set -e
pip install --break-system-packages -q numpy scipy numba trimesh manifold3d shapely pillow mujoco cma matplotlib
command -v ffmpeg >/dev/null || echo "WARNING: ffmpeg missing"
python3 - <<'PY'
import numpy, scipy, numba, trimesh, manifold3d, shapely, PIL, mujoco
print("env ok: numpy", numpy.__version__, "| scipy", scipy.__version__, "| numba", numba.__version__,
      "| trimesh", trimesh.__version__, "| pillow", PIL.__version__, "| mujoco", mujoco.__version__)
PY
# The overload monitor (monitor4.py) is always on: cephalo4.py switches it on for every robot sim; the report lands in
# monitor_out/. Scripts that bring their own cephalo4 copy (hop_core): python3 monitor4.py run <script.py> [args].
[ -f monitor4.py ] && echo "overload monitor: on (monitor4.py)" || echo "WARNING: monitor4.py missing - restore it from the project"
