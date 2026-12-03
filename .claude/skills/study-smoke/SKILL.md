---
name: study-smoke
description: Quick smoke test of the cephalo-1 joint-study pipeline (run_study.py --limit 20, rank.py, cheap check scripts) after checking for path regressions. Use before a full study or after touching joint-study/sim.
---
# study-smoke

`python3 tools/study_run.py smoke [--limit 20] [--workers 2]` (about 30 s).

Checks dependencies and path regressions (WARN if a `joint-study/sim` script hard-codes `/mnt/project-files` or writes a cwd-relative `results`; all scripts now resolve `joint-study/results` through `sim/paths.py`, overridable with `JOINT_STUDY_RESULTS`), runs `run_study.py --limit N` with `--out` in the scratch dir (never touches committed files), then checks the CSV (rows, columns, key columns). Needs `numba`, `scipy`, `pandas`, `mujoco` (`/setup-env`).
