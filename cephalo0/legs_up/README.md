# Cephalo-0 legs up: study folder

Question: can the four arms leave the shell going UP and arch over to the floor, instead of swinging DOWN 134.5 deg (A) and 156 deg (B)?  Answer in `cephalo0-legs-up.md` (outcome first): no, because the knuckles curl toward the body.

Geometry of record: rev 6.1 in `../rev6` (read only).  Everything here is written inside this folder.  Needs `manifold3d`, `numpy`, `matplotlib`, `mujoco` (same as rev 6).  Set `PYTHONDONTWRITEBYTECODE=1` so that nothing is written into `../rev6`.

## Run commands (from this folder)

| Command | What | Time |
|---|---|---|
| `./run_all.sh` | everything below in order | about 6 min |
| `python3 s1_geometry.py` | step 1: sign of the curl, sweeps of root swing x curl, floor roots, stance, relief overlap, path against the real rev 6.1 body solids -> `results/s1_geometry.json` | 45 s |
| `python3 s1b_extra.py` | up-bend family, B reverse bend needed, leg-root-height table -> `results/s1b_extra.json` | 40 s |
| `python3 s2_loads.py` | step 2: static joint torques of the posed CAD axes, crank holding torque from the linkage of record -> `results/s2_loads.json` (needs s1) | 20 s |
| `REV6_DETENT="A:2:0.30:0.3:3,B:0:0.60:0.3:3,B:1:0.30:0.3:3,A:3:0.05:0.3:3,B:2:0.05:0.3:3" python3 s3_swing_sweep.py 1.0,0.9,0.8` and `... 0.6,0.4` | step 3: MuJoCo, servo goals at a fraction of today's swing (rev 6.1 plant, original files imported read only) -> `results/s3_swing_sweep_*.json` | 15 s per fraction, 2 jobs |
| `python3 figs.py [1..5]` | figures -> `figures/` | 1 min |

## Files

| File | What |
|---|---|
| `cephalo0-legs-up.md` | the note |
| `legs_lib.py` | helpers: poses about the real pin axes, centreline, metrics, stance, root solver |
| `s1_geometry.py`, `s1b_extra.py`, `s2_loads.py`, `s3_swing_sweep.py`, `figs.py`, `run_all.sh` | scripts |
| `results/*.json`, `results/*.log` | numbers behind every table |
| `figures/fig1..fig5*.png` | figures (fig2 and fig3 are the frame sequences on the CAD) |
| `sim/` | MuJoCo run logs (and MuJOCO_LOG.TXT) |
