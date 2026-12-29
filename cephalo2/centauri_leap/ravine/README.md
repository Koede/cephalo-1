# Centauri-1 walking a Utah ravine

A physics test of the whole robot walking 8 m of slot-canyon ground: a rubble field, two ledges up, a tight hole, a crawl-through,
a drop into slickrock with potholes, a bigger drop, and loose stones. Shown on the Centauri-1 page (Ravine tab).

The robot is Hippos-1 with the rev D legs, the v4.1 shell and Cephalo-2 docked, 45.6 kg, with all eight arms tucked. Every joint is a
motor that is in the CAD, held to its real peak torque and its torque-speed line; hoof pads and tendons are passive.

| File | What it does |
|---|---|
| `build_robot.py` | MuJoCo model of the robot from the rev D CAD (bodies, masses, joints, tendons, gas struts, carpus locks) |
| `course.py` | the ravine as convex rocks: exact collision, exact height map for the planner, same solids on the page |
| `walker.py` | planner (footholds, centre-of-mass path, body height and pitch), 500 Hz controller, reflexes, load monitor |
| `core.py` | the compiled controller step |
| `tune.py` | CMA-ES tuning over short stretches, and `score` for the full eight-section suite |
| `arm_tuck.py`, `body_export.py` | tucked arm pose, its exact mesh check, body collision solids and page meshes |
| `limits.py`, `robust.py` | how far each obstacle can go; the whole ravine on unseen ground |
| `leg_clear.py` | exact clearance of the moving legs to arms, shell, neck, dome and each other over a recorded walk |
| `export_page.py`, `viewer/` | page data and the page itself |

Run: `python3 build_robot.py && python3 tune.py score PARAMS.json && python3 export_page.py PARAMS.json && python3 leg_clear.py`
(needs mujoco, clarabel, numba, scipy, trimesh, python-fcl, cma; the arm tools need the workspace of `../clearance/setup_workspace.sh`).

## How it copes

The planner solves footholds, balance and body height for the whole walk, then looks for places where the balance point leaves the safe
middle of the planted hooves (or a leg runs out of reach) and changes the strides around them. While walking, the plan's clock stops
when a loaded hoof slides, a hoof lands late or the body is pushed off its path. With all four hooves loaded it then plans the rest of
the walk again from where it really stands. The hind flex joint is held to 134 degrees, because past that the links meet the shell.

## Results (Dec 28 to 29, 2026)

| | First walk | Now |
|---|---|---|
| The ravine on the page (seed 3) | falls at 1.7 m | 8 m in 70 s, nothing but legs touches rock |
| 24 unseen ravines, grip 0.55 to 0.8, weight -3 to +5 % (`robust.py`) | 1 gets through | 23 get through |
| Average speed | 6.7 cm/s | 11.5 cm/s |
| Rubble / ledge up / drop, 3 of 3 layouts (`limits.py`) | 65 / 100 / 140 mm | 85 / 120 / 140 mm |
| Hole width / roof height | 550 / 720 mm | 550 / 710 mm |

Peak motor torque 98 % of its limit (pivot), average heating at most 84 % of rated, battery 17 A peak. Moving legs clear the shell by at
least 5 mm and the arms by 13 mm. `limits.json` and `limits_first_walk.json` hold every limit run.

## Not modelled

Sand, mud, crumbling rock, state estimation and vision (the robot knows its pose and the ground exactly), gearbox play, motor heating
over time, and the seconds a new plan takes to compute. Tendon, buffer and gas strut stiffness are estimates.
