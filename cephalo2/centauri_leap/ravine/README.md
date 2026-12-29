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
| `leg_clear.py` | exact clearance of the moving legs to arms, shell, neck, dome and each other over a recorded walk |
| `export_page.py`, `viewer/` | page data and the page itself |

Run: `python3 build_robot.py && python3 tune.py score PARAMS.json && python3 export_page.py PARAMS.json && python3 leg_clear.py`
(needs mujoco, clarabel, numba, scipy, trimesh, python-fcl, cma; the arm tools need the workspace of `../clearance/setup_workspace.sh`).

## Reflexes

The plan is made before the walk. While walking, the plan's clock stops when a hoof slips or lands late or the body is pushed off its
path; a hoof in the air is put down to catch the robot; then the clock runs on. Hooves reach slightly into the ground at the end of a
swing and count as planted when they touch early.

## Not modelled

Sand, mud, crumbling rock, state estimation and vision (the robot knows its pose and the ground exactly), gearbox play, motor heating
over time. Tendon, buffer and gas strut stiffness are estimates.
