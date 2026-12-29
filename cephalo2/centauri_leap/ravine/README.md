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
middle of the planted hooves (or a leg runs out of reach) and changes the strides around them. The hind flex joint is held to 134
degrees, because past that the links meet the shell.

The map it plans on may be wrong. While walking (`walker.py`, `P0` lists every setting):

- hooves keep reaching down until they touch (`seek`), and a hoof that touches early is planted there (`feel`)
- the body's height and pitch follow the ground the hooves find (`gz`, `tip`), and the balance point stays inside the real hooves (`poise`)
- a hoof that bumps something lifts over it (`stumble`), and what it touched is added to the map before the next plan (`memo`)
- after a slide, a shove or a missed step it stops on four hooves and plans the rest again from its real posture (`ease`, `hang`). It
  only stops if the body can still be stopped over the hooves on the ground (`brake`); past the middle of a step it finishes the step (`finish`)
- the planner sees the map through a median filter (`median`) and never puts a hind hoof on the front hoof of the same side

`firm` (stiffer hold for a hoof that just bounced) was tried and left off: as safe, but rougher.

## Results (Dec 28 to 29, 2026), settings in `walk.json`

| | First walk | Now |
|---|---|---|
| The ravine on the page (seed 3) | falls at 1.7 m | 8 m in 67 s, nothing but legs touches rock |
| Whole ravines, exact map, seeds 100 to 123 (`robust.py`) | 1 of 24 | 24 of 24 |
| Same, seeds 124 to 147, never used for tuning | not run | 24 of 24 |
| Map wrong by 10 mm (height, and shifted sideways), seeds 100 to 123 | not run | 23 of 24 |
| Map wrong by 10 mm, seeds 124 to 147 | not run | 23 of 24 |
| Map wrong by 10 mm and an 8 N s shove every 8 s, seeds 124 to 135 | not run | 12 of 12 |
| Average speed | 6.7 cm/s | 11.9 cm/s |
| Rubble / ledge up / drop, 3 of 3 layouts (`limits.py`) | 65 / 100 / 140 mm | 100 / 120 / 160 mm |
| Hole width / roof height | 550 / 720 mm | 535 / 710 mm |

Random ravines have a grip of 0.55 to 0.8 and a robot 3 % lighter to 5 % heavier than the controller believes. The falls on seeds 100 to
123 were studied to write the last reflexes, so 124 to 147 is the fair number. Both wrong-map falls (105 and 128) came at or just after
the big drop. In 2 of the 48 wrong-map runs a tucked arm or hand brushed the rock.

On the page's walk: peak motor torque 100 % of its limit for a moment (pivot), average heating at most 87 % of rated, battery 18 A peak.
Moving legs clear the shell by at least 5 mm and the arms by 13 mm, the arms clear the roof by 19 mm. `limits.json` and
`limits_first_walk.json` hold every limit run.

## Not modelled

Sand, mud, crumbling rock, state estimation and vision (the robot knows its pose exactly, and is handed a map), gearbox play, motor heating
over time, and the seconds a new plan takes to compute. Tendon, buffer and gas strut stiffness are estimates.
