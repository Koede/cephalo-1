# Centauri-1 agility on the rev B legs: bounding leaps, turns, show course (2026-11-19, leaps reworked same day)

Forest: "make a rodeo / horse show obstacle course and optimize running patterns and save the angles etc based on best paths and timing" and "i want to see how high it can jump, how far it can leap, how tight it can turn / turn around".

Code: `claude/code/hippos/legs_v3b/agility.py` (needs the rev B files beside it). Outputs: `agility.json` (numbers), `agility_course.csv` (60 Hz joint table of the course: sideways swing, twist, pivot, flex, hoof pitch and stance flag per leg, body x / y / z / heading / speed), `viewer_agility/`.
Viewer: https://claude.ai/artifact/By1zKxCSN61BCuCatV2s99
Known gap in the code: the sideways-swing torque estimate leaves out the turn's side force (`k = 0.0` in `analyze`), so the turning margins below are optimistic (on the 0.5 m circle the side force is about 29 N at 0.47 m).

## What it is
A kinematic plan on the CAD leg tree with all four joints per leg. The body follows a path of straights, arcs and spins; a gait clock (walk, trot, fast trot, gallop blended by speed, each leg with its own phase) places footfalls; hooves are planted in the world in stance (heel / toe roll past the ball joint's cone). Leg twist is set in swing for the turn at the next footfall and held in stance; steps shorten in tight turns. Before a leap and around a spin the legs square up one at a time. A leap is a run of bounds (section below).
Not simulated: balance, grip. Leap forces and timing are estimates from the standing-jump motor model (below).
Checks per run: joint ranges (legs_cad_verify.RANGE), IK residual, hoof cone 15 deg, joint speeds against the motors at 39.6 V (rule x1.5), sideways-swing motor torque (ground force x lever, est.), clearances inside each leg and leg to leg / neck.

## Results
| | |
|---|---|
| Standing jump (straight up) | body rises 121 mm after the hooves leave (study push model at 39.8 kg); flight 0.31 s |
| Bar cleared in a forward leap | 105 mm at 1.4 m/s take-off (0.9 push; hooves 120 mm up over a 140 mm span, 15 mm margin); the leap carries 396 mm |
| Longest leap | 401 mm hooves off to hooves down at 1.5 m/s forward (0.85 push, flight 0.27 s). Whole run of 5 bounds: 1.88 m in 2.25 s |
| Old near-vertical leaps (75 / 55 deg from a standstill, 129 mm bar / 236 mm long) | replaced: Forest: "Make sure the jumping is done in a way that carries horizontal distance. As it stands you just jump straight vertical" |
| Tightest circle | 0.50 m radius at a 0.6 m/s trot (6.9 s a lap with run-in); 0.70 m at 0.9 m/s |
| Turn around on the spot | 180 deg in 2.0 s (110 deg/s) |
| Course | 39.5 s over 24.7 m, top speed 1.2 m/s (longer than before: each leap now has a bounding run-up and run-out) |

Course (start -> 4-pole weave, poles 1.2 m apart, 0.30 m off the body's centre line -> bar 91 mm, leapt at 1.4 m/s -> half turn and barrel loop, path radius 0.57 m -> ditch 260 mm, leapt at 1.35 m/s -> quarter turn -> turn-around box (spin 180) -> sprint home). Splits: weave 8.5, bar 15.4, barrel 23.0, ditch 29.3, turn-around 35.4, finish 39.5 s.
Path / timing search: barrel radius (0.57..1.1 m), weave angle (35..55 deg), top speed (0.9 / 1.2 m/s) ranked by a time-optimal speed profile (sideways 1.6 m/s2, speed-up / braking 1.0 m/s2, both est.), then run in full in order of time until one passes every check. The fastest option (0.57 m barrel, 55 deg weave, 1.2 m/s) passed first; nothing rejected this time. The earlier run rejected 1.2 m/s for a fore pastern meeting the hind fetlock servo; with the longer straights of the bounding leaps that contact did not occur (every frame above 0.92 m/s checked).
All runs kept: joints in range, IK exact, >= 1.5 mm inside a leg, >= 4.8 mm leg to leg (same-side fore and hind hoof shoes at 1.2 m/s; every frame of the fast stretches and the leaps checked), >= 9.2 mm to the neck receiver, lowest joint-speed margin x1.55.

## How a leap runs now (bounding)
Square up (one leg at a time, hooves set ahead for the first push) -> run-up bounds, all four legs together, each a small hop (0.7 m/s up), forward speed rising at most 0.55 m/s per bound -> main bound -> ballistic flight with the hooves tucked 60 mm -> run-out bounds stepping the speed down -> final landing -> square up -> gait. `bounds(vx, vz)` builds the list; `leap_plan(seq)` sets every bound's heights and timing; `leap_loads` reports the loads.
Timing comes from what the motors can do (all est.): a landing is braked at 15 m/s2 over its own depth; the up-stroke runs at the standing-jump model's mean net acceleration, 10.1 m/s2 (1.54 m/s over the 117.5 mm stroke), over exactly the stroke it needs; the stride before the main bound lands low so it arrives at the main crouch. Take-off and landing at stand height.
Longest leap (1.5 m/s, 0.85 push): bounds 0.52 / 1.01 / **1.5** / 1.01 / 0.52 m/s; main crouch 85 mm, on the ground 0.21 s, hooves travel 262 mm under the body in that time.
Search: take-off 0.8 to 1.6 m/s x push 0.7 to 1.0 on a 6 m line (`leap_trials` in agility.json). Push 0.95 and 1.0 fail at every speed: the deep crouch (97 to 108 mm) takes the fore flex joint past its range. 1.6 m/s passes only at 0.7 push (352 mm). Near misses on the x1.5 joint-speed rule alone: 1.5 m/s at 0.9 push (424 mm, x1.49) and 1.6 m/s at 0.8 (402 mm, x1.48). Earlier tries at 1.8 and 2.0 m/s failed IK.
Loads (est.): push 792 N on four legs; braking a landing 987 N against 1311 N the legs have at peak torque at that crouch (x1.33; 1817 N at the stand); 1.04 kW mechanical at take-off, about 33 A from the 39.6 V bus at 80 % drive efficiency; touch-down sink speed up to 1.31 m/s. Joint speed margin x1.57, sideways-swing margins fore x3.09, hind x1.57.

## Sprinting long jump (added 2026-11-19, Forest: "make me a sprinting long jump")
Gallop in, no stop: `run(..., leaps=[(sigma, sprint_seq(vs, vx, vz), True)])`; search in `sprint_jump()`; `sprint_addon.py` runs only this and adds it to agility.json, the viewer data and `agility_sprint_jump.csv` (60 Hz joint table).
How it runs: gait up to speed over a 3.2 m run-up -> lift-off stride (0.08 s: the planted legs raise the body to 0.5 m/s up, legs still in swing carry on at their gait pace) -> gather flight 0.17 s, hooves tucked only 20 mm, all four land together with the body already 31 mm low -> main push, speeding up to the take-off speed -> flight -> two bounds down -> landing -> square up.
Result: **sprint 1.3 m/s, take-off 1.6 m/s at 0.8 push, 402 mm in the air in 0.25 s; 691 mm from a hoof's take-off mark to its landing mark; hooves 113 mm up at mid-flight; body top +77 mm.** Lift-off to final landing 1.78 m in 1.65 s.
Sprinting adds no air distance over the bounding leap (401 mm): both stop at the same limit in the take-off push (fore flex joint speed, x1.52 here). 1.7 m/s at 0.75 push gives the same 401 mm; 1.7 at 0.8 and 1.8 at 0.75 fail the speed rule (x1.46, x1.41 in earlier sweeps).
Sprint speed: the clean straight-line gait tops out at 1.3 m/s in this planner; at 1.4 m/s the hind flex joint leaves its range in the gait itself.
Where in the stride it can start: only where at least two legs are planted through the lift-off (first tries passed "clean" with no leg on the ground at all: rejected, nothing could lift the body). At 1.3 m/s the windows are 0.21 to 0.27 m and 0.48 m after the 3 m mark; at 1.2 m/s 0.09 to 0.12 and 0.30 to 0.33 m. Elsewhere a planted leg runs out of reach or over the speed rule. So the take-off has to be timed to the stride, as a horse does.
Checks (every frame from 0.5 m/s on): joints in range, IK exact, 1.5 mm inside a leg, more than 12 mm leg to leg and to the neck, joint speed x1.52, sideways-swing fore x4.09 / hind x2.13.
Loads (est.): lift-off 639 N on 2 legs = 319 N each against 454 N a leg has at the stand (x1.42); main push 792 N on four; landing brake 987 N against 1331 N; 0.98 kW at take-off, about 31 A from the bus.

## More jump power (2026-11-20, Forest: "Make the jump power more")
What limits the jump today is the **fore flex motor's speed** (RS06 through its 1.5:1 belt: 1584 deg/s free at 39.6 V), not torque. 39.6 V is the 12S pack nearly empty (3.3 V per cell, legs_v3_study.BUS_V), so every jump number so far was the empty-pack rating.
**Done, no new parts: the jump is rated by pack charge.** Sprint jump (sprint 1.3 m/s, same rules: speed x1.5, two legs planted at lift-off):
| Bus under load | Take-off | In the air | Standing jump rise | At take-off |
|---|---|---|---|---|
| 39.6 V (nearly empty) | 1.6 m/s, 0.8 push | 402 mm | 121 mm | 0.98 kW, 31 A |
| 44.4 V (about half) | 1.8 m/s, 0.8 push | 488 mm | 141 mm | 1.14 kW, 32 A |
| 48 V (near full) | 1.8 m/s, 0.8 push | 511 mm (826 mm hoof mark to mark, hooves 120 mm up, 0.28 s) | 154 mm | 1.25 kW, 33 A |
48 V run (`CENT_BUS=48 python3 sprint_addon.py`, viewer motion "Sprint jump, charged pack", `agility_sprint_jump_48V.csv`): every frame checked, joints in range, 1.5 mm in-leg, more than 12 mm leg to leg, joint speed x1.57; push 902 N on four legs, landing 987 N against 1331 N. The controller has to pick the push from the measured bus voltage. 48 V under a 33 A draw needs about 4.1 V per cell open-circuit with two 6S 5000 packs in series (19 mOhm each, est.): only near the top of the charge.
Option study (figure `jump_power_options.png`, script `jump_power_study.py`; sprint jump mm in the air at 39.6 V unless stated):
| Option | Jump | Verdict |
|---|---|---|
| A keep | 402 | |
| B speed rule x1.2 for the jump only | 453 (567 with 48 V) | no parts; less torque left at take-off speed (est.) |
| C rate by charge | 488 / 511 | **applied** |
| D fore flex belt 1:1 | 529 | ruled out: fore flex trot load x0.68 of the rule |
| E belt 1.25:1 | 418 | ruled out: trot x0.81 |
| F fore flex range 140 -> 150 deg | 402 | no gain alone (speed limits first; hind pivot range also in the way at 0.9 push) |
| H RobStride 04 (40 / 120 N m, 1.42 kg, dia 120, $296) with a 2:1 speed-up belt on the fore flex joints | 540; 637 at 44.4 V; 726 at 48 V; standing rise 172 to 208 mm | 1980 deg/s and 19 / 57 N m at the joint; fore flex trot load x0.97 -> x1.24; +0.8 kg and +$41 per fore leg; fore upper stack redrawn; 45 to 50 A at take-off; added mass not in these numbers (est. -4 %). **Awaiting Forest's choice.** |

## Findings
- **Sideways-swing (abduction) motors were overloaded just standing** with the hooves straight under the hips: the axis sits 65 mm (fore) / 82 mm (hind, moved in rev B) inboard of the hoof, so the ground force has that lever. Stand: hind 6.4 N m against RS02's 6 rated; trot rms about 9 N m. Rev A / B never checked this. **Fix used here: base-narrow stance, hooves 40 mm inboard** (opened by 30 mm in tight turns). Straight-line trot margins then x2.6 fore / x1.2 hind. Cost: tip-over limit down (sideways limit used: 1.6 m/s2), less inward swing travel.
- **Hind sideways-swing motor still short in sustained turning:** x0.78 of the rule on the tight circle, x0.65 in the spin, x0.96 over the course. Options: RS06 at the hind (as the fore), or move the hind axis back outboard and re-solve the femur clearance another way.
- Same-side fore and hind hooves pass 4.8 mm apart at 1.2 m/s on the course (it passes the 1.5 mm rule, but it is tight for a plan without dynamics). The earlier 0.9 m/s cap is lifted.
- Hoof toe / heel roll on the course up to 20 deg.
- Leap length is set by the motors, not by geometry: see the leap section.

## Open
Dynamics simulation (balance, grip, landing loads, pitch in the bounds: all four legs push together here, a real bound would rock fore and hind); hind abduction motor; stand pose in the rev B viewer still has the hooves under the hips.
