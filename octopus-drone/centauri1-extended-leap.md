# Centauri-1 extended bounding leap with a learned landing (2026-11-20, rev C legs)

Forest: "I'm talking about a full extended bounding leap with full front forward extended and back forward, full back fully extended. And I mean, like, you gotta learn how to land and stuff like that."

Code: `claude/code/hippos/legs_v3b/extended_leap.py` (needs agility.py and the rev C files beside it; the two plans it loads are stored in `extended_leap.json` under `plan` and `standing_version.plan`). Outputs: `extended_leap.json`, `agility_extended_leap.csv` (60 Hz joint table with body pitch and phase), viewer motion "Extended bounding leap" in https://claude.ai/artifact/By1zKxCSN61BCuCatV2s99

## What is different from the earlier leaps
The earlier leaps (agility.py) keep the body level and push with all four legs at once. This one works the pairs in turn and lets the body pitch:
gallop in at 1.3 m/s -> lift-off stride and gather flight (from agility.py) -> all four down -> **push, both pairs** (0.17 s: the weight moves onto the hinds, nose comes up to 9 deg) -> **push, hinds alone** (0.07 s, hinds stretch out behind) -> **flight** (fores reach forward, hinds trail back, nose turns down at 59 deg/s) -> **fores land first** and carry it alone for 0.18 s -> **hinds come down under the body** -> both pairs bring it to rest -> stand.

It is also the first plan here that is dynamically consistent in the side view (est. rigid body, massless legs):
- with one pair down, the vertical force follows from the planned height and the horizontal force is the one that gives the planned pitch acceleration about the centre of mass (I th'' = dx Fz + h Fx). Forward speed is an output: fore pairs brake, hind pairs drive.
- with both pairs down, the motion is planned and the fore / hind split of the force follows from the same balance; a split outside 0..1 (a pair would have to pull on the ground) is rejected.
- a stance ends when the leg has swept back to its planned lift-off pose, a flight ends when the next pair reaches the ground at its planned touch-down pose.
Assumed: centre of mass 87.5 mm ahead of the body origin (60 % of the weight on the fores, study) and 450 mm up (est.), pitch inertia 2.3 kg m2 (est.), mass 41.65 kg.

## Learning the take-off and landing
39 numbers describe the leap (push times, heights, speeds, pitch and pitch rate at each hand-over, touch-down and lift-off leg poses, how deep the fores give, when and where the hinds come down, the leg paths in the air). A random search changes a few at a time and keeps a change when it lowers the rule violations, and once every rule is met, when it lengthens the flight. About 6000 trial leaps for the run-up version, 4000 for the standing one.
Rules: joints in range, IK exact, joint speed x1.5, leg force at most 1/1.1 of peak motor torque through the leg Jacobian, grip Fx / Fz at most 0.7, hooves 15 mm or more off the ground in the air, hoof tilt inside its 15 deg cone, fore share of the force between 0 and 1.
What the search had to learn: the first hand-set landing put the fore hooves 0.3 m ahead of the centre of mass and the body stalled and went backwards; landing the fores later and less far ahead, giving 78 mm at the fore legs, and bringing the hinds down while the body still moves at 0.68 m/s is what works.

## Result (run-up version, every frame checked)
| | |
|---|---|
| In the air | 249 mm in 0.15 s at 1.66 m/s; body rises 7 mm |
| Hind take-off mark to fore landing mark | 908 mm |
| Reach in flight | fore legs 34 deg forward of vertical at 95 % of their reach; hind legs 33 deg back at 93 % |
| Take-off | 1.66 m/s forward, 0.63 m/s up, nose up 9.4 deg |
| Landing | fores touch at 0.84 m/s sink, nose up 1.6 deg; fores alone 0.18 s (speed 1.66 -> 0.68 m/s); at rest 229 mm and 0.73 s after touch-down; fores carry 71 to 100 % of the load in the double phase |
| Leg force / peak motor torque | push both pairs: fore 0.45, hind 0.84; push hinds 0.89; landing fores 0.82; landing both: fore 0.64, hind 0.16 (limit 0.91) |
| Grip needed | 0.69 |
| Joint speed margins | fore pivot x2.14, fore flex x2.30, hind pivot x6.1, hind flex x3.3 |
| Clearances | 1.5 mm inside a leg, more than 12 mm leg to leg and to the neck |
Standing version (sit back on the hinds, then the same leap): 274 mm in the air, 984 mm mark to mark.

## Findings
- **The extended leap is much shorter than the four-leg sprint jump (589 mm at 39.6 V).** Once the fores leave, one pair carries the whole push. Leg force and grip both sit at their limits.
- **Stronger hind flex motors alone do not fix it:** a trial with RobStride 04 and the 46:22 belt on the hind flex joints (added mass not counted) gave 278 mm at best.
- A sustained bound (fore pair, hind pair, flight, repeated) is out of reach of these motors: a first try at 2 to 3 m/s needed 2 to 9 times peak torque in the short fore stances.
- Results depend on the estimated centre of mass and pitch inertia; neither is measured.

## Not simulated
Leg mass (the legs are 42 % of the robot, and swinging them forward and back changes the pitch), uneven sharing inside a pair, compliance and impacts, slip, anything out of the side-view plane. The run-up part is the level-body agility.py plan.

## Open
Measure or compute the centre of mass and pitch inertia from the CAD masses; add leg mass to the model; a proper dynamics simulation (MuJoCo, as used for the octopus) before trusting the landing on hardware; whether to accept a shorter extended leap or keep the four-leg jump for distance.
