# Sidecar stow: the box goes over the dome onto the shoulders of two flying arms (2026-11-12)

Ask (Forest), after `sidecar-carry.md`: when it grabs the box, lift it over the dome and onto arms in the sidecar position, so the box is stored there, supported by those arms. The arms that moved it go back to flying; the box stays, sitting on the sidecar arms, and the whole thing stays in sidecar. Then an unloading phase the same way. A relay through intermediate arms was offered in case the grabbing arms cannot reach.

Code: `claude/code/stow4.py` (builds on `carry4.py`; scene `stow` in `flex_video.py`).
Output: `cephalo1_sidecar_stow.mp4` (1920×1080, 55 s). Robot: rev 4 + XL claw-props + 2 packs. Box: 0.5 kg shoebox, 300 × 150 × 100 mm. Right = −y, forward = +x.

## How to run
`carry4.py poses` and `carry4.py path` first (the pickup poses are reused), then
`python3 stow4.py shelf` (70 s) → `poses` (55 s) → `flyers` (3 min, table only) → `path` → `run` (170 s) → `check`; video: `flex_video.py chunk stow <i> 8` per core, then `join1 stow 8 cephalo1_sidecar_stow.mp4`.

## 1. Who does what
- **Handlers: arms 5 + 6** (right). Rotors stopped while they work, claws folded into hands.
- **Shelf: arms 1 + 2** (left). They keep flying. Their first three links (75-205 mm from the root) are the two rails the box lies on.
- **Arms 0, 3, 4, 7** fly and slide their hubs sideways (sidecar).
- **No relay needed:** arms 5 + 6 reach over the dome all the way to the shelf. The price: at the shelf their root pitch is 1° from its limit (−58 of −59°) and root yaw 1° from its limit (29 of 30°).

**Shelf pose** (arm 1; arm 2 mirrored): [−7, 29, −1, −92, −41, 5, −42, 4]°.
- The two rails run parallel under the box's long edges, sloping 6° down toward the dome, so the box leans against the dome.
- At the fourth joint the arm turns out from under the box, rises beside its side face (14 mm clear) and carries its rotor at (±212, 307, 266) mm, axis vertical.
- Disc to the box and the space above it (the box comes down from above): 42 mm. Disc to arm 0 / arm 3: 83 mm. The arm can carry 25 N in this pose (0.75 × stall).
- Box centre on the shelf: (0, 258, 127) mm in the body frame.

**Handler poses** (arm 6; arm 5 mirrored), found with CMA-ES against the box, the body, the mid-plane and arms 7, 0, 1 with their discs:
- box above the dome: [−13, 8, −33, 12, −63, 10, −69, 15]°, static servo load 0.34
- box on the shelf: [−58, 29, −67, 30, −27, 21, −31, −1]°, static servo load 0.52

## 2. Can it hover? (hover LP, box as a point mass)
Busiest rotor / roll-pitch authority left / smallest clearance between arms and discs:
| Stage | Rotors | Busiest rotor | Authority | Clearance |
|---|---|---|---|---|
| Reach, no box | 6 + fan | 71 % | 5.8 N m | 78 mm |
| Box lifted beside the pedestal (worst) | 6 + fan | 82 % | 3.3 N m | 78 mm |
| Box over the dome | 6 + fan | 69 % | 8.2 N m | 73 mm |
| Box set on the shelf | 6 + fan | 57 % | 12.6 N m | 77 mm |
| Stowed, handlers flying again | 8 + fan | 41 % | 21.9 N m | 52 mm |

- While handling, the hubs of arms 0, 3, 4, 7 are shifted 140 mm toward the pedestal side and 60 mm down. Once stowed they are shifted 60 mm toward the box side.
- **The pickup is the limit, not the stowed flight.** Lifting beside the pedestal: 0.75 kg needs 87 %, 1.0 kg 92 %, 1.25 kg does not hover. Stowed on the shelf the LP still closes with 3 kg (62 %), structure and servos not checked at that weight.

## 3. The move set (54.7 s)
| t (s) | Step |
|---|---|
| 1.0-2.6 | SIDECAR + SHELF: arms 1 + 2 take the shelf pose, arms 0, 3, 4, 7 slide toward the pedestal side (all eight rotors still on) |
| 2.6-5.7 | REACH: rotors 5 + 6 fade out over 1 s, the two arms reach for the box, hands close |
| 5.7-8.9 | GRIP + LIFT 80 mm, TURN FLAT (a quarter turn between the hands) |
| 8.9-14.3 | OVER THE DOME: up, across 34 mm above the dome top, down onto the shelf from above |
| 14.3-15.8 | STOW: set down, grip fades out, hands open 35 mm |
| 15.8-21.0 | HANDS HOME: arms 5 + 6 back out the same way, return to the flight pose, spin up |
| 21.0-30.8 | SIDECAR, STOWED: eight rotors; flies 1.6 m in 5.2 s |
| 30.8-38.3 | UNLOAD: hubs slide back, rotors 5 + 6 stop, the arms reach over the dome, hands close on the box |
| 38.3-43.9 | LIFT OUT: off the shelf and back over the dome |
| 43.9-49.2 | PUT DOWN: turn upright, hold 0.8 s, lower onto the second pedestal, let go |
| 49.2-54.7 | BACK TO 8 ROTORS |

## 4. Flown in the full-robot sim
| Phase | Position error mean / max | Altitude | Tilt | Rotor thrust | Worst servo |
|---|---|---|---|---|---|
| SIDECAR + SHELF | 0.7 / 1.5 cm | 1.4 cm | 0.3° | 6.1-13.4 N | 0.24 |
| REACH | 1.8 / 3.7 | 1.5 | 0.4° | 0-21.3 | 0.81 |
| GRIP + LIFT | 1.1 / 1.6 | 2.0 | 1.3° | 2.8-23.1 | 0.75 |
| TURN FLAT | 2.8 / 3.6 | 2.0 | 0.4° | 3.3-23.0 | 0.70 |
| OVER THE DOME | 4.3 / **6.1** | 1.2 | 0.6° | 3.9-22.3 | 0.68 |
| STOW | 0.7 / 1.9 | 1.1 | 0.1° | 9.5-20.0 | 0.43 |
| HANDS HOME | 2.7 / 4.6 | 1.2 | 0.4° | 8.5-21.3 | 0.47 |
| SIDECAR, STOWED (incl. the flight) | 0.7 / 1.9 | 2.0 | 0.4° | 0-24.7 | **0.86** (rotors 5 + 6 spinning up) |
| UNLOAD: SIDECAR + REACH | 1.8 / 3.6 | 1.8 | 0.4° | 0.5-21.3 | 0.70 |
| UNLOAD: LIFT OUT | 1.4 / 2.9 | 1.2 | 0.4° | 3.8-22.8 | 0.68 |
| PUT DOWN | 2.5 / 4.7 | 1.2 | 2.3° (as the hands let go) | 2.4-23.0 | 0.73 |
| BACK TO 8 ROTORS | 2.0 / 3.9 | 1.5 | 0.4° | 0-25.5 | 0.81 |

- No rotor saturates. Heading error up to 6.9°. Clutch slip ≤ 0.3°. Battery: 28 % of 2 × 5000 mAh in 55 s (156-208 A).
- **On the shelf, hands off (22.5 s, including the 1.6 m flight):** the two arms carry 4.3 N of the box's 4.9 N (1.5-6.4 N), the dome 0.8 N (up to 2.6 N). The box moves at most 3.8 mm relative to the body.
- **Put down 6 mm from the target** on the second pedestal, upright.
- **Clearances over every frame:** arms ≥ 77 mm apart, arm-body ≥ 18 mm, disc-arm ≥ 39 mm, disc-disc ≥ 44 mm, disc-body ≥ 194 mm. Box to the handlers' structure ≥ 52 mm, box to flying arms and discs ≥ 13 mm (the shelf arms' own links beside it, 14 mm by design), robot to pedestals ≥ 171 mm.

## 5. Findings
1. **Pose first, then stop the rotors.** Starting the unload with the hub shift and the rotor fade at the same moment gave a servo peak of 0.97 × stall and 1.6° of clutch slip, and the load of the box on the shelf arms jumped from 4.9 to 11 N. With the hubs moved first (1.6 s) and a 1 s fade: 0.70 and 6.4 N.
2. **The handling arms sag about 3 cm under the box** (servo stiffness over 0.6 m of arm). A slow integral on the box's position (0.4 s) keeps it on its planned path; on the real robot the sag is read from the joint angles. Without it the box met the shelf early and the hands kept pushing.
3. **Load feed-forward follows the grip load.** The altitude and trim feed-forward use the share of the box's weight the robot is really carrying. Switched on a timer instead, the robot climbed 6 cm at the put-down and dropped 8 cm at the shelf.
4. **The shelf arms do not steer.** While the box is on them, arms 1 + 2 hold their pose rigidly and the other rotors do the tentacle steering.
5. **The body holds position only to 2-6 cm while the box crosses**, and stays 2-3 cm off for seconds. The hands make up for it: they go to where the box or the pedestal really is (up to 80 mm of correction). A higher position integral (1.5 instead of 0.54) did not help.
6. The first shelf pose left only 3 mm between the box's side face and the rising link; the cost now asks for 10 mm there and keeps the arm under the box (not beside it) until it has left the footprint. Result: 14 mm.
7. The dome had no collision shape in the model; `stow4.py` adds one for the box (an ellipsoid on the torso) without touching `sim4.py`.

## 6. What is and is not modelled
- Box: rigid, 0.5 kg. It rests on arms 1 + 2 and the dome by contact, friction 0.8.
- **Nothing clamps the box on the shelf.** Gravity, friction, the 6° slope toward the dome and the two arm links 14 mm either side hold it. It rode a 1.6 m flight (about 0.35 m/s² peak); hard manoeuvres, gusts and a rotor failure were not tested.
- **The hands are not modelled as fingers** (spring ties and a rotational tie, as in `sidecar-carry.md`). A real claw pinching cardboard and turning the box is unproven.
- Downwash: the discs of arms 1 + 2 are 42 mm outside the box's side faces and above it. Their wash on the box, and the box's effect on the fan inflow, are not modelled.
- Thrust, masses and pack resistance are estimates as before.

## Next
- A printed lip or hook on the shoulder links so the box is held positively, then test hard manoeuvres and a rotor failure with the box stowed.
- A heavier box: the limit is the pickup beside the pedestal (two rotors off on that side). Options: pick up with one arm pair while a third arm steadies, or pick up closer in.
- Two boxes: a second shelf on arms 5 + 6 loaded by arms 1 + 2.
- The body's position hold while the load moves across (feed-forward of the hub shift and of the moving arms).
- A real grip (fingers), then the box from the floor.
