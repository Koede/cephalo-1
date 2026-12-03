# Sidecar carry: picking up a box with the two right arms (2026-11-12)

Ask (Forest): keep SIDECAR. A complex move set: pick up a box with two (or four) of the right arms, orient it, and while picking it up move into sidecar so the box can sit on the extended arms.
Choices made with Forest: 0.5 kg box, picked up in flight off a pedestal, a shoebox (300 × 150 × 100 mm) turned to lie flat.

Code: `claude/code/carry4.py` (poses, paths, flight, checks); scene `carry` in `flex_video.py`. Builds on `flex4.py`, `flexsim4.py`, `flexodd4.py`.
Output: `cephalo1_sidecar_carry.mp4` (1920×1080, 29 s). Robot: rev 4 + XL claw-props + 2 packs. Right = −y, forward = +x.

## How to run
`python3 carry4.py poses` (45 s) → `flyers` (3 min, optional: see the file header) → `path` → `run` (95 s) → `check`; then `python3 flex_video.py chunk carry <i> 6` per core and `join1 carry 6 cephalo1_sidecar_carry.mp4`.

## 1. Why two arms, and why sidecar
- **Four right arms cannot carry.** With arms 4-7 off flight duty the four left rotors and the EDF cannot balance the robot at all, even without a box (the hover LP has no solution).
- **Two right arms (5 + 6) can**, with rotors 0, 1, 2, 3, 4, 7 and the EDF flying.
- Without a sidecar shift a 0.5 kg box needs 100 % of the busiest rotor. With the six flying hubs shifted toward the box it needs 71 % (reaching), 82 % (box held out at 0.5 m) and 79 % (box cradled), with 5.5 / 2.9 / 4.3 N m of roll/pitch authority left.
- Weight limit with untuned poses: 1.0 kg is marginal (94 %), 1.5 kg does not hover.
- Flying pose used: hubs shifted toward the box by 140 mm (arms 0, 3), 134 mm (arms 4, 7) and 60 mm (arms 1, 2), all 60 mm lower. Discs stay 78 mm apart. The grid's best pose had more authority but only 44 mm between discs, which shrank to 11 mm in flight.

## 2. The move set (29.4 s)
| t (s) | Step |
|---|---|
| 1.0-3.4 | REACH: rotors 5 + 6 fade out over 0.8 s, claws fold into hands, the two arms reach to 35 mm outside the box's side faces; the six flying arms morph into the sidecar pose (2.2 s) |
| 3.4-4.1 | hands close on the two 150 mm-apart faces, 60 mm above the box centre |
| 4.3-5.4 | GRIP + LIFT: 80 mm up, off the pedestal; the grip takes the weight gradually (soft at first) |
| 5.4-7.3 | TURN FLAT: a quarter turn about the line through the two hands |
| 7.3-10.0 | TUCK: the box comes in over the two arms (60 mm above them), then is lowered onto them |
| 10.8-16.0 | SIDECAR CARRY: fly 1.6 m forward |
| 16.8-23.2 | PUT DOWN on a second pedestal: untuck, turn upright, lower, let go |
| 23.9-29.4 | hands open, arms 5 + 6 return to the flight pose, rotors fade back in, flyers return to TULIP |

**The cradle.** Arm 6 (arm 5 mirrored), joint angles [1, −29, −2, 85, 47, −69, −99, −99]°: the root yaw turns the two arms parallel, their upper links (120-270 mm from the root) run under the box as two rails, and the outer half of each arm loops out and back so the hand presses the box's side face. j6 and j7 sit 1° from their ±100° limits. The reach pose is [−14, 27, 24, −8, 11, −59, 5, −27]°. Poses were found with CMA-ES (hand on the grip point, 4 mm clear of the box everywhere else, body and mid-plane clearance, servo load, rails 2 mm under the box bottom).

## 3. Flown in the full-robot sim
| Phase | Position error mean / max | Altitude error | Tilt | Rotor thrust | Worst servo |
|---|---|---|---|---|---|
| REACH | 1.6 / 3.3 cm | 1.7 cm | 0.3° | 0.2-23.3 N | **0.86** (momentary) |
| GRIP + LIFT | 1.1 / 2.0 | 2.4 | 1.1° | 2.0-22.6 | 0.75 |
| TURN FLAT | 3.0 / 3.8 | 1.9 | 0.7° | 2.8-22.7 | 0.76 |
| TUCK | 3.7 / 4.2 | 1.3 | 0.7° | 3.7-22.3 | 0.72 |
| SIDECAR CARRY (incl. the 1.6 m flight) | 1.7 / 3.9 | 1.2 | 0.3° | 5.2-21.9 | 0.67 |
| PUT DOWN | 0.3 / 0.7 | 3.3 | 0.8° | 3.1-22.4 | 0.74 |
| BACK TO 8 ROTORS | 0.6 / 1.3 | 2.0 | 0.4° | 0-25.2 | 0.78 |

- No rotor saturates, but the margin is thin: rotors 0 and 3 run at 21-23 N of 28 N, and rotors 4 and 7 at 15-18 N of the 19 N their arms can carry in that pose.
- **The box really sits on the arms:** while carried, the two arms' links carry 3.2 N of its 4.9 N by contact; the hands carry the rest and steady it. Hand-to-grip stretch ≤ 1.8 mm while lifted.
- **Put down 7 mm from the target** on the second pedestal, upright.
- Heading error up to 7.6° while the two arms swing out and 8.6° when they swing back.
- Battery: 15 % of 2 × 5000 mAh in 29 s (180-200 A).
- **Clearances over every frame:** arms ≥ 82 mm apart, arm-body ≥ 22 mm, disc-arm ≥ 62 mm, disc-disc ≥ 41 mm, box to flying arms and discs ≥ 84 mm, robot to pedestals ≥ 174 mm. Box to the carrying arms' structure: 0 (it rests on them; 3 mm of overlap between the check's capsules and the sim's contact surface).

## 4. Findings
1. **Feed the box's weight forward into the attitude trim.** Without it the robot tilted 4.5° at the lift, sat 4-6 cm off position while carrying, and wandered 17 cm when the box was let go (the attitude integral was still trimmed for it). The controller knows where the box is (its hands) and how much of its weight it holds (grip load), so the moment r × W is added to the trim directly: 1.1° at the lift, 1.3 cm after release.
2. **Sideways force authority is low in sidecar.** Tentacle steering leans the rotors on the far side of the push, and in this pose those are the lightly loaded ones (3-6 N). Position error stays at 2-4 cm while carrying.
3. **Soft grasp at pickup:** the grip stiffness starts at 5 % and ramps up during the lift, so the weight moves from the pedestal to the robot over about 0.4 s.
4. **The hands follow the real box and the real pedestal**, not the planned ones: a correction of up to 40 mm on the hand targets absorbs the body's drift.
5. MuJoCo ≥ 3 keeps per-body collision masks for its broad phase: enabling a geom's `contype` at run time does nothing until `body_contype` / `body_conaffinity` are set too.

## 5. What is and is not modelled
- The box is a rigid 0.5 kg body. It stands on the pedestal and rests on the two arms' links by contact (friction 0.8).
- **The hands are not modelled as fingers.** Each hand holds its grip point through a spring-damper tie (as in quad mode), and the box's quarter turn is driven by a rotational tie reacted on the two pods. A real Snap-Digit claw pinching a cardboard face, and turning a box between two pinch points, is unproven.
- The box is not clamped from above while carried: the hands and friction hold it. Hard manoeuvres or a failure with the box aboard were not tested.
- Rotor downwash on the box and the pedestal, and the pedestal's effect on the EDF flow, are not modelled.
- Thrust, masses and pack resistance are estimates as before.

## Next
- Find the heaviest box (tune the six flying poses with the box moment in the cost; relieve arms 4 + 7).
- A real grip: fingers closing on the box, or a tray/hook so the hands are not needed while carrying.
- Sideways authority in sidecar (lean all loaded rotors, not only the far ones).
- Pick up from the floor; pick up while standing and take off with the load (needs the XL legged take-off solved).
- A rotor failure while carrying: drop the box or keep it?
