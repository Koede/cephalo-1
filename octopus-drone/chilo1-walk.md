# Chilo-1: first model and wave walk (2026-11-12)

Code: `claude/code/chilo1.py` (single source of truth: geometry, masses, servo data, leg IK/FK, `Wave` gait, MuJoCo model), `chilo_walk.py` (sim + metrics → `chilo_walk.npz/.json`), `chilo_video.py` (`still <t>`, `chunk <i> <n>`, `join <n>` → `chilo1_wave_walk.mp4`, 1920×1080). Needs only `geom.py`, `render.py` from the Cephalo-1 code. Run: `python3 chilo1.py`, `python3 chilo_walk.py`, then the video chunks.

Status: first MuJoCo model of the plan in `chilo1-plan.md`. Masses, pods and link sizes are still the plan estimates; no CAD, no flight, no printed parts.

## Model
- 6 segment boxes (84 × 120 × 60 mm) at 120 mm pitch, 5 spine joints (yaw STS3215 + pitch STS3250 about one point between segments), 12 legs (coxa yaw STS3215, femur pitch STS3250, tibia pitch STS3215; 50 / 110 / 150 mm). 46 stall-limited position servos (kp = stall / 2°, kv = 0.02 kp, reflected rotor inertia 0.012 / 0.020 kg·m², est.). Total 7.914 kg.
- Group A legs (L1 R2 L3 R4 L5 R6) carry a 190 g pod on the tibia and stand on the folded claw; group B has plain feet. Floor friction 1.0; only feet and segment shells touch the floor.
- Stand: segment centre 140 mm above the floor (belly 110 mm), feet 200 mm from the centreline, leg angles 0 / −4.5 / 102.1°. Worst servo standing: 0.11 × stall.
- MuJoCo note: the model uses `<compiler angle="radian"/>`; without it the joint ranges were read as degrees and the robot collapsed.

## Gait (`Wave`)
- Cycle 1.8 s, duty 2/3 (8 of 12 feet down), stride 80 mm, lift 35 mm, swing 0.6 s, 6.7 cm/s. Neighbouring legs 1/6 cycle apart, left/right in antiphase.
- **The wave runs head → tail.** A tail → head wave put neighbouring legs through each other (−15 to −26 mm in the sweep): the rear leg lands forward while the leg in front of it is still back. Head → tail gives 28.5 mm minimum between neighbouring legs.
- **Stance feet are integrated in the segment frame** (body advance + spine shape change). The first version planned feet at fixed home points and bent the spine under planted feet: the spine yaw servos sat at stall during the curvature ramp and two legs collided. With the integration, loads stay low through the ramp.
- Steering: constant-curvature arc, every spine yaw joint = 2·atan(κ·60 mm) (8.6° per joint at R 0.8 m); each foot's stance path is a rotation about the turn centre.

## Result (19.5 s: stand, 6.5 s straight, 3 s curvature ramp, arc at R 0.8 m, stop)
| Joint | Servo | Peak (× stall) | rms (× rated) | Peak commanded speed |
|---|---|---|---|---|
| Coxa yaw | STS3215 | 0.34 | 0.20 | 177°/s (swing, unloaded) |
| Femur pitch | STS3250 | 0.27 | 0.42 | 117°/s |
| Tibia pitch | STS3215 | 0.27 | 0.37 | 137°/s |
| Spine yaw | STS3215 | 0.22 | 0.19 | 5°/s |
| Spine pitch | STS3250 | 0.14 | 0.19 | 0 |

- Feet on the floor: mean 8.3, minimum 7 (momentary, at touchdown/lift-off hand-over).
- Straight: 361 mm walked for 373 mm asked (3 % slip), side drift 0.2 mm. Arc: 41.3° turned for 42.5° asked.
- Segment height 138.8-139.7 mm (1.2 mm sag), max segment tilt 0.4°.
- Clearances (mj_geomDistance on the model geometry, 30 fps): neighbouring legs ≥ 28.5 mm (L5-L6), legs to segments ≥ 43 mm.

## Found while modelling
- **Battery packaging is open.** A 6S 5000 mAh pack is about 155 mm long; a segment is 84 mm. The model lumps one pack into each of segments 2 and 3. Options: several smaller packs (one per segment), or a rigid double segment in the middle (loses one spine joint).
- The femur STS3250 is lightly loaded in walking (0.27 × stall); it is sized by flight (plan: 0.59 at peak thrust), not by walking.
- The video plays 1 % slow (states saved every 33 ms, played at 30 fps); the on-screen clock is sim time.

## Next
- Flight pose + take-off on group B (plan step 5), prop-disc and disc-leg clearances, spin pattern.
- Rear-up / step crossing with the spine pitch joints (they are idle in this walk).
- Faster gaits: the 180°/s swing limit on the coxa sets the speed; longer coxa reach or a spine yaw wave phased with the legs would add stride.
- Body CAD with real servo cradles; resolve the battery layout first.
