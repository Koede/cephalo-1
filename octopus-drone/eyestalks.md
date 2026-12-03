# Cephalo-1 eyestalks: 4 crab/snail eyes, one per side (2026-11-11; folded into the main design 2026-11-12)

Ask (Forest): crab or snail eyes that poke out and can be oriented to look around; 4 of them, one for each side, each pivoting on its own.
Code: `claude/code/eyes4.py` (single source of truth for the eyestalks: geometry, parts, limits, checks, mesh), `claude/code/eyes_video.py`. Video: `cephalo1_eyestalks.mp4` (1920×1080, 19 s, kinematic).
**Status: part of the main design.** Mass, COM and inertia are in `cephalo4.py` (`CEPH_SENSES=0` removes them), every renderer on `viz4.scene_from_state` draws them, `states4.py` checks them against the arms over every run, and `cephalo1-design-state.md` has the fold-in results (mission re-run, thrust floor). Not yet done: eye behaviours in `body4.py`, and re-runs of the body4 / XL benches at the new mass. The tentacle-tip cameras that go with the eyes are in `claude/tipcams.md`.

## Design
| Item | Value |
|---|---|
| Count / placement | 4 stalks at body azimuths 0°, 90°, 180°, 270° (front, left, back, right), each midway between two arm roots (arms are at 22.5° + 45°·i) |
| Eye socket | a notch in the dome: flat shelf at z = 112 mm, pan axis vertical at r = 80 mm; a TPU brow guard beside it |
| Pan | Feetech STS3032 under the shelf, shaft up (body inside the dome, z ≈ 83-112) |
| Tilt | Feetech STS3032 in a printed PETG yoke on the pan horn; tilt axis horizontal at z = 128 mm |
| Stalk | printed TPU 95A tube OD 14 / ID 9, cable inside, 90 mm from the tilt axis to the eye centre (bends instead of breaking) |
| Eye | printed PETG ball Ø36 holding a Seeed XIAO ESP32S3 Sense (21 × 17.8 mm board, OV3660 camera, Wi-Fi); camera looks along the stalk |
| Angles | pan = about body z from the stalk's own radial direction; elev = above the body's horizontal plane |
| Limits | pan ±135°; elev −15…+95°; **elev ≥ clip(|pan| − 80°, −15°, 40°)** (the stalk must rise as it swings round the dome) |
| Neighbour interlock | (stalk k swung +) + (stalk k+1 swung −) ≤ 130°, otherwise neighbours meet in their shared quadrant |
| Rest ("awake") | pan 0°, elev 35°: eye centre at r 154 mm, top of the eye 198 mm above the plate underside |
| Tuck | pan +130°, elev 42° on every stalk (pinwheel): the stalk lies back along the dome flank, eye inside r 82 mm (the plate is r 125) |
| Wiring | servo bus + 5 V to each eye through the hollow pan/yoke; images over Wi-Fi (or USB) from each XIAO; the STS3032s sit on the existing 6-7.4 V rail and servo bus (IDs 73-80 suggested) |
| Mass (est.) | **89 g per eyestalk, +357 g on the robot** (with the 8 tip cameras: 10.15 → 10.54 kg) |

Mass per stalk (g, est.): 2 × STS3032 40, yoke + horn bracket 7, socket insert 8, TPU tube 8.2, eye shell + collar 7, XIAO Sense + camera + antenna 9, cable + JST + M2 screws 5, brow guard 5.

## Checks (`python3 eyes4.py`, ~3 min → `eyes4.json`)
Arm configurations sampled: stand, flight (tulip), quad candle, spider (inverted walk), lying, 9 stand ↔ flight blends; each with root yaw j1 at ±15/±30° and 40-150 random ±12° perturbations on all joints. Arms use the conservative `arm_capsules` radii, pods as spheres, spinning prop discs as rings.

| Check (any stalk angle inside the limits) | Result |
|---|---|
| Gap to arms/pods/props: stand, flight, unfurl, candle, lying | ≥ 15 mm (worst: stand, pan −40°, elev −15°) |
| Gap to arms: spider (inverted walk) | 9.6 mm at pan −35°, elev +35° → **tuck or keep |pan| ≤ 25° while inverted** |
| Gap to the dome (outside the socket) | ≥ 4 mm |
| Stalk to neighbouring stalk, with the interlock | ≥ 16 mm; all four tucked: 44 mm |
| Rest pose | 36 mm to arms, 28 mm to the dome |
| Tuck pose | 90 mm to arms, 6 mm to the dome |
| Video motion (every frame, `eyes_video.py check`) | arms 21 mm, dome 4.8 mm, stalk-stalk 43 mm |
| **Full-robot mission (`sim4.py mid` with the eyes, `states4.py`)** | **arms / pods / claw-props to the stalks: 98 mm at rest, 115 mm tucked, 16 mm at the worst of every allowed gaze** |

Loads:
- Tilt servo, stalk horizontal, 1 g: 20 mN·m = 0.05 × stall (0.14 × rated). With the planning acceleration (2400°/s²): 0.06 × stall.
- The eye back-drives the tilt servo above about 22 g; body impacts in falls reach 24-59 g (`falls-and-recovery.md`), so the TPU stalk and a tuck reflex are the protection.
- TPU stalk (E = 26 MPa assumed): 388 N/m, 0.46 mm sag at 1 g sideways, first bending mode ≈ 22 Hz (est.). If images shake, use a PETG tube with a short TPU neck.

Thrust effect of eyes + tip cameras together (6 in claw-props, ideal supply; `cephalo4.py`):
| Case | T/W | Load on 6 claw-props (take-off step) | Mission (`sim4.py`) |
|---|---|---|---|
| pess 10.1 N | 1.24 → 1.19 | 94 % → **101 %** | tips over in the take-off (completed marginally before) |
| 11.0 N | | 87 % → 93 % | takes off, tips over in the stepwise landing (was clean) |
| 11.5 N | | 89 % | completes, landing tilt 10° |
| 12.0 N | | 85 % | clean |
| mid 12.6 N | 1.44 → 1.38 | 76 % → 81 % | completes: take-off 0.85 → 0.92 × stall, landing 0.74 → 0.79 |
| opt 15.1 N | 1.64 → 1.58 | 63 % → 68 % | not run |
**The bench target per 6 in claw-prop rises from ≥ 11 N to ≥ 12 N.** With the XL claw-props (the proposed fix for battery sag) the extra 0.39 kg is small.

## Seeing
- Each eye covers pan ±135° on its side; neighbours overlap, so any direction above −39° elevation can be watched, most by two eyes (81.5 % of the sphere, `tipcams4.py`).
- Two neighbours looking along their shared diagonal form a stereo pair with a 113 mm baseline.
- Looking down is limited to −15° elevation (arms and dome below). In flight the tip cameras cover everything below; the tip ToF sensors still do the final landing approach.
- Lens field of view is taken as 66° diagonal (est., not verified for the OV3660 module).

## Video (`cephalo1_eyestalks.mp4`)
Tucked → wake up in a wave → each eye looks around on its own → eyes facing the ball track it, the others watch their sides → posed take-off, every eye watches the ground on its side → front + left eyes form a stereo pair → tuck. Arms are posed (stand, blend, tulip), not simulated; eye servos follow 240°/s, 2400°/s² limited references (assumed). In videos made from sim states the eyes do a slow idle look-around (`viz4.eye_gaze`), labelled as drawn, not simulated.

## Open items
1. Eye behaviours as body4 skills: tuck reflex on falls, hits, the flip and inverted walking; gaze follows the walking/flying direction; look at the hand during chores.
2. Re-run `body4.py mid day`, `power4.py` and the XL benches at 10.54 kg; check the stalks against the flip roll path, the kickstand struts, the chores' hand arms and the Trivet rotor.
3. Socket vs the crown vents (Ø50 at r 60): vent azimuths are not fixed in the docs; put the sockets between vents or move the vents to the arm azimuths. Check the pan servo pocket against the battery/Teensy layout inside the dome.
4. Dome-first falls and the kickstand take-off: tucked eyes still sit above the crown line (top ≈ 201 mm vs dome top 156 mm). The proposed TPU crown pad would have to be a ring taller than that, or the eyes accept the hit (TPU stalks).
5. CAD: yoke, socket insert, eye shell (XIAO pocket, lens window, heatsink air path), cable path through the pan axis.
6. Confirm from datasheets/bench: STS3032 speed at 7.4 V (300°/s assumed), XIAO Sense mass with camera board, TPU modulus, lens field of view, Wi-Fi video from several boards at once next to 9 motors.
7. Lighter option: 9 g micro servos (Adafruit #169 class) save 88 g but give no position feedback, which the gaze geometry needs.
