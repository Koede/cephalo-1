# Cephalo-1 tentacle-tip cameras (2026-11-12; folded into the main design the same day)

Ask (Forest): put cameras on the tentacles as well, so the tentacles can block the crab stalks and the robot still sees.
Code: `claude/code/tipcams4.py` (single source of truth for the tip cameras + the coverage check; needs `eyes4.py`), `claude/code/tipcams_fig.py`. Figure: `cephalo1_tipcams.png`. Builds on `claude/eyestalks.md`.
**Status: part of the main design.** The 4 g per tip is in `cephalo4.py` (`M_TIPCAM`, inside the tip-bay mass; `CEPH_SENSES=0` removes it), `viz4.senses_mesh` draws the camera bump on every arm, and `cephalo1-design-state.md` has the fold-in results. The guard pose is posed and statically checked only; nothing here is in `body4.py` yet.

## Design
| Item | Value |
|---|---|
| Count | 8, one in every tip bay (454-478 mm) |
| Part | the tip bay's XIAO node is a Seeed XIAO ESP32S3 Sense (same 21 × 17.8 mm footprint; its base also takes an OV5640) with a **120° wide lens** camera module (lens/module to be picked and its connector checked) |
| Lens position | arm s = 466 mm, on the ventral ("sucker") face, 18 mm from the arm centre line (a 4 mm bump proud of the skin) |
| Lens axis | out of the ventral face (arm-local −z), **tilted 35° toward the arm root** |
| Mass (est.) | +4 g per tip (camera board + window; the XIAO is already there), +32 g on the robot |

Why ventral: in the flight pose and in any pose with the arms curled up, the ventral face is the outside of the arm. The dorsal face is the outside only when standing, where the stalks already see everything above the arms.
Why 35°: tilts of 0 / 15 / 25 / 35 / 45° were compared. In flight the view below −60° elevation goes 0 → 53 → 88 → 99 → 99 %; at 45° the guard pose starts losing the sky.
Why a wide lens: with the stock lens (66° diagonal, est.) the tips add far less (flight 92 %, guard 43 % of the sphere).

## Coverage check (`python3 tipcams4.py`, ~5 s → `tipcams4.json`)
Method: 4000 directions on the sphere. A camera sees a direction when it is inside its cone and the ray from the lens runs 1.5 m without touching an arm, a pod, the dome, the plate or the EDF can. A stalk may first turn toward the direction inside its limits; a tip camera is fixed to its arm. Lens cones are circular approximations (stalk 24°, wide tip lens 55° half-angle, est.). Spinning props count as see-through. This is for distant scenery: close objects can still be hidden.

| Pose | Eyestalks alone | + 8 tip cameras (ventral, wide, 35°) |
|---|---|---|
| Stand | 81.5 % of the sphere; 26 % of everything below −30° | no change (the tips are the feet; their cameras look in under the body) |
| Flight (tulip) | 81.5 %; 26 % below −30° | **100 %**; 100 % below −30° |
| Guard (arms closed over the tucked stalks) | 9.6 %; 3 % of the ±30° horizon band | **92 %**; 100 % of the horizon band (the rest is the floor side) |

Findings:
- **In the normal stand and flight poses the arms hardly hide anything from the stalks.** One stalk alone loses 3.6 % (stand) or 10.8 % (flight) of what it can aim at, and a neighbouring stalk always sees past the arm. What the stalks really cannot see is downward: they stop at −15° elevation.
- **In flight the tip cameras fill exactly that gap**: the ground under and around the robot, the landing zone and anything hanging below.
- **When the arms do cover the stalks (guard pose), the tip cameras see 100 % of the directions the arms hide.**
- A second, dorsal camera per tip would bring the guard pose to 99.9 %, but needs a second board per tip. Not proposed.

## Guard pose (new, posed)
Lying on the EDF bumper, arms closed over the dome in two tiers like a bud, stalks tucked inside. Degrees j0..j7:
- even arms: [−17, 0, −100, 0, −10, 0, 10, 0] (hubs at r 85 mm, 375 mm above the plate underside)
- odd arms: [−11, 0, −50, 0, −90, 0, −10, 0] (hubs at r 99 mm, 254 mm up)
Found by grid search for the smallest hub radius with ≥ 12 mm to the dome and to the tucked stalks and ≥ 10 mm arm to arm (folded claw taken as a 45 mm sphere). Static servo load 0.21 × stall. In this pose the arms block 44 % of what the tucked stalks point at.

## Open items
1. Guard pose as a body4 skill: the path into and out of it (from lying) is not planned or simulated; even-arm j2 sits on its −100° shell limit.
2. Pick the wide camera module (120° OV5640 class on the XIAO Sense connector), measure its real field of view and mass.
3. Vibration: the lens sits about 35 mm from a 2207 motor; expect rolling-shutter wobble in flight. Soft-mount the camera board on TPU.
4. Hand arms: the fiddlehead hand also sits under the tip bay. On those arms the lens goes beside the hand root, or the coil will fill part of the image (it does give an eye-in-hand view of the grasp).
5. Data: 12 cameras (4 stalks + 8 tips) on Wi-Fi at once is too much video. Stream only the cameras the current mode needs (flight: tips for the ground, stalks for the horizon) or send low-rate JPEG / on-board detections.
6. Tip node load: the same XIAO also reads the IMU and ToF; check it keeps its loop rate with the camera running.
7. Standing: the area under the robot stays unseen. A dorsal or along-axis tip camera would cover it if needed.
8. Tip cameras as the downward view in body4 landings (with the ToF), and a CAD bump for the lens in the tip-bay shell.
