# Cephalo-0 flight sim (equal-leg layout)

Forest asked: "And it can still fly? Setup a flight sim." This is a rigid-body sim of the equal-leg sphere with three coaxial rotor sections, runs in a phone browser (touch sticks), and doubles as a flight check. Kinematics and dynamics only, nothing measured.

Live page (Claude artifact): https://claude.ai/artifact/MUSLu3hjZfJfdob632QnKx
Source: `sim_core.js` (physics, no DOM), `ui.js` (three.js scene, sticks, HUD), `template.html`, `build.py` -> `index.html`. Headless tests: `test_core.js`, `test_cases.js`, `test_gust.js`, `test_land.js` (run with node). Rotor coefficients: `coeffs.json` from `../bem.py` (pitch 20 deg, chord 90 mm, 2 blades, roots -65.9/-40.5/-15 deg).

## What it models
- 6-DOF rigid body, 8.69 kg (or 8.19 kg earlier fit, +15% mass, +30% blade drag, -20% battery as toggles).
- Three rotor sections, thrust and torque from the study's blade-element tables; motor limits T6007 class, belt 1:3 (7.5 N m, 1150 W, 80% of no-load rpm); battery 100 Wh x 0.85, 30 W avionics.
- Yaw: the three sections must balance their reaction torques. At equal thrust the residual is about 3.7 N m, so the sim runs one section (upper band) the other way and splits thrust 20/24/41 N (cap/lower/upper) for least power.
- Attitude only by sliding the battery (0.71 kg, 30 mm each way, 0.21 N m), as in the study. Rotor spin momentum is included (about 4.8 N m s at hover, inertias are GUESSES).
- Autopilot: velocity, altitude, heading hold; sticks command climb, turn, move.

## Findings (scripted flights in node, then checked in a phone-sized browser)
- Takes off, climbs, holds, turns, flies 3 m/s, lands, auto-lands at 8% battery. Endurance in the sim: base 229 s (study 3.79 min), mass +15% 186 s, battery -20% 183 s, drag +30% 208 s: all within a few seconds of the study.
- Hover thrust margin with yaw balanced: 1.16x (earlier fit 1.23x). The study's 1.57x used equal thrust per rotor. Mass +15% 1.01x, drag +30% 1.05x, all three: cannot hover. The study gate asks for 1.25x, so this fails it.
- Steady wind up to 6 m/s is fine. Gusts: 30 mm slide handles 2 m/s and loses control at 3 m/s; 60 mm handles 4; 100 mm handles 5; with rotor spin momentum off 3 m/s is fine. So the weak point is tilt authority against the rotor gyro, not thrust.

## Not checked / caveats
- Rotor-section inertias, body inertia, drag coefficients, slide speed are guesses; real values move the gust limit a lot.
- The study puts the battery in the spinning sections (rotor_batt) AND uses it as the moving mass: both cannot be true. The sim follows the study numbers; a separate fixed-body slider mass is needed.
- No blade-to-blade interaction beyond the 1.5 induced factor, no ground effect, no flapping, no real takeoff from the walking pose (arms assumed already extended), pad cradle is assumed.
- Collective changes kick yaw because section inertias differ; the sim cancels it with motor torque (limited by the 7.5 N m motor limit).
