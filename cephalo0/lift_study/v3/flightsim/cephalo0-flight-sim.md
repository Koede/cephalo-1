# Cephalo-0 flight sim (equal-leg layout)

Forest asked: "And it can still fly? Setup a flight sim." This is a rigid-body sim of the equal-leg sphere with three coaxial rotor sections, runs in a phone browser (touch sticks), and doubles as a flight check. Kinematics and dynamics only, nothing measured.

Live page (Claude artifact): https://claude.ai/artifact/MUSLu3hjZfJfdob632QnKx
Source: `sim_core.js` (physics, no DOM), `ui.js` (three.js scene, sticks, HUD), `template.html`, `build.py` -> `index.html`. Headless tests: `test_core.js`, `test_cases.js`, `test_gust.js`, `test_land.js` (run with node). Rotor coefficients: `coeffs.json` from `../bem.py` (pitch 20 deg, chord 90 mm, 2 blades, roots -65.9/-40.5/-15 deg).

## What it models
- 6-DOF rigid body, 8.69 kg (or 8.19 kg earlier fit, +15% mass, +30% blade drag, -20% battery as toggles).
- Three rotor sections, thrust and torque from the study's blade-element tables; motor limits T6007 class, belt 1:3 (7.5 N m, 1150 W, 80% of no-load rpm); battery 100 Wh x 0.85, 30 W avionics.
- Yaw: the three sections must balance their reaction torques. At equal thrust the residual is about 3.7 N m, so the sim runs one section (upper band) the other way and splits thrust 20/24/41 N (cap/lower/upper) for least power.
- Attitude only by sliding the battery (0.71 kg, 30 mm each way, 0.21 N m), as in the study. Rotor spin momentum is included (about 3.7 N m s at hover; inertias from the MuJoCo geometry model).
- Autopilot: velocity, altitude, heading hold; sticks command climb, turn, move.

## Findings (MuJoCo model with inertias from geometry, plus the browser sim; both agree)
- Takes off, climbs, holds, turns, flies 3 m/s, lands, auto-lands at 8% battery. Endurance in the sim: base 229 s (study 3.79 min), mass +15% 186 s, battery -20% 183 s, drag +30% 208 s: within a few seconds of the study.
- Hover thrust margin with yaw balanced: 1.16x (earlier fit 1.23x). The study's 1.57x used equal thrust per rotor. Mass +15% 1.01x (cannot hold hover in MuJoCo: crashes in 2 s), drag +30% 1.05x (hovers at 95% of limit), all three: cannot hover. The study gate asks for 1.25x, so this fails it.
- Which rotor turns the other way matters: upper band lone works; cap lone crashes at once (rpm limit), lower band lone tumbles after 35 s.
- Steady wind to about 12 m/s and gusts to about 5 m/s are held with the study's 30 mm slide (gust 5: drift under 1 m). Gust 7: survived with 66 m excursion and 19 deg tilt; gust 10: flips. With blade drag +30% a 5 m/s gust flipped it.
- (Superseded by mujoco/cephalo0-mujoco-tilt-study.md: the 20 and 30 degree tumbles were my motor-limit bug; with it fixed they recover, slowly, and cancelling the rotors' net spin momentum with 0.13 kg of tip ballast cuts recovery from 10.5 s to 1.8 s.) Upset recovery was thought to be the weak spot: rotor spin momentum is 3.7 N m s at hover, so the 0.21 N m slide tilts the body only 3 deg/s (checked: open-loop precession in MuJoCo matches H = I*Omega hand maths). A 10 deg kick recovers in 3.5 s; 20 and 30 deg kicks tumble, also with a 60 mm slide.
- CORRECTION of my first message: "gusts of 3 m/s lose control with 30 mm" was a controller artifact (feed-forward from the noisy measured rate made the loop orbit). With the feed-forward from the desired rate, softer gains, 30 mm is enough for gusts to 5 m/s.
- The net spin momentum is a small difference of large terms (0.109*82 + 0.161*74 - 0.198*86); small inertia changes move it a lot, so it can be designed to near zero.

## MuJoCo model (mujoco/)
`mj_model.py` builds the vehicle (fixed core + 3 spinning sections with 2x5 segment arms + sliding battery) from a guessed mass split (arms 0.6 kg, section shell 0.45 kg, battery 0.71 kg, core 3.03 kg); MuJoCo computes inertias: spin 0.109/0.161/0.198 kg m2, tilt 0.32 kg m2 (blades aligned makes it 0.10 to 0.54 over a blade turn), yaw 0.50. `mj_sim.py` applies thrust and torque from the study coefficients, motor limits, wind, and the autopilot. `run_tests.py`, `run_extremes.py`, `tune*.py` and the logs are the test runs (pip install mujoco).

## Not checked / caveats
- The mass split between parts, drag coefficients and slide speed are guesses; inertias follow from the split.
- The study puts the battery in the spinning sections (rotor_batt) AND uses it as the moving mass: both cannot be true. The sim follows the study numbers; a separate fixed-body slider mass is needed.
- No blade-to-blade interaction beyond the 1.5 induced factor, no ground effect, no flapping, no real takeoff from the walking pose (arms assumed already extended), pad cradle is assumed.
- Collective changes kick yaw because section inertias differ; the sim cancels it with motor torque (limited by the 7.5 N m motor limit).
