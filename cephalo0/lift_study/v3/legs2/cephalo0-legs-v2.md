# Cephalo-0 legs, rethought (2026-12-28)

Forest: the legs look wonky and have joints we don't need. Study only, nothing built. Servo, mass and price numbers are guessed or recalled.

## Why the old legs looked wonky
The three rotor sections have their arm roots at different heights (-169, -116, -47 mm from the ball centre), so the old fit gave each section a different leg: 2, 3 or 4 segments, different angles, with leftover segments folded back as stubs, and 4 working joints per leg (24 walking joints).

## New legs (same ball, same arms, same flight)
- Every leg is identical: thigh 1 segment (80 mm), shin 2 segments (160 mm), and the last 2 arm segments folded flat behind the shin. The fold knuckle is the foot. Root height differences are absorbed by the joint angles, not by different parts.
- 2 walking joints per leg: hip = STS3250 (as before), knee = STS3215 (was MG90S). All other arm joints are locked straight while walking. Needed because with a straight, light knee the leg cannot reach sideways without loading the knee: 26.8 N per leg in a tripod stance gives 0.3 to 1.1 N m at the knee over a 30 to 90 mm reach window (limit with STS3215: 1.47).
- The sideways motion comes free from the three rotor sections, which already turn for flight: each section turns so its two opposite legs point at the foot that is planted. That is the third degree of freedom per leg, shared by each pair. Walking joints: 12 leg servos + 3 existing section motors (before: 24).
- Stance: ball centre 300 mm up, foot reach 57 mm from each root, hip 1.53 N m of 2.45 (half stall), knee 0.03 to 0.6 N m standing.

## Gait check (kinematics only, gait_sim.py / gait_plot.py)
Rotary tripod: one leg from each section planted, the opposite leg of each section lifted. Stride 25 mm works in all 24 tested headings, tilt margin at least 44 mm (58 mm straight ahead), closest feet of different sections 115 mm apart (legs are 90 mm wide). Stride 30 mm fails the reach window.

## Cost of the simpler legs (model estimate, mass +3.1%)
Mass 8.19 to about 8.45 kg, hover 4.1 to about 3.9 min (3.7 to 3.6 pessimistic), parts about +$126 (guess). With mass +15% the hip gate fails by about 3% (2.52 vs 2.45 N m).

## Not checked
Swing-leg path and ground scuff, torque while a section turns, locked-joint stiffness in the shin, knee servo size against the 36 mm thick segment, speed (guess about 10 mm/s), the 5-legs-down slow gait of the old model is replaced by a tripod gait with 26.8 N per leg, the foot knuckle modelled as a 36 mm radius roller.

## Files
`rt.py` ray tracer, `ballsurf.py` ball surface, `draw_walk_v2.py` legs, `torque_2r.py`, `gait_sim.py`, `gait_plot.py`, `final/` pictures, `../render/draw_sphere_clean.py` clean ball.

## Update 2026-12-28 PM: all six legs the same length (Forest: "they should all come out the same length")
The first version used identical parts, but the hips still sat at three different heights (the three rotor sections have their arm roots at different heights), so the legs looked and stood unequal. Fix: the hip is no longer always the arm root. It is the arm joint that lands at the same height on every arm: the cap arms keep their first 2 segments stowed flat on the sphere, the lower-band arms keep 1, the upper-band arms keep 0. The rest of each arm (3 to 5 segments) is the leg: thigh 1 segment, shin 2 segments, and any extra segments (0, 1 or 2) folded flat behind the shin. The stowed segments are held by their pocket, so the root hinge carries no leg load.
- Arm roots move from -70/-40/-15 to -65.9/-40.5/-15 deg (one segment of arc apart) so the three hips all sit at latitude -15 deg, 47 mm below the ball centre, 174 mm from the axis. Stow check (azimuth overlap, buried layer) still passes.
- Six hips 60 deg apart at one height; identical feet radius 231 mm; cap legs get a printed 36 mm round foot pad so the foot drop matches (they have no folded tail, so they are one layer thinner).
- Hip 1.53 N m (limit 2.45), knee 0.03 to 0.15 N m standing, up to about 1.15 N m over the 30 to 90 mm reach window (STS3215 limit 1.47).
- Gait (kinematics only): 25 mm stride works in all 24 headings, tilt margin at least 87 mm (was 44), closest feet of different sections 166 mm (was 115).
- Cost: strong servos now sit at different joints on different arms (hip + knee at joints 2+3 on cap arms, 1+2 on lower band, 0+1 on upper band): about +0.5 kg, about +$270 (guessed). Model estimate: 8.69 kg, hover 3.8 min (3.4 pessimistic), margin 1.57; mass +15% fails the hip gate; drag +30% 3.4 min; battery -20% 3.0 min. The root servos of the cap and lower-band arms may be downsized (not checked), which would give back about 0.25 kg.
- Not checked: loads through the stowed proximal segments into the pockets, the unfold sequence for arms whose fold point moves, section turn torque.
