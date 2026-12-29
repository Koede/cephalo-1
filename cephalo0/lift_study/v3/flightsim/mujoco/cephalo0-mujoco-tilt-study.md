# Cephalo-0 equal-leg sphere: making it recover from upsets (MuJoCo, study only)

Follow-up to `../cephalo0-flight-sim.md`. All numbers are from `mujoco/` (pip install mujoco). Mass split, drag and slide speed are guesses; inertias come from the geometry.

## 1. Correction to the previous write-up
The earlier "20 and 30 degree kicks tumble, the slide only tilts it 3 deg/s" was mostly wrong. Those runs crashed because my motor model let the upper (reversed) rotor hit its 7.5 N m torque limit and then ran away: the yaw correction was spread over all three motors, the limited motor could not follow, the body spun up to 200 rad/s and the vehicle tumbled. With the torque limit handled properly (clip the speed loop first, spread the yaw correction only over motors that still have room) the same kicks are survived. Gusts of 10 m/s and a 5 m/s gust with blade drag +30% also stop crashing.

## 2. What really limits tilting
Spin momentum of the rotors is H = sum(s * I * Omega) = 3.7 N m s at hover with the study layout. The battery slide gives 0.21 N m, so the body precesses at about tau/H = 3 deg/s instead of accelerating. That is slow, not fatal: a 30 degree kick recovers in 10.5 s, drifting 179 m. A 100 mm slide cuts that to 3.3 s.

## 3. Fix: cancel the net spin momentum
Add 0.13 kg of ballast at the blade tips of the UPPER band (the reversed rotor). H drops from 3.7 to 0.03 N m s. All rotor speeds scale together with thrust, so H stays near 0 over 80 to 110% of hover thrust.
Cost: +0.13 kg (1.5%), hover 3.75 to 3.67 min, thrust margin 1.16x to 1.14x.

Matched gains (Kv 0.15, Kth 1.0, Kw 3), 30 mm slide, saturation-aware motors:

| variant | 30 deg kick recovery | gust 10 m/s | wind 12 m/s | gust 5 m/s max tilt |
|---|---|---|---|---|
| study layout, H 3.7, 30 mm | 10.5 s (drift 178 m) | ok, 33 m | ok | 3 deg |
| study layout, 100 mm slide | 3.3 s | crash at 24 s | ok | 3 deg |
| half ballast (0.06 kg), H 2, 30 mm | 5.5 s | ok, 5 m, max tilt 11 deg | ok | 5 deg |
| full ballast (0.13 kg), H 0, 30 mm | 1.8 s | ok, 11 m, max tilt 32 deg | ok, recovers in 18 s | 15 deg |
| full ballast, 20 mm | 2.3 s | recovers in 18 s | crashes at 8 s | 18 deg |
| full ballast, 12 mm | 3.3 s | crash | crash | 19 deg |

Takeaways: zero net momentum with the existing 30 mm slide beats a 100 mm slide on kicks. Keep the 30 mm travel, do not shrink it: with H 0 the slide is the only thing resisting steady wind torque. Half ballast is the calmer choice in gusts (the tilt response is less twitchy) and needs less mass. The 0.13 kg is only a trim: any inertia or speed error moves H, so the real design should allow adjusting the tip weights on the bench.

## 4. What did not change (real limits)
- Hover thrust margin is thin: the upper reversed rotor runs at 88% of its torque limit at hover (needs about 40 N of the 85 N). Mass +15% cannot hover (crash at 2.2 s), +8% passes hover but a 10 degree kick crashed it after 9 s, drag +30% hovers at 95% of the limit.
- Tilt beyond about 30 degrees is not survivable: holding altitude at 45 degrees needs 1.41x thrust, the vehicle has 1.14 to 1.16x. A 45 degree kick crashes in 1.5 s with every variant.
- Upper-band-lone is the only layout that works: cap lone crashes at 1.5 s, lower lone at 35 s.
- Still unresolved from the study: the battery is in the spinning sections and also the moving mass.

## 5. Files
`mj_model.py` (ballast option), `mj_sim.py` (saturation-aware motor allocation), `tilt_study.py`, `tune3.py`, `tune4.py`, `h_sens.py`, logs `tilt_study_2.log`, `tune3_h0.log`, `tune4.log`, `run_tests.log`, `run_extremes.log`.
