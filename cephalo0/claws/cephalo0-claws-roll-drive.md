# Cephalo-3: can the closed ball roll on an internal drive?

Status 2026-12-17. Rough, bounded check (Forest asked to wrap up). CAD (round-3 leg, `leg_cad5/`) and hand calculation only; nothing built or measured. Tags: [CAD] solid model, [calc] hand calculation, [assumed] my number, [repo] from the repo. Code: `roll/` (`r1`, `r2`, `r3`, `r4`, `r6`, `r8`; results in `roll/results/`). Figure: `roll/figures/fig1_roll_space.png`.

Reading used: Forest's "internal mechanisms that allow the ball to roll when it's in ball form" (2026-12-16) is about Cephalo-3 in its closed ball form.

## Verdict

**The closed ball has room for a roll drive only in the dome, and only as a short-armed pendulum. A conventional pendulum below the ball centre does not fit without redesigning the lower half.** Nothing here is simulated or built.

| What I measured [CAD, closed pose] | Result |
|---|---|
| Free space inside (cavity R 148) | 13.5 L, 92 % free; dome above the 2 mm plate 6.6 L, 98 % free |
| Lower half (four lunes) | 6.8 L, 88 % free, but cut into four wedges by 2 mm flat walls that all meet on the axis: free radius on the axis is 0 |
| Folded legs vs the axis | nearest leg 17.6 mm from the axis (z -130 to -2); 39.6 mm below z -60 |
| A pendulum must turn a full circle about its axle, because the motor holds it at a fixed angle while the shell rolls round it | A swing of +-15 or +-45 degrees is a rock, not a roll |
| Full disc through the ball centre (axle at the centre) | largest clear radius 17-20 mm (20 mm thick) against the legs alone, 0 mm once the lune walls count |
| Full disc with the axle in the dome (z 65-80) | clears dome, legs, servos, locks and lunes at any azimuth up to radius 68 mm (axle z 70, 80 mm thick); limit is the 2 mm plate below and the roof above |

## Options

1. **Dome-axle pendulum (fits now).** Axle at z about 70, bob radius up to 68 mm. Because the bob must clear the plate, its arm is shorter than the axle height, so the bob stays above the ball centre and the axle orbits the centre by 70 mm as the shell turns. [calc, not simulated] A held bob then sees a drive offset of at most the arm (about 48 mm) and an orbit ripple of 70 mm, which is bigger. Expect a start-up that needs rocking and a slow, lumpy crawl at best, and it raises the ball's centre of gravity slightly. An existing 0.53 kg pack as the bob moves the centre of gravity only about 3 mm.
2. **Re-lay the lower half for a central pendulum.** Drop the flat walls for ribs, move the leg fold outward, give a 60-80 mm bob a clear sweep. Then the sizing below applies: 0.53 kg at 95 mm lever gives about 0.37-0.39 m/s2 and 4 degrees of slope, 1.0 kg about 0.73 m/s2 and 8 degrees [calc, quasi-static; an independent simulation of the 0.53 kg case gave 0.385 m/s2]. Needs a new round on the lunes and legs.
3. **Roll dome-down.** The dome is nearly all free, but the ball then rolls with the lunes on top and must flip before standing. No flip exists.

## Numbers that hold for any pendulum drive [calc]

- Quasi-static acceleration a = g mp L sin(phi) / (R ((M - mp)(1 + k) + mp)), M 4 kg, k 0.5 [assumed]. Holding torque mp g L sin(phi): 0.32 N m (0.53 kg, 95 mm, 40 degrees), well inside the STS3215 2.94 N m stall figure.
- The shell's centre of gravity must stay within about mp L / Ms of the centre (14.5 mm for 0.53 kg at 95 mm), or the drive stalls. The closed-ball centre of gravity is +4 to -16 mm for the planned parts, +-15 mm uncertain [repo mass study].
- Servo speed caps rolling at about 0.7 m/s unless geared down. Axle must turn continuously (continuous-rotation mode); a slip ring is needed only if the battery is the bob.
- Added ballast loads shoulders already at 1.10x the 0.98 N m continuous figure on four legs [repo round 1].

## Untested, unproven

Bob, axle, bearings, motor, wiring, ripple and start-up of the dome-axle pendulum (not simulated; my first simulation attempt never finished and was dropped), rolling resistance, real shell inertia, steering sideways (a second axis or a slider), strength of lunes with notches or ribs, lune pop-out clearance with the bob (the walls block a 10 mm rod until the lunes are about 20 % out), a latch to hold the lunes closed, closed-ball self-righting, slip-ring rating. The free-space figures are for the closed pose only.
