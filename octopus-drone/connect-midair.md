# "Connect": two drones flying upright find each other, one flips, and they dock mid-air (2026-11-14, v4: optimised dock on the real arms)

Ask (Forest): both drones fly upright; on "connect" one flips upside down to meet the other, as fluidly as possible, from any starting position, velocity, tilt and heading.
Status: **13 of 13 starts lock (1 hand-picked + 12 random), 19.0-20.8 s from "connect" to lock.** Rigid-body flight sim for the meet, the full claw sim (`claw5.py`, see `hand-clasp-dock.md`) for the dock.
Code: `claude/code/flip5_path.py` (arm path for the roll), `flip5_check.py` (prop gating), `flip5_settle.py` (arms into the dock layout), `meet5.py` (flight sim + planner), `mc5.sh`, `claw5.py` (now takes the hand-over state), `connect_video.py`.
Videos: `cephalo1_connect_show.mp4` (one case, 1920×1080), `cephalo1_connect_grid.mp4` (4 random starts side by side).

## How it works
1. **Who flips:** the lower drone (B). The upper one (A) brakes and holds height (≥ B + 0.5 m, ≥ 1.2 m).
2. **Plan:** B flies to a staging point 0.8 m below A's docking point (transit time 1.6 s + distance/0.55 m/s, clamped 5.8-9 s), then rises at 0.30 m/s through the docking height. It turns to A's heading during the first 60 % of the flip.
3. **The flip (4.2 s, while travelling):** the body rolls 180° about the horizontal axis through arms 0 and 4. That axis is chosen because rolling a drone with A's heading about it gives exactly the docking attitude (rotz 45° · RX), so after the flip nothing else has to turn.
4. **Arms during the roll** (`flip5_path.py`, 72 steps, per-arm least squares): every claw-prop keeps pointing at the sky (tentacle gimbal), the six side arms cross the roll axis one at a time (1, 5, 2, 6, 3, 7, staggered 27° of roll) so there are always hubs pushing on both sides of the axis, the hub centroid stays on the COM, ≥ 25 mm from the body, ≥ 15 mm arm to arm, ≥ 20 mm from any spinning disc. Result: prop axes within 10.5° of vertical, body clearance ≥ 16.5 mm worst, arm-to-arm ≥ 9.4 mm worst.
5. **Prop gating** (`flip5_check.py`): a prop is switched off while any part of the robot is within 5 mm of its disc. During the flip arm 5 is off for 28 of 72 steps and arm 7 for 5; never fewer than 6 props running.
6. **Settle** (`flip5_settle.py`): both drones move their arms into the 7-prop re-fan layout and open the arm-0 claw (A from the cruise pose, B from the end of the flip), collision-aware.
7. **Hand-over** to `claw5.py` at 115 mm stand-off, which does the line-up, clasp, reel-in and lock.

Flight control in `meet5.py`: position PD → common lean ≤ 25°, geometric attitude PD, bounded least-squares thrust allocation over the props that are on (yaw by tangential prop lean ≤ 8°, since the claw-props have no yaw torque to speak of), prop on/off fades over 0.25 s, 0.5 N rms gusts on each drone.

## Results (`mc5.sh`; random starts: position ±1.2 m, height 0.8-2.2 m, velocity ±0.8 m/s horizontal ±0.6 vertical, tilt ≤ 25°, any heading, body rates ±30°/s, at least 1.2 m apart in plan)
| Case | Start separation | Fastest start speed | Start tilt A / B | Meet (s) | Worst tracking (m) | Fewest props A / B | Closest bodies before settle (m) | Hand-over offset | Dock to lock (s) | Total (s) |
|---|---|---|---|---|---|---|---|---|---|---|
| show | 1.82 m | 0.62 m/s | 0° / 20° | 9.2 | 0.15 | 7 / 6 | 0.59 | 19 mm | 9.8 | 19.0 |
| rand1 | 1.35 m | 0.55 m/s | 19° / 24° | 9.2 | 0.17 | 7 / 6 | 0.58 | 8 mm | 9.8 | 19.0 |
| rand2 | 1.68 m | 0.91 m/s | 14° / 8° | 9.2 | 0.10 | 7 / 6 | 0.57 | 3 mm | 9.8 | 19.0 |
| rand3 | 1.47 m | 1.13 m/s | 10° / 22° | 9.3 | 0.16 | 7 / 6 | 0.62 | 9 mm | 9.8 | 19.1 |
| rand4 | 2.31 m | 0.84 m/s | 23° / 12° | 9.7 | 0.16 | 7 / 6 | 0.61 | 15 mm | 9.8 | 19.5 |
| rand5 | 1.64 m | 0.92 m/s | 16° / 17° | 10.0 | 0.13 | 7 / 6 | 0.53 | 11 mm | 9.8 | 19.8 |
| rand6 | 1.86 m | 0.75 m/s | 22° / 20° | 9.2 | 0.17 | 7 / 6 | 0.66 | 21 mm | 9.8 | 19.0 |
| rand7 | 1.57 m | 1.01 m/s | 8° / 1° | 9.2 | 0.09 | 7 / 6 | 0.58 | 14 mm | 9.8 | 19.0 |
| rand8 | 1.62 m | 0.68 m/s | 22° / 14° | 9.5 | 0.18 | 7 / 6 | 0.57 | 5 mm | 9.8 | 19.3 |
| rand9 | 1.53 m | 0.51 m/s | 18° / 14° | 9.2 | 0.12 | 7 / 6 | 0.58 | 5 mm | 9.8 | 19.0 |
| rand10 | 2.00 m | 0.75 m/s | 21° / 13° | 9.2 | 0.15 | 7 / 6 | 0.57 | 16 mm | 9.8 | 19.0 |
| rand11 | 2.05 m | 1.05 m/s | 9° / 9° | 11.0 | 0.07 | 7 / 6 | 0.63 | 12 mm | 9.8 | 20.8 |
| rand12 | 1.81 m | 0.92 m/s | 0° / 2° | 9.2 | 0.05 | 7 / 6 | 0.65 | 19 mm | 9.8 | 19.0 |

Hand-over twist and relative tilt: ≤ 0.05° in every case. Dock: all LOCKED, seated 0.16-0.56 mm off centre.

## v2: two hands for the frame lock (Forest: "to frame lock, you can grab with more than one hand")
**Why:** one clasp is a pivot. The clasped rotors turn freely on their shafts, so drone B can swing around the clasp point; v1 relied on B's flight controller to hold the relative yaw until the cones seated. Two clasps 0.72 m apart (arms 0 and 4 of both drones) fix the relative frame mechanically.
**Layout:** arms 0 and 4 out as hands, the other six arms in the docked pose (two opposite stopped props leave it balanced, so no re-fan). `flip5_settle2.py` (collision-aware settle, both hand props stopped first) → `flip5_check.py 2` (no gating in either settle; closest disc 6.8 mm) → `HANDS=2 meet5.py` → `CLAW_N=2 claw5.py` (the wrists now also take up the axial gap before closing, otherwise the 2-hand gate never fired in still air). Run: `mc5_2.sh <case> <seed>`; video: `HANDS=2 connect_video.py show ...` → `cephalo1_connect_show_2hands.mp4`.

Same 13 starts, one hand / two hands (0.5 N rms gusts):
| Case | Meet (s) | Worst relative twist clasp→seated | Worst lateral offset in the reel-in | Twist when seated | Peak thrust in the dock | Connect to lock (s) |
|---|---|---|---|---|---|---|
| show | 9.2 / 9.2 | 1.02° / 0.163° | 10 / 2 mm | 0.23° / 0.001° | 82% / 87% | 19.0 / 18.8 |
| rand1 | 9.2 / 9.2 | 1.00° / 0.181° | 10 / 2 mm | 0.24° / 0.001° | 82% / 87% | 19.0 / 18.8 |
| rand2 | 9.2 / 9.2 | 1.07° / 0.252° | 10 / 2 mm | 0.24° / 0.001° | 82% / 87% | 19.0 / 18.9 |
| rand3 | 9.3 / 9.3 | 1.08° / 0.141° | 11 / 2 mm | 0.24° / 0.001° | 82% / 87% | 19.1 / 18.9 |
| rand4 | 9.7 / 9.7 | 0.96° / 0.108° | 10 / 2 mm | 0.24° / 0.001° | 82% / 87% | 19.5 / 19.4 |
| rand5 | 10.0 / 10.0 | 0.92° / 0.168° | 10 / 2 mm | 0.23° / 0.001° | 82% / 87% | 19.8 / 19.7 |
| rand6 | 9.2 / 9.2 | 1.04° / 0.134° | 10 / 2 mm | 0.24° / 0.001° | 82% / 87% | 19.0 / 18.8 |
| rand7 | 9.2 / 9.2 | 1.05° / 0.139° | 10 / 2 mm | 0.24° / 0.001° | 82% / 87% | 19.0 / 18.8 |
| rand8 | 9.5 / 9.5 | 0.94° / 0.216° | 10 / 2 mm | 0.23° / 0.001° | 82% / 87% | 19.3 / 19.2 |
| rand9 | 9.2 / 9.2 | 0.98° / 0.114° | 10 / 2 mm | 0.24° / 0.001° | 82% / 87% | 19.0 / 18.8 |
| rand10 | 9.2 / 9.2 | 1.14° / 0.433° | 10 / 2 mm | 0.24° / 0.001° | 82% / 87% | 19.0 / 18.8 |
| rand11 | 11.0 / 11.1 | 0.96° / 0.323° | 10 / 2 mm | 0.24° / 0.001° | 82% / 87% | 20.8 / 20.7 |
| rand12 | 9.2 / 9.2 | 1.19° / 0.303° | 11 / 2 mm | 0.24° / 0.001° | 82% / 87% | 19.0 / 18.8 |

**All 26 runs lock.** Two hands: twist held 4-8× tighter during the clasp and reel-in, seated twist 0.001° instead of 0.24°, reel-in offset 2 mm instead of 10.

Dock alone (`claw5.py`, B starts 25 mm off and 8° twisted):
| Case | One hand: twist / reel-in offset / seated twist / peak | Two hands |
|---|---|---|
| still air | 0.09° / 3.2 mm / 0.05° / 80 % | 0.02° / 0.1 mm / 0.001° / 84 % |
| 0.5 N rms | 0.90° / 10 mm / 0.23° / 82 % | 0.13° / 2.0 mm / 0.001° / 87 % |
| 1.5 N rms | 3.6° / 23 mm / 0.44° / 86 % | 0.77° (while the claws close) / 7.2 mm / 0.002° / 95 % |
| props at 90 % thrust | — | locks, peak 94 % |
| props at 85 % | — | locks, peak 99 % |
| **props at 80 % (pess)** | **locks**, peak 100 % briefly | **falls** (saturated) |

**The cost:** each drone flies on 6 props instead of 7 while clasped (21.0 N per prop instead of 18.5 N, 79 % of the 26.5 N estimate instead of 70 %). Two hands keep working down to 85 % of the estimated thrust; one hand down to 80 %. To keep the same 20 % reserve with two hands the claw-prop has to make ≥ 28 N (26.5 × 0.85 / 0.80), about 6 % more than estimated, or the drones have to be ~6 % lighter while docking. The thrust bench (`xl-claw.md` open item 2) decides; the 26.5 N is itself an estimate.
**Default now:** two hands. One hand stays as the fallback if the bench comes in under 28 N.

## v4: optimised (2026-11-14, "optimize optimize optimize")
All in `claw6.py` (defaults changed; every knob is an environment variable). Batches: `opt_batch.sh <tag> <case> <seeds>` + `opt_sum.py <tag> <case>`.
| Change | Why (what the runs showed) |
|---|---|
| **Arms stiffen again during the reel-in**: servo P from 15 % back to 50 %, torque limit 40 → 80 % over the first half of the reel (`REEL_KP`, `REEL_TQ`) | soft arms let the bodies sit 15-50 mm apart in 1.5 N gusts, so they arrived off the cones (both v3 misses). Soft through the clasp and untwist is kept: stiff arms there gave 3-7° of twist |
| **Seat check waits up to 1 s and pushes 12 N instead of 6 N while it waits** (`SEAT_WAIT`) | the one-shot check at the end of the reel failed runs that were 0.4 mm short |
| **Missed clasp, seat or lock → retry** (up to 2, `RETRY`): claws open, stiffness ramps back over 0.6 s, bodies back to 0.20 m, hands back to the stand-off, steering paused, then line up and close again | before, any miss was an abort. On the v3 settings it turned a seat miss into a lock (gust seed 6, +9 s); seed 4 still failed its second try. Not needed in any of the v4 batches below |
| **Shorter timeline**: clasp hold 0.9 → 0.6 s, untwist 1.0 → 0.4 s (two clasps leave little twist), reel 2.6 → 2.2 s, blade extension 0.7 × the time (`T_CLASP`, `T_TWIST`, `T_REEL`, `EXT_SCALE`) | the full compression (reel 1.8 s, extension 0.6 ×) locked too but hit 100 % thrust in 3 of 6 gust runs; this middle set in 2 of 6, the old timeline in 1 of 8 |
| Tried and dropped: stiffer station keeping for B (kp 16 / 25) | 25 went unstable, 16 no better |

**Dock alone:**
| Case | v3 | v4 |
|---|---|---|
| 1.5 N rms, seeds 1-8 | 4 of 6 lock (5 of 7 with seed 7) | **8 of 8 lock**, no retries, seated twist 0.03-0.26° (old timeline); **6 of 6** with the new timeline, lock 7.5 s (9.3 s in the worst seed) |
| 0.5 N rms, seeds 1-6 | 6 of 6, lock 9.4 s | **6 of 6, lock 7.5-7.6 s**, servos ≤ 53 % of stall, thrust ≤ 91 % |
| claw-props at 85 % / 80 % of 26.5 N | locks / falls | locks (peak 100 %) / falls: unchanged, still needs the current build's 28 N ceiling |

**Connect, same 13 starts, 0.5 N rms (`mc6.sh`): 13 / 13 lock, 16.7-18.7 s from "connect" to lock (v3: 18.6-20.5 s).** Seated twist 0.07-0.16° (v3: about 0.2°).
| Case | Meet (s) | Worst twist clasp→seated | Worst offset in the reel-in | Twist when seated | Worst servo (× stall) | Peak thrust | Connect to lock (s) |
|---|---|---|---|---|---|---|---|
| show | 9.2 | 1.07° | 11.6 mm | 0.078° | 39 % | 88 % | 16.7 |
| rand1 | 9.2 | 0.74° | 18.5 mm | 0.082° | 40 % | 91 % | 16.7 |
| rand2 | 9.2 | 1.12° | 11.4 mm | 0.076° | 39 % | 88 % | 16.7 |
| rand3 | 9.3 | 0.83° | 16.2 mm | 0.066° | 40 % | 88 % | 16.8 |
| rand4 | 9.7 | 1.10° | 14.4 mm | 0.065° | 39 % | 88 % | 17.2 |
| rand5 | 10.0 | 1.06° | 9.1 mm | 0.066° | 39 % | 88 % | 17.5 |
| rand6 | 9.2 | 1.35° | 12.5 mm | 0.074° | 59 % | 88 % | 16.7 |
| rand7 | 9.2 | 0.93° | 9.3 mm | 0.068° | 42 % | 88 % | 16.7 |
| rand8 | 9.5 | 0.82° | 10.3 mm | 0.070° | 39 % | 88 % | 17.1 |
| rand9 | 9.2 | 0.81° | 10.7 mm | 0.074° | 39 % | 88 % | 16.7 |
| rand10 | 9.2 | 1.36° | 12.5 mm | 0.077° | 39 % | 88 % | 16.7 |
| rand11 | 11.1 | 1.44° | 17.2 mm | 0.160° | 58 % | 90 % | 18.7 |
| rand12 | 9.2 | 1.15° | 10.4 mm | 0.070° | 61 % | 88 % | 16.7 |
Video: `cephalo1_connect_v4.mp4`.
Still open: the meet (9.2-11.1 s) is now the longer half; the 80 %-thrust case; one gust seed (4) needs 9.3 s and touches 100 % thrust.

## v3: the hands are the arms' own fans, on the real arms (2026-11-13; Forest: "the real fans connecting, not the added tubes")
Until v2 each hand in the dock sim was a free 3-axis positioner (800 N/m, 6 N per axis) carrying the claw on a short stub, and the video drew the arm only part way plus a coloured tube to the claw. **Now (`claw6.py`) each hand is the arm's own pod: cephalo4's 8 servo-in-link joints from the body to the spigot (STS3250 root, 7 × STS3215, position servos limited to stall torque, reflected rotor inertia, real link masses: 985 g per hand arm with pod and claw), and on the spigot the same F90 + XL claw-prop the drone flies on.** The arm firmware runs damped-least-squares IK on the arm's own kinematics at 500 Hz (hub position + full pod orientation, nullspace pull to the collision-checked `claw_pose.py` pose); the tip camera's line-up correction feeds that target. Nothing is added to the robot.
New control details forced by the real arms:
- **Arms go soft once clasped:** servo P gain to 15 % and torque limit to 40 % of stall at the clasp (STS servos can set both). With stiff arms the two flying bodies fight through them: twist in the clasp 2.7-7° instead of ~1°, and in 1.5 N gusts the pair went unstable (120 mm, servos at stall).
- **Close in faster:** 0.35 s from the 115 mm stand-off to contact (was 0.6 s), so the hubs don't drift apart again before the fingers close.
- The steering gain stays at 12 /s: 30 /s made the arm-reaction ↔ body loop unstable.

Dock alone (`claw6.py`, 6 gust seeds each): **0.5 N rms: 6 / 6 lock**, servos ≤ 47 % of stall, peak thrust 85-90 %. **1.5 N rms: 4 / 6 lock** (+ seed 7: lock), the 2 misses abort safely ("not seated on the cones") with the pair flying. Thrust: 85 % of the 26.5 N estimate locks (peak 98 %), 80 % does not (unchanged from v2). The current build in `mission-fly-then-run.md` (2 packs) gives the claw-props a 28 N ceiling; 80 % of that is 22.4 N, about the 85 % case, which locks.

Connect, same 13 starts, 0.5 N rms (`mc6.sh`): **13 / 13 lock**, 18.6-20.5 s from "connect" to lock.
| Case | Meet (s) | Worst twist clasp→seated | Worst offset in the reel-in | Twist when seated | Worst servo (× stall) | Peak thrust | Connect to lock (s) |
|---|---|---|---|---|---|---|---|
| show | 9.2 | 1.23° | 8.9 mm | 0.207° | 39 % | 89 % | 18.6 |
| rand1 | 9.2 | 1.07° | 9.2 mm | 0.153° | 39 % | 89 % | 18.6 |
| rand2 | 9.2 | 1.29° | 9.0 mm | 0.216° | 39 % | 89 % | 18.6 |
| rand3 | 9.3 | 1.04° | 8.6 mm | 0.207° | 40 % | 89 % | 18.7 |
| rand4 | 9.7 | 1.26° | 8.9 mm | 0.197° | 39 % | 89 % | 19.1 |
| rand5 | 10.0 | 1.20° | 9.1 mm | 0.196° | 39 % | 89 % | 19.4 |
| rand6 | 9.2 | 1.49° | 9.1 mm | 0.194° | 59 % | 89 % | 18.6 |
| rand7 | 9.2 | 1.07° | 9.1 mm | 0.183° | 42 % | 89 % | 18.6 |
| rand8 | 9.5 | 0.92° | 9.0 mm | 0.209° | 39 % | 89 % | 18.9 |
| rand9 | 9.2 | 0.95° | 9.0 mm | 0.211° | 39 % | 89 % | 18.6 |
| rand10 | 9.2 | 1.57° | 9.0 mm | 0.193° | 39 % | 89 % | 18.6 |
| rand11 | 11.1 | 1.57° | 14.7 mm | 0.442° | 40 % | 91 % | 20.5 |
| rand12 | 9.2 | 1.32° | 9.0 mm | 0.193° | 61 % | 89 % | 18.6 |

Against the ideal positioner (v2): the frame lock is looser (twist ~1.2° instead of 0.1-0.4°, seated 0.2° instead of 0.001°) because real arms are compliant, and softened on purpose after the clasp. That is about what one hand on an ideal positioner gave; the cones and latch take it to zero at the lock either way.
Video: `cephalo1_connect_realarms.mp4` (hand arms drawn from the simulated joint angles; claws from `xlclaw_cad.py`, the Snap-Digit CAD × 1.25 on the F90).

## Fixes along the way
- First flip path: hubs lined up along the roll axis mid-roll → almost no roll authority, 0.4-0.6 m tracking error, props saturated. Fixed with the staggered axis crossing + centroid term (≤ 0.18 m).
- Arm-arm interference (−35 mm) and arms through other props' discs → clearance and disc terms in the IK.
- Settle switched off prop 0 and arm 6 too early → arm-0 prop stops 0.8 s before the settle, gate threshold 10 → 5 mm.
- Slower flip (5.0 s) did not reduce saturation (0.68 s vs 0.46 s) → kept 4.2 s.

## Limits (honest)
- **One prop hits 100 % for ~0.5 s mid-flip** in most cases (B, when arm 5 is gated). Margin there is thin; a heavier payload would need a slower flip or a lighter B.
- Arm joints are kinematic in the meet sim: arm reaction torques and the change of inertia while arms move are ignored. The servos' speed to follow the flip path (~180° of roll in 4.2 s) has not been checked against STS3032 speed under load.
- Lower drone always flips; starts closer than 1.2 m in plan were not sampled (the planner would need a separation step first).
- Gusts 0.5 N rms only in the meet (the dock alone was tested to 1.5 N).
- Ground not modelled: lowest point was rand5, B's body origin at 0.24 m. A real planner needs a minimum altitude (≥ 0.8 m) for the flip.
- No wake interaction between the two drones (B flies up into A's downwash in the last 0.8 m).

## Open items
1. Servo speed/torque check along the flip path (`body4.py` joint model).
2. Downwash of A on B during the rise.
3. Minimum-altitude constraint and a separation step for close starts.
4. Either drone flips (choose by height and battery).

## Run it
`python3 flip5_path.py` (≈ 20 min) → `python3 flip5_check.py` → `python3 flip5_settle.py` → `bash mc5.sh` (meet + dock for show, rand1-12) → `python3 connect_video.py show|grid chunk <i> <n>`, then `join <n>`.
