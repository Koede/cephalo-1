# Hop: push off the 4 rear claw-props, land on the 4 front ones (2026-11-11)

Ask (Forest): a render of Cephalo-1 hopping off four of the back propellers, leaping into the air and landing on the other four, in a realistic way.
Code: `claude/code/hop4.py` (the run), `hop_poses.py` + `hop_spec.json` (flyer / tuck poses), `hop_checks.py` (clearances + servo torque-speed line), `hop_video.py`. Video: `cephalo1_hop.mp4` (real time, then 1/10 slow-motion replays of the push-off and the touchdown).
Robot: rev 4 + XL 7.5 in claw-props (toes on the XL finger radius 95.3 mm), 1 pack, STS3250 at j1: 10.91 kg, W 107 N. Travel is +x. Rear arms 2, 3, 4, 5; front arms 6, 7, 0, 1. Values marked (est.) are estimates.

**Runs on the trimmed working copies in `claude/code/hop_core/`** (cephalo4 with `CEPH_CLAW_R`, sim4 core with `TORSO_XML`, body4 core with a no-argument `Body`, viz4 meshes, states4). Copy them next to `hop4.py` and run from that folder: `python3 hop4.py`, `python3 hop_checks.py`, `python3 hop_video.py chunk i n` / `join n`. `hop_poses.py` reads `poses4.json` (stand/flight angles from the rev 4 doc, `stand_h` 0.3165 m recomputed for the XL toes). Porting the hop into the full body4 as a skill is open.

## The idea: the roles swap in mid-air
The front claw-props are the thrusters at launch and the feet at landing; the rear claw-props are the feet at launch and the thrusters at landing.

| t (s) | Phase |
|---|---|
| 0-0.9 | Stand on 8 feet, EDF spools to 33 N |
| 0.9-2.3 | Front pair 0+7 unfurls (6 feet down) and takes load |
| 2.3-3.9 | Feet 1+6 are unloaded (sensed, < 12 N), then 1+6 unfurl. The robot balances on its 4 rear feet; the 4 front claw-props hold the nose up. Their thrust comes from the moment balance about the rear-foot centroid; the feet carry the rest |
| 3.9-4.6 | Crouch 7 cm on the rear legs, nose up 6° |
| 4.6-4.9 | Push: rear legs extend 17 cm up / 8 cm forward in 0.45 s while thrust carries ≥ 85 % of the push load (+25 % weight boost). Lift-off sensed when the rear feet carry < 8 N |
| 4.9-6.7 | Front-only flight. Rear legs tuck (0.45 s), then unfurl tip-first into thrusters (1.75 s), curling outward clear of 1/6. The body rears nose-up to −25° and the front claws lean forward up to 18° |
| 6.7-7.4 | All 8 claw-props up; front hubs move back to the tulip; the glide to a natural stop begins |
| 7.4-9.25 | Legs 0+7 reach down (2.1 s, IK-guided onto stand spots under wherever the body is); 6 claw-props carry |
| 9.25 | Touch felt on 0+7; feet latched; body sinks 2 cm into them |
| 9.6-11.5 | Legs 1+6 swing down onto their spots (rear claw-props hold the tail) |
| 11.5-14.3 | Rear pairs hand their load to the feet (0.5 s), then swing down: 2+5, then 3+4. Body rises to stand height; claw-props and EDF spool down |

Result: CoM apex 0.55 m (lift-off at 0.41 m), peak forward speed 1.4 m/s, peak climb 0.6 m/s. Travel 2.1 m. Lift-off to first touch takes 4.3 s, so this is a thrust-assisted leap rather than a ballistic hop: the servos cannot swap the arm roles faster.

## Why it has to be done this way (findings)
1. **The arms are 75 % of the mass.** Whichever group is flying alone has its thrust centroid far from the CoM: all 4 front hubs are ahead of it at launch, all 4 rear hubs behind it at landing. Without help the body pitches over. The first runs reached 36-45° of pitch error.
2. **Three things fix it at launch, and all are visible in the motion:**
   - **Flyer arrangement** (`hop_poses.py`): hubs 1/6 swing back over the shoulders (az ±95°, r 0.30), and 0/7 pull in over the dome (r 0.24, az ±38°).
   - **Rear legs tuck under the body** after the push.
   - **Thrust vectoring.** The front claw-props lean forward together (up to 18°). A forward pull at hub height, above the CoM, pitches the nose down, and it is also what throws the robot forward: the leap.
   - The lean is chosen together with the thrust split: a grid over the common lean, with a bounded least-squares split at each value, done at 100 Hz.
   - The body rears nose-up to −25° while the rear arms rise, because their mass goes back. More rearing means less lean and a shorter leap: −20° gave 2.2 m, −25° 1.3-2.1 m, −28° 1.1 m.
3. **Landing on the rear group alone does not work.** Static checks need 22-35° of backward lean. In the sim the body pitched to +30°, the rear claw-props cut out at the 40° permission limit, and it fell. The landing is therefore pairwise with ground support: all 8 claw-props glide down, 0+7 reach down while 6 claw-props fly, then 1+6 come down with 0+7 already holding.
4. **Hand the load over before an arm leaves.** Cutting the 3+4 claw-props as they began to fold dropped the tail: 9° nose-up, 29° clutch slip. Each rear pair now fades its thrust to 15 % over 0.5 s before it swings.
5. **Feet must land under the actual body, not the plan.** Using planned spots (the body had drifted 14-25 cm) put legs 0 and 2 at stall and gave 36° of clutch slip.
6. **The servo torque-speed line shaped the timings.** A 230°/s leg push was 2.5-2.7× over the line. The push is now thrust-led (legs ≤ 130°/s, 0.73× the line).
   - In-air limits are 150°/s and 700°/s². A tip-first unfurl keeps the heavy XL pod on a short lever; root-first put rear j2/j4 at stall.
   - Swing-downs take 2.1 s (they were 1.55 s at 1.6-1.8× the line).

## Results (full-robot MuJoCo, 1 pack at 100 %)
| Phase | Worst servo (× stall) | Gear load (of 3× stall, est.) | Clutch slip | Attitude error | Claw-props saturated |
|---|---|---|---|---|---|
| Front up (0+7, then 1+6) | 0.62 | 0.41 | 0.2° | 0.9° | 0 s |
| Crouch | 0.24 | 0.13 | 0.1° | 0.4° | 0 s |
| Push | 0.63 | 0.28 | 0.1° | 3.2° | 0.3 s |
| Air (role swap + glide + reach) | 0.92 (front flyer yaw j3, 8 frames > 0.9) | 0.37 | 0.1° | ≤ 20° during the swap (reference −25°), ≤ 3° once 8 claw-props are up | 1.6 s |
| Touchdown + 1+6 down | 0.66 | 0.24 | 0.2° | 1.3° | 0 s |
| Rear down + stand | 0.95 (arm 5 j5, 3 frames) | 0.41 | 3.3° | 6.7° | 0 s |

- **Battery:** pack ≥ 20.5 V, peak 232 A, 100 → 88 % charge.
- **Torque-speed line:** 9 of 1293 frames above it, all brief:
  - front flyer yaw j3 holding near stall in the front-only phase: 1.19×;
  - front unfurl at 180°/s: 1.06×.
  - Push 0.73×, touchdown 0.88×, settle 0.97×.
- **Clearances (`hop_checks.py`):**
  - arm-arm ≥ 74 mm;
  - arm-body ≥ 19 mm (an earlier tuck went 3 mm into the body);
  - arm structure ≥ 105 mm above the floor;
  - spinning discs ≥ 58 mm from any other arm.

## Limits / open
- The front-only phase is the thin spot: the flyers run near their ceiling (1.6 s saturated) with a 20° attitude error at worst. A lower charge or 2 packs would probably not make it. Not tested below 100 %.
- The 18° lean and the 1.4 m/s forward speed are the price of the swap; leap length is an outcome (1.1-2.5 m across the tunings), not a set value.
- Contact force stands in for foot sensing (real robot: servo load + tip IMU / ToF).
- Aerodynamic interaction of claws leaning over the dome is not modelled; EDF inflow under tucked legs is not modelled.
- Not yet a body4 skill; not yet run with the full body4 / sim4 files.
