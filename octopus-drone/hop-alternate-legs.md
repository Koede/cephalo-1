# Bounding hop on alternate arms: legs 1, 3, 5, 7 hop while 2, 4, 6, 8 fly (2026-11-12)

Ask (Forest): make it able to hop with 4 arms, where 1, 3, 5, 7 hop and 2, 4, 6, 8 fly. Follow-up the same day: "maybe it's not enough hop to take off". The hops were made about twice as high and longer; see "Bigger hops" below. That is now the default.
Numbering: Forest's 1..8 = arms 0..7 in the code. Legs are arms 0, 2, 4, 6 (a square stance); flyers are arms 1, 3, 5, 7.
Code: `claude/code/hop_alt.py` (`python3 hop_alt.py [n_hops] [step_m]` → `hopalt.npz/.json`; `HA_APEX=0` with `HA_STEP=0.35 HA_LIFT=0.07 HA_VLZ=0.5 HA_VLX=0.35 HA_BOOST=0.2 HA_PSHARE=0.85 HA_TPUSH=0.4 HA_AXY=3` reproduces the first, low hop). It subclasses `hop4.Hop`, whose ground thrust law is now an overridable `ground_wrench()`; `hop4` output is bit-identical after that refactor. `hop_checks.py hopalt.npz`. Video: `HOP_NPZ=hopalt.npz HOP_OUT=<name>.mp4 HOP_BASE=1 HOP_HEAD=-22.5 HOP_TITLE="..." python3 hop_video.py chunk i n` / `join n` (arm numbers shown 1..8). Videos: `cephalo1_hop_alternate.mp4` (low hops), `cephalo1_hop_alternate_big.mp4` (default). It runs on the `claude/code/hop_core/` working copies, as `hop4` does (see `hop-rear-to-front.md`).
Robot: rev 4 + XL 7.5 in claw-props, 1 pack, STS3250 at j1, 10.91 kg. Values marked (est.) are estimates.

## Why this split works so much better than rear-to-front
- Every flyer sits between two legs, so the 4-flyer thrust centroid stays on the body axis.
  - No arm changes role in the air, so there is no thrust vectoring and no rearing.
  - Body pitch stays within ±1.4°, against up to 25° in the rear-to-front hop.
- The flyers' spin pattern is −, +, −, +, so the rotor torques cancel.
- The flyers use the candle pose from quad mode (`quad-mode-and-power.md`): claw axes vertical, hubs at r 0.30 m and 0.36 m above the plate.
- **Hop heading −22.5°** (along flyer 8, between legs 1 and 7). Along +x, leg 1 led alone and took every landing (1.0 × stall at its j4). On the diagonal, legs 1 and 7 lead and legs 3 and 5 push, as a symmetric pair each.

## Sequence (`hop_alt.py`, default: 4 hops of 0.45 m asked)
| t (s) | Phase |
|---|---|
| 0-0.9 | Stand on 8 feet, EDF to 33 N |
| 0.9-3.4 | Flyers unfurl to the candle pose: 2+6 first, then 4+8 0.9 s later. The robot stands on the rest; the claw-props take up to 62 % of the weight with the EDF |
| 3.4-4.0 | Crouch 6 cm on the 4 legs |
| per hop | **Push** (0.45 s planned): legs extend at ≤ 130°/s while claw-props + EDF carry 75 % of the push load (+20 % boost). The legs carry the rest, so they push for longer before lift-off is sensed. **Air** (~1.43 s): the CoM rises 15 cm above its lift-off height over 0.75 s, then comes down to the touchdown point over 0.9 s, arriving at −0.15 m/s; horizontally it follows one minimum-jerk glide. Each foot tucks 12 cm up and swings forward on a body-frame arc to its next stand spot (IK on the measured body); the flyers lean for the forward speed, capped at 1.6 m/s². **Touch**: each foot is latched only on felt contact; the body sinks 5 cm into the legs over 0.48 s while its speed fades. The next push waits until all 4 feet carry ≥ 20 % of the weight and the body has stopped sinking |
| 12.8-18.1 | After the 4th landing, flyer pairs hand their load to the feet (0.5 s) and swing down onto their stand spots (2.1 s each pair). The robot stands on 8 feet; claw-props and EDF spool down |

## Bigger hops (default) vs the first low hops
| | Low (first version) | Big (default) |
|---|---|---|
| CoM apex / in the stand | 0.43 / 0.30 m (+13 cm) | 0.55 / 0.30 m (**+26 cm**) |
| Time in the air per hop | ~0.68 s | **~1.43 s** |
| Hop period | ~1.31 s | ~2.27 s |
| Travel over 4 hops | 1.18 m (asked 1.40) | **1.82 m** (asked 1.80) |
| Foot tuck in the air | 7 cm | 12 cm |
| Touchdown speed (forward / down) | 0.3-0.5 / 0.12-0.21 m/s | 0.12 / 0.22-0.27 m/s |
| Worst servo | 0.80 × stall (touch) | 0.80 × stall (touch) |
| Claw-props saturated | 0.71 s | 0.25 s |
| Battery over the run | 100 → 90 % (15 s) | 100 → 86 % (18 s) |

**Why the hops can't be much bigger: thrust.** In this mode only 4 claw-props + the EDF lift: about 4 × 26.5 + 33 = 139 N against 107 N of weight, T/W 1.30 at the sagged pack voltage.
- Keeping ~15 % of the claw-prop range for attitude control leaves ~1 m/s² of upward acceleration.
- The servo legs add up to ~0.5 m/s at the push. The torque-speed line caps the leg extension at ~130°/s under load.
- So a hop is a powered climb plus a controlled fall, not a ballistic leap.
- A first try at a 25 cm rise in 0.55 s saturated all 4 claw-props for 1.9 s. They lost attitude authority (24° error), landed at 0.85 m/s and stalled servos.
- A taller hop, or one that turns into real take-off, needs the other 4 arms' claw-props too (8 + EDF: T/W ~2.3). That is a different motion: either all 8 fly, or the legs unfurl into thrusters in the air.

## What it took (findings)
1. **Stiff position-servo legs bounce if the feet are aimed below the floor.** Aiming 3 cm under the floor made the robot rebound 4 cm and land a second time at 0.39 m/s (1.0 × stall).
   - The feet now aim at the floor surface and reach at most 2.5 cm further, slowly, while they feel for it.
   - The planned sink speed at touchdown is 0.15 m/s.
   - In the big hops, a 0.7 s descent still landed at 0.24-0.38 m/s (0.99 × stall); 0.9 s brought it to 0.22-0.27 m/s and 0.80.
2. **The claw-props must not stop the fall: the legs do.** Feeding the absorption deceleration into the thrust lifted the body off its feet again (thrust > weight).
   - Thrust now gets only a share of the weight, plus a 10 % cushion that fades over the absorption.
3. **Latch only on felt contact.** A timeout latch put feet "down" in mid-air after a bounce. The next push then started while the body was still falling.
4. **The push is thrust-led but leaves the legs real work.** Legs ≤ 130°/s; air swings 150°/s, 1000°/s². Every joint stays inside the servo torque-speed line.

## Results, big hops (full-robot MuJoCo, 1 pack at 100 %)
| Phase | Worst servo (× stall) | Gear load (of 3× stall, est.) | Clutch slip | Attitude error | Claw-props saturated |
|---|---|---|---|---|---|
| Flyers up | 0.57 | 0.39 | 0.2° | 0.1° | 0 s |
| Crouch | 0.22 | 0.10 | 0.0° | 0.1° | 0 s |
| Push (×4) | 0.46 | 0.35 | 0.1° | 0.8° | 0 s |
| Air (×4) | 0.68 | 0.37 | 0.1° | 1.6° | 0.22 s total |
| Touch (×4) | 0.80 | 0.40 | 0.1° | 1.8° | 0.03 s |
| Flyers down + stand | 0.61 | 0.24 | 0.2° | 0.9° | 0 s |

- **Torque-speed line:** 0 of 1678 frames above it; worst 0.94 (leg 5 j0 at 136°/s, 0.68 × stall, in the air).
- **Battery:** pack ≥ 20.6 V, peak 222 A, 100 → 86 % over 18 s, roughly 2.5 % per big hop.
- **Clearances:** arm-arm ≥ 81 mm, arm-body ≥ 19 mm, arm structure ≥ 105 mm above the floor, spinning discs ≥ 215 mm from other arms.

## Open
- Hop into flight: in the last hop, unfurl legs 1, 3, 5, 7 in the air into thrusters. This is symmetric, so unlike rear-to-front it needs no rearing or vectoring.
- Turning while hopping, uneven ground, and hopping down/up a step (the touch is already sensed).
- Battery: not tested below 100 % or with 2 packs.
- Real feet sense contact by servo load + tip IMU / ToF, not contact force.
- Swapping groups (hop on 2, 4, 6, 8 with 1, 3, 5, 7 flying) is the same code with the lists and heading exchanged; not run yet.
