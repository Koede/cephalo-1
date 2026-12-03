# Hop off 2 legs with 6 arms flying (2026-11-12)

Ask (Forest): "It might need to be 6 arms are flying, and then it hops off 2, like pushes down and hops off." This came after the 4-leg bound (`hop-alternate-legs.md`), whose 4 claw-props + EDF only reach T/W 1.3.
Numbering: Forest's 1..8 = arms 0..7. **Legs: Forest's 1 + 5 (arms 0 + 4)**, the same opposite pair the body4 take-off stands on last. **Flyers: Forest's 2, 3, 4, 6, 7, 8 (arms 1, 2, 3, 5, 6, 7)** in the rev 4 tulip flight pose.
Code: `claude/code/hop_alt.py` with `HA_MODE=two`. Settings used:
`HA_MODE=two HA_HEAD=-67.5 HA_SHARE=0.85 HA_PSHARE=0.8 HA_APEX=0.25 HA_TUP=0.65 HA_TDN=1.1 HA_VTDZ=-0.12 HA_TABS=0.6 HA_STEP=0.5 python3 hop_alt.py`
Then `hop_checks.py hopalt.npz`. Video: `cephalo1_hop_two_legs.mp4` (`HOP_BASE=1 HOP_HEAD=-67.5`). It runs on the `claude/code/hop_core/` working copies.
Robot: rev 4 + XL 7.5 in claw-props, 1 pack, STS3250 at j1, 10.91 kg.

## Why 6 flyers
- Thrust: 6 claw-props + EDF ≈ 6 × 26.5 + 33 = 192 N against 107 N of weight, T/W 1.8 (4 flyers: 1.3).
- The flyers come in opposite pairs (2+6, 3+7, 4+8 in Forest's numbers), so their thrust centroid stays on the body axis and the body stays level (±0.8°).
- On 2 feet the robot is a balance on a line. The claw-props hold roll and pitch: the attitude error stays ≤ 2.3° through every push and landing.
- **Heading −67.5°**, perpendicular to the foot line: the two feet push side by side, like a person jumping forward with feet together.

## Sequence (4 hops of 0.5 m asked)
| t (s) | Phase |
|---|---|
| 0-0.9 | Stand on 8 feet, EDF to 33 N |
| 0.9-4.3 | Flyer pairs unfurl 0.9 s apart (2+6, 3+7, 4+8). The thrust share rises as feet leave: 85 % of the weight is on claw-props + EDF once only legs 1 + 5 stand |
| 4.3-4.9 | Crouch 6 cm on the 2 legs |
| per hop | **Push**: the legs push down and extend (≤ 130°/s) while thrust carries 80 % of the push load (+20 % boost); lift-off is sensed after ~0.15-0.18 s. **Air** (~1.53 s): the CoM rises 25 cm above lift-off in 0.65 s, then descends over 1.1 s, arriving at −0.12 m/s. Both feet tuck 12 cm and swing to their next spots. **Touch**: each foot latches on felt contact; the body sinks 5 cm over 0.6 s. The next push starts once both feet carry ≥ half their share of the load and the body has stopped sinking |
| 14.1-21.8 | Flyer pairs hand their load to the feet and swing down. The thrust share drops as each pair lands. The robot stands on 8 feet; claw-props and EDF spool down |

## Results (full-robot MuJoCo, 1 pack at 100 %)
| | 2 legs + 6 flyers | 4 legs + 4 flyers (big hops) |
|---|---|---|
| CoM apex / in the stand | 0.67 / 0.30 m (**+37 cm**) | 0.55 / 0.30 m (+26 cm) |
| Time in the air per hop | **1.53 s** | 1.43 s |
| Distance over 4 hops | **2.07 m** | 1.82 m |
| Touchdown speed down | 0.21-0.27 m/s | 0.22-0.27 m/s |
| Worst servo, hopping (push / air / touch) | 0.32 / 0.53 / **0.79** | 0.46 / 0.68 / 0.80 |
| Claw-props saturated while hopping | **0 s** | 0.25 s |
| Battery | 100 → 84 % (22 s), peak 233 A, ≥ 20.2 V | 100 → 86 % (18 s) |

**Per phase, 2 legs:**
- flyers up: 0.92 × stall (arm 5 j0 as the first pair unfurls, 2 frames);
- crouch 0.17;
- push 0.32;
- air 0.53;
- touch 0.79 (leg 1 j4);
- final 0.84.
- Clutch slip ≤ 0.6°.
- Gear load ≤ 0.39 of the 3 × stall limit (est.).

- **Torque-speed line:** 0 of 1754 frames above it; worst 0.93 (arm 6 j6 as it swings down at the end).
- **Clearances:** arm-arm ≥ 81 mm, arm-body ≥ 19 mm, arm structure ≥ 105 mm above the floor, spinning discs ≥ 149 mm from other arms.

## Findings
- **Two legs landing need a slower arrival.** With a 0.9 s descent (−0.32 to −0.38 m/s at touch) leg 1's j4 hit 1.0 × stall for 41 frames. A 1.1 s descent at −0.12 m/s planned, with a 0.6 s absorption, brought it to 0.79.
- **The "ready to push" test must scale with the thrust share.** The 4-leg test (feet ≥ 20 % of the weight) can never be met when the claw-props carry 85 %; the robot waited on the floor forever. It is now half the feet's planned share.
- **Hand the weight back to the feet as the flyers come down.** Keeping the 85 % thrust share while flyer pairs landed saturated the last claw-props for 0.87 s. The share now falls with the number of arms still flying.
- The push is short and mostly thrust: the legs do the "push down" and set the direction; the claw-props do the climbing. Hop height is set by the thrust budget, not the legs (servo speed line ~130°/s under load).

## Open
- Hop into flight: on the last hop, unfurl legs 1 + 5 in the air → 8 claw-props, T/W ~2.3.
- Turning, steps and uneven ground (touch is sensed).
- Lower charge / 2 packs not tested.
