# Chilo-1: centipede sibling of Cephalo-1 (plan, 2026-11-11)

Status: **plan only. Nothing here has been modelled or simulated yet.** Every number is a first-pass hand estimate built from Cephalo-1 rev 4 and the quad-mode/power doc; each one gets replaced when the model exists.

Name: **Chilo-1**, from Chilopoda (the centipede class), the same way Cephalo came from Cephalopoda. Alternates: Scolo-1 (Scolopendra), Myria-1 (Myriapoda).

## 1. Concept
- 6 body segments in a row, one leg pair per segment: **12 legs, 6 per side**.
- Segments joined by 2-DOF spine joints (pitch + yaw), so the body undulates, steers, rears up and drapes over obstacles.
- Legs are short 3-DOF limbs (coxa yaw, femur pitch, tibia pitch) instead of Cephalo's 8-joint tentacles.
- **It still flies.** The 12 legs split into the two alternating gait groups:
  - Group A (L1, R2, L3, R4, L5, R6): carry XL Snap-Digit claw-props (7.5 in, 28xx motor) at the tip.
  - Group B (R1, L2, R3, L4, R5, L6): plain feet.
- **Take-off and landing happen with all 6 group-B feet on the floor.** Group A lifts and points its props up while the robot stands statically stable on a zigzag of 6 feet. Cephalo-1's hardest problem (balancing on legs 0 + 4 during the 6-fan step) does not exist here.
- No EDF: there is no central dome to put it in, and 6 XL props are enough (below).

## 2. First-pass geometry (est.)
| Item | Value |
|---|---|
| Segment pitch | 120 mm → body ≈ 720 mm long |
| Segment | PETG box, ≈ 120 wide × 60 tall, 2 coxa servos + spine joint |
| Leg links | coxa 50, femur 110, tibia 150 mm |
| Stand | belly ≈ 110 mm above floor, feet ≈ 200 mm out from the centreline |
| Flight pose (group A) | femur out and level, tibia vertical, prop axis vertical; hub ≈ 220 mm from the centreline |
| Prop discs | r 95 mm; same-side flyers sit 240 mm apart → ≈ 50 mm disc gap; inner disc edge ≈ 65 mm outside the body wall |

## 3. Actuators (est.)
| Joint | Count | Servo | Why |
|---|---|---|---|
| Coxa yaw | 12 | STS3215 | low load |
| Femur pitch | 12 | STS3250 | flyer: 26.5 N peak × 0.11 m = 2.9 N·m, which is 1.0 × STS3215 stall but 0.59 × STS3250 stall (hover 0.28) |
| Tibia pitch | 12 | STS3215 | |
| Spine pitch | 5 | STS3250 | body bending |
| Spine yaw | 5 | STS3215 | |

Total **46 servos** (17 × STS3250, 29 × STS3215) against Cephalo-1's 64. Clutch set v1 is reused at the femur joints if the hit sims call for it (≈ 26 g each).

## 4. Mass, thrust, endurance (est.)
| Group | Mass (g) |
|---|---|
| 6 segments | 720 |
| Spine joints (10 servos + brackets) | 850 |
| 12 legs (3 servos + structure, STS3250 femurs) | 3230 |
| 6 XL pods at 190 g | 1140 |
| 2 × 6S 5000 mAh | 1620 |
| Electronics, wiring | 350 |
| **Total** | **≈ 7.9 kg** |

- Thrust: 6 × 26.5 N = 159 N at 21.3 V → **T/W ≈ 2.0**. Hover ≈ 13 N per prop, about half of the ceiling.
- Hover power with the power4 fit (P = 5.1 W·T^1.5): ≈ 1.45 kW props + servo bus → **≈ 7 min hover** on 2 packs at 80 % usable. Cephalo-1 quad mode was about 1 minute.
- The XL Snap-Digit is still unbuilt and unmeasured, exactly as for Cephalo-1.

## 5. Modes to build and film
1. Metachronal wave walk (the centipede ripple, ≥ 8 feet down).
2. Spine-steered turning and S-curve walking.
3. Rear-up and step/gap crossing (front segments lift, rear legs carry).
4. Take-off: group A unfurls in a head-to-tail wave while group B stands → hover → landing in reverse.
5. Hexa flight with spine flex (banana / S shapes for steering and squeezing through gaps).
6. Perch: land and curl the body around a pipe or branch.
7. Walk-work: front 1-2 leg pairs as hands, rear pairs stand.

## 6. Known risks to check first
- **Standing servo load.** 77 N on 6 feet (take-off stance, props off) = 12.9 N per foot; at 150 mm reach that is ≈ 1.9 N·m at the femur. Fine for STS3250 (0.39 × stall), which is the second reason for that servo there.
- **Rearing.** Three cantilevered segments ≈ 7 N·m at one spine pitch joint, above STS3250 stall (4.9 N·m). Rearing is limited to 1-2 segments unless legs or props assist.
- **Neighbour-leg collisions.** 120 mm pitch leaves roughly ±50 mm of stride before adjacent feet meet; the wave phase lag has to be chosen by the collision check, not by eye.
- **Prop spin pattern and yaw.** A zigzag hexa with all-left / all-right spin directions couples yaw into roll; the pattern is picked in the allocation study.
- **Spine in flight.** A 720 mm flexible body between thrust points can oscillate; spine servo stiffness vs. attitude loop bandwidth is checked in MuJoCo.
- **No roll DOF in the spine**, so self-righting from its back relies on legs + props. A roll joint at mid-body is the fallback.

## 7. Work plan
1. `chilo1.py`: parametric single source of truth (segments, spine, legs, pods, masses), reusing `geom.py`, `render.py`, `mjviz.py`, the STS3215/3250 envelopes and `power4.py`.
2. Pose optimisation (stand, flight, rear-up) + static joint loads, as in `poses4.py`.
3. Collision checks over all poses and gaits (leg-leg, leg-body, disc-disc, disc-leg), as in `states4.py`.
4. MuJoCo: wave walk, turning, step crossing. Servo load and rms tables.
5. MuJoCo: take-off on group B, hover, side/radial hits, landing, with battery sag. Prop spin pattern and allocation.
6. Videos of each mode in section 5.
7. Printable CAD: segment box, spine joint, leg cradles, pod mount; BOM with real fasteners.

## 8. Defaults chosen (change any of them)
- 12 legs (not 10); 6 segments.
- Props on 6 legs only. All 12 would add ≈ 1.1 kg and give flight redundancy plus role swapping.
- Group-B legs end in plain feet; small 6 in Snap-Digits as hands on the front pair are an add-on.
- No spine roll joint.
