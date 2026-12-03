# Finger driver hand (option 5), built as real parts — 2026-11-20

Chosen in `claude/driver-hand-fingers-study.md`; replaces the iris chuck (`claude/driver-hand-iris.md`) as the desk arm's driver hand. CAD and checks by an agent; code in `finger_driver_hand_code.zip` (finger_kin.py, finger_hand_cad.py, finger_hand_checks.py/.json, finger_hand_bom.md, finger_hand_wiring.md, finger_anim.json, arm_finger.py), STLs in `finger_driver_hand_stl.zip` (sent in chat; not yet saved file by file in the project). Nothing is a bench result.

## Design
- Frame does not spin. Hand base identical to the iris hand's (coupler rev B).
- Spindle: Waveshare ST3215-HS (1.96 N·m stall, 106 rpm) → horn, 4 × M2 → printed spindle in 2 × 6702ZZ → hex bore on the shank of a Wera 893/4/1 K magnetic bit holder, M2 grub screw.
- Three fingers at 120°, two links each, one Feetech STS3032 per finger (4.5 kg·cm stall / 1.5 rated, 1.2 A, 4.8–6 V, 20 g, 41.66 USD RobotShop) through a printed 10:22 spur stage (module 1.5, 319° of servo travel). Sector gear and proximal link share a 3 mm dowel; a coupler folds the distal up to 88° when the proximal is blocked; steel stop pin + O-ring keep it straight in free motion.
- 6 V for the finger servos: Pololu D42V55F6 (5.5 A). No controller in the hand; all four servos on the arm's STS bus. Hand-ID 27 kΩ (proposal).
- 10 different printed parts, 20 pieces, each one watertight body.
- Finger servo rejected: SC09 (2.3 N rated even geared), STS3045M (hand ≈ 325 g), Dynamixel XC330-T288 (second protocol), Power HD-1810MG PWM (needs a controller).

## Numbers
| | Value |
|---|---|
| Mass | 280.2 g (87 printed + 193 bought; about 33 g of it estimated). Target 272 missed, cap 300 met |
| Centre of mass | 47.9 mm from the hand-base face, 3.0 mm off axis |
| Length | fingertips 142.5 mm closed; bit tip 110 mm (25 mm bit) / 135 mm (50 mm bit); holder nose 99.5 mm |
| Radius | 43.6 mm closed, 63.2 mm at 110 mm opening, 83.9 mm fully open |
| Opening | 0–163.5 mm; tips meet on the axis |
| Fingertip force | 5.39 N rated / 16.2 N stall on the axis; lowest 4.83 N rated at 58 mm opening |
| Payload, friction 0.3 | 0.49 kg rated on the axis, 0.44 kg at 58 mm |
| Payload by form | 30 mm cylinder 0.52 kg; 60 mm ball 0.79 kg (rated) |
| Drive torque | arm's 1.0 N·m continuous governs; spindle stall 1.96 N·m peak; lowest resin safety factor in the spindle path 2.6 at 1.96 N·m |
| Finger strength | lowest safety factor 2.1 (frame stop bosses, servo stalled on a stop); gear teeth 2.8–3.1 |
| Bearings | static safety factor 8.7 under 8 N at a 50 mm bit tip |
| Tightest clearance | 0.91 mm (range math, 1430 states of one finger); mesh cross-check 0.22 mm near a stop boss |
| Pin current | 4.42 A all stalled (margin 1.18 on 5.2 A); 1.61 A driving at 1 N·m |
| Bought parts | 228 USD (205 read on seller pages) |

## Misses and limits (known)
1. Mass 280 g, not 272 g.
2. Steadies a screw on a 50 mm bit only; on a 25 mm bit the pads meet 29.5 mm beyond the tip.
3. 60 mm ball is held on the distal links only (nibs 13 mm past the equator), not a full two-link wrap. 30 mm cylinder: one finger folds 29°, two fold 62°.
4. Wrapping needs the object on the holder nose: no bit or a 25 mm bit fitted.
5. 5 N continuous is met on the axis only; 4.8 N between about 20 and 80 mm opening.
6. Driving with a 25 mm bit needs the fingers fully flat: hand 168 mm across. With a 50 mm bit the bit stands 31 mm proud.
7. Host must limit each finger at the axis position when empty (beyond it the pads cross); folding with nothing in the hand can reach the bit or another finger (29 % of folded states). No hard stop on the fold.
8. A screw picked off the desk is gripped across the shank; the hand cannot put it on its own bit.
9. Longer than the iris hand: bit tip 135 mm vs 117 mm, centre of mass 47.9 vs 38.3 mm.

## On the arm (desk test `arm_finger.py`; hand collision shape = 44 mm radius cylinder to the fingertips)
| | Finger hand | Iris chuck | hand3 |
|---|---|---|---|
| Moving mass | 1.255 kg | 1.269 kg | – |
| Flat reach, joint 0 ÷ rated | 1.94 (hold 18 s) | 1.97 | 2.31 |
| Side lean | 1.89 | 1.91 | – |
| Cobra | 1.27 (59 s) | 1.28 | – |
| Look down | 0.66 | 0.67 | – |
| Z-park | 0.51, nothing moves on power cut, gap 1.9 mm | 0.53 | – |
| Random poses that collide | 5.1 % | 3.3 % | – |
| Demo run | peak 0.83 × stall, 9.31 A peak / 4.5 A mean, heating 0.80 | 0.84, 9.38 / 4.53 | – |
| End-of-life bank fold from reach + yaw | reaches park, bus min 8.1 V | reaches park | failed |

Drive test: 8 N push-back, torque reaction ramped to 1.96 N·m in stand tall, look down, cobra, reach, lean 20: nothing gives (twist ≤ 1.0°). All named poses clean on exact solids.

## To measure before printing
- STS3032: shaft and ear positions, case depth, 25T spline (pinion is printed onto it; drawn from the outline only). Seller pages disagree on encoder type.
- Wera 893/4/1 K: shank length (20 mm assumed), seat depth (14.5), mass (22 g): bit-tip and pad heights depend on them.
- ST3215-HS horn disc must be bought separately; dimensions as assumed for the iris hand.
- Gear efficiency (0.85), O-ring force, resin data, regulator output at 12 V in, grub-screw holder retention (≈ 75 N est.).
- Hand-ID value, coupler RETURN pin, data level of 6 V servos beside 12 V ones, spring-pin rating.
- Supply: STS3032 "on demand" at RobotShop; regulator "rationed" at Pololu.

## Open
- Fingers do not animate in the replay viewer (finger_anim.json exists for it); finger grasps are not yet simulated with contact on the arm.
- Wires and servo leads not in the collision check.
- cephalo4.py does not know this hand.
