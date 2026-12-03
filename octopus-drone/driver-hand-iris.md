# Driver hand: iris chuck (option D), built as real parts — 2026-11-20

Chosen from `claude/driver-hand-study.md` ("D it is"). Three jaws on a self-locking iris ring that clamp a 1/4 in hex bit, open as fingers, and spin as a chuck. CAD and checks were made by an agent; code is in `iris_chuck_hand_code.zip` (iris_kin.py, iris_hand_cad.py, iris_hand_checks.py, ring_fea.py, arm_iris.py), STLs in `iris_chuck_hand_stl.zip`. Not yet saved file by file in the project.

## How it works
- One spindle servo (Waveshare ST3215-HS: 1.96 N·m stall, 106 rpm, 2.4 A stall) turns a hub in 2 × 6705ZZ bearings. The hub carries the three jaws on shoulder screws.
- A ring sits around the jaws. A micro servo (Waveshare SC09 / SCS0009) drops a pawl into one of 24 windows in the ring skirt and holds the ring still. Spindle forward with the ring held = jaws close; reverse = open. Pawl out = the whole chuck spins.
- Fast zone (ring 88→58°): drive pins in jaw grooves swing the jaws 54.7→7.5 mm. Lock zone (58→0°): ring wedge pads (lead 5.2°) push the jaw noses 7.5→6.1 mm; self-locking, safety factor 2.2 at friction 0.2.
- Each jaw carries 2 hardened 2.5 × 6 dowel pins that sit on the hex flats.
- Electrical: both servos on the arm's existing bus. 12 V → spindle and Pololu D24V10F6 (6 V) → pawl servo. No controller in the hand. Hand-ID resistor 22 kΩ (proposal). Proposed bus IDs 21 (spindle), 22 (pawl).

## Numbers
| | Built | Study target |
|---|---|---|
| Mass | 294 g (169 g printed) | 215 g |
| Centre of mass from hand base face | 38.3 mm | – |
| Length to fingertips / bit tip (50 mm bit) | 87.6 / 117.4 mm | – |
| Radius | 40.5 mm | – |
| Drive torque limit (firmware) | 0.74 N·m | 1 N·m |
| Cam-out of the hex in the jaws | 1.71 N·m | – |
| Opening | 6.1–54.7 mm | 0–60 mm |
| Pinch per finger (fast zone) | 6.9 N at stall, 2.3 N rated (est.) | – |
| Closing time | 0.12 s no load, 0.42 s at 30 rpm | – |
| Bearing static safety factor (8 N at bit tip) | 9.3 | – |
| Clearances over the opening range | no collisions; tightest 0.39 mm | – |
| Bought parts / with resin | $82.83 / about $96 | – |

Limit of 0.74 N·m = safety factor 2 on the weakest printed section (resin behind the loaded pin in the jaw nose), with Resinify CarbonTough data-sheet values, print factor 0.8.

## Misses against the study (known, not hidden)
1. 79 g heavier than estimated: the ring (58.5 g upper) has to be solid; pocketed lobes tripled the deflection.
2. Torque limit 0.74 N·m, not 1 N·m. Ways up, not built: a stiffer filled resin for ring_upper and the jaws, or a steel hex socket in the hub so the jaws only centre the bit.
3. Does not close to zero (6.1 mm minimum) and stops at 54.7 mm.
4. Only objects of 6.1–7.5 mm are held by the self-locking wedge. Larger objects are held by servo torque through the pawl; with the pawl out they are released. So: grip anything up to 54.7 mm with the brake in, spin only hex bits / 6–7.5 mm shanks.
5. Run-out est. 0.5–1 mm at the tip of a 50 mm bit: fine for screws, not for precise drilling.

## On the arm (desk test, `arm_iris.py`, real link/tip bay/stand solids)
| | Iris hand | hand3 |
|---|---|---|
| Moving mass | 1.269 kg | – |
| Flat reach, joint 0 ÷ rated | 1.97 (hold 18 s) | 2.31 |
| Side lean | 1.91 | – |
| Cobra | 1.28 | – |
| Look down | 0.67 | – |
| Z-park | 0.53, nothing moves on power cut, smallest gap 1.9 mm | – |
| Random poses that collide | 3.3 % empty, 3.5 % with a 50 mm bit | – |
| Demo run | peak 0.84 × stall, bus 9.38 A peak / 4.53 A mean | – |
| End-of-life bank, fold from reach + yaw | reaches park, bus min 8.06 V | failed |

Drive test: 8 N push-back, drive-torque reaction ramped to 1.96 N·m in stand tall, look down, cobra, reach, lean 20. Nothing in the arm or stand gives (twist ≤ 1.0°, tight clutch line). The hand's 0.74 N·m limit governs, not the arm.

## To measure on the real parts before printing
- ST3215-HS: shaft offset 11.4 mm, horn disc 20 × 2.8 with 4 × M2 on 14 mm circle, horn thread, whether the horn is in the box, torque-limit register scaling.
- SC09: shaft position and ears (pocket drawn from the outline), horn hole radius (~4.8 mm).
- Bit groove position (9.0 mm from the shank end assumed) → rib height in `iris_hand_cad.jaw()`.
- Pad friction resin on resin (0.2–0.35 assumed; 0.12 greasy worst case) on printed coupons.
- The user's actual carbon resin properties; printer build volume (190 × 120 × 200 mm assumed).
- Data-line level of an SCS0009 on 6 V sharing the line with 12 V servos; coupler RETURN pin function; spring-pin rating (5.2 A assumed); hand-ID table.
- Prices marked est. in the BOM (bearings, shoulder screws, dowel pins).

## Open
- Coupler pad board for this hand not re-designed (taken as on hand3).
- Hand does not animate in the replay viewer (drawn closed on a bit).
- cephalo4.py does not know this hand yet.
