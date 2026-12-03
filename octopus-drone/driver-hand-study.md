# Driver hand for the desk arm: option study and decision (2026-11-20)

Ask (Forest): "a new hand just for this that is more of a 3point finger that can clasp in and become a drill bit driver". Thirteen principles were compared in two rounds (figures `driver_hand_study.png`, `driver_hand_study2.png`, scripts `driver_hand_study.py`, `driver_hand_study2.py`; sent in the chat, not in the Project). **Decision: D, the iris chuck.** CAD build started 2026-11-20; results go in a separate doc.
All masses and torques below are estimates from the study, not from CAD. Arm load = worst joint (root, STS3250) share of rated torque in the flat reach on the real-parts arm, (1.82 + m g (0.441 + c)) / 1.63 with hand mass m and its centre of mass c beyond the hand base.

## What the hand must live with (arm side, from `arm-real-parts.md`)
- The arm reacts about 1 N m continuously and 2.9 N m peak about the tool axis, and pushes only about 8 N along it: small screws and light drilling in wood or plastic.
- Mounts on the coupler rev B hand base; contacts: 12 V, GND, servo data, return, hand ID pins and three 4 mm bullets.
- hand3 on this arm: 396 g, 2.31 x rated in the reach.

## Options
| | Principle | Mass | Arm load | Verdict |
|---|---|---|---|---|
| 0 | Keep hand3 | 396 g | 2.31 | does not drive a bit |
| A | Stock keyless chuck on a gearmotor | 330 g | 2.11 | not a hand |
| B | Three 2-joint fingers on a spinning hub, fingertip V-flats on the hex | 280 g | 1.94 | most parts; out |
| C | Still fingers + spinning hex socket in the palm | 275 g | 1.93 | 4 actuators, fingers are not the chuck; out |
| **D** | **Iris chuck: three cam fingers swing in around the axis; one gearmotor closes and spins them, a brake holds the scroll ring** | **215 g** | **1.75** | **chosen** |
| E | Fingertip thirds close into one hex stub | 270 g | 1.91 | about 0.2 N m; out |
| F | hand3-mini (three tendon fingers) on a geared spindle | 260 g | 1.88 | heavier, cords on a spinning hub; out |
| G | Sleeve collet claw (leaf fingers squeezed by a sliding sleeve) | 205 g | 1.72 | runner-up; leaf fingers likely need spring steel |
| H | Plain gripper picking up a bought powered screwdriver | 120 g + tool | 1.46 / 1.96 with tool | button and charging; out |
| I | Wrist roll (STS3215 motor mode, 45 rpm, 2.94 N m stall) + spring gripper | 145 g | 1.54 | lightest screw driver, cannot drill; third choice |
| K | Three roller fingertips | 190 g | 1.68 | about 0.1 N m on a bit; out |
| L | Two swap-on heads | 150 g | 1.55 | coupler collar is turned by hand; out |
| M | Impact spindle add-on (B, D, F, G) | +40 g | 1.87 on D | later upgrade |

## Why D
The fingers are the chuck, the drive torque tightens them on the bit, one motor closes and spins, fewest parts for a hand that can also drill lightly. Cost accepted by Forest: it pinches (centred three-point, up to about 60 mm) and does not wrap.

## Bought-part data looked up for the study
- Pololu 25D HP 12 V gearmotors, 91 g, 5 A stall: #3203 20.4:1, 500 rpm no-load, 7.4 kg cm stall; #3207 99:1, 100 rpm, 29 kg cm (pololu.com).
- Feetech / Waveshare ST3215 12 V: 45 rpm no-load, 30 kg cm, motor mode available (waveshare.com).
