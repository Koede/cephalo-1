# WIDEN: power, control, safety

Sub-function: store and switch energy, read Forest's intent while his index finger points, and keep every failure safe. Tags: (calc) from `/home/user/cephalo-1/hand-exo/study/calc/power_calc.py`, (looked up: URL), (guess). Frame as in the brief.

## Main findings

1. **Peak current sizes the battery, not capacity.** A 30 min session (20 M3x10 screws, 40 deploys, 10 wraps, LED glow, 5 min of laser) uses **~89 mAh** (calc). With 80 % usable depth and 80 % ageing/cold margin, that becomes **~140 mAh** (calc). But the motor, capped at 1 A by the DRV8830 at 6 V, draws **1.9 A from the cell**. Unlimited stall would draw **3.05 A** (calc, 85 % boost, guess). A typical 350–500 mAh wearable pouch is good for about 1–2C, so **0.35–1.0 A** (looked up: https://learn.adafruit.com/li-ion-and-lipoly-batteries/protection-circuitry). Every ordinary cell this small fails. Pick a high-C micro cell such as the BETAFPV BT2.0 300 mAh 30C: 8.28 g, 67.3x11.8x6.1 mm (looked up: https://betafpv.com/products/bt2-0-300mah-1s-30c-battery-8pcs). It gives ~80 min (calc). It has no protection board, so add a PCM and a fuse.
2. **The small boost board is too small.** The Pololu U3V16F6 limits input to 2 A instantaneous and 1.6 A typical (looked up: https://www.pololu.com/product/4942). Use the U3V40F6: 4 A continuous input (looked up: https://www.pololu.com/product/4013). Motor current must go **cell → PCM → fuse → boost**, never through the XIAO's battery pads.
3. **Hair can be pulled at the torque we need.** At 0.2–0.3 N·m, hair wound on a 4 mm bit (r = 2 mm) is pulled at **100–150 N** (calc). A torque limit cannot prevent this. Only a dead-man switch, a fast stop and spin-only-when-pointed can. At 200 rpm, a 50 ms stop still turns the bit **60°** (calc). Target **≤20 ms** (24°, calc), by shorting the motor (brake mode), not coasting.
4. **Heat limits duty more than energy does.** Stalling for 2 s heats the 9.5 g motor by 4.5 K. Stalling for 10 s heats it by 22 K. One 12 s screw at 0.2 N·m heats it by 8.7 K if no heat escapes (all calc). The ~13 % duty of a session (20×12 s in 30 min) averages ~0.19 W. That gives ~6 K steady-state if the heat spreads into a ~3300 mm² pod (calc). **The skin-contact limit is 41 °C design and 43 °C hard** (guess. 43 °C is a forum reading of IEC 60601-1 Table 24: https://elsmar.com/elsmarqualityforum/threads/iec-60601-1-11-1-3-e-test-criteria-temperature-measurements.80280/post-656378. CEM43 skin damage starts at 300–600 equivalent minutes at 43 °C: https://pmc.ncbi.nlm.nih.gov/articles/PMC9849420/figure/F0004. Moritz & Henriques 1947 is the burn time/temperature basis: https://pmc.ncbi.nlm.nih.gov/articles/1934304/. TS1 touch limits come from ISO 13732-1: https://japan.ul.com/wp-content/uploads/sites/27/2014/06/1_techbrief_touchtemp.pdf). Fit a thermistor on the motor can. Stop at 40 °C and lock out until it cools to 38 °C (guess). Keep a 1 mm air gap plus a TPU liner between the pod and the skin.
5. **"Pistol hand" puts the thumb on the curled middle finger.** With the index pointing, the thumb rests on the radial side of the middle finger's middle phalanx (guess, to be checked on Forest). A rocker there does not push the index off aim. A button on the index pushes it sideways when pressed.

## Recommended control mapping (thumb while the index points)

| Action | Input | Why |
|---|---|---|
| Tighten / loosen | Thumb **hold** rocker forward / back (ring on middle-finger middle phalanx) | Holding the rocker is the dead-man. Releasing it brakes in ≤20 ms. |
| Arm / disarm tool | Hold both ends of the rocker for 1.5 s (guess) | Hard to do by accident. The LED ring changes colour. |
| Torque step 0.05/0.1/0.2/0.3 N·m | Double-tap rocker back while not spinning | Haptic buzz count = step |
| Extend bit | Index straight (PIP angle sensor <15° flexion, guess) **and** armed | His words: "extend my finger" |
| Retract bit | Index curls >30° (guess), or fist detected, or disarm | Removes the knuckle spike (deploy.md finding 4) |
| Close wrap | Finger pressed into the cup, FSR above threshold for 0.3 s (guess) | His "press your finger down into" |
| Open wrap | Bit retracted + hold rocker back for 2 s, or mechanical pull tab | Always possible with power dead |
| Laser module | Single tap forward while the laser is docked; auto-off after 10 s (guess) | Class 2 (<1 mW) only (looked up: https://hps.org/hpspublications/articles/laser.html) |
| Battery tester | Automatic when its module ID is read | No input needed |

## Battery placement

| Place | Moment / feel | Heat on skin | Impact / pinch | Cable crosses a joint? | Verdict |
|---|---|---|---|---|---|
| Finger rail | +8 g at x≈60 adds ~0.005 N·m about the MCP (calc) | Directly on skin | Worst | No | No |
| Back-of-hand plate | Small | Over tendons, thin skin | Hits things | No | Second choice |
| **Dorsal wrist cuff** | Near zero | Over a 1 mm air gap | Moderate | Wrist only, with a strain-relief loop | **Choose** |
| Forearm or belt tether | Zero | None | Low | Yes. Snag risk. | Only with a magnetic breakaway |

## Options (6 distinct architectures)

| # | Option | How it works | Hand numbers | Pros | Cons | Killer risk |
|---|---|---|---|---|---|---|
| **A** | **Thumb-rocker gauntlet** (recommended) | XIAO nRF52840 Sense (BLE, IMU, PDM mic, BQ25101 charger 50/100 mA, looked up: https://wiki.seeedstudio.com/XIAO_BLE/) in the wrist cuff. BT2.0 300 mAh 30C cell + PCM + 3 A polyfuse (guess) + U3V40F6 + DRV8830 (1 A cap). Mapping as in the table above. | 2.2 A peak (calc), ~140 mAh needed (calc), 80 min (calc); cuff electronics ~25 g (guess); charge 300 mAh at 100 mA ≈ 3.5 h (calc) | Real dead-man. Works without a phone. One thumb. Cheap (~$45, guess). | Slow charge. Ring on the middle finger is one more part to put on. | Rocker ring catches or rotates on the finger, so the thumb misses. Key it to the wrap plate. |
| B | **Push-to-drive** (unusual) | No spin button. A strain gauge or a sprung sleeve with a hall sensor on the bit carrier reads axial push. Spin starts at >5 N push (guess) with the finger straight. Direction comes from wrist roll at the start (IMU: clockwise = tighten), like turning a real screwdriver. | 5 N start, 50 N design push (deploy.md); the bit stops the moment it leaves the screw | Most "Iron Man": just push and it drives. Cannot spin in free air, so hair risk is very low. | Needs a sliding stage that carries 50 N. Can't spin to check direction. Wrist-roll direction guess can be wrong. | Spins against skin when he pushes the fingertip on his own body. Needs skin/metal discrimination (capacitive) or a backup arm switch. |
| C | **IMU gesture + flex** | Finger-pod IMU + PIP hall sensor. Gestures: flick = deploy, wrist roll = drive, fist = stop. | LSM6DS3 accelerometer 9–85 µA (looked up: https://forum.seeedstudio.com/t/xiao-ble-sense-lsm6ds3-int1-single-tap-interrupt/264206?page=2); BMI270 gestures in hardware 30 µA (looked up: https://www.mouser.in/en/new/bosch/bosch-sensortec-bmi270/) | No buttons. Gestures look great on video. | Gestures go off by accident. Users take ~weeks to learn them (guess). | Spin from a mis-read gesture. Never let a gesture alone start the motor. |
| D | **EMG trigger (MyoWare 2)** | Forearm electrode reads the "squeeze" intent. A thumb tap confirms. | $43.50, 3.3–5 V supply (looked up: https://www.sparkfun.com/myoware-2-muscle-sensor.html); stick-on electrodes each session | Best story ("it reads my muscles"). | Signal drifts with sweat and electrode placement. Electrodes cost money every session. Pointing the finger already flexes the forearm. | False triggers from the forearm work that pointing itself needs. Use only as a display, not as a gate. |
| E | **JARVIS voice + phone** | Phone app over BLE with voice commands ("deploy", "torque two", "laser"). The PDM mic on the XIAO Sense, or the phone, does the recognition. Spin still needs the rocker. | Latency 0.5–1.5 s (guess); BLE adds ~5 mA (guess) | Huge wow. Settings, logs and a battery gauge in the app. | Noisy workshop. Needs a phone. Talking to your hand. | Voice starts a hazardous action. Allow voice only for non-hazard commands. |
| F | **Smart cartridges (distributed power)** | Each module (driver, laser, tester) has its own 1S cell and driver behind the Adafruit 6-pin magnetic connector. The hand MCU sends enable + I2C ID only. | Driver cartridge ≈ cell 8 g + driver 2 g (guess) on the finger; hand side runs on ~10 mAh/30 min (calc) | Swapping a module also swaps a full battery. A shorted module can't drain the hand. | Three cells to charge. 8 g more on the finger. Contacts arc if unplugged at 1.9 A. | LiPo on the finger, at the most-hit spot. |
| G | **Remove the function: zero-power gauntlet** | No battery on the body. Wrap = spring snap + latch. Bit = spring-out, push-back detent (deploy option F). Driving = wrist rotation through a one-way ratchet in the finger rail, like a manual precision driver. Optional CR2032 for LED glow only. | Hand torque limited by wrist and grip. A manual precision driver reaches 3 N·m by hand (looked up via drive.md: https://manuals.plus/wowstick/wowstick-1f-precision-screwdriver-user-manual). LED 20 mA / 220 mAh coin ≈ 11 h (calc, guess cell) | No LiPo, no heat, no runaway motor, no firmware. Lightest. | Not "technologically advanced". Ratcheting with the wrist is slow (~1 s per half-turn, guess). | Fails Forest's stated wish for a powered tool. Keep it as a fallback and as the first printable test. |

## Interlocks and safety rules (apply to A–F)

| Rule | Number |
|---|---|
| Spin allowed only if: armed AND bit extended + locked (hall sensor) AND finger straight AND dead-man held AND T_motor <40 °C AND V_cell >3.5 V under load | (guess thresholds) |
| Torque: DRV8830 sense trip + firmware step limit + mechanical ball clutch ~0.4 N·m backstop | drive.md, looked up: https://www.ti.com/document-viewer/DRV8830/datasheet/specifications |
| Stall: stop at fault after 275 ms. Slow to ~30 rpm when current rises | DRV8830 (looked up, above); drive.md |
| Brake on release ≤20 ms → ≤24° at 200 rpm | calc |
| Low battery (<3.5 V loaded / <10 %): stop spin, retract bit, open wrap, refuse to re-arm | guess |
| Any fault or brown-out: wrap motor **fails open** (bias spring + back-drivable or latch-released) | wrap.md option C |
| Mechanical overrides: wrap pull tab; bit push-back detent; **magnetic breakaway battery lead = e-stop and anti-snag fuse** | guess |
| Charging: no charging while worn, 0–45 °C cell temperature window (guess), cell in a PC/PETG box with vent side away from the skin | guess |
| Laser: Class 2 <1 mW, 650 nm; on only while held or for 10 s max; never with the bit extended | looked up: https://hps.org/hpspublications/articles/laser.html |

## FMEA top 10 (S severity, O occurrence, D detection, 1–10, all guess)

| # | Failure | Effect | Cause | Control | S | O | D | RPN |
|---|---|---|---|---|---|---|---|---|
| 1 | Hair/glove/string winds on the spinning bit | Hair pulled at 100–150 N (calc) | Spin near the head | Dead-man, ≤20 ms brake, spin only when pointed, current-rise stop | 8 | 4 | 5 | 160 |
| 2 | Motor spins on its own | Cut / skin twisted | Stuck button, firmware bug, ESD | Hardware AND gate: dead-man in series with the driver enable, not only firmware | 8 | 3 | 5 | 120 |
| 3 | Wrap won't open with power dead | Finger trapped | Self-locking drive, dead cell | Fail-open + pull tab + no gap that closes past the knuckle | 9 | 2 | 4 | 72 |
| 4 | LiPo punctured or swells on the wrist | Fire, burn | Impact, crush, over-discharge | Rigid box, PCM, polyfuse, storage voltage advice | 10 | 2 | 6 | 120 |
| 5 | Motor pod >43 °C on skin | Low-temperature burn | Long stall, repeated screws | Thermistor lockout at 40 °C, air gap, duty limit | 6 | 4 | 3 | 72 |
| 6 | Bit left out during a fist or face touch | Eye or face poke | Retract fails | Flex auto-retract + IMU "hand near face" retract (guess) | 8 | 3 | 4 | 96 |
| 7 | Laser into an eye | Retinal exposure | Pointing at people | Class 2 only, hold-to-fire, interlock with the bit out | 7 | 2 | 6 | 84 |
| 8 | Brown-out reset mid-drive | Random state, servo twitch | 1.9 A pull on a weak cell | High-C cell, separate motor rail, defined boot state = retracted + wrap open | 5 | 5 | 4 | 100 |
| 9 | Torque overshoot | Stripped screw or twisted finger | Inertia at seating, 0.3–0.9 N·m spike (drive.md) | Soft finish, clutch backstop, twist into the plate | 5 | 5 | 3 | 75 |
| 10 | Wrist cable snags | Jerk on the hand | Cable on a machine or door handle | Short cable, magnetic breakaway, no tether in option A | 6 | 3 | 3 | 54 |

## Open questions for later stages

- Measure on Forest: the thumb-to-middle-finger reach in the pistol pose, and the PIP angle when he says "pointed".
- Bench-measure real motor current at 0.2 N·m and heating at the skin face.
- Ask whether a phone app (E) is welcome or annoying.
- Network note: nasa.gov and advancedenergy.com were blocked in this session, so the touch-temperature table values are not quoted from the standard itself.
