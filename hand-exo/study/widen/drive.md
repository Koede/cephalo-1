# WIDEN: screw drive (torque, speed, motor, clutch, bit)

Sub-function: turn a bit at the index fingertip hard enough and fast enough to really drive small screws, without hurting the finger. Frame and tags as in the brief: (calc), (looked up: URL), (guess).

## 1. What the drive must do

| Job | Torque needed | Source |
|---|---|---|
| M2 self-tapper into plastic | ~0.05 N·m (50 % of a 0.1 N·m twist-off) | (looked up: https://in.c.misumi-ec.com/book/NBK1_SEA_05/pdf/0082.pdf) |
| M1.6 / M2 machine screw, stainless | 0.2 / 0.4 N·m | (looked up: https://accu-components.com/us/p/14-screw-torque-and-force-capacity) |
| M1.6 / M2 socket cap, steel, max | 0.25 / 0.53 N·m | (looked up: https://my.c.misumi-ec.com/book/NBK1_SEA_05/pdf/0042.pdf) |
| M2 / M2.5 / M3 / M4, class 8.8, μ 0.12 | 0.4 / 0.7 / 1.3 / 3.0 N·m | (looked up: https://www.zimmer-group.com/en/td) |
| M3 into a heat-set insert in a print | 0.3-0.5 N·m | (guess) |
| Small wood screw (#4, 3 mm) into pine | 0.5-1.5 N·m | (guess) |

**How the bought tools compare**

| Tool | Powered torque | No-load speed | Mass | Bit | Source |
|---|---|---|---|---|---|
| Xiaomi Electric Precision | 0.05 / 0.2 N·m | 170 rpm | 59 g tool, 16.4 mm dia, 350 mAh | 4 mm hex (guess) | (looked up: https://www.mi.com/global/product/xiaomi-electric-precision-screwdriver/specs/) |
| Wowstick 1F+ | 0.15 N·m powered, 3 N·m by hand | 200 rpm | n/a | 4 mm hex (guess) | (looked up: https://manuals.plus/wowstick/wowstick-1f-precision-screwdriver-user-manual) |
| Fanttik E1 Max | 0.05 / 0.2 N·m, 3 N·m by hand | 200 rpm | n/a | 4 mm hex (guess) | (looked up: https://microcenter.com/product/682523/fanttik-e1-max-37v-mini-electric-screwdriver-50-bits) |
| HOTO S-A01 | 0.1 / 0.35 / 0.5 N·m at 120 / 180 / 250 rpm | 250 rpm | n/a | 4 mm hex (guess) | (looked up: https://www.microcenter.com/quickview/694516/hoto-s-a01-master-precision-screwdriver-set) |
| Bosch GO 2 | 2.5 soft / 5 hard N·m | 360 rpm | 310 g | 1/4 in hex | (looked up: https://www.bosch-pt.com.au/manuals/professional/au/en/online-manual/200430718/en-GB/12502367499.html) |

**Proposed targets for the drive**
- Powered torque 0.2-0.3 N·m, set in 3 or 4 steps from 0.05 N·m. This covers M1.6-M2.5 into metal, every plastic self-tapper, and M3 into a print (calc, from the table above).
- M3 and M4 at full 8.8 preload (1.3-3 N·m) need a hand-turned final tightening. Every pen driver above works the same way (manual 3 N·m).
- Speed 150-250 rpm (benchmarks). An M3x10 screw (20 turns) takes 6 s at 200 rpm and 12 s at 100 rpm (calc).

## 2. Physics that applies to every option

**Push force against cam-out.** A Phillips wing angle of 26.5° gives axial cam-out = 0.43 × tangential force (looked up: https://patents.google.com/patent/US4998454). With friction μ and contact radius r: F_push ≈ (T/r)·(tan α − μ)/(1 + μ tan α).

| Case | Push needed |
|---|---|
| PH00, T 0.05 N·m, r 0.7 mm (guess) | 12-19 N (calc, μ 0.3-0.2) |
| PH1, T 0.2 N·m, r 1.2 mm (guess) | 29-45 N (calc) |
| PH1, T 0.3 N·m | 43-68 N (calc) |
| Hex / Torx (near-0° flank) | ~5 N, just to keep the bit seated (guess) |

People push 67-80 N in manual screwdriving (looked up: https://www.eng.mu.edu/nagurka/Hickok_Screwdriver-bit-head%20_HFES%202014_Final.pdf).
- **Consequence 1:** the finger rail must carry 30-45 N of push along the finger into the hand plate. A straight, splinted finger takes that in compression. A bent fingertip does not (guess).
- **Consequence 2:** cap Phillips at about 0.2 N·m. Use hex or Torx bits for anything higher.

**Reaction torque on the wearer.** Holding 0.2 N·m with a friction ring on the finger needs (calc: p = T/(μ·2π·r²·w), μ 0.5, r 10 mm, w 20 mm):

| Torque | Skin pressure |
|---|---|
| 0.1 N·m | 16 kPa |
| 0.2 N·m | 32 kPa |
| 0.3 N·m | 48 kPa |

That is above the 16-34 kPa cuff discomfort band, which **confirms the prior wrap finding**. The drive housing must bolt to a rigid finger rail that is keyed into a back-of-hand plate. At the plate, 0.3 N·m is only a 7.5 N couple at a 40 mm half-hand lever (calc).

**Seating spike.** The motor's spinning rotor carries energy through the gearbox. For an N20 at 298:1 and 100 rpm output, rotor J ≈ 0.6-1.6e-8 kg·m² (guess):
- E ≈ 0.03-0.08 J (calc).
- Stopped within 5° of bit turn, that is a 0.3-0.9 N·m spike (calc). It is 2-4× the set torque, and it strips M2 threads and Pololu gear teeth.
- Fix: slow to about 30 rpm once current starts to rise. That cuts E by 11× (calc). A slip clutch on the output also caps it.

**Torque limiting: current limit vs slip clutch**

| | Electronic current limit | Mechanical slip clutch (ball detent + steel spring) |
|---|---|---|
| Parts | TI DRV8830: 2.75-6.8 V, 1 A, I2C speed set, sense trip 160/200/240 mV (±20 %), fault after 275 ms (looked up: https://www.ti.com/document-viewer/DRV8830/datasheet/specifications). Or DRV8833: 2.7-10.8 V, 1.5 A/bridge, R = 0.2 V/I (looked up: https://www.ti.com/document-viewer/DRV8833/datasheet/application_and_implementation) | 3-4 steel balls, wave/coil spring, printed or brass detent ring |
| Accuracy | ±25-30 % at the bit: ±20 % trip, plus gearbox efficiency drift (guess) | ±10-15 % (guess); printed detents creep, so use metal faces |
| Seating spike | Not caught unless firmware soft-finish | Capped mechanically |
| Settings | Any number, set in the app/HUD | 1, or a twist collar |
| Mass, length | 0 g on the finger | +3-5 g, +8-12 mm on the finger (guess) |
| Wow | HUD readout "0.20 N·m ✓" | Real ratchet "click" sound |

Recommendation: current limit with soft-finish as the working setting, plus a ball clutch fixed at about 0.4 N·m as a hard backstop for the gears and the finger.

**Voltage.**
- 1S direct: the 298:1 N20 runs at only 62 rpm (calc).
- 1S → 6 V boost: 100 rpm. At 0.2 N·m it draws 0.86 A at 6 V, which is 1.65 A from the cell at 85 % boost efficiency (calc). A 350 mAh cell drives about 200+ M3 screws (calc).
- 2S: overvolts a 6 V motor by 23 % (calc) and needs a balance charger on the hand. Not worth it.

**Bit standard.**
- **H4 (4 mm hex, 28 mm, DIN 3126 C4).** Example: Wiha 40621 (looked up: https://www.voltimum.co.uk/product-details/JzFB750s/wiha/wiha-micro-bit-28-mm-hexagon-4-mm-40-mm-x-532-40621). It is the precision-driver standard, needs about a 7 mm OD holder (guess), and is sized for torques of 0.5 N·m and below (guess).
- **1/4 in (C6.3).** Needs about an 11 mm holder and heavier bits, and is built for 2-5 N·m that this hand cannot react.
- Choose H4 with a magnetic holder. The bit extends on a sliding hex spline (an interface for the extend sub-function).

## 3. Options

| # | Option | How | Torque at bit | Speed | Mass on finger rail | Twist path | Wow | Cost |
|---|---|---|---|---|---|---|---|---|
| D1 | **N20 rail drive** | Pololu HP 6V 298:1 (or 150:1) on the finger rail above the proximal phalanx. Bit along +x, z ≈ +13 mm. 1S→6V boost, DRV8830 soft-finish, H4 holder, 0.4 N·m backstop clutch | 0.39 N·m stall at 6 V (calc, from 4.0 kg·cm, looked up: https://pololu.com/product/994/specs). Set to ≤0.25. 150:1 gives 0.235 stall (looked up: https://www.pololu.com/product/997/specs) | 100 rpm (298:1), 210 rpm (150:1) | 9.5 g motor (looked up: https://www.pololu.com/product/3069/specs) + ~10 g holder/housing (guess) = ~20 g | Rail → hand plate | 3 | ~$25 (guess) |
| D2 | **Harvested pen-driver core** | Buy a Xiaomi or Fanttik driver and strip it. Reuse the motor + planetary + H4 chuck (+ board and cell) inside an Iron-Man shell on the rail | 0.05 / 0.2 N·m (looked up, Xiaomi) | 170-200 rpm | Tool is 59 g (looked up). Gearbox core ~25 g (guess) | Rail → plate | 3 | $30-40 (guess) |
| D3 | **Slim coreless barrel** | 10-12 mm coreless planetary in a fingertip "gun barrel", custom high ratio | Cheap listings rate only 0.12-0.23 kg·cm = 0.012-0.023 N·m (looked up: https://oyostepper.com/goods-1338-37V-Micro-Coreless-Brushed-DC-Planetary-Geared-Motor-025A-012kgcm-15W-12mm.html, https://mm.digikey.com/Volume0/opasdata/d220001/medias/docus/2962/MOT-IG12M-3V-64.pdf). Needs a brand-name gearhead for 0.2 | 45-150 rpm | ~12-20 g (guess) | Rail → plate | 4 | $15 cheap, $150+ brand (guess) |
| D4 | **Forearm motor + flex shaft** (unusual) | Motor sits on the wrist/forearm cuff. A 2-3 mm flex core in a sheath runs over the wrist to the bit bearing at the fingertip. Pushing the core also extends the bit. | Any. A 16 mm planetary gives up to 7 kg·cm rated (looked up: https://www.robotshop.com/products/e-s-motor-16mm-dc-planetary-gear-motor-6v-187-rpm, family page) | 150-250 rpm | ~6 g (bearing + sheath end) (guess) | Reaction stays in the **forearm cuff**. The finger feels only the push | 4 | ~$30 (guess) |
| D5 | **"Smart" gimbal BLDC + FOC** | GM2804 with encoder + 5:1 printed planetary on the back of the hand. Bevel or flex to the finger. SimpleFOC torque control: counts turns, detects seating, synthesizes a haptic "click" | GM2804 0.025-0.1 N·m (looked up: https://shop.iflight.com/ipower-gm2804-gimbal-motor-pro1153) × 5 × 0.85 = 0.1-0.4 N·m (calc) | 100-300 rpm (guess) | 42-51 g on the plate (looked up) | Plate | 5 | ~$60 (guess) |
| D6 | **Continuous servo hack** | FS90R with its horn replaced by an H4 holder | 1.3-1.5 kg·cm = 0.13-0.15 N·m stall (looked up: https://www.pololu.com/product/2820) | 80-130 rpm (looked up) | 9 g (looked up) + holder | Rail → plate | 2 | ~$6 (guess) |
| D7 | **No motor: wrist-twist ratchet** (function removed) | H4 holder with a ratchet on a rigid splint rail keyed to the plate. Pointing straight, the forearm axis lines up with the finger, so pronation/supination turns the bit. Also a "manual finish" spindle-lock for D1/D2/D4 | Up to 13-16 N·m wrist (looked up: https://pure.ul.ie/en/publications/forearm-torque-strengths-and-discomfort-profiles-in-pronation-and/). Cap 1 N·m with a slip | 1 turn per 2 ratchet strokes (guess) | ~5 g (guess) | Plate → forearm | 1 | ~$3 |

**Pros, cons, killer risk**

| # | Pros | Cons | Killer risk |
|---|---|---|---|
| D1 | Datasheets known, cheap, 10×12 mm fits above the finger, any torque setting | Spur gearbox hates stall, so a backstop clutch is needed. 100 rpm is slow at 298:1 | Gearbox strip from the seating spike if soft-finish fails |
| D2 | Proven torque, speed and bits; less to design | Internals undocumented, 16.4 mm body is bulky on a finger, firmware locked | Teardown shows a gearbox too long to fit the rail |
| D3 | Best Iron-Man look, quiet | Cheap parts too weak, good ones expensive and long-lead | No affordable part reaches 0.2 N·m |
| D4 | Zero twist on the finger, lightest fingertip, motor size free | Shaft crosses a bending wrist. Windup 10-30° (guess) and 10-30 % loss (guess) | Wrist flexion binds or kinks the shaft |
| D5 | Most "advanced": true torque control, seat detection | Heavy, large driver board, highest effort | Mass and size on the back of the hand |
| D6 | All-in-one, one PWM pin | No torque setting, plastic gears | Gears shatter on the first seated screw |
| D7 | Can't fail, no battery, high torque | Not "Iron Man", slow | Finger and forearm axes misaligned, so the bit orbits |

## 4. Interface needs for other sub-functions
- **Wrap / hand plate:** the twist must go into the hand plate. That means 0.3 N·m and 30-45 N axial push, through a rigid finger rail (calc).
- **Extend:** the bit must slide on a hex spline. Bambu N20 M3 lead-screw motors (400 rpm / 370 g·cm) suit extension, not drive: 0.036 N·m is too weak (calc).
- **Attach:** the screwdriver module needs 1.7 A peak at 3.7 V (calc). The Adafruit 5467 pin rating needs checking.
- **Safety:** run only while the trigger is held. Stall cutoff ≤0.3 s. A rotating bit near hair or gloves is an entanglement risk.

## 5. Early lean (not a pick)
- **D1** is the build baseline: soft-finish plus a 0.4 N·m clutch, and a D7 spindle-lock for final tightening.
- **D2** is the fast prototype to measure real torque.
- **D4** is the unusual option worth carrying to scoring, because it removes the twist problem completely.
- **Kill D6.** Consider D3 only if a brand-name gearhead datasheet turns up.

Not reachable from here: pololu.com product pages (fetch blocked). Pololu figures come from search snippets. Verify gearbox limits before using them.
