# Auto-wrapping finger cup and hand clasp: options study

## Main findings

1. **The finger cup should hold the finger in place. It cannot hold against the screwdriver's twist.** I estimate a small powered screwdriver puts 0.1–0.3 N·m (est.) of reverse twist on the finger. To resist that by friction alone, a 20 mm wide band (radius 10 mm, friction μ about 0.5, est.) needs 20–60 N of squeeze. That works out to **17–50 kPa** on the skin. Squeezing a limb all the way round becomes uncomfortable at about 16–34 kPa [1]. So a finger-only ring fails the screwdriver task by 2–4×. The twist has to go into a rigid plate on the back of the hand and a wrist cuff. A finger-only ring is fine for light modules such as the laser or the battery tester.
2. **A comfortable wrap needs very little force.** For a band, pressure p = T/(w·r), where T is band tension, w is width and r is radius. For the finger (w = 20 mm, r = 10 mm, est.), 4 kPa needs only **0.8 N** of tension. Every powered option below is 3–50× stronger than that, so each one needs a force limit.
3. **The same low pressure also lets him pull free.** At 4 kPa over 1200 mm² (20 mm band on a 60 mm finger circumference, est.), the normal force is 4.8 N and the pull-out force about 2.4 N. Even with power dead, the finger slides out. This holds only if the cup never closes past a bulge. The PIP knuckle is about 20 mm across, against about 18 mm (est.) for the shaft of the bone in front of it.

## Requirements this subsystem must meet

| # | Requirement | Number |
|---|---|---|
| R1 | Steady skin pressure for 30+ min | Target ≤4–8 kPa. The classic capillary figure is 32 mmHg = 4.3 kPa [2]. It is an approximation, not a hard limit [2]. Hard cap 16 kPa (where cuff discomfort starts [1]). |
| R2 | Close time for the "Iron Man" feel | Finger ≤0.3 s (est.), wrist ≤1.5 s (est.) |
| R3 | Removal with a dead battery | Off with the other hand in under 10 s, no tools, no power |
| R4 | Pinch | Petal tip force ≤5 N (est.). No gap that shrinks from more than 4 mm to under 1 mm. Closes only when the finger is fully seated and the press is deliberate. |
| R5 | Mass on the finger | ≤15 g (est.). The actuator sits on the back of the hand if there is a hand plate. |
| R6 | Heat on skin-contact surfaces | ≤41 °C (est., medical-device practice) |
| R7 | Fit drift | Handles about ±1.5 mm (est.) of finger swelling over 30 min |
| R8 | Load path | Not in the tool's twist path (see main finding 1) |

## Options table

| Option | Principle | Close time | How the squeeze is limited | Dead battery | Bought parts (real specs) | Wow | Biggest risk | Verdict |
|---|---|---|---|---|---|---|---|---|
| **A. Passive snap-fit C-clip** | Printed PETG/TPU C-ring with 0.5–1 mm interference (est.). The finger is pushed in and the ring snaps round it. | Instant (done by the user) | By geometry only. Fixed. | Always removable | None. About 3 g printed (est.). | 1/5 | Fit drift: the finger swells and the ring gets tight | Simplest option. Use it as the liner or backup, not the show. |
| **B. Stored-spring snap with trigger latch** (mousetrap, slap bracelet, bistable shell) | A spring or bistable band is held open by a latch. A trigger plate in the cup bottom releases it. | <0.05 s (est.) | Spring preload. Fixed, adjust by shimming. | Mechanical: peel or lever it open | Spring-steel tape or music wire, about 2 g (est.). An SMA or servo re-arm is optional. | 4/5. Real snap. | Snap pinch at the petal edges. Re-arming is manual unless a motor is added. | Fun and cheap, and the snap could be added to D later |
| **C. Servo and linkage petals** (iris or clamshell) | 2–3 petals driven by a micro servo through a series spring | 0.18 s for 90° (ES08MA II: 0.12 s/60° at 4.8 V [3]) | Series spring, or a bus servo's torque limit | **Fail-open** if a bias spring opens the petals and the gears can be back-driven | ES08MA II: 12 g, 23×11.5×24 mm, 1.6 kg·cm at 4.8 V [3]. Or Forest's Feetech bus servo (torque limit plus current readback; check its size). | 5/5 | Too much force: 10 N at the petal tip if the limit fails | **Recommended for the finger** |
| **D. Motorised tendon or lace, BOA style** (motor in a pod on the back of the hand) | N20 gearmotor winds a lace on a spool. The lace runs through printed guides around the finger and/or wrist. | 0.5–2 s depending on gear ratio | Slip clutch or current limit | **Stuck closed** if a self-locking worm is used. Needs a pull-up release. | Pololu 1000:1 HPCB: 10.5 g, 11 kg·cm stall, 1.5 A at 6 V. Do not exceed 2.5 kg·cm instantaneous [4]. BOA lace is rated ≥40 kg [5]. | 4/5. Whirr and cinch. | The gearbox can pull 49 N, so the lace can over-tighten | **Recommended for the wrist** |
| **E. Motorised strap with ratchet** (Nike Adapt style) | Worm gearmotor plus a ratchet strap. Nike Adapt reaches 140 N and uses a 505 mAh cell [6]. | 1–2 s | Current limit | Stuck closed unless the pawl can be lifted by hand | GW12 N20 worm motor: about 13 g, up to 3 kgf·cm stall. Its self-locking is not a certified brake [7]. | 4/5 | Dead battery with the strap tight | Same as D with more parts. Choose D. |
| **F. SMA wire** | Flexinol 0.006" wire contracts about 4% when heated and pulls the petals shut | About 1 s to close. Cooling allows about 20 cycles/min (LT wire) [8]. | Current. Pull drops when it cools. | Fail-open, but it needs a bias spring | 0.006" wire: 330 g pull, 400 mA, 50 Ω/m [8]. LT wire changes at about 70 °C [9]. | 2/5. Silent, nothing to see. | Heat next to the skin while holding, and slow release | **Gimmick as the main clamp.** Good as a silent latch trigger for B. |
| **G. Pneumatic bladder** | A thin bladder inside a rigid printed shell. Bladder pressure is roughly the skin pressure. | Finger about 0.3–0.5 s, wrist about 1 s (est.) | **Pressure is the control variable.** A regulator or relief valve set to 6 kPa is safe by its nature. | **Fail-open**: a normally-open valve vents | ZR320-02PM pump: 1.8 L/min, 600 mA at 4.5 V, -55 kPa rated [10]. Bladder about 3 g (est.), valve 5–10 g (est.). | 3/5. Hiss on release is good. | Leaks in printed or heat-sealed TPU bladders, plus bulk and noise | Honest, and the safest on pressure. Best fallback for the wrist. |

## Kill checks (numbers)

**1. Squeeze force needed (p = T/(w·r))**

| Site | w, r (est.) | 4 kPa | 8 kPa | 16 kPa (cap) |
|---|---|---|---|---|
| Finger at the proximal phalanx | 20 mm, 10 mm | 0.8 N | 1.6 N | 3.2 N |
| Wrist (about 159 mm circumference, from 60×40 mm ellipse, est.) | 30 mm, 25 mm | 3.0 N | 6.0 N | 12 N |

Pressure peaks where the curve is tightest, at the edges of the wrist (the styloid bumps). Pad those spots. Industrial upper-arm exoskeleton cuffs run at 3.2–4.4 kPa on average, with peaks about 6.5 kPa [11]. That supports a 4–8 kPa target.

**2. Actuator force margin, and why a force limit is required**
- **Servo:** 0.157 N·m over a 15 mm petal lever gives 10.5 N at the tip. That is 3–6× the 1.6–3.2 N needed. Put a series spring (about 0.3 N/mm, est.) in the linkage so the closing force is set by the spring's deflection, not by the servo. Hold current at this small load is about 20–80 mA (est.), which is negligible for 30 min.
- **N20 at 1000:1:** the 2.5 kg·cm limit on a 5 mm spool gives 49 N of lace tension, 8× the wrist need. A 6 N lace load is only about 3% of stall torque, so current sensing is too coarse to limit it. Use a ratio of about 100–250:1 (est.) or a slip clutch in the spool. Speed check: 1000:1 at about 30 rpm (est.) on a 5 mm spool gives about 16 mm/s, so 30 mm of take-up takes about 2 s. That is too slow for the "Iron Man" feel. A 250:1 motor is about 0.5 s.
- **Pinch case:** 10.5 N on a 2×10 mm petal edge is about 52 N/cm². The provisional ISO/TS 15066 pain-onset value is about 200 N/cm² for the back of the hand, and the standard lists 140 N for hands and fingers [12][13]. So a petal will not injure, but a fold of skin caught in a closing gap will hurt. Use overlapping petals, edges rounded to ≥1 mm, and a TPU liner.

**3. SMA power and heat:** 10 mm of stroke at 4% needs 250 mm of wire. That is 12.5 Ω, so 5 V and 0.4 A, or 2 W while it closes. Holding it shut needs about 0.5–1 W (est.) of continuous heating, with the wire at 70 °C or more [9] a few millimetres from the skin. It also takes about 3 s to cool and release. **It fails as the main clamp.** As a latch pull of about 0.3 s, it uses about 0.6 J per firing, which is fine.

**4. Pneumatic flow:** 1.8 L/min is 30 mL/s. A finger bladder (20×60×3 mm, est. about 4 mL plus tubing) fills in 0.15 s in theory, about 0.4 s in practice (est.). A wrist bladder (about 25 mL) takes about 1 s. Total force on the wrist at 6 kPa is 29 N spread over 4800 mm². This passes.

**5. Mass and lever on the finger:** a cup with its servo on board is about 22 g (est.) at about 50 mm from the MCP knuckle, or 0.011 N·m. The finger can carry it, but it feels like a heavy ring and swings when he gestures. With the servo moved to the back-of-hand plate and a Bowden cable driving the petals, the cup is about 8 g (est.). This passes R5.

**6. Finger detection (prevents pinch and false triggers)**

| Sensor | Data | Weakness |
|---|---|---|
| Microswitch in the cup bottom | 0.5–1.5 N (est.) to actuate | Mechanical wear, a dead zone |
| FSR 402 | 0.46 mm thick, 12.7 mm active area, triggers from about 0.1 N [14] | Drifts. Use as a threshold only. |
| Capacitive pad | Sensing through plastic, no parts on the surface | Sweat, the other hand, false triggers |
| ToF VL6180X | 5–100 mm range, 4.8×2.8×1 mm chip. NRND; ST points to the VL53L4CD [15]. | Needs a clear window, adds I2C |

**Recommended rule:** the ToF must read under 5 mm (finger fully seated) **and** the FSR must read over 1 N for 150 ms before the cup closes. That matches Forest's "press your finger down into it" exactly, and it stops the cup closing on a half-inserted finger or a finger of the other hand.

## Recommendation by architecture

**Whole-hand (preferred, because it is the only version that can drive a screwdriver):**
- **Back-of-hand shell plus wrist cuff (option D).**
  - Drive: an N20 gearmotor of about 150–250:1 (est.) in the dorsal pod, winding a coated lace on a spool through a slip clutch set to about 6 N (about 8 kPa).
  - Release: a BOA-style pull-up knob that disengages the spool. Use a side-release buckle as a second, independent release.
  - Fallback if over-tightening or wrist pressure spots keep happening: a pneumatic wrist bladder (option G).
- **Finger: option C petals, driven by cable from a servo on the shell.**
  - The cup weighs about 8 g, with a bias spring that opens it when power is off.
  - A series spring limits the squeeze to 1.5–3 N.
  - A passive C-clip liner (option A) gives location.
  - The cup does not take any of the tool's twist.
- **Sequence for the "Iron Man" effect:**
  - Finger seated: the petals snap shut in about 0.2 s, then the wrist cinches in about 0.5–1 s, then an LED confirms.
  - Release by double-press: the petals open and the wrist unwinds.
- **Dead battery:** the petals spring open, and he lifts the pull-up knob on the wrist.

**Finger-only (laser and battery-tester modules only):**
- **Option C with the servo on the cup** (about 22 g), or B with an SMA re-arm if he wants it lighter and with a sharper snap.
- **State plainly that it cannot react screwdriver torque** (see main finding 1).

**Why not the others:**
- E duplicates D with more parts.
- F (SMA as the main clamp) is a gimmick: hot, slow to release, nothing to see.
- A has no wow.
- B is good fun, but snap pinch and manual re-arming make it a later add-on, not the core.

**Single biggest risk for the recommendation:** a force-limiter failure (a stuck clutch, or a servo running without its series spring) lets the actuator squeeze 10–49 N. Test each limiter on a load cell before it goes on a hand.

## Notes
- Several sources could not be fetched: Dynalloy's Flexinol datasheet (cdn.robotshop.com, shop.boxtec.ch) and the DGUV/IFA sheet with the ISO/TS 15066 hand values (sifa.dguv.de). Flexinol figures come from a retailer copy of Dynalloy's table [8]. The ISO back-of-hand value of 200 N/cm² is read from a Fraunhofer slide and is provisional [13].
- Not verified: Pololu 1000:1 output speed, servo hold current, bladder volumes, friction μ, screwdriver torque. All are marked est.

## Sources
1. Cuff-pressure discomfort and pain thresholds, review: https://pmc.ncbi.nlm.nih.gov/articles/PMC7922704 and https://www.pubmed.gov/29412078/
2. 32 mmHg capillary closing pressure, origin and limits: https://pmc.ncbi.nlm.nih.gov/articles/PMC10014985 , https://wounds-uk.com/wp-content/uploads/sites/2/2023/09/WUK_2023_19_3_52_61_MED23_SJA_Interface-pressure_WUK.pdf
3. EMAX ES08MA II specs: https://www.getfpv.com/electronics/servos/emax-es08ma-ii-12g-mini-metal-gear-analog-servo-for-rc-model.html
4. Pololu 1000:1 micro metal gearmotors: https://pololu.com/product/3080/specs , https://www.pololu.com/file/0J1487/pololu-micro-metal-gearmotors.pdf
5. BOA load ratings: https://www.boafit.com/innovation
6. Nike Adapt 140 N lace tension, battery: https://www.nike.com/help/a/adapt-engine-components , https://www.nike.com/jp/en/help/a/adapt-safety-jp
7. CHF-GW12T N20 worm motor: https://rcdrone.top/products/chf-gw12t-n20va-worm-gear-motor
8. Flexinol table (Jameco FAQ, values from Dynalloy): https://www.jameco.com/Jameco/robot/muscleqa.html
9. Flexinol 0.006" LT, 70 °C: https://robotshop.com/en/dynalloy-flexinol-006-lt-actuator-wire.html
10. ZR320-02PM pump: https://www.mouser.com/datasheet/2/737/ZR320_02PM_4_5V-1900860.pdf , https://littlebirdelectronics.com.au/products/air-pump-and-vacuum-dc-motor-4-5v-and-1-8-lpm-zr320-02pm
11. Exoskeleton upper-arm cuff pressures: https://pubmed.ncbi.nlm.nih.gov/35134687/
12. ISO/TS 15066 body model, 140 N for hands and fingers: https://arxiv.org/pdf/2311.13814
13. Fraunhofer/NIST biomechanical thresholds slides: https://www.nist.gov/document/head-toe-biomechanical-thresholds-protect-robot-operators-against-injuries
14. FSR 402: https://www.teachengineering.org/content/uconn_/activities/uconn-2662-contractions-calculations-force-resistance-activity/uconn-2662-contractions-calculations-FSR400series-datasheet.pdf , https://www.digikey.com/en/product-highlight/i/interlink/fsr-402-round-force-sensing-resistor
15. VL6180X: https://st.com/en/product/vl6180x.html , https://learn.adafruit.com/adafruit-vl6180x-time-of-flight-micro-lidar-distance-sensor-breakout

No memory was used. Nothing new to save.