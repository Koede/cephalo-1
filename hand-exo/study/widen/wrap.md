# WIDEN: WRAP, the press-in auto-closing cup and clasp

Builds on `wrap_prior_partial.md`. It checks that file's numbers again and adds an unusual option (G) and a no-wrap option (H). Frame and hand sizes are from the brief. Tags: (calc), (looked up: [n]), (guess).

## 1. What the numbers say

**1. A cup that grips by friction can hold the low torque setting but not the high one.** The worst-case twist comes from a Xiaomi-class driver: 0.05 N·m on level I and 0.2 ± 0.08 N·m on level II, so up to 0.28 N·m (looked up: [1]). A friction ring has to press at p = T/(μ·2πr²·w). With r = 10 mm, w = 20 mm (est. from the brief) and μ = 0.5 (guess), that gives:

| Torque | Ring pressure needed |
|---|---|
| 0.05 N·m (level I) | **8 kPa** (calc), at the 30-minute limit |
| 0.2 N·m (level II) | **32 kPa** (calc) |
| 0.28 N·m (level II worst case) | **45 kPa** (calc) |

People start to find all-round squeeze uncomfortable at about 16–34 kPa, it hurts at about 20–27 kPa, and it can become unbearable below 40 kPa (looked up: [2]). **This confirms the earlier finding, with one change:** level-II twist has to go into a back-of-hand plate plus a wrist cuff. A 60 mm wide plate takes 0.28 N·m as a 4.7 N force pair. On 15×30 mm pads that is about 10 kPa at the peak (calc). That is acceptable for short bursts.

**2. A comfortable wrap needs very little force.** Band tension is T = p·w·r.

| Target pressure | Finger band tension | Wrist band tension (w 30, r 25 mm, est.) |
|---|---|---|
| 4 kPa | 0.8 N (calc) | 3 N (calc) |
| 8 kPa | 1.6 N (calc) | 6 N (calc) |

The 30-minute target is 4–8 kPa, based on the 4.3 kPa capillary figure, which is an approximation (looked up: [3]). Arm cuffs on industrial exoskeletons average 3.2–4.4 kPa (looked up: [4]). **Any actuator that can push more than about 3 N at the finger needs a force limit.**

**3. A wrap that loose lets him pull out with power dead.** 4 kPa on a 1200 mm² band gives about 2.4 N of pull-out force at μ = 0.5 (calc). This only works if the cup never closes behind the PIP knuckle bulge: about 20 mm across the knuckle against about 18 mm across the bone shaft (guess).

## 2. Requirements (unchanged from the partial, condensed)

| # | Requirement | Value |
|---|---|---|
| R1 | Skin pressure for 30 min or more | 4–8 kPa target, 16 kPa hard cap (looked up: [2][3]) |
| R2 | Closing time (wow) | Finger ≤0.3 s, wrist ≤1.5 s (guess) |
| R3 | Dead-battery removal | One hand, no tools, under 10 s (assumed rule) |
| R4 | Pinch | Petal tip ≤5 N (guess). No gap may close from more than 4 mm to under 1 mm. ISO/TS 15066 hand/finger limit is 140 N (looked up: [5]). |
| R5 | Mass on the finger | ≤15 g (guess) |
| R6 | Skin-contact temperature | ≤41 °C (guess, medical practice) |
| R7 | Swelling over 30 min | ±1.5 mm (guess) |

## 3. Options

| | Option | How it works | Close time | What limits the force | Dead battery | Real parts | Wow (1–5) |
|---|---|---|---|---|---|---|---|
| **A** | Passive snap C-ring | A printed PETG/TPU ring with 0.5–1 mm interference (guess). He pushes the finger in. | Instant, by the user | Geometry | Slides off | None, about 3 g printed (guess) | 1 |
| **B** | Spring snap with trigger latch and magnetic closure | Two spring-steel or bistable petals held open by a latch. A trigger plate in the cup floor fires them. 6×3 mm N52 magnets hold the petals shut, so they break away. | <0.05 s (guess) | Spring preload. Magnets cap the hold force. | **Peel open** against about 13 N of magnet pull, 1.34 kg per magnet to steel (looked up: [6]) | Music wire or tape spring, 2× N52 6×3 mm magnets, about 6 g (guess). Optional servo to re-arm. | 4 (real "snap") |
| **C** | Servo and cable iris petals | 2–3 petals closed by a Bowden cable from a servo on the back-of-hand plate. A series spring sets the squeeze. A bias spring opens the petals. | 0.18 s for 90° (calc from 0.12 s/60° (looked up: [7])) | Series spring of about 0.3 N/mm (guess) | **Springs open** if the gears back-drive | ES08MA II: 12 g, 23×11.5×24 mm, 1.6 kg·cm at 4.8 V (looked up: [7]). Or the 2.2 g micro servo, about 0.1 kg·cm (brief) | 5 |
| **D** | Motorised lace, BOA-style, on the wrist and back of hand | An N20 motor in a pod on the back of the hand winds a lace on a 5 mm spool through a slip clutch. | 150:1 motor: 0.55 s for 30 mm. 298:1 motor: 1.15 s (calc from 210/100 rpm (brief)) | Slip clutch at about 6 N (guess) | **Pull-up knob** frees the spool. Side-release buckle as a second release. | Pololu HP 6 V, 150:1 or 298:1, about 9.5 g (brief). BOA-type lace. | 4 (whirr and cinch) |
| **E** | Pneumatic bladder | A thin TPU bladder inside a rigid shell. Bladder pressure ≈ skin pressure. | Finger about 0.4 s, wrist about 1 s (calc from flow; see [8]) | **A relief valve at 6 kPa sets the pressure directly** | **Normally-open valve vents it** | ZR320-02PM: 1.8 L/min, 600 mA at 4.5 V (looked up: [8]). Valve 5–10 g (guess) | 3 (hiss) |
| **F** | SMA tendon | 250 mm of 0.006" Flexinol pulls the petals shut | About 1 s to close, about 2 s to release (looked up: [9]) | Heating current | Opens by bias spring once it cools | 0.006" wire: 330 g pull, 400 mA (looked up: [9]) | 2 (silent) |
| **G** *(unusual)* | **Vacuum-jamming "freeze" sleeve** | A soft double-walled TPU sleeve filled with small grains (coffee, chia, microbeads). The finger pushes into it and the sleeve flows around it, much like Forest's "press in and it wraps around". The pump pulls a vacuum and the sleeve sets **rigid as a custom mould**. | About 0.5 s (guess): roughly 3 mL of air in a 7.5 mL annulus (calc) | **Vacuum pulls the inner wall away from the skin**, so it grips by **shape** and does not squeeze (calc, from geometry) | **Normally-open valve, sleeve goes soft** | ZR320 pump (-55 kPa, looked up: [8]), 3 V NO solenoid valve, TPU film and grains. The JammJoint wearable reached a 4× increase in torsional stiffness (looked up: [10]). | 5 (soft to solid) |
| **H** *(drop the function)* | **No auto-wrap** | Forest puts on the back-of-hand plate once with a manual BOA dial or velcro. The tool barrel lies along the index metacarpal and proximal phalanx. The finger rests in an open TPU saddle with an elastic loop. The "wow" comes from the bit extending instead. | n/a | n/a | Always removable | Manual BOA-type dial about 10 g, or velcro (guess) | 1 for wrap. The bit extension gives the wow. |

Rejected or merged:
- Motorised ratchet strap (Nike Adapt, 140 N lace tension, looked up: [11]) does the same job as D with more parts, and can jam shut. Folded into D.
- Pure electromagnet hold fails open on power loss but uses power the whole time it holds. An electro-permanent magnet stays locked when dead. Both rejected. Passive magnets live on inside B.

## 4. Kill checks

| Check | A | B | C | D | E | F | G | H |
|---|---|---|---|---|---|---|---|---|
| Can hit 1.6 N / 8 kPa? | Fixed, drifts with swelling (R7 fail) | Preload must be shimmed. A bistable band presses at its **tips**, which is a pressure hotspot (guess). | ES08 gives 10.5 N at the tip with 15 mm lever. **Limiter needed.** The 2.2 g servo gives 0.98 N at 10 mm (calc), which is **naturally safe** but marginal. | Stall pulls 94–157 N of lace tension (calc). Load at 6 N is only 4–6% of stall, so **current sensing is too coarse** and a clutch is required. | Yes, by the regulator | 330 g = 3.2 N (looked up: [9]). Fine. | Squeeze ≈ 0. Grip comes from shape. | n/a |
| Can a finger-mounted version take level-II torque? | No (32–45 kPa) | No | No | Yes, through the wrist and plate | Wrist bladder yes. Finger no. | No | **Maybe.** Form-fit around the non-round finger and nail transfers some twist. **Untested (guess).** | Yes. The plate carries the tool. |
| Pinch | None | Snap edge at about 1 m/s (guess). Needs overlapping petals with rounded edges ≥1 mm. | Low with the series spring | Lace can over-tighten if the clutch fails | None | None | None | None |
| Heat | none | none | none | none | Pump 2.7 W while running (calc: 4.5 V × 0.6 A) | **Wire at 70 °C or more, a few mm from the skin, about 0.5–1 W to hold (guess)**. **FAIL as the main clamp.** | Pump only runs to top up | none |
| Mass on the finger | 3 g | about 6 g | about 8 g with the servo on the plate (guess) | 0 | about 5 g (guess) | about 4 g | about 8 g sleeve, pump on the plate (guess) | about 3 g |

## 5. Detecting the finger (shared by B, C, E, G)

| Sensor | Data | Weakness |
|---|---|---|
| Microswitch in the cup floor | 0.5–1.5 N to trip (guess) | Wear, dead zone |
| FSR 402 | 0.46 mm thick, triggers from about 0.1 N (looked up: [12]) | Drifts. Use only as a threshold. |
| Capacitive pad | No moving parts | Sweat, false triggers from the other hand |
| ToF sensor | VL6180X reads 5–100 mm, NRND. The replacement is VL53L4CD (looked up: [13]). | Needs a clear window, I2C |

**Rule:** close only if ToF reads under 5 mm **and** FSR reads over 1 N for 150 ms (guess). That stops a half-inserted finger from being clamped. B is mechanical, so the trigger plate's travel itself must need the full seat depth.

## 6. Ranking for the next stage

| Rank | Option | Role |
|---|---|---|
| 1 | **D + C**: lace at the wrist and plate, cable servo petals at the finger | Safest full answer. Reacts level-II torque. |
| 2 | **G**: vacuum jamming sleeve | Best fit to "press in and it wraps", strongest wow, fails safe. **Needs a bench test of grip and twist.** |
| 3 | **B**: spring snap with magnetic break-away | Cheapest real snap. Suits finger-only modules (laser, battery tester). |
| 4 | **E**: bladder | Fallback for wrist pressure problems |
| 5 | **H**: no wrap | The honest baseline. Use it if wrap eats the budget. |
| ✗ | A (no wow, swelling), F (heat, slow release) | A as a liner, F as a latch trigger only |

**Biggest risk overall:** a failed force limiter. That covers a stuck slip clutch (D: up to 157 N) and a servo with no series spring (C: about 10 N). Test every limiter on a load cell before it goes on a hand.

## Sources
1. Xiaomi screwdriver specs: https://www.mi.com/global/product/xiaomi-electric-precision-screwdriver/specs/ , https://www.mi.com/global/product/xiaomi-electric-precision-screwdriver/
2. Cuff-pressure review: https://www.pubmed.gov/29412078/
3. 32 mmHg capillary figure: https://pmc.ncbi.nlm.nih.gov/articles/PMC10014985
4. Exoskeleton cuff pressures: https://pubmed.ncbi.nlm.nih.gov/35134687/
5. ISO/TS 15066 values: https://arxiv.org/pdf/2311.13814
6. 6×3 mm N52 magnet: https://www.jc-magnetics.com/6mm-x-3mm-n52-diametric-neodymium-magnet
7. ES08MA II: https://www.getfpv.com/electronics/servos/emax-es08ma-ii-12g-mini-metal-gear-analog-servo-for-rc-model.html
8. ZR320-02PM: https://www.mouser.com/datasheet/2/737/ZR320_02PM_4_5V-1900860.pdf
9. Flexinol: https://www.imagesco.com/nitinol/wire.html , https://www.jameco.com/Jameco/robot/muscleqa.html
10. JammJoint (EPFL): https://infoscience.epfl.ch/record/231801
11. Nike Adapt: https://www.nike.com/help/a/adapt-engine-components
12. FSR 402: https://www.digikey.com/en/product-highlight/i/interlink/fsr-402-round-force-sensing-resistor
13. VL6180X: https://st.com/en/product/vl6180x.html

Notes:
- pololu.com was blocked in this session, so the gearmotor figures are the brief's own and were not checked again.
- Sources 3, 4, 5, 8, 11, 12 and 13 were carried over from the partial report and were not fetched again here.
- The 6×3 mm magnet listing is diametrically magnetised. Check the pull of an axial magnet before buying.
