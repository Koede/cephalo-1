# Hand exo option study: a wearable screwdriver hand for Forest

Stage: final write-up. Inputs: `seed.md`, `widen/*.md`, `calc/C1..C8`, `score.md`, `refine/C2|C6|C7.md`, `review/C2|C6|C7.md`. New arithmetic for this stage: `calc/final/final_score.py`, with its output in `calc/final/out.txt`. Figures: `fig/fig1_concepts.png` and `fig/fig2_comparison.png`, made by `fig/make_figs.py`.

Frame: x runs along the index finger from the MCP knuckle (+ toward the tip, fingertip at x 94). y points toward the thumb. z points up from the back of the hand. Units are mm, g, N and N·m. Every figure carries a tag: (calc), (looked up: source) or (guess).

## 1. Goal and real need

Forest's words: "make an exoskeleton for me on my hand that would allow me, like Iron Man, to have a thing ... a thing you press your finger down into and it pushes up, it wraps around it ... so technologically advanced that it has like an extendable like screwdriver in it, so I can literally just extend my finger and screwdrive something."

Our reading of the real need is a wearable, Iron-Man-styled hand device that does four things:
1. It closes around the finger by itself when he presses the finger in.
2. It carries a powered screwdriver that he aims by pointing the index finger. The bit extends when he wants it and retracts when he is done.
3. It takes swappable tool modules.
4. It is a showpiece that must also really drive small screws.

## 2. Constraints

Forest added these, verbatim:
- **(Forest)** "I also want it to have um, a way to detach the um, holster that has the screwdriver in it so you can replace it for different things like a battery tester or a laser."
- **(Forest)** "It could honestly clasp onto my whole hand."
- **(Forest)** "Restart the project, but with your new brains. I want you to think more about option study."

Hard constraints (assumed):
- 3D-printed structure plus bought stock parts.
- Safe on a hand. No pinch that cannot be released. Removable with the power dead. Eye-safe (Class 2) laser. LiPo safety. No entanglement.
- Wearable for 30 minutes or more.
- Right hand, index finger as the tool finger.

Soft wishes: an Iron Man look with "wow" when it wraps and when the bit extends; "technologically advanced"; the hand stays usable; low cost (assumed).

## 3. Ambiguities and our reading

- **"pushes up, it wraps around it":** a cup that the finger presses into. The press triggers it, and it closes around the finger.
- **"extend my finger and screwdrive":** he straightens or points the finger, and the bit slides out past the fingertip along the finger's line. Screwdriving happens while the device is still on the finger. That last point is the reading that decided the pick (section 9). Question 1 in section 12 asks Forest to confirm it.
- **"clasp onto my whole hand":** allowed, not required.
- **Hand size:** a typical adult hand (guess), to be measured on Forest. Index phalanges 24/25/45 mm, hand breadth 85 mm, wrist crease at x −110.

## 4. Sub-function options (widen stage)

Seven widen reports (`widen/`) listed 7-8 options for each sub-function, including one unusual option and one "remove the function" option per sub-function.

| Sub-function | Options studied | Key number that sorted them | Carried forward |
|---|---|---|---|
| ATTACH | A finger rings, B thimble + ring, C half gauntlet (plate + strap + MCP-hinged splint), D full gauntlet + bracer, E glove, F thumb wing, G hand-held grip | One 20 mm ring needs 32 kPa of skin pressure for 0.2 N·m. A dorsal plate couple needs 6-7.5 kPa for 0.3 N·m. Limit: 8 kPa continuous (calc, attach.md) | C, D; A/B only at 0.05 N·m |
| WRAP | A passive C-ring, B spring snap, C servo petals, D motor lace, E bladder, F SMA, G vacuum jamming, H none | 0.8-1.6 N squeeze target at the finger. The 2.2 g servo stalls at about 1 N, so it is safe by its own size (calc, wrap.md). SMA wire runs at about 70 °C (looked up, wrap.md) | B, C, G (D only at the wrist) |
| DEPLOY | A lead screw, B hex plunger through spline, C switchblade arm, D telescope barrel, E flex shaft, F pen-click, G finger-straightening tendon, H always out | A takes 3.6 s per 30 mm. E needs an 80 mm bend radius against a 10-15 mm finger joint (calc/looked up, deploy.md). G gives 27 mm of stroke from 60° of MCP motion (calc) | B, C, D, F, G, H |
| DRIVE | D1 Pololu micro gearmotor, D2 stripped Xiaomi core, D3 slim coreless, D4 flex shaft, D5 gimbal BLDC + FOC, D6 CR servo, D7 wrist-twist ratchet | Xiaomi 0.05/0.2 N·m at 170 rpm (looked up: mi.com). Pololu 150:1 stalls at 0.235 N·m (looked up: pololu.com/product/997). D3 manages 0.012-0.023 N·m (looked up) | D1, D2, D5, D7 |
| IFACE (holster) | A dovetail + snap, B bayonet, C magnetic pogo + latch, D T-rail, E cold shoe, F auto-swap dock, G fixed multi-tool, H USB-C | Magnets alone peel off at 0.08-0.11 N·m against a 1.2 N·m design bend (calc, iface.md) | A, B, C, F |
| POWER | A thumb rocker, B push-to-drive, C IMU gesture, D EMG, E voice/app, F smart cartridges, G zero power | 2.2 A peak, about 140 mAh per 30 min session (calc, power.md). Gesture, EMG and voice are never allowed to start the motor | A (+E for non-hazard commands), B, F, G |
| PRIOR ART | 18 products and builds (P1-P18) | Hidden-blade finger-ring trigger (P4), Xiaomi donor (P14), Third Thumb (P16), prosthetic quick-disconnect (P13) | Ideas fed into C4, C6, C7, IFACE |

Combinations dropped at the seed stage, with reasons:
- A flex shaft across a finger joint: it cannot bend that tightly.
- A continuous-rotation servo drive: no current limit, and plastic gears.
- SMA as the clamp: the hot wire sits next to skin.
- A LiPo on the finger.
- A laser above Class 2.
- Magnets as the only module lock.

## 5. Concepts (seed stage)

| # | Concept | One line |
|---|---|---|
| C1 | Ring Driver | Everything on the finger: thimble, snap cup, short N20 driver capped at 0.05 N·m |
| C2 | Pointer Half-Gauntlet | Dorsal plate, MCP-hinged finger splint, servo petal cup, tendon "point to extend", Pololu drive module on a dovetail |
| C3 | Mark Gauntlet | C2 plus forearm bracer, motor lace, auto-swap dock and show servos |
| C4 | Hidden Blade | Xiaomi core on the plate. A hex telescope shoots out over the straight finger when a finger cord trips it |
| C5 | Knuckle Bevel | Gimbal BLDC on the plate, bevel gear at the MCP, jamming sleeve, push-to-drive |
| C6 | Switchblade Sixth Digit | A servo arm flips 180° to lie beside a bare index finger |
| C7 | Dock and Draw | The driver is a stripped-Xiaomi module that docks on the back of the hand and is drawn into the palm for full torque |
| C8 | Zero-Power Gauntlet | No battery. Pen-click bit, ratchet turned by forearm rotation. The baseline every powered concept must beat |

## 6. Criteria and weights (seed section 3)

| # | Criterion | Weight | Measured as |
|---|---|---|---|
| K1 | Real screwdriving | 22 | Usable torque = min(drive, body anchor at 8 kPa); rpm at 0.1 N·m; bit-tip deflection at 30 N push |
| K2 | Safety, single fault | 20 | 8 checks: dead-power removal, wrap force, entanglement brake, fist/face, LiPo, heat, laser, pinch |
| K3 | Forest's wishes + wow | 18 | 12 points: wrap, extend, finger aim, holster, look, tech |
| K4 | Wearability | 15 | Finger mass, total mass, skin pressure, don/doff time minus blocked hand tasks |
| K5 | Buildability / risk | 12 | 10 minus unproven mechanisms, precision parts, long-lead parts, hours over 20 |
| K6 | Module swap | 8 | Swap time, seat strength, module types |
| K7 | Cost | 5 | Bought-parts BOM in USD |

Each criterion is scored 0-10 with the seed rule. Total = Σ weight × score / 10.

## 7. Scores

The SCORE stage scored all eight concepts on rough figures, then applied one common set of cheap fixes (`score.md`). The three best went through refine and an independent adversarial review. The table below is the corrected result. Its figure version is `fig/fig2_comparison.png`.

| Concept | K1 | K2 | K3 | K4 | K5 | K6 | K7 | **Final** | Score stage (as fixed) |
|---|---|---|---|---|---|---|---|---|---|
| **C2 Pointer Half-Gauntlet (PICK)** | 0.157 N·m / 115 rpm / >1 mm → 4.71 | 8/8 after fixes → 10 | 12 → 10.0 | 60 g / 139 g / 4.0 kPa / 23 s − 4 → 5.87 | 4 + 80 h → 3 | 3 s / pass / 4 → 9.0 | $185 → 3.07 | **69.5** | 67.1 |
| C6 Switchblade (BACKUP) | 0.157 / 121 / 1.9 mm → 4.71 | 7/8, check 4 fails → 8.75 | 10 → 8.33 | 0 / 154 / 3 / 18 − 2 → 8.30 | 3 + 94 h → 4 | 3 / pass / 4 → 9.0 | $205 → 2.53 | **68.6** | 68.3 |
| C4 Hidden Blade | 0.20 / 153 / 2.54 → 6.00 | 10 | 10 → 8.33 | 4.5 / 175.5 / 5.0 / 30 − 2 → 7.37 | 6 + 100 h → 0 | 5 / pass / 4 → 8.33 | $207 → 2.48 | 67.2 | 67.2 |
| C8 Zero-Power | 0.24 / 15 rpm / 1.17 → 4.80 | 10 | 7 → 5.83 | 46.9 / 81.2 / 5.0 / 20 − 4 → 6.92 | 5 + 59 h → 4 | 3 / pass / 4 → 9.0 | $92 → 6.49 | 66.7 | 66.7 |
| C5 Knuckle Bevel | 0.20 / 171 / 1.05 → 6.00 | 10 | 10 → 8.33 | 51.2 / 212 / 5.0 / 21 − 2 → 6.01 | 6 + 158 h → 0 | 3 / pass / 4 → 9.0 | $254 → 1.23 | 65.0 | 65.0 |
| C7 Dock and Draw (docked) | 0.05 / 170 / ±4 mm → 1.0 | 8/8 after fixes → 10 | 11 → 9.17 | 12 / 146 / 6.1 / 19.5 − 4 → 7.44 | 5 + 70 h → 3 | 3 / pass / 4 → 9.0 | $179 → 3.23 | 62.3 | 71.7 |
| *C7 drawn and held in the palm* | *0.20 / 113 / 0.1 → 8.0* | *10* | *8 → 6.67* | *as above* | | | | *(73.2), not ranked: changes the goal* | |
| C3 Mark Gauntlet | 0.234 / 74 / 0.87 → 5.68 | 10 | 11 → 9.17 | 55.8 / 272.5 / 7.7 / 37 − 4 → 3.73 | 7 + 191 h → 0 | 5 / pass / 4 → 8.33 | $297 → 0.08 | 61.3 | 61.3 |
| C1 Ring Driver | 0.05 / n.r. / 0.87 → 0.0 | 10 | 7 → 5.83 | 46.4 / 82.5 / 6.9 / 16 − 4 → 6.76 | 4 + 50 h → 5 | 3 / pass / 4 → 9.0 | $136 → 4.60 | 56.1 | 56.1 |

How the figures are tagged:
- Totals, torques, rpm and deflections are (calc). Tissue stiffness and lash behind them are (guess).
- Pololu and Xiaomi motor specs are (looked up: pololu.com/product/997, pololu.com/category/60, mi.com).
- Masses are mostly (guess) part masses summed (calc).
- Times and hours are (guess).
- Prices are partly (looked up: pololu, adafruit, digikey) and partly (guess).

C1, C3, C4, C5 and C8 keep their SCORE-stage values. They were never refined or attacked, so their totals are less tested than the leaders'.

## 8. Attack results (independent reviews) and corrections

Each review re-derived the refine numbers. I re-checked the findings that change a score. The script is `calc/final/final_score.py`.

### Two findings hit every finger-aimed design
1. **The Pololu gearbox limit.** Pololu recommends at most 20 kg·mm = 0.196 N·m of instantaneous torque for every micro metal gearmotor ratio except 380:1 and 1000:1 (looked up: https://www.pololu.com/category/60/micro-metal-gearmotors). The 0.2 N·m target sits exactly on that limit, and the seating spike goes past it.
   - I accept a 1.1 A current cap. That gives 0.157 N·m at the bit (calc: kt 0.157 N·m/A × (1.1 − 0.1 A free)).
   - Effect: K1 drops from 7.88 to 6.71 before the deflection penalty, for both C2 and C6.
   - Running at 0.196 N·m with spare modules is a sensitivity case, not the base.
2. **Sideways twist (yaw) of a plate-anchored bit.** A 3 N side load at the tip makes a 0.34 N·m yaw at the hinge. Pad friction holds only 0.076 N·m (calc, refine C2). In C6, the 22 mm offset between the bit and the fingertip turns the 30 N push into a 0.66 N·m yaw (calc). Either way, the tip moves more than 1 mm (C6 1.9 mm, calc), so K1 takes −2 in both concepts.
   - A palm-side strut or a second hinge boss could bring it back to −1. That is unproven, so it is a sensitivity case.

### C2 (claimed 77.1; review 67.6; final 69.5)

Accepted:
1. **Dead-man switch carries motor current** (check 3). Ring-size switches are rated about 100 mA (looked up: e-switch.com TL2285). Fix: the switch carries logic only. It gates the driver's sleep and brake inputs in hardware, with no MCU in the path.
2. **Laser feed undefined** (check 7). Fix: a regulator and current limit inside the laser module, fed from the rocker-gated motor pins.
3. **Cell protection board trips at the torque cap.** I get 2.4-2.8 A from the cell at 85 % boost efficiency (calc, efficiency guessed), against a DW01-type trip near 3 A (looked up: components101). Fix: a 6 A protection board with dual FETs and a hold-up capacitor for the MCU.
4. **Gearbox limit:** cap at 1.1 A, as above. Also cut any stall within 0.3 s.
5. **MCP joint overconstrained.** Fix: a passive 10 mm slider and a rubber bushing between hinge and splint. This is the main bench risk.
6. **Yaw:** −2 on K1, as above.
7. **Wrist pinch at 32-35° of backward bend.** Fix: move the pod 30 mm toward the elbow and end the armour at x −85. Fig. 1 shows the moved pod.
8. Minor, accepted: thumb reach to the rocker (cardboard mock-up first), fingertip-sensor false trips (ignore it while driving), bit-rod retention, about 9 wires across the knuckle.

Corrected C2 scores:
- K2 back to 10 after fixes 1-3.
- K4 5.87: finger mass 60 g with the slider, total 139 g.
- K5 3: four unproven mechanisms (hinge alignment, tendon auto-coupling, servo petal cup, free-pitch aim) plus 80 h (guess).
- K7 $185.

### C6 (claimed 73.8; review 68.7; final 68.6)

Accepted:
- **Yaw** (−2, see above).
- **Check 8 pinch fails.** The arm lands at 12.3 rad/s, so a 30 mm edge closes at 0.37 m/s against the 0.2 m/s limit (calc). Fix: slow the last 25° of the swing and fit a TPU skirt. Check 8 then passes.
- **The stowed arm bridges the wrist.** Fix: stow the arm on the plate.
- **"Hold back 2 s" means both loosen and retract.** Fix: give retract its own gesture.
- **Power-off auto-stow cannot run**, because the cut-off switch keeps the servo unpowered.
- **The finger must be held stiff against 30 N.** Fix: drive only within a force band.
- Minor: gearbox life, the LiHV protection board, laser enabled only when latched, a clock-spring wiring loop at the pivot.

Check 4 still fails, and it fails by design. With the arm deployed, the bit tip at x 120 sits about 95 mm past the fist front whenever the firmware hangs or the cell dies (calc).

### C7 (claimed 80.6; review 63.4; final docked 62.3)

Accepted:
- **The score mixed two modes.** K1 = 8 came from the drawn, hand-held mode, while the aim and extend points came from the docked mode. The base score now uses the finger-aimed docked mode, as specified: 0.05 N·m, ±4 mm wobble, so K1 = 1. The drawn mode is shown as a goal-changing variant (73.2).
- **A single fault leaves the module out** (check 4). A cable break leaves the bit at x 110, 95 mm past the fist front (calc). Fix: a spring retracts the module and a palm-side cable extends it.
- **Check 8:** the carriage moves at 0.53 m/s (calc). Fix: a rotary damper.
- **Wrist block at 20°.** Fix: move the pod to x −195..−150.
- **Cable pressure over the knuckle:** about 180 kPa (calc). Fix: route the cable through free air.
- **The 1C cell runs at 2C.** Fix: a high-C cell.
- **Not enough connector pins.** Fix: a logic-level dead-man, and use the ID resistor also as a thermistor.

### Rejected or modified findings
- **C7 #13, DRV8833 trip near 1 A: rejected as stated.** The snippet was for the DRV8833C, while Pololu #2130 carries the DRV8833. I could not find the numeric trip level (looked up: ti.com SLVSAR1 shows only the mechanism). It stays a bench check for C2, C6 and C7.
- **C7 #1, bench K1 ≈ 3: replaced** by the rule value of 1 for the docked mode as specified.
- **C6 #3 pulp area, and the C6 K5 −1 for the finger-push test: rejected as C6-only.** C2 also pushes 30 N through the fingertip, onto an end wall of 250 mm² (guess). I made it a common sensitivity case instead (100 mm² → about 300 kPa, over the 200 kPa design limit).
- **C2 #5, 9-17 mm tip mismatch from a slanted MCP axis: treated as an upper bound.** The hinge is free in pitch and the bushing absorbs the slant. The sliding part is accepted.
- **C2 hours of 85: used 80 instead.** Both give the same K5 deduction (−3).

## 9. Pick, backup, and why the others lost

**Pick: C2 Pointer Half-Gauntlet, with the review fixes.**
- It leads in 12 of 13 sensitivity cases and is in the top three in all 13 (calc).
- It is the only concept that scores the full 12/12 on Forest's own words:
  - pressing the finger into the cup closes the petals;
  - straightening the finger slides the bit out 27 mm by tendon;
  - curling the finger pulls it back, even with the power dead;
  - the bit moves with the finger;
  - the driver, laser and tester modules hot-swap on a dovetail.
- It has a path to 8/8 safety with cheap fixes.

Its corrected design, from inside to outside:
- a windowed PETG dorsal plate on 4 EVA pads;
- a radial-side MCP hinge with a passive slider and bushing;
- a box-section finger splint and a fingertip cup with 3 TPU petals closed by a 2.2 g servo;
- a tendon, shuttle and pawl for the extend;
- a Pololu 150:1 HP module capped at 1.1 A, with soft-finish seating;
- a wrist pod holding a BETAFPV 300 mAh 30C cell, a 6 A protection board and a fuse;
- a logic-level thumb rocker that gates the driver in hardware.

**Backup: C6 Switchblade Sixth Digit (68.6).** Switch to it if the MCP splint cannot be made comfortable on Forest's hand (bench test 1 below). C6 leaves the finger bare and needs no hinge alignment. Its cost is a safety check that fails by design: the deployed arm stays rigid past the fist when the power dies. Build it only if a fold-away breakaway at about 4 N tip force (0.5 N·m at 120 mm, calc) is judged acceptable for that check.

Why the others lost:
- **C2 against C6:** the two are within 1 point, which counts as a tie. The tie rule favours C2: top-three count 13 against 12, with equal push cases. C2 also scores 1.67 more on K3, and C6 has the safety check that fails by design.
- **C7** drives screws best (0.20 N·m at 170 rpm, 0.1 mm wobble), but only when unclipped and held like an ordinary Xiaomi. On the finger it gives 0.05 N·m with ±4 mm wobble. Its review cost 18 points from the claimed 80.6. It wins only if Forest says unclip-and-hold is fine (question 1).
- **C4** (67.2, not attacked): its telescope wobbles 2.54 mm. Its push goes into a forearm bracer at 14 kPa for 7.8 s, and it drops to 62.8 in the push-path case. It also costs 100 h (K5 = 0).
- **C8** (66.7) stays the baseline. C2 beats it by only 2.8 points (calc), mostly on rpm and "technologically advanced".
- **C5** (65.0): a 158 h build with unproven jamming and bevel parts.
- **C3** (61.3): 272 g and 191 h.
- **C1** (56.1): cannot reach 0.1 N·m on the finger alone.

## 10. Sensitivity (corrected set, calc)

| Case | 1st | 2nd | 3rd | 4th |
|---|---|---|---|---|
| Base | C2 69.5 | C6 68.6 | C4 67.2 | C8 66.7 |
| K1 weight ×1.3 | C2 67.6 | C6 66.8 | C4 66.5 | C8 65.1 |
| K1 weight ×0.7 | C2 71.4 | C6 70.4 | C8 68.3 | C4 67.8 |
| K3 weight ×1.3 | C2 71.5 | C6 69.5 | C4 68.2 | C5 66.2 |
| K2 weight ×1.3 | C2 71.8 | C6 70.0 | C4 69.6 | C8 69.2 |
| Pololu run at 0.196 N·m (spare modules) | C2 72.1 | C6 71.1 | C4 67.2 | C8 66.7 |
| Yaw fix proven (−1, not −2) | C2 71.7 | C6 70.8 | C4 67.2 | C8 66.7 |
| **Fingertip push area 100 mm² (C2, C6 −2)** | **C4 67.2** | **C8 66.7** | **C2 65.1** | C5 65.0 |
| Push-path gate (C1, C4, C7 docked −2) | C2 69.5 | C6 68.6 | C8 66.7 | C5 65.0 |
| Tissue compliance ×0.7 | C2 69.5 | C8 68.9 | C6 68.6 | C5 67.2 |
| Tissue compliance ×1.3 | C2 69.5 | C6 68.6 | C4 67.2 | C8 66.7 |
| Build hours ×0.7 | C2 70.7 | C6 69.8 | C4 69.6 | C8 66.7 |
| Build hours ×1.3 | C2 69.5 | C6 67.4 | C4 67.2 | C8 65.5 |

- C2 leads by 0.6-2.1 points in every case but one (calc). That margin is small; the guessed inputs could move it.
- **The one case that flips the pick is fingertip pressure.** If the cup end wall touches only about 100 mm² of fingertip, the 30 N push makes about 300 kPa, which is over the 200 kPa design limit. C2 then falls to third, behind C4 and the zero-power C8.
- That is why the second bench test in section 13 measures exactly this.
- Top-three counts over 13 cases: C2 13, C6 12, C4 10, C8 4, others 0.

## 11. Open flaws that remain in the pick
- **Fingertip load.** The fingertip takes 30 N for about 7 s per screw, 20 screws a session: 120 kPa at a guessed 250 mm² (calc). Not measured.
- **Finger mass and blocked tasks.** 60 g sits on the finger (calc/guess). With the splint on, he cannot make a fist, pen-pinch, type or write. He takes it off for those.
- **Hinge fit.** The splint must follow the real MCP motion. The slider and bushing are a design guess until tried on Forest.
- **Torque cap.** The bit is capped at 0.157 N·m. That suits M1.6-M2.5 screws and M3 into plastic, but not final tightening of M3 into brass inserts, which may need 0.3 N·m or more (guess).
- **Wobble.** Over 1 mm until a palm strut or second hinge boss is proven.
- **Wiring.** About 9 wires cross the knuckle and 3 cross the wrist.

## 12. Questions only Forest can answer (each changes the goal)
1. **When a screw needs full torque, may the driver unclip and be held like a pen, or must it always drive while on your finger?** If unclipping is fine, C7 (73.2 drawn) becomes the pick. Our assumption: it must drive on the finger.
2. **Is it OK that the index finger is splinted while you wear it (no fist, typing or writing with that finger until you take it off)?** If the finger must stay free, the pick moves to C6 and its safety trade-off. Our assumption: OK.
3. **What screws do you mean: small electronics screws (M1.6-M3), or also bigger screws such as M4 and wood screws?** Bigger screws need about 1 N·m or more (guess). That is 5-6 times our cap, and no finger-mounted design here reaches it. Our assumption: small screws.

## 13. Next step and what it proves

**Measure Forest's hand, then build an unpowered C2 bench rig** (about 10 h, about $40, guess). The rig has the printed plate, the radial MCP hinge with slider and bushing, the splint, and a fingertip cup moulded to his finger. A dummy module carries a 28 mm H4 bit. Four tests:
1. **Fit and hinge.** Curl and straighten 100 times. Measure the slider travel and any rubbing.
   - Pass: no red marks after 10 minutes. Fail → switch to the backup C6.
2. **Fingertip push.** Press 30 N for 9 s, 20 times, on a kitchen scale. Ink the fingertip to measure the contact area.
   - Pass: area ≥ 150 mm² (≤ 200 kPa) and no pain. This is the one figure that flips the pick (section 10).
3. **Aim stiffness.** Apply a 3 N side load and 0.16 N·m with a luggage scale and a lever arm. Read the tip movement with a dial gauge.
   - Pass: under 1 mm with a palm strut. That proves the yaw fix.
4. **Drive module on the bench.** Drive the Pololu 150:1 at 1.1 A into M2 and M3 test screws in PETG and in brass inserts, and log the torque. Check that the 0.157 N·m cap seats the screws without the gearbox slipping.
   - Also measure the brake stop time (target 20 ms) and the DRV8833 trip current.

Electronics, petals and show armour come only after tests 1-3 pass. Those three tests decide whether a finger-aimed screwdriver works on this hand at all.
