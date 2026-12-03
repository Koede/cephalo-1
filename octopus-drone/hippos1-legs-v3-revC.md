# Hippos-1 legs v3 rev C: RobStride 04 on the fore flex joints (2026-11-20)

Forest: "Make the jump power more", then chose "Fit the RS04 motors" from the option study (`claude/centauri1-agility.md`, section "More jump power"). During the work: "make all parts real non-schematic, make sure everything actually connects and works as it will irl" (section 4: started, not finished).

Code: `claude/code/hippos/legs_v3b/` (same folder as rev B; `hippos_legs_cad.py` is now rev C, the rev B file is kept locally as `hippos_legs_cad_revB.py`). Supersedes the fore upper stack of `claude/hippos1-legs-v3-revB.md`; everything else in rev B stands. Hind leg unchanged.

## 1. What changed
- **Fore flex (shoulder) joint motor: RobStride 06 -> RobStride 04** (dia 120 x 56 mm, 1.42 kg, 40 / 120 N m, 200 rpm free at 48 V; output flange 9 x M5 on a 35.86 mm circle, housing 10 x M4 on a 106 mm circle: RobStride product page).
- **Speed-up belt 46T : 22T (2.09:1)** in place of the 36T : 54T reduction: 576-8M-20 (72 teeth, stock: RS 175-758, McMaster 7939K109, Gates 576-8MGT-20), 46T printed pulley on the motor (pitch dia 117.1), 22T on the humerus shaft (pitch dia 56.0, the smallest 8M pulley). At the joint: 2070 deg/s free at 39.6 V (was 1584), 18.2 N m rated / 54.5 N m peak after 95 % belt efficiency (was 15.7 / 51).
- **Idler: toothed 22T inside the loop**, centred in the 63 mm gap between the two pulleys, pushing the front span out by 6.1 mm (slack-free length 575.5 mm on the fixed 148.6 mm centres). 8M wants no small back idler (min 100 mm on the back, Ammeraal Beltech HTD8M data).
- **Yoke:** flange 7.5 mm higher (z 62.6, clears the belt's back at r 60.6 and the motor at r 60), outboard cheek 7 mm further out (y 82..90) for the longer motor; stub bearing 6805 moves with it.
- **Scapula:** plate outline as rev B (a wider outline met the folded forearm at 140 deg flex); plate B gets a full 60 mm disc at the pivot for the motor's 106 mm bolt circle; edge webs start lower (rear z -86, front z -112) to clear the wider belt.
- Gas spring anchors re-searched round the larger motor (upper stud at x 38, z -60.6 from the pivot).
- Load model: `legs_motion.ACTS` knee front = RobStride 04, ratio 22/46; belt efficiency now applied to any ratio other than 1.

## 2. Checks
- `legs_cad_verify.py`: no shared volume; **fore 1741 poses, hind 580: tightest 1.5 mm, nothing under the rule.** Flex still clean to 142 deg (first contact at 144: belt against the forearm), fold to 120 deg as before.
- Mass: four legs 17.47 kg (rev B 15.59), Centauri-1 41.65 kg (39.8).
- Loads (study rule, at the new mass): fore flex trot x1.08 (rev B x0.97: now passes), gallop x1.03. **Hind stifle is now further under the rule: trot x0.91, gallop x0.95** (heavier robot; the hind stifle decision is still open).
- Belt: peak 1710 N in a gallop (motion test), about 480 N rms in a trot. Elatech lists 3190 N allowable for a 20 mm steel-cord polyurethane HTD8M; tooth shear on the 22T pulley about 1450 N continuous (est. from the same sheet). The peak is above that continuous figure. A 30 mm belt (576-8M-30, stock) would cover it but needs the plates 6 mm further apart: not done.
- The 46T pulley hangs on the RS04's output bearing: 1.7 kN belt pull about 20 mm from the flange = about 34 N m of tilt. The RS04's allowed tilt moment was not found.

## 3. Jump
| | rev B | rev C |
|---|---|---|
| Standing jump rise, empty pack | 121 mm | 166 mm |
| Sprint jump in the air, 39.6 V | 402 mm (1.6 m/s) | **589 mm** (2.0 m/s take-off, 0.8 push; 941 mm hoof mark to mark; hooves 135 mm up; speed margin x1.61) |
| Sprint jump in the air, 48 V | 511 mm (1.8 m/s) | **708 mm** (2.2 m/s; 1073 mm mark to mark; hooves 150 mm up; x1.74) |
| Take-off power / bus current | 0.98 kW, 31 A | 1.42 kW, 45 A (39.6 V); 1.73 kW, 45 A (48 V) |
| Landing brake | 987 N | 1033 N against 1331 N at that crouch |
Every frame of both runs: joints in range, 1.5 mm inside a leg, more than 12 mm leg to leg and to the neck. 2.2 m/s was the fastest take-off tried at 48 V. The bounding leap, bar leap, turns and course in the agility viewer are still rev B runs.
Pack: 45 A at take-off is 22.5 A per pack with two strings; the earlier body note fused each pack at 30 A.

## 4. Real parts (started 2026-11-20, not finished)
State of the model today:
- **Real geometry:** printed structure with bearing seats, bores and running fits; line routes; toggle; buffer; stock belt lengths.
- **Envelope only:** motors (plain cylinders: no flanges, bolt holes, connectors), pulleys (no teeth, flanges or hubs), belts (smooth bands), bearings (rings), servos (boxes), gas springs, pins and studs (no retention).
- **Nothing holds these yet (no fastener is modelled anywhere):** every motor to its mount and to what it drives; pulleys to shafts; shafts and bearings axially; middle arms to their shaft; cradle to the brackets and the brackets to the body; servo mounts; hoof stack; tendon anchors and tensioners; the idler's slot; gas spring ends; cables.
Data found: RS04 (above); RS03 output 9 x M4 on 30.35 mm, housing 8 x M4 on 98 mm; RS02 output 6 x M4 on 24 mm, housing 9 x M3 on 73 mm.
Not found: the RS06 hole pattern (not in any listing: needs RobStride's RS06 STEP model or manual drawing); which face of each housing carries the mounting holes; the RS04's tilt-moment rating.
Order of work: 1 motors as real bodies with their bolt patterns, screws and matching holes; 2 pulleys and belts with teeth, hubs and flanges; 3 shaft and bearing retention; 4 printed-to-printed joints with screws and heat-set inserts; 5 servos, line anchors, tensioners; 6 cable routes. Fasteners become parts, so the clearance sweep covers them.

## 5. Open
Hind stifle under the load rule (worse in rev C); belt width; RS04 output bearing tilt; pack fuse against 45 A; body shell redraw; rev C runs of the bounding leap, bar leap and course; everything in section 4.
