# WIDEN: Attach and anchor (where the device grips, and where the loads go)

Sub-function: hold the device on Forest's right hand, and carry two loads into his body. The first is the screwdriving reaction twist, 0.05–0.3 N·m about the bit axis. The second is the push, 10–30 N along the bit. Frame: x runs along the index finger from the MCP knuckle (fingertip at x≈94), y points toward the thumb, z points up from the back of the hand. Calcs: `/home/user/cephalo-1/hand-exo/study/calc/attach_calc.py`.

## Main findings

1. **The earlier wrap report's claim holds for one ring, but it is too pessimistic for a long sleeve at the low torque setting.** Friction torque on a sleeve is T = μ·p·2πr²w.
   - One 20 mm ring at μ=0.5 needs 16 / 32 / 48 kPa for 0.1 / 0.2 / 0.3 N·m (calc). That matches the earlier 17–50 kPa. Cuff discomfort starts at about 16–34 kPa (looked up in the earlier report, ref [1]), so the claim is confirmed.
   - With two rings (35 mm of contact) or a 50 mm sleeve, **0.05 N·m needs only 4–8 kPa** (calc, μ 0.3–0.5). That covers the Xiaomi-style "low" setting of 0.05 N·m, which is enough for M1.6–M2.5 electronics screws (guess).
   - 0.2–0.3 N·m still needs 14–35 kPa (calc). That is too much to hold for 30 min, but it may be tolerable in 2–5 s bursts if the wrap tightens only while the motor runs. That clamp idea belongs to the wrap lane.
   - Skin friction μ is about 0.5 for dry skin and rises when skin is moist ([Derler & Gerhardt review](https://doc.rero.ch/record/315296/files/11249_2011_Article_9854.pdf)). Sweat helps grip, but the value cannot be relied on.
2. **Slip is not the only problem: so is compliance.** Even with no slip, the twist passes through skin shear (7–18 kPa at 0.2 N·m for 50–20 mm of contact, calc) and then through the finger's own axial roll at the MCP. I found no published stiffness figure for that roll. My guess is 10–20° of roll at 0.2 N·m. So a finger-only mount "wobbles" under full torque even when it does not slip.
3. **Taking the twist on the back of the hand is easy.** The hand is about 85 mm wide (est.), so a dorsal plate reacts 0.3 N·m with a couple of about 5–6 N across a 50–60 mm lever. That is **6–7.5 kPa on 20×40 mm pads** (calc), inside the 4–8 kPa comfort target. After the plate, the forearm takes the load: maximum pronation and supination torque is 13.1 / 16.2 N·m ([PubMed 12121684](https://pubmed.ncbi.nlm.nih.gov/12121684/)). The screwdriver uses about 2% of that (calc).
4. **The push has a natural home: the fingertip.** A closed thimble tip spreads 10–30 N over about 150 mm² at **67–200 kPa** (calc). That is like pressing a stiff button, and well under the pressure-pain threshold over the nail bed of about 615 kPa (95% CI 266–1424) ([12 healthy subjects](https://pesquisa.bvsalud.org/paraguay/resource/es/mdl-15629873)).
   - A palm strap that tries to take the push instead tends to slide toward the wrist, where the hand narrows from about 85 to about 60 mm (est.). So it needs a thumb-web strap (10–30 kPa, calc) or a wrist cuff.
   - A forearm cuff pushed toward the elbow wedges onto the widening forearm, so it locks itself (guess on geometry).
5. **Mass is not the limiter.** About 48–52 g on the finger at an average x≈62 mm gives **0.03 N·m about the MCP** (calc). Index-finger extension force is about 38% of the 110.7 N flexion force, so about 42 N ([Li et al. 2003](https://experts.arizona.edu/en/publications/multi-directional-strength-and-force-envelope-of-the-index-finger/)). At a guessed 22 mm lever that is about 0.9 N·m (calc), so the device uses about 3%. The wrist moment is 0.08–0.12 N·m in every option (calc). For comparison, the commercial Carbonhand glove system weighs 700 g in total ([Exoskeleton Report](https://exoskeletonreport.com/product/carbonhand/)). The real limits are **comfort pressure, wobble and donning**.
6. **Pointing conflict.** If the tool sits on the hand plate, pointing the finger no longer aims it. To keep "extend my finger", the tool must ride on the finger, and the twist must reach the plate through a **link that locks only while driving**: a lockable MCP hinge or splint.

## Options

| | Option | How it grips and where the loads go | Mass on finger / total (g, guess) | M about MCP / wrist (N·m, calc) | Twist path and skin pressure (calc) | Push path (calc) | Don (one-handed, left) | Mobility |
|---|---|---|---|---|---|---|---|---|
| A | **Finger-only split rings** (2 rings on proximal + middle phalanx, TPU liner, magnetic dock for tool) | Everything on the finger | 49 / 49 (battery on ring) | 0.030 / 0.076 | Friction plus nail-flat form fit. 0.05 N·m at 5 kPa. 0.2 N·m at 20 kPa (μ 0.5): fails for sustained use | Ring edge on skin, about 30 kPa+; slides | ~5 s (guess) | Full |
| B | **Thimble + proximal ring** (closed fingertip cap with nail-flat key, plus 1 ring) | Finger only, with the push into the tip | 52 / 52 | 0.033 / 0.081 | Form-fit cap + ring, 35–50 mm of contact. 0.05 N·m OK. 0.2 N·m at 14–20 kPa in bursts. Roll wobble 10–20° (guess) | Fingertip cap 67–200 kPa: good | ~5 s | Full, but fingertip feel lost |
| C | **Half gauntlet: dorsal hand plate + palm/thumb-web strap + finger splint with lockable MCP hinge** | The tool rides on the finger. While driving, the hinge locks and the twist goes into the plate | 48 / 128 | 0.031 / 0.118 | Plate couple: 0.3 N·m gives 6–7.5 kPa: **pass** | Fingertip cap, or splint → plate → thumb-web strap at 10–30 kPa | ~10–15 s with a one-hand magnetic buckle ([Fidlock](https://fidlock.com/components/en)) | MCP free when unlocked. Wrist free |
| D | **Full gauntlet: C + hinged wrist cuff + forearm bracer** (battery and electronics on the forearm) | Wrist hinge passes the push into the tapered forearm cuff | 48 / 198 | 0.031 / 0.107 | Plate couple 6–7.5 kPa, then cuff | Through the wrist hinge into the forearm taper. About 14–42 kPa if about 15% of the cuff bears (guess) | ~20–30 s (BOA-style dial, guess) | Wrist flexion/extension through the hinge. Radial/ulnar deviation limited unless 2-DOF |
| E | **Glove-integrated** (textile glove with printed thimble and dorsal plates riveted or sewn on) | The fabric spreads the load | 42 / 119 | 0.028 / 0.108 | Fabric stretch lets the plates rotate. Stiffness poor (guess) | Fingertip of the glove | ~15–20 s | Tactility and heat worse for all fingers |
| F | **Unusual: thimble + "thumb wing" (pen-grip anchor)** | A lateral wing on the thimble at y≈20–30 mm. The thumb presses it, as when holding a pen. The user's own pinch reacts the twist. No straps | 50 / 80 | 0.032 / 0.093 | Thumb force 7–15 N for 0.2–0.3 N·m (calc). Thumb pad, short bursts. Strap pressure 0 | Fingertip cap | ~8 s | Full while not driving. The thumb is busy while driving |
| G | **Removes the function: hand-held "power knuckle" grip** (palm handle the fingers close around; the index finger lies in a top cradle that still wraps; the bit extends past the fingertip) | Hand grip, like any tool | 5 / 102 | 0.003 / 0.104 | Grip on handle. Trivial | Palm 4–12 kPa | ~1 s (pick it up) | The hand is occupied, so it is not a wearable |

### Pros, cons, killer risk

| | Pros | Cons | Killer risk |
|---|---|---|---|
| A | Lightest, simplest. Laser and battery-tester modules need no twist path | Cannot hold 0.2–0.3 N·m. Ring edges take the push | Bit rolls and skids at full torque. Forest calls it a toy |
| B | Push goes where nature puts it. Very "Iron Man finger" | Twist still only marginal. Hot, sweaty fingertip; nail-flat fit needs a measured finger | Finger roll compliance (unmeasured) makes the high-torque setting unusable |
| C | Only option that meets every load case inside 8 kPa and keeps pointing aim. Natural place for the battery and the wrap actuators | The MCP hinge must follow the human MCP's moving centre. The palm strap reduces grip a little | Hinge misalignment chafes the MCP during free flexing, or the lock releases while driving |
| D | Maximum Iron Man look. Push goes cleanly into the forearm. Battery mass is off the hand | About 200 g, 20–30 s to put on, sweat under the cuff, the wrist hinge must align too | Bulk and don time stop him wearing it, and wrist-hinge misalignment |
| E | Fast to make, spreads pressure | Fabric creep, poor stiffness, heat, looks less "machine" | Twist stiffness too low. Plates migrate |
| F | Zero standing strap pressure. Strong (pinch force is tens of N, guess). Cheap | Needs the thumb. Not hands-free. Less "exo" | Forest finds it "not an exoskeleton". Thumb fatigue on long jobs |
| G | Trivially solves every load. Fastest to build | Not worn. Breaks the brief's spirit | Fails Forest's core wish ("on my hand") |

## Recommendation to carry into the next stage

- **Primary: C (half gauntlet with lockable MCP splint).** Upgrade to **D** only if the forearm bracer is wanted for the look or for battery mass.
- Combine C with B's **closed fingertip cap for the push**, and use A-style rings for location only.
- Firmware rule: **lock the MCP hinge only while the motor runs.** Allow full 0.2–0.3 N·m only when the lock is engaged. When it is not (finger-only mode), cap torque at about 0.05 N·m.
- Keep F's thumb wing as a cheap printed add-on, a "manual brace" for stubborn screws.
- **Measure on Forest** before CAD:
  - index phalanx lengths, breadth and depth at the DIP and PIP
  - hand breadth at the MCP heads and at the wrist
  - forearm circumference 50 mm and 100 mm from the wrist crease
  - nail width
- Prior art shows that finger-borne screwdrivers exist as passive rings and thimbles: [screwdriver ring](https://yetch.studio/products/screwdriver-ring), [Tool Ring](https://www.yankodesign.com/2021/07/15/a-wearable-multitool-edc-shaped-like-a-ring-so-you-can-carry-an-entire-toolkit-on-your-finger/amp/), [US2788817 thimble screwdriver](https://patents.google.com/patent/US2788817), [fingertip ratchet US20190039231](https://patents.justia.com/patent/20190039231). None of them reacts powered torque. Those are all hand-turned, so the user's finger is the motor and the reaction torque never arises.

## Rejected wildcards
- **Skin adhesive patch with a magnetic dock.** Sweat over 30 min and peel on removal (guess).
- **Vacuum-jamming liner.** Adds a pump and leaks. Belongs in the wrap lane if anywhere.

## Gaps and caveats
- I found no published figure for finger axial-roll stiffness or for pressure-pain thresholds on the back of the hand. Both stay (guess) and are worth a bench test: a 0.2 N·m torque wrench on a thimble, measuring roll.
- Li et al. 2003: I read only the abstract via search. The lever arm for the extension force is assumed.
- Two hosts were blocked in this session (pmc.ncbi.nlm.nih.gov, sites.pitt.edu), so full texts were not read.
- The skin comfort limits (4–8 kPa sustained, 16–34 kPa discomfort) come from the earlier report's sources and were not re-fetched.
- All masses are (guess) until the other lanes size the tool module.
