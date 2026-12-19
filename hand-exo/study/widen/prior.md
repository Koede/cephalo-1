# WIDEN: Prior-art sweep (real products and maker builds)

Tags: (calc) = worked here, (looked up: URL) = from a source, (guess) = estimate. "UNVERIFIED" = the source is a secondary article or listing, or the claim is unclear.

## Key findings

1. **No single product does what Forest wants.** The parts all exist separately. Wrist hidden blades extend a blade past the fingers when a finger lifts. Tendon gloves close fingers with a motor far from the hand. Precision drivers make 0.05 to 0.2 N·m. Prosthetic quick-disconnect wrists swap tools with a button-and-twist. Servo Iron Man gauntlets open armour plates on a hand gesture.
2. **I could not identify the viral auto-closing "finger armour".** The closest real things are listed below. None of them closes around a finger by itself when the finger is pressed in. **Ask Forest for the link.** It may be a cable-linked articulated armour ring that moves with the finger, or a bistable snap shape like a finger trap or slap bracelet.
3. **Commercial gloves set a mass budget.** Ironhand puts about 50 g on the hand and carries the rest (2.75 kg) in a pack (looked up: https://www.newequipment.com/product-directory/safety/ergonomics/exoskeletons/product/55121676/72880-bioservo-technologies-ironhand-20). SenseGlove Nova is about 320 to 350 g per glove and is worn for training sessions (looked up: https://www.knoxlabs.com/products/senseglove-nova, https://bestware.com/en/senseglove-nova-2.html). **Lesson: keep the motor and battery on the wrist or forearm. Send motion to the hand by cable or shaft.**
4. **The Iron Man gauntlet project on GitHub already has a safety pattern we can copy** (looked up: https://github.com/TobyM-engineering/Iron-Man-Gauntlet-Mark-1):
   - a three-position SAFE/SHOW/FULL switch
   - nothing moves at power-up
   - servo stall detection (INA219) that releases a jammed servo
   - a 10 A fuse
   - LEDs that stop before 55 °C
   - a watchdog that resets the controller if the code hangs.

## Prior-art table

| # | Item | What it does / mechanism | Mass, price (tagged) | What we borrow |
|---|---|---|---|---|
| P1 | MakerWorld articulated finger armour: fishing-line "eagle" armour, print-in-place hinged rings | Fishing line runs from a ring to the armour plates. Bending the finger moves the plates. Passive. | Not stated. Likely a few g (guess). | Finger motion drives the show with no power. Gets the "transform" look cheaply. (looked up: https://makerworld.com/models/1225127; UNVERIFIED that this is Forest's video) |
| P2 | Printed finger traps; bistable Venus-flytrap demonstrator | Snap-through shells that have two stable shapes. A push flips them. | Not stated | A self-closing cup that needs no motor: the finger trips the snap. (looked up: https://www.instructables.com/Working-Finger-Trap-Keychain/, https://arxiv.org/pdf/2511.01350) |
| P3 | Servo Iron Man gauntlets: TobyM Mark 1, TommyTech MK42 (Cults3D), Fab Academy glove | MG90S or MG996R servos on a PCA9685 driver open plates in sequence. Flex sensors read gestures. The Fab Academy glove opens and closes by servo to make it easier to put on. | Mark 1: 2S LiHV 1100 mAh pack, 6× MG90S (looked up: GitHub above). Mass not given. | Gesture trigger, sequenced "wow", safety modes, stall release. (looked up: https://cults3d.com/en/3d-model/gadget/3d-printed-iron-man-gauntlet-fully-transformable-and-interactive-mk-42-inspi-tommytech2, https://fabacademy.org/2025/labs/riidl/students/mihir-shah/project/) |
| P4 | Assassin's Creed hidden-blade builds, dual-action | A blade on a drawer slide under the forearm. A cord to a finger ring trips the latch, and a spring or band extends the blade. Dual-action designs also retract it. | One build uses a 16 in drawer slide and a 1/4 × 3 in extension spring. Another has 42 parts. (looked up: https://www.instructables.com/Assassins-Creed-Hidden-Blade-Xiphoid, https://printables.com/model/216934-assassins-creed-hidden-blade-dual-action) | **"Extend my finger" trigger**: a finger-ring cord, plus a long slide that runs past the fingertips. |
| P5 | Bioservo Ironhand and Carbonhand | Motors in a pack pull artificial tendons in the glove. Palm pressure sensors set the grip force. | Up to 80 N grip, about 50 g on the hand, 2.75 kg system, about $6,500 (2020) (looked up: https://www.therobotreport.com/ironhand-robotic-glove-uses-faulhaber-drives-reduce-worker-strain/, newequipment link above; UNVERIFIED listing) | A remote motor with a cable to the finger. Force set by a sensor. |
| P6 | Dexmo (Dexta) | A linkage exoskeleton on the back of the hand. 5 force-feedback units, 11 DoF. | About 170 g (UNVERIFIED). Kickstarter F2 $179 (2016) (looked up: https://www.engadget.com/2016/08/24/dexmo-exoskeleton-glove-force-feedback/, https://roadtovr.com/?p=162746) | A hub on the back of the hand with links to the fingertip thimbles. |
| P7 | SenseGlove Nova | Magnetic brakes pull cables to the fingertip straps. Resists up to 20 N per finger within 10 ms. | 320–350 g per glove, $5,000–6,000 (looked up: knoxlabs, uploadvr https://uploadvr.com/senseglove-nova-2-gloves-palm-feedback) | Fingertip strap with a cable. A brake (no motor) can hold a pose. |
| P8 | HaptX G1 | 135 microfluidic actuators per glove, driven by a backpack Airpack. | Airpack about 7.7 kg. $5,495 per pair plus $495 per month (looked up: https://vrarwiki.com/wiki/HaptX_Gloves_G1, https://www.eenewseurope.com/en/haptic-gloves-priced-for-scalable-deployment) | What **not** to do: off-hand fluid power is too heavy for us. |
| P9 | Festo ExoHand | 8 double-acting pneumatic cylinders (DFK-10) on an SLS polyamide exoskeleton fitted to one hand. | Force not published (looked up: https://www.festo.com/ph/en/e/about-festo/research-and-development/bionic-learning-network/highlights-from-2010-to-2012/exohand-id_33631) | A hand-fitted printed shell and linear actuators along the back of the fingers. |
| P10 | e-NABLE Raptor Reloaded | Body-powered. Wrist flexion pulls cords that close the fingers, and elastic opens them. A student clamp locks the cords. | e-NABLE devices about 1 lb typical, 100–280 g target (looked up: https://bmedesign.engr.wisc.edu/public/projects/f18/enable_hold/file/view/62a1f5d2-90f0-478d-84a4-03373be6da28/Final%20Report.pdf) | A cord-lock to hold the wrap with no power. Elastic return means it opens when released. |
| P11 | Tool Ring (titanium), screwdriver rings, finger-tool patents | A ring holds 1/4 in hex bits: PH2, pen, cutter, flashlight. Patents cover thimble drivers and a fingertip ratchet. | $65 early-bird for the ring and 4 bits (looked up: https://www.yankodesign.com/2021/07/15/a-wearable-multitool-edc-shaped-like-a-ring-so-you-can-carry-an-entire-toolkit-on-your-finger/amp/; patents https://patents.google.com/patent/US2788817, https://patents.justia.com/patent/20190039231) | **Hex bit as the module standard.** A manual fallback. |
| P12 | Leatherman Tread | A bracelet whose links are tools (hex drives, screwdrivers). | 168 g, $165, 29 tools (looked up: https://www.leatherman.com/products/tread, https://www.backcountry.com/leatherman-tread-multi-tool-bracelet) | Tools carried as part of the cuff structure. 168/29 = **5.8 g per tool** (calc). |
| P13 | Prosthetic quick-disconnect wrists (Q-C, USMC-style, TRS) | Press a button, twist, and pull off the terminal device. Locks against rotation. | (looked up: https://3d.nih.gov/entries/3DPX-020305/1, https://fillauer.com/products/quick-disconnect-wrist) | **The module interface**: rotation-locked, one-hand release. A printable version exists on NIH 3D. |
| P14 | Xiaomi Electric Precision Screwdriver | Motor, gearbox and clutch in a 16.4 mm tube. 4 mm hex bits. | 0.05/0.2 N·m, 170 rpm, 350 mAh at 3.7 V, 59 g driver, 159 mm long (looked up: https://www.mi.com/us/product/xiaomi-electric-precision-screwdriver/specs/) | A proven drive with a torque limit, bought ready-made. |
| P15 | Wowstick 1F+ | The same type of tool. | 0.15 N·m soft, 200 rpm, about 280 g (unclear whether this is the set or the driver; UNVERIFIED) (looked up: https://shop.pimoroni.com/products/wowstick-1f-precision-dual-power-screwdriver-set) | A second donor option. |
| P16 | Third Thumb (Dani Clode) | A printed extra thumb. Two motors on a wrist strap pull cables. Pressure sensors under the toes control it over Bluetooth. | Mass not found (looked up: https://www.ucl.ac.uk/news/2021/may/robotic-third-thumb-use-can-alter-brain-representation-hand) | An **extra digit** carries the tool, so the real finger stays free. |
| P17 | Ringly (2014) | A notification ring with an LED and a vibration motor. | $195. Mass not given ("hefty") (looked up: https://www.wareable.com/reviews/ringly-review) | Only an indicator LED or buzz in a ring-sized part. |
| P18 | Laser classes | Class 2: visible light, 400–700 nm, ≤1 mW continuous. Safe only because people blink away from bright light; not safe when stared into or viewed through optics. | (looked up: https://www.gov.uk/government/publications/laser-radiation-safety-advice/laser-radiation-safety-advice) | The laser module must be ≤1 mW and visible. US "pointer" modules are often Class 3R at 1–5 mW, which is too strong. |

## Shared numbers used below

- Load on the wrist cuff from 0.2 N·m of driver twist, with straps 60 mm apart (guess): force couple 0.2/0.06 = **3.3 N** (calc). On a 20×30 mm pad that is **5.6 kPa** (calc), under the 16 kPa discomfort limit [wrap.md].
- Driving an M2×5 screw (0.4 mm pitch): 12.5 turns. That takes **4.4 s at 170 rpm** and **7.5 s at 100 rpm** (calc).
- A 2.2 g micro servo (0.1 kg·cm) on a 4 mm pulley gives 0.0098/0.004 = **2.5 N** of cable pull (calc). The wrap needs about 0.8 N [wrap.md], so a force limit is still needed.

## Options (whole-concept, each built on prior art)

| Opt | Name | How it works | Key numbers |
|---|---|---|---|
| A | **Hidden-blade driver** (P4+P14) | Forearm or back-of-hand cuff carries a stripped Xiaomi drive. A hex shaft slides inside a hex tube and runs along the back of the index finger. Straightening the finger pulls a ring cord, which trips a latch, and a spring or small motor extends the bit past the fingertip. Twist goes into the cuff. | Bit travels from x≈70 to x≈120, a **50 mm stroke** (guess). Torque 0.2 N·m (looked up). Mass on hand about 40 g, about 120 g on the cuff (guess). |
| B | **Tendon-wrap Iron Man glove** (P5+P3+P10) | A wrist pod holds the motors. Cables close printed armour petals round the finger when a fingertip switch is pressed. A cord-lock holds the wrap with no power. A pull-tab releases the lock. The driver module clips to the back-of-hand plate. | Pull 2.5 N against 0.8 N needed (calc). Mass on hand ≤50 g, Ironhand benchmark (looked up). Close time ≤0.3 s (guess). |
| C | **Quick-disconnect tool bay** (P13+P11+P12) | The back-of-hand plate has a rotation-locked bayonet socket with pogo pins (Adafruit 5467, 6 pins). Modules: driver (4 mm hex), battery tester, Class 2 laser, LED. | Laser ≤1 mW (looked up). Module mass target 10–60 g (guess). Swap time <5 s (guess). |
| D | **Servo armour showpiece** (P3) | Copy the TobyM Mark 1 layout: flex sensors pick the gesture, servos sequence the plates, SAFE/SHOW/FULL switch, stall release. The screwdriver is one "FULL"-mode module. | 2S 1100 mAh pack: 7.4 V × 1.1 Ah = 8.1 Wh (calc). 6× MG90S (looked up). |
| E | **Unusual: sixth "tool finger"** (P16) | A printed extra digit on the outer (radial) side of the index finger holds the driver. Pressing the index finger, or a thumb switch, makes it swing out and point. The real finger stays bare and usable. | Digit about 100 mm long (guess). 30 g tool at 100 mm gives 0.03 N·m on the plate (calc). |
| F | **Passive snap-wrap** (P2+P1+P10) | A bistable printed or steel band (slap-bracelet idea) snaps round the finger when the finger presses a trip tab. A peel tab opens it. No electronics in the wrap. The driver still comes from A or C. | Trip force 2–5 N (guess). Wrap electronics 0 g (calc). |
| G | **Remove the function: holster + passive ring** (P14+P11) | No powered tool on the finger. A Xiaomi driver sits in a magnetic quick-draw holster on the forearm. A Tool Ring carries a manual bit. The "exo" becomes look plus LED or laser. | 59 g driver (looked up). Draw time about 2 s (guess). Cost about $65 + about $40 (Tool Ring looked up, driver price a guess). |

### Pros, cons, killer risk

| Opt | Pros | Cons | Killer risk |
|---|---|---|---|
| A | Matches "extend my finger" exactly. The hidden-blade trigger is proven. The drive with its clutch is bought ready-made. | A rigid shaft along the finger blocks finger bending while extended. The telescoping shaft needs to be stiff. | The shaft must stow behind the PIP knuckle, or the finger cannot bend when the bit is retracted. |
| B | Strongest "wraps around it" wow. Motor weight is off the hand. Holds with no power. | Cable routing and friction. Force must be limited to ≤5 N. | Cable jams and pinches the finger. Mitigation: the pull-tab always opens it with no power. |
| C | Directly answers Forest's swap request. A standard hex makes modules cheap. | Connector wear and bayonet slop. | Pogo pins stay live and short when the bit is inserted. Mitigation: power only after the lock clicks home. |
| D | Proven open build with a ready safety pattern. Maximum Iron Man look. | Heavy, many servos, little practical screwdriving. | Mass and heat over 30 min. Mitigation: plates move only in SHOW mode. |
| E | Novel. Keeps the hand fully usable. No bit to align along a bending finger. | Unfamiliar to control. Bulky on the outer side of the hand. | Hits objects or the thumb during normal use. |
| F | Cheapest and failsafe. Instant snap is a good wow. | One fixed size. The snap force is set at print time. | Snap force pinches, or drifts with PETG creep. |
| G | Zero risk, works today, about $100. | Not an exoskeleton, so no wow. | Forest rejects it as not what he asked for. |

## Lean for next stage (not a pick)

Combine **A + C + B/F**:
- a back-of-hand plate with a quick-disconnect bay (C)
- a hidden-blade-style extending driver as the first module (A)
- a finger cup closed by cable or snap, used for location only (B or F)
- the TobyM safety-mode pattern (D).

Keep G as the baseline that any option must beat.

## Gaps

- The viral video Forest means is not identified.
- Dexmo mass, Wowstick driver-only mass and Third Thumb mass are not verified.
- tarvk.github.io (ring hidden blade) and pololu.com failed to resolve from this session, so the Pololu numbers in the brief were not re-checked here. Those hosts need allowing in the network settings for a re-check.
