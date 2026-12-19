# Hand-exo option study: SEED (whole concepts, criteria, common assumptions)

Stage: SEED, no new calculation. Every number here is copied from the widen reports in
`/home/user/cephalo-1/hand-exo/study/widen/` (attach, wrap, deploy, drive, iface, power, prior) and keeps
their tag: (calc), (looked up: source) or (guess). Numbers new to this file are marked (guess) or (calc) by
simple arithmetic. Frame: x along the index finger from the MCP (+ toward the tip, fingertip at x~94),
y toward the thumb, z up from the back of the hand. Units: mm, g, N, N·m.

Sub-function codes used below (from the widen reports):
- ATTACH: A rings, B thimble+ring, C half gauntlet (dorsal plate + strap + finger splint with lockable MCP hinge), D full gauntlet (C + wrist hinge + forearm bracer), E glove, F thumb wing, G hand-held grip.
- WRAP: A passive C-ring, B spring snap + trigger latch + magnetic break-away, C servo + Bowden iris petals, D motorised BOA lace, E pneumatic bladder, F SMA, G vacuum-jamming sleeve, H no auto-wrap.
- DEPLOY: A lead-screw carriage, B hex plunger through spline output, C switchblade swing arm, D telescoping hidden-blade barrel, E flex shaft push-pull, F pen-click, G finger-straightening tendon, H always-out capped.
- DRIVE: D1 N20 rail drive, D2 harvested pen-driver core, D3 slim coreless, D4 forearm motor + flex shaft, D5 gimbal BLDC + FOC, D6 CR servo hack, D7 wrist-twist ratchet.
- IFACE: A dovetail + 90-deg snap + button, B bayonet about z + pin, C magnetic pogo + pins + flick latch, D mini T-rail, E cold shoe, F auto-swap dock, G fixed multi-tool, H USB-C.
- POWER: A thumb-rocker gauntlet, B push-to-drive, C IMU gesture, D EMG, E voice/app, F smart cartridges, G zero-power.

## 1. Concepts (8)

### C1 "Ring Driver": simplest finger-only
- Summary: everything rides on the index finger. A closed thimble plus one proximal ring, a spring-snap petal
  cup that fires when the fingertip presses its floor, a short capped bit always out, a small N20 driver
  capped in firmware at the low (0.05 N·m) setting, and a thumb wing for a manual brace. Light modules
  (laser, tester) snap on by magnet.
- Choices: ATTACH B + F thumb wing; WRAP B (spring snap, N52 break-away); DEPLOY H (bit always out, TPU cap)
  or F pen-click as an upgrade; DRIVE D1 150:1 at 1S direct, firmware cap 0.05 N·m, thumb-wing brace for
  manual finish; IFACE C magnetic pogo + 2 pins + flick latch; POWER F-lite: one 300 mAh 30C cell in a
  wrist band with a 4-wire lead along the finger (no cell on the finger), single momentary button on the
  thimble side as dead-man.
- Layout: thimble x 70-100; proximal ring x 10-30; drive pod on top z +8 to +20 at x 30-75; bit tip at x~105,
  z~+12. Cell + XIAO + driver in a 70x25x12 mm wrist band (guess). Finger mass target ~50 g (attach A/B,
  guess); total ~80 g (guess).
- Known weakness carried to scoring: 0.2 N·m needs 14-20 kPa on the finger (calc, attach B).

### C2 "Pointer Half-Gauntlet": finger-aimed, plate-anchored (balanced)
- Summary: a dorsal hand plate with palm/thumb-web strap carries battery, electronics and the wrap servo. A
  finger splint hinges on the plate coaxial with the MCP; the hinge is free when idle and locks while the
  motor runs, so twist goes into the plate. Pressing the fingertip into the cup closes servo-driven iris
  petals. Straightening the finger extends the bit by tendon ("point to extend, curl to retract").
- Choices: ATTACH C (+ F wing as add-on); WRAP C (servo + Bowden iris petals, series spring, bias-open) at
  the fingertip + manual hook-and-loop on the plate; DEPLOY B+G (hex plunger through the motor's spline
  output, tendon across the MCP, pawl lock at full extension, lockout default locked); DRIVE D1 298:1 on 6 V
  boost, DRV8830 limit, soft-finish + 0.4 N·m ball-detent backstop; IFACE A dovetail + 90-deg snap +
  push-button, 6 pogo pins (GND, VBAT switched, 3V3, SDA, SCL, DET); POWER A thumb rocker on the middle
  finger, XIAO nRF52840 Sense, U3V40F6 boost, 300 mAh 30C cell.
- Layout: plate on dorsum x -70 to -5, 20x40 mm pads at y +/-25 (calc lever 50-60 mm, attach C);
  MCP lock hinge at x 0, z ~+13; splint x 0-60; module seat x 45-80 on top; spline motor x 10-35; bit tip
  stowed x~85, extended x 110-120 (deploy, guess); fingertip cup x 70-100. Finger 48 g / total 128 g
  (guess, attach C).

### C3 "Mark Gauntlet": whole-hand + forearm bracer, full suit-up show
- Summary: the full Iron-Man glove. Forearm bracer with motorised lace cinch, wrist hinge, dorsal plate,
  articulated finger plates on the index. Bracer holds battery, electronics and a holster of modules; the
  finger points into the holster and an auto-swap latch grabs the next module. Servo armour flaps run in a
  SAFE/SHOW/FULL mode pattern.
- Choices: ATTACH D; WRAP D (motorised BOA lace on bracer and plate, slip clutch + pull-up release) + C petals at
  the finger; DEPLOY B with servo rack (button deploy) + G auto-retract on flexion; DRIVE D1 298:1 on the
  splint; IFACE F auto-swap dock (latch geometry of A, servo-driven, manual release lever) with modules
  parked on the bracer; POWER A + E voice/app for non-hazard commands + TobyM SAFE/SHOW/FULL pattern,
  battery in the bracer.
- Layout: bracer x -250 to -120 (wrist at x~-110, guess from hand length 190 and MCP at ~95 from wrist);
  wrist hinge 2-DOF at x~-110; plate x -100 to -5; splint and tool as C2. Finger 48 g / hand 106 g /
  total 198 g (guess, attach D) + ~25-40 g for show servos and dock (guess).

### C4 "Hidden Blade": forearm/plate drive, telescoping barrel, nothing heavy on the finger
- Summary: the driver core lives on the back of the hand (or forearm). A two-to-three stage brass hex
  telescope carries the torque. When Forest straightens the finger, a finger-ring cord trips a pawl and a
  spring shoots the barrel out over the knuckle along the straight finger; curling the finger pulls the cord
  the other way and a small reel retracts it. Aim comes from the hand pose, the finger is the sight line.
- Choices: ATTACH C plate + D bracer (optional) with only a light finger ring/saddle; WRAP B spring snap ring
  on the proximal phalanx as the trigger ring (or H saddle); DEPLOY D (3 x 40 mm hex tube stages, spring out,
  pawls) triggered by G-style cord, retract by N20 cable reel; DRIVE D2 harvested Xiaomi/Fanttik core on the
  plate (0.05/0.2 N·m, 170 rpm, looked up mi.com), fall back to D1; IFACE B bayonet about z + spring pin: the
  whole drive pod is the module and docks on the plate, light modules ride on the same seat;
  POWER A thumb rocker, retract interlock on fist.
- Layout: drive pod x -70 to -10 on the plate at z +15 to +30 (guess); barrel tip from x 0 (stowed) to x 110
  (deploy D, calc); finger ring x 15-30, 3-5 g (guess). Finger ~5 g / total ~170 g (guess: plate 60 +
  pod 60 + barrel 20 + electronics 25).

### C5 "Knuckle Bevel Smart Driver": BOLD, smart motor on the plate, jamming sleeve, push-to-drive
- Summary: a gimbal BLDC with encoder sits on the plate with its axis on the MCP flexion axis (y). A bevel
  pair centred on the MCP hinge pin carries the torque into a short shaft along the finger, so the finger
  carrier holds only bearings, a shaft and the bit, and the twist is reacted by the hinge into the plate.
  The fingertip is held by a vacuum-jamming sleeve that goes soft-to-solid when the finger presses in.
  Driving starts when he pushes the bit onto a screw (closed-loop torque, seat detection, haptic click).
- Choices: ATTACH C (hinge locks in drive, bevel pinion coaxial with the hinge); WRAP G vacuum-jamming sleeve
  with ZR320 pump and NO vent valve on the plate; DEPLOY G tendon or B plunger on the finger shaft (spline);
  DRIVE D5 GM2804 + AS5048A + printed 5:1 planetary + bevel at the hinge (SimpleFOC); IFACE C magnetic pogo +
  pins + flick latch at x 45-80; POWER B push-to-drive (spin only above ~5 N push with finger straight and
  armed) + A rocker as arm/dead-man backup + E app/HUD.
- Layout: motor 28 mm dia x ~20 mm on the radial (+y) side of the MCP at x~0 (guess); planetary inline;
  bevel at x 0; finger shaft x 0-85 at z ~+12; jamming sleeve x 55-100; pump + valve + cell on plate
  x -70 to -10. Finger ~25 g (guess) / total ~180 g (guess: motor 42-51 g looked up iFlight + pump + plate).
- Note for calculators: a bevel orbiting a fixed pinion adds bit rotation when the finger flexes; harmless
  because drive is only allowed with the hinge locked.

### C6 "Switchblade Sixth Digit": BOLD, tool finger beside the real finger
- Summary: the tool is not on Forest's finger at all. A printed arm (a sixth "finger") pivots on the radial
  edge of the hand plate. Stowed, it lies back along the forearm/plate. Pressing the index into a cradle
  cup on the plate (which wraps round it) fires a servo flip of 180 deg, and the arm lands alongside the
  index, latched over-centre, bit past the fingertip. The real finger stays bare and free.
- Choices: ATTACH C plate + palm strap (no finger splint); WRAP C servo petals as the "press-in" cradle (arming
  trigger only, holds the index while armed); DEPLOY C switchblade arm (ES08MA II, torque-limited, over-centre
  latch) + optional F pen-click bit extension at the arm tip; DRIVE D1 298:1 in the arm tip pod; IFACE A
  dovetail at the arm tip (modules swap on the arm); POWER A thumb rocker + clear-zone rule (swing only with
  hand below shoulder by IMU).
- Layout: pivot at x~-10, y~+30 (radial side), arm 110 mm (deploy C, calc arc); deployed pod alongside the
  index at y~+18, x 30-90, bit tip x~110. Finger 0 g / total ~150 g (guess: plate 60, arm+pod 45, servo 12,
  electronics 25, wrap 8).

### C7 "Dock and Draw": CHANGES THE GOAL, the screwdriver is a module you hold
- Summary: the exo is a light gauntlet (plate + wrist band) with the auto-wrap fingertip cup, a fixed
  multi-sensor fingertip (Class 2 laser, LED, ToF, tester probes), and a magnetic quick-draw dock. The
  screwdriver is a self-contained smart pen module (stripped Xiaomi core in an Iron-Man shell, own cell)
  that parks along the back of the index on the dock for light work (0.05 N·m, finger-aimed), and is drawn
  from the dock into the palm for full torque like a normal driver.
- Choices: ATTACH C-lite (plate + wrist band, no lockable hinge) + G grip for full torque; WRAP B spring snap
  (or C petals) at the fingertip; DEPLOY H/draw (module draw is the "extend") + F pen-click bit in the module;
  DRIVE D2 harvested pen core in the module; IFACE C magnetic pogo + 2 pins (dock) + G fixed sensor tip;
  POWER F smart cartridge for the driver module (own cell, not on the finger when drawn), A-lite button on
  the module.
- Layout: dock along the dorsum x -40 to +60 at z~+15 (guess); fingertip sensor cap x 80-100; module 16.4 mm
  dia x ~130 mm (guess, cut down from 159 mm looked up mi.com). Finger ~15 g docked-light / total ~140 g
  (guess: driver 59 g looked up + plate 40 + sensors 8 + wrap 8 + band electronics 25).

### C8 "Zero-Power Gauntlet": mechanical baseline every concept must beat
- Summary: no LiPo. Spring snap wrap, pen-click bit, a ratchet H4 holder on a finger splint keyed to the plate;
  the bit is turned by forearm rotation with the finger pointing straight (wrist-twist ratchet). Optional
  CR2032 LED glow.
- Choices: ATTACH C (splint with MCP lock lever, manual) ; WRAP B; DEPLOY F pen-click (thumb button);
  DRIVE D7 ratchet, 1 N·m slip cap; IFACE A dovetail; POWER G.
- Layout: as C2 without electronics; plate x -70 to -5; splint x 0-60; ratchet holder x 60-95; tip x~110.
  Finger ~30 g / total ~80 g (guess).

## 2. Dropped combinations (with reasons)

- Any drive that reacts 0.2-0.3 N·m through finger rings or thimble alone at full torque (attach A/B, wrap A)
  as the ONLY anchor: 14-48 kPa needed vs 8 kPa target and 16-34 kPa discomfort (calc, attach/wrap/drive).
  Kept only in C1 capped at 0.05 N·m.
- DRIVE D4 / DEPLOY E (flex shaft across MCP or wrist): 3 mm shaft needs ~80 mm bend radius vs 10-15 mm finger
  joint radii (looked up machinedesign; guess). Physically cannot cross the joint.
- DRIVE D6 continuous-rotation servo hack: no current limit, plastic gears, 0.13-0.15 N·m stall (looked up)
  below target; shatters on seating.
- DRIVE D3 cheap coreless 10-12 mm: 0.012-0.023 N·m (looked up) far below target; good ones cost $150+ (guess).
- DEPLOY A lead-screw carriage as the main deploy: 3.6-9 s stroke (calc), 2x over finger mass budget; fast lead
  loses self-locking. Allowed only as a tail drive inside B.
- WRAP F SMA as a clamp: ~70 C wire next to skin (looked up partial) vs 41 C design limit. Allowed only as a
  latch trigger.
- WRAP E pneumatic bladder on the finger: leak/creep and bulk; superseded by G (same pump, fails soft, no squeeze).
- WRAP D motorised lace AT THE FINGER: 94-157 N stall lace tension (calc); lace kept only at wrist/plate (C3).
- ATTACH E glove as structure: fabric creep, poor twist stiffness; fine as a comfort liner under any concept.
- IFACE magnets only (no latch) for the screwdriver: peel capacity 0.08-0.11 N·m vs 1.2 N·m design bend (calc).
- IFACE bayonet with axis along the bit: loosening a screw unlocks it.
- IFACE E cold shoe: two-hand thumbscrew and bought lasers bypass the Class 2 rule. IFACE H USB-C: carries side
  load, bulky; IFACE D mini T-rail: seat length crowds PIP (kept as a variant of A).
- POWER C gesture or D EMG as a MOTOR START gate: false triggers; allowed only as display/non-hazard layer.
- POWER F with a LiPo on the finger: crush/puncture site. C1/C7 keep the cell on the wrist or in a drawn module.
- Laser above Class 2 (> 1 mW), any 3R/3B pointer module: finger-aimed beam sweeps faces.
- DEPLOY C switchblade combined with finger-mounted tool (double mechanism, no gain) and DEPLOY D telescope
  combined with a finger-hinged carrier (the telescope cannot cross a flexing MCP while extended).
- WRAP G jamming + finger-only anchor (C1): pump and valve must sit on a plate, so G is only offered with ATTACH C.
- ATTACH G hand-held grip as a whole concept on its own: fails "exoskeleton on my hand"; absorbed into C7
  (drawn module) and kept as the baseline idea there.

## 3. Criteria (weights sum to 100)

All calculators score each criterion 0-10 using the rule given, then weighted score = sum(weight x score)/10
(max 100). Report the raw measured value AND the score, each tagged.

| # | Criterion | Weight | Units |
|---|---|---|---|
| K1 | Real screwdriving capability | 22 | N·m, rpm, mm |
| K2 | Safety on the hand (single-fault) | 20 | pass count / 8 |
| K3 | Match to Forest's wishes and Iron-Man wow | 18 | points / 12 |
| K4 | Wearability (mass, comfort, don/doff, hand function) | 15 | g, kPa, s, tasks |
| K5 | Buildability and technical risk | 12 | count, h |
| K6 | Module swap quality | 8 | s, N·m, types |
| K7 | Cost | 5 | USD |

### K1 Real screwdriving capability (22)
Why: the brief says it must genuinely drive small screws, not just look like it.
How to measure:
1. T_drive = torque the drive can deliver at the bit with its working limiter set (N·m), from motor stall x
   gear/efficiency, capped by the limiter. Use the common motor numbers in section 4.
2. T_anchor = largest bit torque the body anchor reacts with every contact pad at or below 8 kPa continuous
   (or 16 kPa if the load only lasts while the motor runs, max 5 s), mu = 0.5 for friction paths, couple
   lever measured as the real pad spacing in the concept layout.
3. T_usable = min(T_drive, T_anchor).
4. rpm at the bit at 0.1 N·m load.
5. Tip deflection: lateral bit-tip movement (mm) with 30 N axial push and 0.2 N·m (or T_usable if lower),
   summing printed-part bending (PETG E = 2.0 GPa) and skin/soft-tissue compliance (use 10-20 deg finger
   axial roll at 0.2 N·m for any finger-friction path, guess from attach).
Score: T_usable 0.05 -> 3, 0.10 -> 5, 0.20 -> 8, >= 0.30 -> 10 (linear between). Subtract 2 if rpm < 100;
subtract 1 if rpm > 300 (cam-out); subtract 2 if tip deflection > 1.0 mm, 1 if 0.5-1.0 mm. Floor 0.
Mechanical-only concepts (C8) use the hand torque through the 1 N·m slip and score rpm as 0 (-2).

### K2 Safety on the hand, single-fault (20)
Why: worn on a human hand with a spinning bit, a LiPo, a laser and actuators that squeeze.
How to measure: count passes of these 8 checks, assuming the worst single fault (stuck actuator, failed
limiter, firmware hang, or dead battery):
1. Dead-power removal: whole device off the hand in <= 10 s using only the other hand, with no tool.
2. Wrap fault force: max skin pressure if the wrap actuator stalls or its limiter fails <= 34 kPa
   (any wrap with no actuator passes; compute actuator stall force over the contact area).
3. Entanglement: hardware dead-man in series with driver enable AND brake <= 20 ms, OR cannot spin in free air.
4. Fist / face hazard: with the bit or arm deployed, no rigid point protrudes > 20 mm past the fingertip line when
   the hand makes a fist, and no swept arc > 60 mm radius can move without a held arm switch.
5. LiPo: no cell distal of the wrist crease; protection board + fuse present.
6. Thermal: worst skin-contact surface <= 41 C after a 10 s stall (motor heats 22 K adiabatic, calc power.md;
   pass if a 1 mm air gap + TPU liner + 40 C thermistor lockout is present, or no motor touches skin).
7. Laser: Class 2, <= 1 mW, arrives OFF on hot-plug (or no laser).
8. Pinch: no closing edge faster than 0.2 m/s (guess limit) that can trap a skin fold, or a soft/compliant wrap.
Score = 10 x passes / 8. Any concept with a fail on 1 or 5 is flagged "must fix before build" regardless of score.

### K3 Match to Forest's wishes and wow (18)
Why: it is a showpiece; Forest's literal words define success.
How to measure: points (max 12):
- Press-in auto-wrap round the finger: 2 = triggered by the finger press and closes visibly by itself,
  1 = closes by spring snap with manual re-arm or wraps something other than the finger, 0 = none.
- "Extend my finger and screwdrive": 2 = bit extends along the finger line, triggered by the finger itself,
  1 = extends by button/servo, 0 = fixed or held.
- Finger aiming: 2 = bit axis moves with the index finger, 1 = aimed by hand pose with finger as sight line, 0 = held.
- Detachable holster for other tools (laser, tester): 2 = one-hand hot swap, 1 = swap needing two hands or a dock
  and table, 0 = fixed.
- Iron-Man look: 2 = covers hand back or more with visible moving armour/mechanism, 1 = finger-only device, 0 = tool-like.
- "Technologically advanced": 2 = closed-loop torque, sensing or app/HUD, 1 = powered with simple limits, 0 = unpowered.
Score = 10 x points / 12.

### K4 Wearability (15)
Why: wearable 30+ min, hand still usable.
How to measure, four sub-scores averaged (each 0-10):
- Finger mass m_f (g) = everything carried distal of the MCP joint (finger rides it when the hinge is free):
  <= 15 g -> 10, 30 g -> 7, 50 g -> 4, >= 80 g -> 0 (linear).
- Total worn mass m_t (g): <= 80 -> 10, 150 -> 7, 250 -> 4, >= 400 -> 0.
- Continuous (non-drive) skin pressure p_c (kPa), max over all pads: <= 4 -> 10, 8 -> 7, 16 -> 3, >= 34 -> 0.
- Don+doff time (s), from parts laid on a table, other hand allowed, to ready-to-drive and back:
  <= 10 -> 10, 30 -> 6, 60 -> 2, >= 120 -> 0; then subtract 1 per hand task blocked when idle and stowed,
  from: make a fist, pen pinch (thumb-index), type on a keyboard, grip a 70 mm mug, write with a pen.

### K5 Buildability and technical risk (12)
Why: 3D-printed + bought parts in a home shop; unknowns cost months.
How to measure: start at 10 and subtract:
- 1 per mechanism needing an unproven bench test before it can be trusted (e.g. jamming grip, lockable MCP
  hinge alignment, telescope wobble, harvested core fit);
- 1 per custom-precision part (tolerance tighter than +/- 0.1 mm or metal machining);
- 1 per bought part not orderable from a normal hobby source within 2 weeks;
- 1 per 20 h of estimated build + firmware time above 20 h.
Floor 0. List each deduction.

### K6 Module swap quality (8)
Why: Forest asked for a detachable holster for other tools.
How to measure, three sub-scores averaged:
- Swap time (s) with one free hand from module-in-holster to running: <= 2 -> 10, 5 -> 7, 15 -> 3, > 30 -> 0;
  fixed tools (no swap) -> 0.
- Seat strength: passes the design seat loads (0.9 N·m twist, 45 N pull, 1.2 N·m bend, 90 N push, x3 printed SF
  already included, calc iface) -> 10; passes twist/push only -> 5; fails -> 0.
- Module types supported without redesign (driver, laser, tester, light, gripper): 2 per type, max 10.

### K7 Cost (5)
Why: low cost (assumed soft wish).
How to measure: bought-parts BOM in USD (printing filament at $0.03/g, guess), excluding tools and bits:
<= 40 -> 10, 80 -> 7, 150 -> 4, >= 300 -> 0.

## 4. Common assumptions (every calculator must use these)

Body (typical adult, to be measured on Forest; brief est.):
- Index phalanges distal/middle/proximal 24/25/45 mm; finger breadth 17 mm at DIP, 20 mm at PIP; hand breadth 85 mm;
  hand length 190 mm; wrist breadth 60 mm; forearm 250 mm. Fingertip at x~94. Wrist crease at x~-110 (guess).
- Index MCP extension capacity ~0.9 N·m (calc, attach from Li 2003). MCP flexion 80-86 deg (looked up, deploy).
- Forearm pronation/supination max 13.1/16.2 N·m (looked up PubMed 12121684).
- Skin-pad friction mu = 0.5 (looked up Derler & Gerhardt).
- Skin pressure: 8 kPa continuous design target; 16 kPa allowed only during a drive (<= 5 s);
  16-34 kPa discomfort band; 40 kPa unbearable (looked up PubMed 29412078). Nail-bed pressure-pain threshold 615 kPa
  (looked up bvsalud), design limit 200 kPa on a closed fingertip cap.
- Wrap squeeze target: 0.8-1.6 N at the finger, 3-6 N at the wrist (calc, wrap).
- Skin-contact temperature 41 C design, 43 C hard (forum reading of IEC 60601-1, not verified).

Loads:
- Bit torque settings: low 0.05 N·m, high 0.2 N·m (Xiaomi spec, looked up mi.com), stretch 0.3 N·m. Manual finish
  above that is out of scope for scoring.
- Axial push: 30 N nominal working push (calc range 29-45 N for PH1 at 0.2 N·m, drive); 50 N design hold with no
  backdrive (guess, deploy); 67 N peak human Phillips push (looked up Hickok HFES 2014) as the stop strength case.
- Module seat design loads (x3 SF included): 0.9 N·m twist, 45 N pull, 1.2 N·m bend, 90 N push (calc, iface).
- Entanglement pull on hair at 0.2-0.3 N·m on a 4 mm bit: 100-150 N (calc, power).

Parts (use these numbers, do not substitute without flagging):
- Pololu HP 6 V 150:1: 210 rpm, 2.4 kg·cm (0.235 N·m) stall, 1.6 A; 298:1: 100 rpm, 4.0 kg·cm (0.39 N·m) stall,
  1.6 A; 9.5 g, 10x12 mm body (brief/pololu.com/product/997, /994; not re-fetched).
- At 1S direct (3.7 V) scale speed and stall torque by 3.7/6 (calc, drive: 298:1 -> 62 rpm, 0.24 N·m).
- Xiaomi precision driver: 0.05/0.2 N·m, 170 rpm, 59 g, 16.4 mm dia, 159 mm long, 350 mAh (looked up mi.com).
- GM2804 gimbal motor: 0.025-0.1 N·m, 42-51 g (looked up iFlight, inconsistent units).
- ES08MA II servo: 12 g, 1.6 kg·cm at 4.8 V, 0.12 s/60 deg (looked up getfpv). 2.2 g micro servo: ~0.1 kg·cm at 3.7 V (brief).
- ZR320-02PM pump: 1.8 L/min, 600 mA at 4.5 V, -55 kPa (looked up mouser).
- Cell: BETAFPV BT2.0 300 mAh 1S 30C, 8.28 g, 67.3x11.8x6.1 mm (looked up betafpv.com). Nominal 3.7 V, 4.2 V full,
  3.3 V cutoff. Protection board + 3 A polyfuse.
- Boost: Pololu U3V40F6 6 V, 4 A input (looked up pololu.com/product/4013). Driver: DRV8830 1 A cont, 2.75-6.8 V
  (looked up TI); current cap 1 A ~ 0.14 N·m on 150:1 (calc, iface). Use the drive report's figure that 0.2 N·m on
  298:1 at 6 V draws 0.86 A motor / 1.65 A from the cell (calc).
- MCU: Seeed XIAO nRF52840 Sense (looked up seeedstudio). Electronics block (MCU + driver + boost + protection +
  cell + wiring) = 25 g (guess, power).
- Bit: H4 (4 mm hex) 28 mm, 3.0 g; holder ~7 mm OD (guess, drive).
- N52 6x3 mm magnets: 1.34 kg to steel each (looked up jc-magnetics). 2x 6.35x3.18 mm N52 = 25 N on steel (looked up K&J).
- Laser: Picotronic DI650-1-3(5x12), 650 nm, 1 mW, Class 2 (looked up).

Materials (densities, g/cm^3): PLA 1.24, PETG 1.27, TPU 1.21, brass 8.5, steel 7.85, aluminium 2.70 (standard
values). Printed structural parts: use solid density x 0.75 to account for walls + 40% infill (guess). PETG
E = 2.0 GPa, allowable stress 15 MPa for snaps/latches (guess). Foam/TPU liner 2 mm thick on all skin pads.

Usage:
- Session 30 min, 20 screws (M2x6 into a brass insert and M3x10 into PETG mix), 10 laser uses, 5 tester uses.
  Session draw ~89 mAh, 140 mAh with margins (calc, power).
- Mass reporting: m_f = mass distal of the MCP joint carried by the finger; m_hand = mass on the hand between wrist
  crease and MCP; m_t = total worn. Moments: M_MCP and M_wrist with hand horizontal, palm down.
- Don/doff measured from parts on a table, other hand allowed.
- Every figure in a calculator output is tagged (calc), (looked up: URL) or (guess).
