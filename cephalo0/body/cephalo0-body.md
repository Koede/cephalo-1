# Cephalo-0 body: rotor drive, park lock, battery and steering, slip rings, mass table, MuJoCo fragment

Folder: `/home/user/cephalo-1/cephalo0/body`. Date: 2026-12-06. Work for the Cephalo-0 build pack. Rule followed (Forest, 2026-12-05): joints get their motion from real constraints and real actuators, never from a script posing CAD parts. Electronics run from firmware-like code.

Tags: [CAD] taken from the solids in this folder, [calc] hand arithmetic or a script, [repo] read in this repository, [web] seen in search-result text only (page not opened), [datasheet] none read, [recall] my memory, unchecked, [assumed] my choice, [sim] MuJoCo 4.1.0 result.

## 1. Outcome

1. The body fits. 106 parts (98 drawn, 8 lumped) pass 53 of 53 body checks: no part touches another across a full 360 deg turn of either rotor, no part enters an arm pocket, the steering stage clears everything at all nine corner poses, the CG sits on the mast axis. [CAD, calc]
2. Real mass is 4.94 kg raw (4.98 kg with the ballast), 5.22 kg in the closed loop with a 5 % margin. The flight study design case was 4.75 kg. Hover is 1653 rpm (A) and 1894 rpm (B), 2.76 N m per rotor, 1284 W electrical, 2.99 min on 64 Wh usable. [calc, repo flight/aero.py]
3. **Biggest problem 1, interface with the arm engineer.** Their servos for the A arms (S_L and W) sit at polar 54 to 92 deg, behind the band. They are carried by rotor A and sweep through the rotor B spokes at z = -30.25 mm (up to 282 mm3 of overlap each turn). Their B lock servo Lk reaches z = +13.6 mm and sweeps through the deck, balance weights and trim slugs. Rotor A parts must stay below z = -32.8 mm and rotor B parts below z = +6.0 mm (r 86 to 125 mm). 2 of 4 interface checks FAIL on this. Section 8. [CAD]
4. **Biggest problem 2, motor.** The RO80-class motor is a search-text part. Hover torque is 2.1 times its listed rated torque (1.3 N m). Copper loss is 78 W per motor. With assumed thermal constants the winding rises 71 K in the 2.99 min hover and 95 K in 239 s. There is no margin for a long hover. Section 3. [calc, web, assumed]
5. **Biggest problem 3, park accuracy.** The slot clearance is 0.573 deg. The lock play alone uses 0.26 deg (A) and 0.17 deg (B). With machined tolerances the worst case is 0.91 deg (A), above the limit. With the notch and pin nose match-drilled at assembly it is 0.52 deg (A) and 0.34 deg (B). So the parts must be match-drilled. In MuJoCo both rotors are caught within 0.41 deg (A) and 0.24 deg (B) from +-5 deg offsets under a +-0.3 N m disturbance. [calc, sim]
6. Pack voltage is 8S (29.6 V). It was chosen with the motor. On 6S the no-load speed is 244 rad/s and rotor B needs 198 rad/s plus the current drop: 11.9 V of the 12.8 V limit, 93 % duty at hover with no climb reserve. On 8S it is 70 %. Section 3. [calc]
7. No motor current crosses a slip ring in this body. The stators are fixed on the mast and the ESCs on the deck. The rings carry only arm-servo power and the servo buses. The electronics README assumed a 30 A pole through the rings. That does not apply here. Section 6. [CAD]
8. The MuJoCo fragment is built from the CAD and has 14 degrees of freedom, all real joints. There are no mocap bodies and no equality constraints. 16 smoke checks and 24 physics checks pass. Section 7. [sim]

Checks run in this folder: body checks 53 PASS 0 FAIL; arm interface checks 2 PASS 2 FAIL (findings, not script errors); smoke test 16 PASS; physics 24 PASS.

## 2. Layout, zones and figures

Frame: sphere centre at the origin, +z up, arm 0 on +x. Rotor A = cap, arms 0 and 2. Rotor B = band, arms 1 and 3. Seams at polar 63.8 and 86.6 deg. [CAD]

Zones:
- Arm pockets (45 mm below the slot floor, |y| <= 45 mm, polar 25 to 100 deg, plus the slot) belong to the arm engineer. No body part is inside a parked pocket. [CAD, check]
- Rotor-carried zone: parts carried by a rotor turn through 360 deg at r 86 to 125 mm. They may occupy only z below -32.8 mm (rotor A, blocker: spokes of B) or below +6.0 mm (rotor B, blocker: the deck). `figs/sweep_zones.png`. [CAD]
- The steering stage sits on the deck diagonals (azimuth 45 and 135 deg), which are pocket-free. The pack stays at radius 133.4 mm or less. [CAD]

Figures (all cut from the CAD solids, nothing redrawn):
- `figs/section_y0.png` section through arms 0 and 2 (the plane y = 0), pockets dashed.
- `figs/section_x_diag.png` vertical section along the X' diagonal.
- `figs/sections_z.png` horizontal sections at tie plane A (z = -85.5), tie plane B (z = -30.25) and the stage level (z = +17.5).
- `figs/sweep_zones.png` free zone for rotor-carried parts.
- `figs/physics_T1_spinup.png`, `physics_T2_stage.png`, `physics_T3_park.png` the three MuJoCo tests.

Stack, top to bottom (z in mm, [CAD]): avionics three boards z 84 to 114 on three CFRP ribs from the upper shell; pack tray z 29.5 to 31.5 and pack above it; X' carriage z 16.5 to 18.5; deck z 7 to 9; drum B and lock B z -14 to +6.5; rotor B stack (plate z -32.3 to -28.3, bearings, boss, rotor board, bell and stator to z -66); rotor A stack (the same shifted down 55.27 mm, plate z -87.5 to -83.5); drum A and lock A z -144 to -128; flow and range sensor at the mast end z -141.

## 3. Rotor drive (job a)

**Motor.** CubeMars RO80 KV105 class frameless outrunner, 352 g, KV 105 rpm/V, rated 1.3 N m, peak 4.0 N m, rated 15 A, peak 50 A at 48 V. [web, search text of a store listing; the page was not opened]
- Outer diameter 80, stator 64 OD, 38 ID, 20 high, bell 36 high, 14 pole pairs, R_ll 85 mohm, L_ll 120 uH. All [assumed]. The pole pairs and R are not in the listing text.
- Phase constant Ke = 0.0525 V s/rad (sine EMF), torque constant KT = 1.5 Ke = 0.0788 N m per A peak [calc from KV]. The listing KT is 0.087 N m/A [web]; the 10 % difference is the sine-versus-trapezoid convention. I used the calc value.
- Mounting: stator on a sleeve on the mast (fixed), bell bolted to the underside of the hub plate (rotor). Stator mass share 58 % [assumed], so the bell is 148 g and the stator 204 g.

**Pack voltage chosen with the motor.** 8S LiPo, 2.7 Ah, 29.6 V nominal, 33.6 V full, 26.4 V cut-off, 531 g. Scaled from an HRB 6S 4000 mAh listing (590 g, 88.8 Wh) [web search text]; no cell chosen.
- Hover needs 173.1 rad/s (A) and 198.3 rad/s (B). Phase voltage needed 10.6 V and 11.9 V, limit Vbus/sqrt(3) = 17.1 V. Duty is 62 % and 70 %. [calc, sim]
- 6S (22.2 V, limit 12.8 V) would give 244 rad/s no-load and put rotor B at 93 % duty at hover (11.9 V needed). No climb or gust margin. [calc]
- Drive efficiency pack to shaft 0.80 (flight study assumed 0.72). Copper 78 W per motor, iron 6 W [assumed], ESC loss from the motor constants. Bus 43.4 A. [calc]
- The mass loop still charges 15 W and 19 W to a DC-side resistance of 0.040 ohm per rotor [assumed, the flight study's wire-plus-slip-ring term]. In this body no drive current crosses a ring, so that is conservative by about 30 W. With 0.005 ohm of pack lead and connector the hover would be about 3.06 min instead of 2.99 min. [calc]

**Mass loop with real masses** (`body_mass_loop.py`, a copy of `flight/mass_loop.py` that imports the flight aero model):

| quantity | flight study design case | this body |
|---|---|---|
| mass | 4.746 kg | 5.224 kg (4.940 kg raw x 1.05 + 37 g ballast) |
| rpm A / B | 1575 / 1805 | 1653 / 1894 |
| torque per rotor | 2.51 N m | 2.762 N m |
| hover time | 2.33 min (60 Wh) | 2.99 min (64 Wh usable, 0.80 efficiency) |

Envelope (mass 4.82 to 5.62 kg): hover 3.38 to 2.66 min, Iq 32 to 38 A. Ballast: 37.1 g on rotor B at r = 0.32 m (two halves on arms 1 and 3), set so that I_A w_A = I_B w_B and the net spin momentum is zero. [calc] The air gives yaw damping, so the final yaw rate is zero anyway. The ballast only matters in the spin-up transient: 0.22 rad/s with it, 3.68 rad/s without. [sim]

**Hubs, spokes, cones, ties.** [CAD]
- Hub plate: 6061 Al, 4 mm, r 36, hole 33 for the 30 mm mast. A: two lugs to r 38.5 on the arm 0 and 2 axis, clevis pin 5 mm at r 35. B: two bars to r 70 (14 x 4 mm) with pins at r 66. The exit-hinge pin planes are the tie planes z = -85.52 (A) and -30.25 (B). The pull is axial in the plate: 23.6 MPa on 88 mm2 (A, pull 2081 N), 16.3 MPa (B bar, 1822 N), clevis bearing 104 MPa on the 4 mm plate. [calc from flight/blade_loads_out.txt]
- Torque path to the shell: rotor A four 14 x 2 mm CFRP spokes on the cone line from the plate rim (r 36, z -87.5) to the cap pole zone (r 60, z -134), inside polar 25 deg (pocket-free), at azimuth 45, 135, 225, 315. Rotor B four 12 x 3 mm CFRP spokes in the tie plane from r 34 to the band ring at r 143. At hover the spoke root stress is 11 MPa (A) and 12 MPa (B) from the motor torque alone. Acceleration and arm-contact loads are not included. [calc]
- Boss: 14 mm tall housing for the bearing pair; rotor board ring PCB around it (OD 72, ID 52).
- Rim stiffeners 3.5 x 3 mm PETG just inside each seam edge and a 3 x 4 mm ring in the band at the hub plane, all broken by the slots.

**Mast.** 6061 Al tube OD 30, ID 24, z -144 to +9, 105 g [CAD, assumed material]. Hollow for wires. Fixed to the deck. The stator sleeves and bearing inner rings sit on it.

**Bearings.** Two 61806-2RS class (30 x 42 x 7) stacked per rotor, inner ring fixed on the mast, outer ring in the boss. C = 4.4 kN, C0 about 3.0 kN [recall]. Mass 22 g each [assumed]. [calc in `body_calcs.py`]
- Thrust 21 N (A), 32 N (B). A 5 % blade-pull asymmetry gives a rotating radial load of about 100 N: L10 above 1e6 h.
- The gyroscopic couple is the real load. H = I w = 7.3 N m s per rotor. At a vehicle pitch rate of 1 rad/s the 7 mm span gives 1044 N on each bearing and L10 of 660 to 760 h. At 2 rad/s it is 2087 N, 68 % of C0, and L10 of about 90 h. Life is fine at 3 min per flight. The static margin in a hard maneuver or landing is not.
- A stacked pair with 10 um play tilts 0.16 deg under that couple [calc, play assumed]. Preloaded pairs or a wider span are the fix. Both rotors need it. Open item.

**Seals and contamination.** The bearings are sealed (2RS) [recall]. Nothing else is sealed. The shell slots are open to the outside. Brush rings are exposed to dust through the slots. [CAD]

**Cooling.** No vents are drawn. The heat goes by conduction from the stator into the sleeve and mast, and from the bell by convection into the sealed interior. Interior thermal mass is large for a 3 min flight: 205 W of losses (motors, iron, ESCs) raise the structure and air about 8 K in 3 min [calc, 4.5 kJ/K assumed]. The motor winding is the limit. Thermal constants (capacity 160 J/K, Rth 2.5 K/W, tau 400 s) are [assumed]. Winding rise at the end of hover is 71 K; steady rise would be 211 K; +95 K at 239 s. The motor cannot hover for long. Peak torque 4.0 N m is 1.4 times hover torque, so a climb reserve exists for seconds. [calc]

**Centrifugal load.** The rotor boards (30 g, r 36 mm) see 171 g at 2060 rpm and the drum sleeves 133 g. Bond them. [calc]

## 4. Park and index (job b)

**Sensing.** [assumed concept, CAD geometry]
- A 28-pole ring magnet (OD 60, ID 48, 3.9 mm, 30 g NdFeB) on each bell face. A fixed sensor board at r 27 mm reads it 1.5 mm below. One index pellet gives the absolute angle.
- The chip class is AS5047P (14-bit, SPI/ABI/UVW) [web, `electronics/parts_candidates.md`]. No chip is chosen. One count is 0.0220 deg over a whole turn (0.058 mm at R = 150), or 0.0016 deg within a pole pair. [calc]
- The encoder is not what sets the park accuracy. The pin and the notch do.

**Lock.** Fail-locked: a spring (250 N/m, 1.5 N preload [assumed]) pushes the pin in. A solenoid (A, 6 g) or a micro servo (B, 9 g) pulls it back [assumed, 6 N in the model].
- Lock A: radial 4 x 4 mm steel pin at the pole, into a 4.2 mm notch in the 2 mm pole disc (r 15 to 26), with a 1.5 mm lead-in at the bore. Straight engagement r 16.5 to 22. Pin travel 9 mm.
- Lock B: radial 4 mm round pin into a 4.2 mm hole through the 10 mm flange ring (r 24 to 34) on drum sleeve B, with a 1.5 mm countersink. Travel 10 mm.
- Funnel capture range: +-6.3 deg (A), +-2.9 deg (B). [CAD]

**Sequence** (firmware in `body_physics.py`, a speed loop on the FOC drive): spin down to 0.1 to 0.3 rad/s; release the puller so the spring presses the pin on the ring; creep toward the index; cut the torque 0.15 deg before it; the pin drops in the funnel; the motor stays off. To unlock, pull the pin before applying torque.

**Tolerance chain against 0.573 deg (1.5 mm at R = 150).** [calc, `out/calcs_out.txt`]

| case | rotor | play | notch position | pin position | worst-case sum | RSS |
|---|---|---|---|---|---|---|
| unmatched (+-0.15 / +-0.10 mm) | A | 0.26 | 0.39 | 0.26 | 0.91 deg | 0.54 deg |
| unmatched | B | 0.17 | 0.25 | 0.17 | 0.59 deg | 0.35 deg |
| match-drilled (+-0.05 mm) | A | 0.26 | 0.13 | 0.13 | 0.52 deg | 0.32 deg |
| match-drilled | B | 0.17 | 0.08 | 0.08 | 0.34 deg | 0.21 deg |

The machining tolerances are [assumed]. Not in the chain: shell flexure under the lock reaction and the arm's own mounting error in the shell.

**MuJoCo test T3** [sim]: from +-5 deg offsets with a +-0.3 N m disturbance for 0.3 s each way, worst excursion 0.41 deg (A) and 0.24 deg (B), final angle 0.24 deg and 0.03 deg. Creep approach from 10 deg out at 0.1 to 0.5 rad/s ends in the notch within 0.16 deg (A) and 0.16 deg (B). A motor-off coast from 35 deg out was tried first. For A it was caught only at 1.0 rad/s, for B at none of 0.1 to 1.0 rad/s, and the low-speed runs ended 28 to 76 deg from the index within the 3 s run. I did not find the cause (run length and drag are the likely ones). A motor-off coast catch is therefore not claimed. The creep test replaced it.

## 5. Battery and moving-mass steering (job c)

**Mechanism.** [CAD, sim]
- The pack (531 g) rides on a two-axis cross slide. X' carriage on two 4 mm rods along azimuth 45 deg, Y' tray on two rods on the carriage along azimuth 135 deg. Travel +-30 mm each axis. The slides run along the deck diagonals, which are pocket-free.
- Two STS3215 servos (55 g, 2.94 N m stall, 4.7 rad/s no-load [repo joint-study/sim/servos.py]) each turn a 40 mm crank. The crank pin sits in a slot in the driven part (scotch yoke). Slide = 40 mm x sin(theta), theta max 48.6 deg. The Y' crank pin also moves in an 80 mm slot along x' in the tray plate so the tray can follow the carriage.
- Servo X' is on a riser on the deck. Servo Y' hangs through a cut-out in the deck with an ear plate at z 9 to 11.

**CG authority.** Moving mass is 668 g for X' (carriage group plus pack) and 578 g for Y' (tray plus pack). Per 30 mm of travel the CG moves 4.05 mm (X') and 3.51 mm (Y') of the 4.94 kg vehicle. The requirement was a trim to 1.5 mm CG. Authority is above twice that. One servo count (0.088 deg) is 0.06 mm of slide. [calc, CAD, sim: T2 matches the CAD prediction to 0.022 mm]

**Static trim.** The eye, camera and servos put the as-drawn CG off the axis. Two fixed brass counterweights (27.3 g and 32.4 g, computed by a linear program) on the deck put the CG at x 0.00, y 0.00 mm, z -32.8 mm with the slides at zero. Two M5 brass slugs (6.6 g each) give only about +-0.1 g mm of trim. The real vehicle needs weighing and a re-set of the counterweights. [calc]

**Hold when unpowered.** The load torque on a crank at 20 deg tilt is 0.09 N m. The STS3215 gear train (1:345 [recall], efficiency 0.65 [assumed]) must hold it unpowered. In MuJoCo a breakaway torque of 0.10 N m holds the carriage with 0.14 mm drift; 0.05 N m does not at 20 deg. The real breakaway torque is not known. [sim]

**Fit.** Everything is inside radius 148.3 mm. The pack corner reaches 133.4 mm. The stage clears the mast, motors, hubs, ESCs and arm pockets at all nine corner poses. Yoke pins keep 0.1 mm margin at the slot ends. [CAD, check]

**MuJoCo test T2** [sim]: the servos drive the cranks, the yoke contact drives the slides. Slide error 0.10 mm over nine corners, CG error 0.022 mm, contact penetration 0.059 mm, peak servo torque 2.94 N m (the stall limit, in corner moves), 60 mm traverse in 0.40 s.

## 6. Slip rings, wiring, avionics, rotor-side electronics (job d)

**What crosses a ring.** Servo power and the servo buses of the arms. Nothing else. [CAD]
- Per rotor 6 servos (287 g): 2 x (STS3215 W, STS3250 S_L, SCS0009 Lk). [repo arms/actuators.json]
- At 12 V per rotor: all stalled 14.8 A, one stalled 4.2 A, idle 1.2 A. Feeding the rings at 29.6 V with a buck on the rotor board: 6.7 A, 1.9 A, 0.54 A. [calc]
- Drum: 8 gold rings, ID 48, 16 mm, brush carrier on the mast. Plan per rotor: V+ x3, GND x3, bus data x2. At 2 A per ring [web: a 12-circuit capsule class, 2 A per circuit; this drum is custom, rating unknown] three rings carry 6 A. That covers one stalled servo at a time and the idle load, not all six stalled. Firmware must serialise servo moves on each rotor.
- Ring surface speed at hover: 4.2 m/s (A), 4.8 m/s (B). Commodity capsule rings are rated near a few hundred rpm [recall]. These run at 1650 to 1900 rpm. Unproven.

**Rotor boards** (30 g each, ring PCB OD 72 x ID 52 x 4 mm around the hub boss, z -80 (A) and -24 (B)): buck 29.6 V to 12 V and 6 V, MCU, servo bus driver, lock driver [assumed content; the 6 V rail is for the SCS0009 per the arm engineer]. Volumes in `body_spec.json` `electronics_volumes`.

**Fixed electronics.**
- ESCs: 40 mm x 34 mm boards under the deck on two diagonals, z -12 to 0, 35 g each (8S, class assumed in the flight study).
- Avionics: flight controller, radio and compute board, power board (buck 33.6 V to 12 V and 5 V, fuse, current sense), three 50 x 50 x 8 mm boards stacked at z 84 to 114 on CFRP ribs. Camera module behind the eye lens at x 112 to 122.
- The IMU sits 120 mm above the CG. The estimator needs the lever arm. [CAD]

**Wiring path.** ESCs under the deck, through the deck hole at the mast top, down the mast bore, out of wall slots at each stator sleeve (z about -110 and -55) to the stator pads. Brush carriers B (z -7) and A (z -137) tap into the bore. Bore 24 mm ID: 6 phase leads (12 AWG), 16 brush leads, 27 other wires (49 in all) fill 31 % with a 1.6 packing factor (limit 40 %). The wall slots are not drawn (about 1 g). [calc, wire diameters recall]

**Sensors and positions** [CAD]: encoder boards at r 27 mm, z -96.7 (A) and about -41.5 (B); flow and range sensor at the mast end, z -141, looking down through the pole disc hole; park position feedback is the pin joint plus the encoders.

## 7. Mass, CG, inertia (job e) and the MuJoCo fragment (job f)

**Mass by group** [CAD solids x density, bought masses stated in `out/parts_list.csv`, arm placeholders]:

| group | mass g | CG (x, y, z) mm | Ixx / Iyy / Izz kg m2 about its own CG |
|---|---|---|---|
| fixed body F | 1582.7 | 0.16, -0.32, -12.75 | 0.01135 / 0.01125 / 0.00683 |
| rotor A (with arms 0, 2) | 1410.7 | 0.0, 0.0, -92.5 | 0.00148 / 0.04191 / 0.04220 |
| rotor B (with arms 1, 3 and ballast) | 1306.2 | 0.0, 0.0, -33.5 | 0.03591 / 0.00169 / 0.03684 |
| X' carriage group | 89.5 | | |
| Y' tray and pack | 578.1 | | |
| whole vehicle, slides at zero | 4977.3 | 0.00, 0.00, -32.7 | |

By category: arm placeholders 1560 g (A 2 x 430, B 2 x 350 [repo flight/params.py]); motors 704; pack 531; shells, rims and lens 513; hubs, bearings, spokes, sleeves and encoders 421; steering stage without the pack 316; lumped harness, fasteners and ribs 259 (not drawn, [assumed]); slip rings and rotor boards 180; ESCs, avionics and camera 171; mast 105; deck 75; balance weights and trim 73; locks and flow sensor 33. Total 4940 g raw. The full per-part table with provenance and inertia tensors is in `body_spec.json` and `out/parts_list.csv`.

Arm placeholders: 20 g per segment plus servos, as the task said. The arm engineer's parts list totals 352.7 g per A arm and 343.4 g per B arm. With those the raw mass is about 4.77 kg and the closed loop about 5.05 kg, between the 5.02 and 5.22 kg rows of the envelope (hover about 3.1 min). [calc]

**MuJoCo fragment** (`mjcf/cephalo0_body.xml` free, `cephalo0_body_fixed.xml` welded, generated by `body_mjcf.py`). SI units.
- Bodies: F with a free joint; rotorA and rotorB hinges on the mast axis; carriage and tray slides; crankX and crankY hinges; lockA and lockB slides with return springs.
- Visual geoms are the CAD STL files. Contact geoms are primitives and convex sector prisms (a non-convex part is built from convex wedges, because MuJoCo collides convex hulls).
- Actuators: motorA and motorB (general, gain and bias from the FOC constants, force limit 3.9 N m = 50 A), servoX and servoY (position actuators with the STS3215 torque and speed limits), pullA and pullB (6 N pullers).
- Nothing is posed. The slides move because a crank pin pushes a yoke wall. The rotors stop because a pin meets a notch wall.
- Fidelity: rigid bodies; ideal bearings (viscous 0.0002 N m s/rad plus Coulomb 0.004 N m); no inductance dynamics; no motor thermal state; no slip ring drag; servo with no backlash; soft contacts tuned stiff (solref 0.001, step 0.2 ms); aero only as kQ w^2 applied from outside. [sim]

**Tests** (`body_physics.py`; 24 PASS):
- T0: MJCF mass 4977.3 g and CG (0, 0, -32.73 mm) equal the CAD list.
- T1: an FOC speed loop (1 kHz, 14-bit encoder, voltage and 50 A limits) spins each rotor to hover against kQ w^2 with the aero torque applied to the rotor bodies only. Motor torque 2.80 N m against aero 2.76 N m, both rotors reach 173.1 and 198.3 rad/s. The reaction on the free fixed body F is -2.616 rad/s against the predicted -2.660 rad/s from the motor torque impulse (1.7 % apart). Net angular momentum stays zero. Peak current is the 50 A limit during the 5 s ramp.
- T2: steering, see section 5.
- T3: park lock, see section 4.

## 8. Interface with the arm engineer (found by `body_checks.py`, tag `ARMS-IF`)

The arm engineer asked the body engineer to confirm the W and Lk servo positions (`arms/cephalo0-arms.md`, the zone contract paragraph). The body engineer cannot confirm them as placed.

| arm part | carried by | z range mm | limit | result |
|---|---|---|---|---|
| servo S_L (A arms 0, 2) | rotor A | -65.7 to -14.2 | below -32.8 | FAIL, sweeps through B spokes (49 mm3) |
| servo W (A arms 0, 2) | rotor A | -43.5 to +3.7 | below -32.8 | FAIL, B spokes (282 mm3) |
| servo Lk (B arms 1, 3) | rotor B | -9.9 to +13.6 | below +6.0 | FAIL, deck (96), servo X' riser (12), trim slug (119), balance weights (96) |
| all other pocket parts (cranks, couplers, bolts, servos W and S_L of B, Lk of A) | | | | PASS |

Also PASS: all 26 part instances touch no body part in the parked pose; all servos, cranks and couplers lie inside the pocket zone. The bolt tips reach y = 49 mm, 4 mm past the |y| <= 45 pocket edge. Nothing of the body is there.

Cause: rotor A's cap wall ends at polar 63.8 deg, but W and S_L reach polar 82 and 92 deg. Those servos cannot be bolted to the cap wall, and anywhere above z = -32.8 mm they sweep the B tie plane. The B tie plane cannot move: it is the exit-hinge plane. Lk of B reaches polar 97.6 deg, past the band edge at 86.6 deg and into the deck zone. Fix on the arm side: move S_L and W down so the whole box is below z = -32.8 mm (polar below about 70 deg at r 100 mm), and Lk down so its top is below z = +6.0 mm.

Other interface points from the arm engineer's files, used here: actuators.json for the slip ring currents; the SCS0009 needs a 6 V rail (buck on the rotor board); servo bus ids 1 to 12, one bus per arm.

## 9. Decisions for Forest

1. **Pack voltage.** Recommend 8S (29.6 V). Built meanwhile. Alternative 6S with a higher-KV motor (none found).
2. **Motor thermal duty.** Recommend keeping the RO80 class and accepting a hover of about 3 min until a bench test gives the real Rth. Alternative: a larger frameless motor, which costs mass and a stack redesign.
3. **Who moves for the sweep zones.** Recommend the arm engineer moves S_L, W and Lk (section 8). Alternative: the body engineer raises the deck and re-routes the B ties, which is not possible for the tie plane.
4. **Lock concept.** Recommend fail-locked spring pins with match-drilled notch and pin nose. Alternative: hold the angle with the motor and encoder, which uses 78 W-class current and has no failsafe.

## 10. Files and how to run

See `README.md`. Interface file: `body_spec.json`.

## 11. Untested hardware / unproven (ranked)

1. **Motor and thermal.** The RO80 numbers come from search text. R, L, pole pairs, geometry, Rth and heat capacity are assumed. Hover is at 2.1 times the rated torque. Bench test: torque constant, resistance, and temperature rise at 2.8 N m for 3 min.
2. **Arm servo placement against the rotor sweeps** (section 8). Open until the arm engineer moves three servos.
3. **Park accuracy on real parts.** Notch and pin tolerances, shell flexure, and the creep approach through real friction. Match-drilling is required by the budget. Spring and puller forces are assumed. A motor-off coast catch was not shown in MuJoCo.
4. **Slip rings.** Custom 8-ring drum at 4 to 5 m/s ring speed, 2 A per ring and noise on a servo bus through a ring at speed are all unknown.
5. **Rotor bearings under gyro load.** A stacked 7 mm pair tilts and has 68 % of C0 at 2 rad/s pitch rate. C and C0 are from memory.
6. **Steering hold when unpowered.** The STS3215 backdrive and breakaway torque is unknown. 0.09 N m is needed at 20 deg tilt.
7. **Angle sensing.** A 28-pole ring plus index pellet read by an AS5047P class chip is a concept. Pole accuracy and absolute reference are unproven. The 14-bit figure is the chip's, not a system accuracy.
8. **Mass.** Bought parts and the lumped 259 g are assumed; the pack is scaled from a listing; the 5 % margin is a guess. The real CG must be set by weighing.
9. **Simulation fidelity.** Soft contacts at 0.2 ms, hover only, aero as kQ w^2, no motor inductance or thermal state, no backlash.
10. **Retention.** The rotor boards and drum sleeves see 130 to 170 g at 2060 rpm and must be bonded.
