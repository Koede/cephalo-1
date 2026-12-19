> SUPERSEDED 2026-12-17: this study used orange-peel eighths and Z-folded blades, which Forest ruled out for Cephalo-0. See v2/cephalo0-arm-frame-study.md.

# Cephalo-0: how fans on the axis, peel-down legs and the closed ball fit in one body

Study only. No CAD was built. No existing file was edited. Everything here is Cephalo-0, the sphere that flies, walks and rolls.
Cephalo-3 is mentioned only as the separate no-flight claw sibling.

Files made for this study (all new):
- `/mnt/project-files/cephalo0/lift_study/cephalo0-lift-transform-study.md` (this file)
- `/mnt/project-files/cephalo0/lift_study/fig_top_concepts.png` (top three concepts in ball, walk and flight mode)
- `/mnt/project-files/cephalo0/lift_study/fig_scores.png` (score chart)
- `/mnt/project-files/cephalo0/lift_study/calc/` (per-concept `rough.py` scripts, `scoring_peel.py`, `scores_peel.json`)

The older `scoring.py`, `scores.json` and `scoring_r2.py` in that folder belong to an earlier study. They were not touched.

**Provenance tags.** [calc] = computed here, formula and inputs shown. [repo] = from the project files. [looked-up] = from a web search, URL given. [guessed] = no source. Nothing in this study is measured. All web figures are search-result summaries. The pages themselves could not be fetched, so every [looked-up] item is unverified until read in full.
Common constants: air 1.2 kg/m3, g 9.81, pack 60 Wh, bus power = shaft power / 0.83 + 30 W [criteria].

---

## 0. Answer in ten lines

1. **Pick: C7, long slow coax wings on body-fixed motors with belts, a flexure swashplate, and legs-only peel eighths.** Round-1 score 7.50 of 10 [calc, scoring_peel.py].
2. **Backup: C2, a dome blade-garage coax with legs-only eighths.** Score 6.19. It shares C7's leg and its blade-stowage risk, so one whirl stand tests both. The independent hedge is C4 (quad pods on the leg elbows, 6.15), but it drops "fans rotating about the sphere axis". Only Forest can allow that (question 1).
3. **Fit of the three jobs.** The blades fold into grooves in the fixed upper dome. Only the blades spin. The eighths stay closed as the lower pole in flight and are legs only. The closed ball rolls on a pack stage, not on the fans.
4. **Why the others lost.** Doubling concepts (C3, C4, C5, C6) save no mass once their added hardware is counted. C3 cannot trim yaw. C5 puts 1.1 kN through the hip joint. C6 and C8 cannot hover within their motor torque limit at a common figure of merit (and C3 cannot either). C1 cannot walk and carries 3 kN hinges.
5. **Honest hover time for C7: about 4 to 5 minutes on 60 Wh.** 5.05 min at FM 0.55, 4.16 min at FM 0.45, 3.6 min if mass is 0.5 kg over my estimate and FM is 0.45 [calc]. The 6.35 min that C7's own estimate gave needs FM 0.70 and is not used.
6. **C7's lead comes from its 0.5 m disc, not from low mass.** At 5.3 kg the same recipe still gives about 4.5 min [calc].
7. **Walking verdict for C7: it really walks, slowly.** Four legs, 3 controlled DOF each, one-leg-at-a-time crawl at about 29 mm/s, stability margin 40 mm [calc, timings guessed]. The weak spot is torque: 2.45 N m on the worst servo in the worst 3-leg stance, 83 % of stall. A hip spring would cut it to about 1.2 N m [calc].
8. **Rolling for C7 is weak.** 2.9 degrees, 0.7 m/s, flat hard floor, 0.1 kg added. A 0.5 kg slug gives about 6 degrees and costs about 0.7 min of hover [calc].
9. **The attack stage returned no findings.** I accepted none and rejected none. The leaders are not attack-tested. Section 6 says what I checked myself and what stays open.
10. **Next step:** a CAD stowage check of the Z-folded blades in the dome, a whirl stand for FM and flutter at 0.5 m, and a five-bar leg torque rig.

---

## 1. Goal in Forest's words, and the constraints

### 1.1 Forest's words (verbatim)

- "We're starting with a sphere that needs a fan to rotate about its axis mechanically. And somehow turn into legs as well. ... And then turn back into a sphere that can roll around."
- "fans rotating about its axis to fly. It needs to be able to fly too, but those are the only constraints."
- On legs: "I suppose there's a few more constraints on the legs. They need to be able to walk, so we can recycle some of Cephalo 3's mechanism." Then "or we could recreate it entirely." Then "which I like better."
- Correction: "Wait, we're mixing Cephalo 0 and Cephalo 3. Cephalo 0 should have the peel down ones."
- On flight parts: "that can also be drone things that can let it fly."
- On rolling: "it will have internal mechanisms that allow the ball to roll" (as quoted in the brief).

### 1.2 Constraints, stated versus assumed

| # | Constraint | Source | Status |
|---|---|---|---|
| 1 | Starts as a sphere | Forest | stated |
| 2 | Flies, lift from fans or rotors spinning about the sphere's own axis | Forest | stated (C4 breaks the literal wording) |
| 3 | Legs that really walk: a real gait, at least 2 controlled DOF per leg, enough legs for static stability | Forest ("need to be able to walk") | stated. The DOF and stability counts are my reading |
| 4 | Turns back into a sphere that rolls | Forest | stated |
| 5 | Leg mechanism designed fresh, not recycled from Cephalo-3 | Forest ("which I like better") | stated |
| 6 | Cephalo-0 uses peel-down legs: the lower half peels into four 1/8-sphere wedges, curved face out, pole down, each on a thin leg that leaves the dome rim going out and a bit down, has an elbow, then drops straight down | Forest's sketch `legs_up/forest_sketch_wedge_tetrapod.jpg` | stated |
| 7 | Upper dome stays | Forest's sketch | stated (C6 breaks it in flight only) |
| 8 | The peeled pieces may also be drone parts | Forest | stated as allowed, not required |
| 9 | Mass about 5.3 kg, ball 300 mm | repo | starting point, not a limit |
| 10 | Pack 8S 2.7 Ah, about 60 Wh, fixed | criteria | **assumed**. Forest has not said |
| 11 | Hover time target | none | **not stated** |
| 12 | Rolling slope and speed target | none | **not stated** |

### 1.3 Why Cephalo-3's chain leg is not reused

Cephalo-3 is a separate no-flight claw tetrapod. It uses the same peel idea. Its legs are two-link and planar. They have no hip swing, so a foot cannot move sideways. They have no real control: the wedge is held pole-down by a two-stage 1:1 chain drive, and the legs only stand and fold [repo claws notes].

Forest also prefers a fresh mechanism. The chain wrist (+0.41 kg [repo round 3]) brings every Cephalo-3 weak point: bush bearing stress 8 to 27 MPa, servo output shaft side load 1.9 to 3.1 N m with no rating, and PETG post roots [repo]. At 5.3 kg the bush stress scales to 11 to 36 MPa [calc: x1.33].

What is taken over is the geometry only: the eighth moves out and down as a pure translation with 0 mm3 overlap in CAD, as a hollow 175 to 217 g open-top shell [repo].

Lessons that carry over to every concept here:
1. Do not hang a foot load on a servo horn. Use a yoke with a bearing on both sides.
2. Keep thrust and centrifugal loads off servo shafts and off PETG roots. Use steel pins and metal lugs.
3. Use a passive hanging ankle, not a chain.
4. With one leg up the 3-leg margin is 0 mm. Hip yaw or a CG shift is mandatory [repo].
5. Use a rubber foot cap and a solid tip block. Bare PETG corner contact is 1.6 to 2.2 mm [repo].
6. Holding a stance on servo torque burns 32 to 81 W [repo]. Use a spring or toggle to cut it.

Lessons that do not carry over: the chain wrist, the arm-as-blade 1000 N hinges, and planar 2-DOF legs.

---

## 2. Option space per sub-function, with prior art

Web figures are search summaries. WebFetch failed on arxiv.org, nature.com, spectrum.ieee.org, moog.com and others, so none of the pages were read in full.

### 2.1 Generate lift

Method: T = M g, ideal power T^1.5 / sqrt(2 rho A), shaft power = ideal x k / FM, k 1.28 for coax, else 1.0 [calc]. Minutes on 60 Wh and 100 Wh at 5.3 kg, from the lift sweep.

| Option | Min (60 / 100 Wh) | Verdict | Prior art |
|---|---|---|---|
| Arms-as-blades coax, r 0.33, FM 0.45 (C1 baseline) | 2.5 / 4.1 strict k 1.28; 3.2 / 5.3 at k 1.0 | kept as the yardstick only | repo; micro coax FM 0.42 (UT Austin, sirohi, search summary) |
| Thin folding blades in the dome, coax, r 0.35 to 0.50 | 3.5 to 5.7 / 5.8 to 9.5 | **carried (C2, C7)** | centrifugal folding blades: https://patents.google.com/patent/US10543915 ; micro rotor FM up to 0.65: https://drum.lib.umd.edu/handle/1903/19319 |
| Telescoping blades, r 0.45 | 4.1 / 6.8 | dropped: sliding joint carries 142 N, no small-scale precedent | NASA variable-diameter rotor reports (not opened) |
| Core duct through the ball, D 0.20 to 0.22 | 1.7 to 1.8 / 2.8 to 3.1 | dropped: takes 69 % of the ball volume | TRDI flying ball: https://www.i-programmer.info/news/169-robotics/3290-a-spherical-flying-robot.html |
| Equator band as a shroud, rim fan, r 0.22 to 0.25 | 3.8 to 4.3 / 6.3 to 7.2 (eta guessed) | carried as bold (C8), lost | Cleo Dronut: https://spectrum.ieee.org/amp/cleo-robotics-demonstrates-uniquely-clever-ducted-fan-drone-2650276669 |
| Shell gores as two petal rotors | 3.2 / 5.4 (FM 0.5 guessed) | carried as bold (C6), lost | none found; MorpHex and Rollocopter are the nearest (below) |
| Single rotor + vanes, r 0.40 to 0.50 | 5.0 to 6.7 / 8.4 to 11.2 | carried (C3), blocked by yaw | UMD/UT Austin shrouded MAV vanes: https://sites.utexas.edu/sirohi/files/2017/07/015_hrishikeshavan11_jahs.pdf |
| Monocopter or samara | 3.2 / 5.3 | dropped: whole payload spins, 84 N per mm of CG error [calc] | Samarai: https://newatlas.com/lockheed-martin-samarai-flyer-monocopter/19572 |
| Slow high-aspect coax wings, r 0.50 to 0.60 | 5.7 to 6.8 / 9.5 to 11.3 at FM 0.70 | **carried (C7)** | micro rotor FM spread 0.42 to 0.67 (search summaries) |
| Tip-prop driven rotor | 3.4 / 5.7 | dropped: props at 70 to 90 m/s inflow, 2.1 kW and 73 A across the joint | tip-jet rotors (recall, no source) |
| Quad props on the eighths or leg elbows | 2.6 / 4.3 (open 8 in) | carried (C4) | M4: https://pmc.ncbi.nlm.nih.gov/articles/PMC10300070/ ; LEO: https://spectrum.ieee.org/bipedal-drone-robot-caltech |
| Four 90 mm EDFs in the eighths | 1.4 / 2.3 | dropped: 2.6 kW from the pack | EDF survey: https://arxiv.org/pdf/2310.00008 |

Convention gap [calc]: the repo's 900 W matches k 1.0 with FM 0.45. The task wants k 1.28. The common recipe here ranks coax on 1.28 and also reports 1.12. The 1.28 figure was not confirmed by search. Coax interference sources: https://issuu.com/jeanlulu/docs/aerodynamicoptimizationofacoaxialproprotor and https://rotorcraft.arc.nasa.gov/Publications/files/Lim_JAHS2009.pdf (search summaries).

### 2.2 Transform the shell, and the walking leg

Leg mechanisms (all numbers at 5.3 kg, 3-leg worst stance, 40 mm CG shift [calc], STS3215 rated 0.98 and stall 2.94 N m [looked-up: https://www.dfrobot.com/product-2962.html , https://robotshop.com/products/feetech-12v-30kgcm-magnetic-encoding-servo-sts3215]):

| Leg option | Hip servo torque | Verdict |
|---|---|---|
| A1 serial yaw + lift + knee, passive hanging ankle, 12 servos | 1.95 N m (2.0x rated) | **reference leg, carried** |
| A2 A1 + 1:1 chain wrist (Cephalo-3 style) | 1.95 N m | rejected: +0.41 kg, brings every Cephalo-3 weak point |
| A3 hip yaw + coaxial five-bar, two servos share the lift | about 1.0 N m each | **carried (C7)** |
| A4 delta leg, wedge as platform | 0.5 to 1.06 N m | rejected: stowed pose unreachable in a crude scan |
| A5 cable-sector 2.5:1 reduction, servos in the dome | 0.78 N m | carried (C3) |
| A6 toggle-locked hip lift | 0.18 N m held | carried (C8), flat-floor crawl only |
| A7 larger hip servo (STS3250 class) | 1.24x rated | fallback |
| A8 torsion spring balance at hip lift | +-0.79 N m | **carried (C2, C4, C6)** |
| A9 quasi-direct-drive hip | torque headroom | rejected: +0.6 kg |
| B planar 2-DOF with body tilt | 19 mm margin | rejected: rocking, no sidestep |
| Telescoping pole legs / tripod stalk | 3.9 to 5.3 N m / cannot lift a leg | rejected: not peel-down, or cannot walk |

Prior art: QRoSS, a 30 cm sphere with four legs, walks at about 0.1 m/s and rolls at about 0.6 m/s [looked-up: https://spectrum.ieee.org/robot-unfolds-legs-to-walk]. Sherobo is a 12-DOF hobby ball that opens into a quadruped [looked-up: https://hackaday.io/project/195156-sherobo-spherical-quadruped-robot]. Stanford Pupper uses three hobby servos per leg [looked-up: https://arxiv.org/abs/2110.00736]. Cephalo-3 claws [repo].

How the eighths relate to flight:

| Role of the eighths in flight | Result |
|---|---|
| Closed, as the lower pole (legs only) | clean, no load. Carried (C2, C7, C8) |
| Vertical swirl vanes | rotor torque 3.1 N m against 0.3 to 0.6 N m of vane torque, 5 to 10x short [calc]. Blocked (C3) |
| Horizontal fins in the wake | 17 N download, 33 % of weight [calc]. Dropped |
| Rotor arms or arm tips | 13.6 N m drag against a 3.6 N m limit, 3.1 kN hinges [calc]. Dropped |
| Four-blade lower rotor + axis fan | FM 0.35, 884 N through the hip, ring at 1340 rpm, +0.5 kg, 2.0 min [calc]. Dropped |
| Hang as landing gear under leg-elbow pods | 6.7 N download [calc, Cd guessed]. Carried (C4) |
| Open as gores and spin | breaks "dome stays". Carried as bold (C6), lost |
| Diffuser petals of a core duct | 69 % of ball volume. Dropped |

### 2.3 Drive and power the spinning parts, and control attitude

| Option | Key number | Verdict |
|---|---|---|
| D1 hub outrunner per rotor | 2.74 N m at 2.1x continuous torque, 178 to 218 W copper [repo review] | baseline. Slip ring only if servos ride the rotor |
| D2 one motor + gear differential | saves 30 to 90 W, single point of failure for all lift | variant only |
| D3 two body-fixed motors + belts or gears | motor near 1.0x continuous, mass neutral, no electronics on the rotor | **carried (C7)** |
| D4 rim-drive ring motor | about 2.8 N m in 10 mm, 2.6 kPa shear is a hand number | carried (C8), unproven. Southampton thesis: https://eprints.soton.ac.uk/47950/1/Lai_SH_PhD_Thesis.pdf |
| D5 tip-driven rotor | 2.1 kW, 73 A | dropped |
| D6 passive centrifugal pawls, nothing electronic on the rotor | pawl 8.3 N at 1744 rpm [calc, mass guessed]. Precedent: rev 6 tail knuckles open centrifugally [repo] | carried |
| D7 rotary transformer + optical link | ferrite shatters on landing | dropped |
| D8 high-speed slip ring | Moog AC6231 108 mm OD against a 12 mm bore [looked-up: https://www.moog.com/products/slip-rings/commercial-industrial-slip-rings/high-speed-slip-ring-capsules/ac6231-ac6266.html] | dropped |
| D9 on-rotor cell | safety item at 140 to 470 g | dropped |
| D10 pod in each eighth | quad layout | carried as C4 |

Attitude control (need about 0.3 N m per axis: 0.104 for a 2 mm CG error + 0.06 to 0.12 for a 3 m/s gust + 30 % [calc]):

| Option | Authority | Verdict |
|---|---|---|
| C1 moving battery, +-30 mm | 0.129 N m (0.43x) | too weak alone. +-60 mm gives 0.26 N m |
| C2 swashplateless torque modulation | 0.01 to 0.10 N m per rotor (my own model) | dropped. Paulos and Yim flew 29 to 870 g: https://www.modlabupenn.org/wp-content/uploads/paulos_flight_performance_ICRA_2015.pdf (not read) |
| C3 flexure swashplate | 0.88 N m per deg, 0.34 deg gives 0.3 N m, 5.3 N m at +-6 deg [repo] | **carried (C7)** |
| C4 vanes in the downwash | needs about 133 cm2 per axis; the repo's 0.13 N m per 6 cm2 pair looks 10x optimistic [calc] | dropped |
| C5 differential coax rpm | yaw 0.13 N m per 1 % [repo] | always on |
| C6 tilt the rotor head | 0.09 N m at 33 mm pivot height | dropped: fights the seams |
| C7 slipstream flaps from the eighths | about 0.05 N m | dropped |
| C8 differential thrust of pods | 0.22 N m at 5 %; yaw weak | carried (C4) |

### 2.4 Roll the closed ball from inside

Slope law: sin(slope) = m e / (M R), R = 0.15 m [calc]. Each 0.1 kg m of offset moment gives about 7 degrees at 5.3 kg. Prior art says rolling is 15 to 40 times cheaper than flying (Quadrolltor, Roller-Quadrotor, FlyOrb; search summaries: https://arxiv.org/pdf/2303.00668 , https://astar-lab.github.io/attaches/docs/journals/RAL2026.pdf), so the fans should not roll the ball.

| Option | Result | Verdict |
|---|---|---|
| A hub drive: flight motors spin the shell on a horizontal mast, offset slug as pendulum | 6.9 degrees with a 0.8 kg slug; needs the flight motors on the shell axis | carried for C1, C3, C5, C6, C8. Not available to C4 or C7 |
| B dedicated 2-axis pendulum (Sphero, BB-8) | 0.8 to 1.5 kg added | carried for C4. Sphero 2.0 claims 2.1 m/s: https://www.engadget.com/2013-08-14-sphero-2.html |
| Dedicated polar-axle gearmotor + slug (Rotundus style) | 4.1 degrees at 6.29 kg | **carried (C2)**. Rotundus: https://orionrobots.co.uk/wiki/rotundus |
| C inner drive cart | under 5 degrees, no continuous inner track | dropped |
| D pack stage driven in a circle | 3.2 degrees at +-100 mm, 0.7 m/s, 0 added mass | **carried (C7)**. Today's +-30 mm stage cannot roll at all (0.13 N m against 0.078 N m of rolling resistance [calc]) |
| E reaction wheel | saturates in 7.5 s on a 5 degree slope | dropped |
| F CMG pair | +0.8 kg, booster only | add-on |
| G band-only drive | fixed circle, ears limit lean to 11 degrees | dropped |
| H wedge-tumble with the peeled eighths | 0.03 to 0.06 m/s | rescue gait, kept as a helper in C7 |
| I thrust rolling | blades hit the floor | dropped for axis fans |

### 2.5 Prior art for the whole combination

No robot flies, walks and rolls from one closed sphere. Closest pieces (all search summaries):

| Robot | Lesson for Cephalo-0 |
|---|---|
| Caltech M4: legs with ducted thrusters and wheels, 5.6 to 6 kg, T/W 1.57 [looked-up: https://pmc.ncbi.nlm.nih.gov/articles/PMC10300070/ , https://arxiv.org/pdf/2503.18307] | Doubling a leg with a flight part is flown, but on an open frame. Wheel and ground gear is 35 % of its mass [calc] |
| Caltech LEO, 2.6 to 2.75 kg [looked-up: https://spectrum.ieee.org/bipedal-drone-robot-caltech] | Thrust-assisted walking costs 82 % of walking power in props. Real walking must run on leg power |
| SPIDAR, about 15 kg, legs carry rotors [looked-up: https://arxiv.org/pdf/2301.04050] | The doubling works, but only on large frames. Every limb carries wires and loads |
| QRoSS: 30 cm sphere, 4 legs, no flight | Legs stowed in a 300 mm ball is real. Walks 0.1 m/s, rolls 0.6 m/s |
| Rollocopter and Shapeshifter [looked-up: https://arxiv.org/pdf/2003.08293] | Flight actuators can roll an open cage. It burns hover-class power |
| TRDI flying ball, 42 cm, 350 g, one ducted fan [looked-up: https://hackaday.com/2011/06/10/spherical-military-drone-coming-to-a-sky-near-you] | One axis fan in a ball is flown, but at about 9 kg/m3 against Cephalo's 375 kg/m3 [calc] |
| Cranfield coax flap sphere [looked-up: https://core.ac.uk/download/74410675.pdf] | Flaps below a coax pair steer a sphere. Yaw authority is weak |
| SQUID, 3.3 kg, folds 3.9x [looked-up: https://arxiv.org/pdf/2402.13195] | Folded arms deploy and latch. A rigid latch is the hard part |
| Flyability Elios and EPFL GimBall | A freely turning cage around the flyer survives impacts. Not a solid ball |
| Parrot Rolling Spider | Prop-guard wheels cost 18 % of mass. Thrust rolling does not scale to 5 kg |
| Disney spherical robots | none found |

---

## 3. The eight whole concepts

All use Forest's peel-down legs except C1. The leg is **LEG-MECH A**, a fresh serial leg: hip yaw (vertical axis at the rim), hip lift (leaves the rim going out and about 25 degrees down), knee (lower link vertical), passive free ankle that hangs the wedge pole-down, 12 STS3215-class servos for four legs. It matches Forest's sketch. Torque reliefs differ by concept.

**C1 current arms-as-legs-and-blades (the one non-peel baseline).** Four knuckle arms stow flush and double as coax blades (r 0.33, FM 0.45 calibrated [repo]) and as 1-DOF toggle legs. Slip rings and rotor boards in the flight path. Rolling by hub drive with a 0.8 kg slug. It stands but cannot step.

**C2 dome blade-garage coax, legs-only eighths.** Two coax rotors on a fixed mast, four thin foil blades (r 0.40, FM 0.50 central) folded in the dome and opened by centrifugal force. Nothing electronic spins. Eighths stay closed in flight. Rolling by a polar-axle gearmotor and a 0.5 kg slug.

**C3 single rotor with the eighths as swirl vanes (doubling).** One three-blade rotor r 0.45, no coax loss. Eighths stand vertical at the lower pole as pitchable vanes. Rolling by dog-clutching the flight motor to the shell.

**C4 quad pods on the leg elbows (doubling).** Four 12 in folding props on the elbows of 0.16 m longer thighs. No axis rotor. Eighths hang as landing gear. Differential thrust control. Rolling by a 2-wheel pendulum carriage.

**C5 legs as rotor spars (doubling).** Thighs swing up as spars of a 0.5 m coax rotor, blades hinged at the strut tips. Eighths tuck closed. Rolling by hub drive.

**C6 flower, eight gores as two petal rotors (full doubling).** Four lower and four upper gores open flat as coax petal rotors, r 0.29. The lower four are also the legs. Breaks "dome stays" in flight.

**C7 long slow wings, belt drive.** Two coax rotors, 2 blades each, r 0.50 m, chord 0.06 m, 956 rpm at hover [calc]. Each blade folds in three 0.17 m segments (a Z-fold about 15 mm deep) into dome grooves. Two body-fixed motors drive shaft-in-tube rotors by 4:1 belts [guessed ratio]. A flexure swashplate on the stationary mast gives roll and pitch. Differential rpm gives yaw. Eighths stay closed in flight. Legs: hip yaw + coaxial five-bar, 12 servos. Rolling by the pack stage driven in a circle, wedge-tumble as a rescue gait.

**C8 equator band as a shroud, rim-driven fan.** The band lifts on four arms and becomes a duct around a custom rim-motor fan, r 0.22. Eighths legs only. Toggle-locked hip lift. Rolling by clutching the rim motor.

See `fig_top_concepts.png` for side views of C7, C2 and C4 in ball, walk and flight mode.

---

## 4. Criteria, weights, round-1 scoring

### 4.1 Criteria and weights [criteria, as given]

Walking 0.17, hover endurance 0.15, thrust margin and control 0.13, rolling 0.14, hinge loads 0.10, transform risk 0.13, mass 0.09, build effort 0.09. They sum to 1.00. Scores are 0 to 10 under the rules in `calc/scoring_peel.py` [guessed anchors: walking 0.15 DOF + 0.55 torque (10 at 0.8x rated, 0 at 3.0x) + 0.2 margin + 0.1 speed; hover 10 x min / 5, zeroed if Tmax/W below 1; hinge linear 300 to 1000 N; risk and build linear between fixed anchors].

### 4.2 Common basis (what I changed against the eight parallel estimates)

The eight estimates used different conventions. They were put on one basis, in `scoring_peel.py`:
1. **FM.** Stated values ran 0.45 to 0.70. Only 0.45 is anchored [repo]. Common rule [guessed]: 0.45 flat printed arms, +0.05 for twisted foil or a catalogue prop, +0.05 more if tip speed is under 65 m/s. Result: C1 0.45; C2, C3, C4, C6, C8 0.50; C5 and C7 0.55. Stated FM and 0.60 are kept as upside runs.
2. **Rotor area.** Gross disc for all. C2 had used an annulus.
3. **Motor class.** Repo spec 3.6 N m peak at 215 rad/s, 365 g, so 774 W per motor [repo, calc]. The 2053 rpm in the repo is a design requirement for an unchosen motor, not a hardware limit. All use torque and power limits. Belt concepts get torque x ratio at the same power (C5 2:1, C7 4:1 [guessed]). C4 small motors 400 W each [guessed]. C8 keeps its custom 2.8 N m rim motor.
4. **Pack.** A 30 C cap of 2106 W bus [guessed] for all.
5. **Servo.** STS3215 at 55 g for all.
6. **Mass margin.** Repo convention x1.05. C7 had 10 %, C3, C5, C6, C8 had none.
7. **Spring relief.** C2's optimum split for every spring or toggle concept. C5 and C7 were not given a spring, and C3 uses its gear. See 6.2 item 7.
8. **Crawl cycle** 3.2 s and 40 mm shift for all. Pendulum offset capped at 0.10 m.
9. **Counts** of single-point failures recounted by one rule.
10. **Thrust margin** recomputed at each concept's own hover state.

I reran `scoring_peel.py` from a copy in scratch. The totals and ranking are identical to `scores_peel.json` [calc].

### 4.3 Scoring table (0 to 10 per criterion)

| Concept | Walk | Hover | Thrust/ctrl | Roll | Hinge | Risk | Mass | Build | **Total** |
|---|---|---|---|---|---|---|---|---|---|
| C7 slow wings, belt | 5.7 | 10.0 | 9.4 | 5.4 | 10.0 | 6.8 | 9.4 | 3.5 | **7.50** |
| C2 dome-garage coax | 8.1 | 5.2 | 7.8 | 5.7 | 7.3 | 6.9 | 1.7 | 4.9 | **6.19** |
| C4 quad elbow pods | 4.5 | 5.5 | 9.1 | 6.5 | 6.7 | 6.8 | 3.7 | 6.3 | **6.15** |
| C3 single rotor, vane eighths | 9.1 | 0.0 | 2.1 | 6.5 | 9.2 | 7.7 | 5.6 | 4.7 | **5.58** (blocked) |
| C5 legs as rotor spars | 4.3 | 6.9 | 7.1 | 6.4 | 0.0 | 1.8 | 1.3 | 4.9 | **4.40** |
| C8 rim shroud fan | 6.7 | 0.0 | 1.7 | 6.7 | 1.6 | 4.0 | 1.9 | 5.3 | **3.64** (blocked) |
| C6 flower gores | 5.5 | 0.0 | 2.1 | 6.9 | 5.1 | 0.3 | 2.0 | 7.4 | **3.57** (blocked) |
| C1 current (non-peel) | 0.0 | 4.0 | 2.6 | 6.4 | 0.0 | 2.2 | 2.8 | 1.7 | **2.53** |

"Blocked" means it cannot hover at the common FM (Tmax/W below 1) or has no yaw authority. See `fig_scores.png`.

### 4.4 Key numbers behind the scores [calc unless tagged]

| Concept | Mass kg | Hover min 60 Wh (FM central) | at FM 0.45 / 0.60 | 100 Wh | Tmax/W | Hip servo N m (x rated, x stall) | Actuators [repo count or guessed] | Risk index | Largest hinge N |
|---|---|---|---|---|---|---|---|---|---|
| C1 | 6.10 | 2.02 (0.45) | 2.02 / 2.68 | 3.37 | 1.04 | 1 DOF, fails | 21 | 103 | 3013 |
| C2 | 6.29 | 2.59 (0.50) | 2.33 / 3.09 | 4.31 | 1.23 | 1.52 (1.55, 0.52) | 22 | 56 | 490 |
| C3 | 5.59 | 4.38 (0.50) | 3.96 / 5.22 | 7.31 | 0.92 | 1.13 (1.15, 0.38) | 19 | 48 | 356 |
| C4 | 5.93 | 2.75 (0.50) | 2.48 / 3.29 | 4.59 | 1.32 | 2.98 (3.04, 1.01) | 23 | 57 | 424 |
| C5 | 6.36 | 3.47 (0.55) | 2.85 / 3.78 | 5.78 | 1.46 | 4.75 (4.85, 1.62) | 22 | 107 | 1110 |
| C6 | 6.24 | 1.91 (0.50) | 1.72 / 2.28 | 3.18 | 0.67 | 2.54 (2.59, 0.86) | 25 | 122 | 607 |
| C7 | 4.91 | 5.05 (0.55) | 4.16 / 5.49 | 8.41 | 1.91 | 2.45 (2.50, 0.83) | 18 | 57 | 277 |
| C8 | 6.26 | 1.94 (0.50) | 1.75 / 2.32 | 3.23 | 0.94 | 2.07 (2.11, 0.70) | 33 | 85 | 853 |

Hover minutes use k 1.28 for C1, C2, C5, C6, C7, and k 1.0 for C3, C4, C8. The k 1.12 sensitivity for coax raises C2 to 2.95, C5 to 3.95, C7 to 5.73 min.

### 4.5 Doubling score: mass saved against loads and complexity

Forest asked for this directly. Result: **doubling does not pay in grams.**

| Concept | Eighths do | Mass vs 5.3 kg | Load or complexity added | Score |
|---|---|---|---|---|
| C7 | legs only | -0.39 kg [calc, mostly guessed lines] | none on the eighths | 7.50 |
| C2 | legs only | +0.99 kg | none on the eighths | 6.19 |
| C4 | landing gear under leg-elbow pods | +0.63 kg | 4 hip locks, 2.3 to 4.0 N m thrust moment per hip, 6.7 N download | 6.15 |
| C3 | swirl vanes | +0.29 kg | vane torque 5 to 10x short, yaw has no authority | 5.58 |
| C5 | rotor spars | +1.06 kg | 1.1 kN at the strut root, in the hip servo joint | 4.40 |
| C6 | blades | +0.94 kg | 20 servos and latches on spinning rings | 3.57 |

C7 is lightest because it deletes the 1.5 kg of arms, the slip rings and the ballast, and carries only 0.1 kg of rolling hardware. It is not lightest because of doubling. At 5.3 kg its hover would still be about 4.5 min [calc]. Most mass lines for every concept are [guessed], so the totals carry about +-0.5 kg.

The doubling concept that survives is C4. It survives because its thrust path is short and no rotor spins on the axis. It still adds 4 locks and a heavy thigh, and its walking is the weakest of the top three.

---

## 5. Sensitivity

From `scores_peel.json` [calc]. Perturbations: FM, added mass, servo torque each +-30 %, and each weight +-30 %.

- **Top three {C7, C2, C4} holds** in the base case, with walking weight +-30 %, servo torque +-30 %, added mass +30 %, and every single-weight change.
- **C7 is first in every run except the all-favourable case**, and first in 93 % of 2000 random draws [calc]. Top-three frequency: C7 100 %, C4 78 %, C2 66 %, C3 56 %. C1, C5, C6, C8 0 %.
- **C2 and C4 are tied** (6.19 and 6.15). Swapping them is not meaningful. Walking weight -30 %, servo torque +-30 % and mass weight +30 % put C4 second.
- **The set changes in three places.** (1) FM -30 %: C2 cannot hover, so C3 or C5 takes third place. (2) Added mass -30 %: C3 enters. (3) FM +30 %, FM 0.60 for all, and the all-favourable case: C3 enters.
- **C3's entries are not credible.** It has no yaw authority and fails its own hover at the common FM. With blocked concepts excluded, the set changes only for FM -30 % (C7, C4, C5) and for the all-adverse case.
- **All-adverse case** (FM x0.7, mass x1.3, servo x0.7): only C7 and C5 can hover at all, and C5 is killed by hinge loads. C7 survives because of its 0.785 m2 disc.

The ranking is robust against FM, added mass and servo torque. It is **not** robust against two things: the mass lines (C7's 4.91 kg is mostly guessed) and C7's untested Z-fold stow.

---

## 6. Round 2: refined leaders, attacks, fixes, what stays open

### 6.1 Attacks accepted and rejected

**The attack stage delivered an empty list.** No finding was supplied, so I accepted none and rejected none. No figure changed because of an attack. No leader was killed, so no concept was promoted. This round is therefore thinner than intended. The leaders are scored, sensitivity-tested, and self-checked below, but not attacked by an independent reviewer. I recommend a real attack round before CAD (section 9).

### 6.2 What I checked myself

1. **Reran the scoring.** Identical totals, ranking and top three [calc].
2. **Rechecked C7 hover.** M 4.912 kg, T = 4.912 x 9.81 = 48.2 N. A = pi x 0.5^2 = 0.785 m2. P_ideal = 48.2^1.5 / sqrt(2 x 1.2 x 0.785) = 244 W. P_shaft = 244 x 1.28 / 0.55 = 567 W. Bus = 567 / 0.83 + 30 = 713 W. Minutes = 3600 / 713 = 5.05 [calc]. It matches the script.
3. **Hover against mass and FM for C7** [calc, same recipe]:

| Mass kg | FM 0.45 | FM 0.55 | FM 0.60 |
|---|---|---|---|
| 4.91 | 4.16 | 5.05 | 5.49 |
| 5.20 | 3.83 | 4.65 | 5.06 |
| 5.40 | 3.63 | 4.40 | 4.79 |
| 5.90 | 3.19 | 3.87 | 4.21 |

4. **Download in the wake.** The closed ball and eighths give about 1 N (1 to 2 % of weight, Cd 0.47 guessed). Adding 1.05 N gives 4.89 min at FM 0.55 [calc].
5. **Belt loss.** The common recipe does not include a belt loss. At 3 to 4 % [guessed] it costs about 0.2 min. **Honest hover for C7: about 4 to 5 minutes on 60 Wh** (4.2 at FM 0.45 to 5.0 at FM 0.55), and about 3.6 min if the mass is 0.5 kg over my estimate and FM is only 0.45. The repo's own figure for C1 is 2.7 to 3.1 min, and 2.0 min on this recipe, so the recipe is the harder one.
6. **Motor thermal for C7.** Hover rotor torque 2.83 N m at 956 rpm, so 0.71 N m per motor after the 4:1 belt [calc], about 0.54x the 1.3 N m continuous rating [repo review]. C1 runs at 2.1x. This fixes the thermal item on paper.
7. **C7 was not given a hip spring.** With the C2 spring rule its worst servo falls from 2.45 to about 1.23 N m (1.25x rated, 0.42x stall) [calc, approximate]. I did not apply it, to keep the common basis. It would raise C7's walking score, so the order does not change.
8. **C7 rolling with a slug.** Adding a 0.5 kg slug at e 0.10 m gives about 6.1 degrees and 3.6 to 4.4 min of hover [calc: asin(0.094 / (5.41 x 0.15)) minus Crr 0.01 rad]. This is an option, not in the score.

### 6.3 Reviewer open problems, and what C7 does about each

| Problem (repo review) | C7 | Status |
|---|---|---|
| Slip rings rated 250 to 800 rpm against 1700 to 2100 | Motors, ESCs and swash servos are body-fixed. Nothing electrical crosses a rotating joint. Rotor speed 956 rpm | fixed by design [calc] |
| Motor constants disputed, hover may be 1.5 to 1.7 min | Motor at about 0.54x continuous | much less exposed. Still needs a motor chosen |
| ESC thermal | same | fixed on paper |
| 1000+ N hinge and bolt loads from centrifugal force | Largest hinge 277 N (blade fold hinge, 0.28x) [calc, blade mass and lug guessed] | fixed on paper. Needs a spin rig at 1.3x rpm |
| PETG insert SF 1.7 | SF about 5.9 with the lift couple [calc, scaled] | improved. Use steel pins and metal lugs anyway |
| CG within 1.5 mm | Swash authority 8.8x of 0.3 N m at +-3 degrees. CG tolerance about 55 mm [calc] | fixed if the swashplate works |
| Firmware does not hold hover | Two attitude loops need an unvalidated model (flexure swash on flexible blades) | **open** |
| Take-off needs a launch cup, landing topples | Not addressed. A closed ball lands and rolls | **open** |

Take-off idea to test: lift off with the eighths peeled down as a stance, then close them in the air with the leg servos unloaded. The hanging eighths cost about 6.7 N of download in the wake [calc from C4, Cd guessed], so they should close early.

### 6.4 Weak points of C7 that stay open

1. **Blade stow.** Four 0.51 m x 0.06 m blades cover 87 % of the dome area if laid flat [calc]. They fit only as a three-layer Z-fold about 15 mm deep, recessed into the dome. That recess also decides whether the ball rolls smoothly (seam step limit 0.15 mm [repo]). No prior art. This is the first kill test.
2. **FM 0.55.** Central FM is a rule, not a measurement. C7's own estimate used 0.70. A blade-element cross-check gave k/FM of 1.58 to 1.79 against the claimed 1.83, so 0.70 is plausible, 0.55 is conservative, neither is proven [calc, guessed lift slope].
3. **Blade flutter** at 0.5 m of thin section, and two fold hinges per blade at 110 to 200 N [calc, guessed masses].
4. **Five-bar hip.** At 85 % of full extension it is not singular but close. The Jacobian puts 2.57 N m on one servo against an even-split 1.52 [calc].
5. **Rolling** is weak by design: 2.9 degrees, 0.7 m/s, flat hard floors only.
6. **Belt layout** of two shaft-in-tube drives in 300 mm, with the pack stage and 12 servos. Not checked in CAD.
7. **Mass.** 4.91 kg is mostly [guessed] lines.

### 6.5 Backup choice, and the correlated risk

C2 is second by score, and it is the closest to Forest's wording (fans on the axis, legs-only eighths). It carries the same stowage risk as C7 and misses the 1.3 thrust margin (1.23). It is a hedge against C7's belt, swashplate and mass guesses, not against the stow. If the stow check fails, the choices are C4 (needs Forest's permission to drop axis fans) or a larger, heavier dome.

---

## 7. Decision

**Pick: C7.** Long slow coax wings (r 0.50 m), two body-fixed motors, 4:1 belts, flexure swashplate, blades Z-folded into the fixed dome, legs-only peel eighths on fresh 3-DOF legs with a coaxial five-bar hip, rolling on the pack stage.

**Backup: C2.** Same leg and same whirl stand, faster to qualify, shorter blades (r 0.40), hub motors on the fixed mast. **Hedge: C4**, only if Forest accepts quad pods on the legs.

Where the three jobs live in the pick:

| Question | Answer in C7 |
|---|---|
| Where do the rotors stow? | In grooves in the fixed upper dome, Z-folded in three 0.17 m segments, about 15 mm deep |
| What do the eighths do in flight? | They stay closed as the lower pole. They carry no flight load. They are legs only |
| What spins? | Only the two coax rotors, at about 956 rpm, on shaft-in-tube drives. Dome, eighths and legs stay still |
| What drives the rotors? | Two motors fixed in the body, through belts, so no slip ring |
| How does it steer in flight? | Flexure swashplate on the mast for roll and pitch, differential rpm for yaw |
| How does it walk? | Eighths peel down on 12 servos, one-leg-at-a-time crawl, hip yaw shifts the CG |
| How does it roll? | Closed ball. Pack stage driven in a circle, plus wedge-tumble as a rescue gait. The fans are not used |

Cephalo-3 lessons used in C7: yoke bearings on every servo output, no thrust or centrifugal load on a servo or PETG root, passive hanging ankle, no chain.

---

## 8. Questions only Forest can answer

1. **Must lift come from rotors spinning about the sphere's own axis, or may it come from props on the legs?** Your words allow "drone things". C4 (props on leg elbows) flies, controls well and needs no slip ring, but it has no axis rotor, its hip servo is at stall, and it needs hip locks. This decides whether C4 is a real hedge.
2. **How well must it roll?** C7 rolls at 2.9 degrees and 0.7 m/s on a flat hard floor and adds almost no mass. A 0.5 kg slug gives about 6 degrees and costs about 0.7 min of hover. A dedicated drive for about 2 m/s (the C2 style, 1.0 kg of rolling hardware) costs more. Which do you want?
3. **How long must it hover, and is the 60 Wh pack fixed?** My honest figure is about 4 to 5 minutes on 60 Wh for the pick, 8 minutes on 100 Wh [calc]. If 2 minutes is enough, the shorter-blade C2 becomes viable. If 8 minutes is needed, the pack must grow.

---

## 9. Next step: refinement round 3

Do this before any CAD:
1. **CAD stowage check** of four Z-folded 0.51 m blades in the dome grooves, beside the mast, pack stage and 12 servos. It proves or kills the fit, and also shows whether the seam step can stay under 0.15 mm.
2. **Whirl stand** for one coax pair at r 0.50 m. Measure FM (is it 0.50 or better?), blade flutter, and fold-hinge unlock at 1.3 x 956 rpm. A pass supports about 4.2 min or better on 60 Wh. The same rig qualifies C2 at r 0.40.
3. **Five-bar leg torque rig** at 5 kg on three legs, with and without a torsion spring. A pass is a worst servo under 1.2 N m.
4. **A real attack round** on C7 and C2: aero, structure, belt layout, swashplate on folded blades, take-off and landing. The attack stage here returned nothing.
5. **Settle the open numbers:** the belt ratio and loss, the 4.91 kg mass list, and the motor choice.

What this round would prove: that the pick fits in the ball, flies at an FM that gives at least about 4 minutes, and walks inside the servo limits. A failure of test 1 or 2 promotes the backup or the hedge.
