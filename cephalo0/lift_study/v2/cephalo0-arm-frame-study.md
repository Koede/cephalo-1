# Cephalo-0 v2: arm frame options study (stubby segmented arms that fly, walk and close the ball)

Study only. No CAD. Date 2026-12-17.
This replaces /mnt/project-files/cephalo0/lift_study/cephalo0-lift-transform-study.md, which used eighths and Z-folds.

Tags used on every number:
- [calc] = computed in a script under /mnt/project-files/cephalo0/lift_study/v2/ (file named in the line or in section 11).
- [repo] = read from the repo or the project files.
- [repo-Vn refine] / [repo-Vn attack] = the Round 2 refine or attack output of variant n, under v2/calc/ and v2/review/.
- [search-summary] = a search engine summary. The page was not opened. I name the URL so you can check it.
- [guessed] = no source.
- [looked-up] = a page I read myself. There are none in this study. Every vendor host I tried (seeedstudio, tmotor, robotshop, amazon, waveshare, hobbyking, getfpv, digikey, aliexpress, openelab, pololu, mcmaster) was refused by the network proxy (HTTP 403). So every price is [guessed], with the source of the guess named.

Main scripts and outputs:
- final/final_round2.py -> final/final_round2_out.txt, final/final_round2.json (Round 2 rebuild, scores, sensitivity, BOM).
- final/cycle_loads.py -> final/cycle_loads_out.txt (cycle table loads for the pick).
- final/make_figs.py -> fig_variants.png, fig_top_variants.png, fig_leg_walk.png.
- calc/scoring.py -> calc/scores_out.txt (Round 1 common-basis scores).

---

## 0. Answer in ten lines

1. Pick: **V2-R2, the feather-yoke quad, rebuilt**. 4 stubby segmented arms (2 on cap rotor A, 2 on band rotor B), 90 mm wide segments, a bus servo in every joint [calc].
2. Backup: **V4-R2, the hexapod 3+3**, if you rank walking stability above flying. It walks far better (77.5 mm margin, 39 mm/s) but hovers only 1.34 min [calc].
3. Why others lost: V3 (the Round 1 leader, 6.46) was killed by its attack (battery slide does not fit, turret is really a hip abduction axis at 2.08 x continuous, frameless motor is not a hobby part) [repo-V3 attack]. V5 cannot hover within motor torque (1.14-1.32 x limit) [calc]. V6 has 2-DOF legs on line feet. V7 overloads its N20 and 1:1 joints. V8 puts 3.25 x stall on its knee-yaw micro servo. V1 cannot step [calc, scores_out].
4. Honest hover: **1.74 min on 60 Wh** (range 1.28-1.99 min for figure of merit x0.73 to x1.15), 2.25 min on an 80 Wh pack [calc]. rev6.1 claimed 2.7-3.1 min, but with plate arms and no joint motors [repo].
5. Flight is indoor and still air only. The rigid-rotor wake-skew moment uses up the gimbal authority at about 0.9 m/s of relative air [calc].
6. Thrust margin is 1.29, set by the pack at 45 C [calc]. Torque runs at 0.85 of a guessed continuous limit [calc, guessed limit].
7. Walking verdict: it really walks. 3 driven DOF per leg (hip roll, hip pitch, knee), static crawl margin 30.2 mm (26.0 mm robust), servos at 0.82 x rated or less. But it is slow: 12 mm/s [calc].
8. There is no hip yaw. The lateral DOF is the hip roll about the arm axis, which is also the blade feather axis [calc, design].
9. Slip rings are replaced by pogo contacts that mate at the Hirth park index (ground power), plus a 2S 300 mAh pack, a 12 V boost and an ESP32 radio on each rotor for flight. That is 1.7 flights per charge [calc].
10. Rough bought cost 2580 USD for the pick, all prices [guessed] [calc]. The next step is a spin test of one printed arm and a thrust stand test of one blade pair (section 10).

---

## 1. Goal, frame, constraints

### 1.1 Goal in Forest's words (verbatim) [repo task frame]
- "fans rotating about its axis to fly. It needs to be able to fly too"
- "[legs] need to be able to walk"; "flexible enough to be legs"
- "I would rather we don't reuse Cephalo's [Cephalo-3's] like mechanism because it doesn't really work, right? It doesn't actually have control."
- "No, not the eighths. That's a Cephalo 3 thing. Cephalo 0 doesn't have the eighths." "Or the Z fold thing."
- "those will be more like flat kind of like the fingers of Cephalo 2."
- "They're not flat. I mean like they're wider, right? Than they are long. Each segment. But the segments are linked in a way that it can bend down or up."
- "there will be like motors and individual control for each leg joint as well."
- "Make sure anything that's made can be made with something I can find online or on the shelf. For a reasonable price, and with my 3D printer."

### 1.2 The frame
- A 300 mm sphere (R 150 mm) [repo], about 5.3 kg as a start, not a limit [repo].
- Split shell: bottom cap = rotor A, band = rotor B, fixed upper body with the eye on a central mast [repo].
- The segmented arms stow flush in meridian slots (ball). Fully out, they are the rotor blades. Then the shells lock and the arms come down as legs. Or the arms fold up and clasp shut for ball mode and rolling [repo].

### 1.3 Constraints
Stated by Forest (hard):
- Fly on axis-spinning shell sections, with the arms as blades.
- Walk with real control.
- Stubby wide segments, wider than long, linked by knuckles that bend down or up.
- A motor with individual control at every joint. No cords, no passive coupled linkages.
- Shelf or online parts plus his FDM printer, at a reasonable price.
- No eighths, no Z-folds, no Cephalo-3 chain leg.

Assumed by me (open to change):
- PETG prints, steel dowels in bushed lugs, Feetech STS-series bus servos [guessed].
- 60 Wh usable pack as the scoring base, 80 Wh as a variant (section 5) [criteria, calc].
- "Reasonable price" read as about 2-3k USD bought parts, because the motor-per-joint rule alone needs 22 joint servos [calc]. Forest must confirm (section 9).
- Flight indoors in still air is acceptable as a first goal [guessed]. Forest must confirm.
- Rolling counts for one line only (C8, weight 0.05) [repo task frame].

### 1.4 What changed from the eighths study
- The old study packed the arms as orange-peel eighths and Z-folded blades. Both are ruled out by Forest.
- Here every arm is a chain of stubby segments 90 mm wide and 40-66 mm long, with a hand3-style knuckle (curl one way, back stop, palm relief) at each joint [calc, repo cephalo2 hand3].
- Every joint now carries its own motor. That adds mass at large radius, so hover time fell from rev6.1's 2.7-3.1 min [repo] to 1.74 min [calc]. That is the main cost of Forest's motor-per-joint rule.
- The old study's aero and power method was kept (momentum + figure of merit, coax factor 1.28) [repo, criteria]. Its picks were not used.

---

## 2. Option space per sub-function, with prior art

Prior art tags: "read by sweep" = a sub-agent in this study read that page. "search-summary" = only a search engine summary was seen. I did not open any of these pages myself.

### 2.1 Arm form (calc/arm_form_sweep.py)
| Option | Gist | Prior art |
|---|---|---|
| O1 quad, thin STS3032 knuckles | 4 arms, 5 segments, micro bus servo per knuckle | Sherobo ball-to-quadruped https://hackaday.io/project/195156-sherobo-spherical-quadruped-robot [search-summary]; STS3032 20 g https://www.robotshop.com/products/feetech-6v-45-kg-serial-bus-servo [search-summary] |
| O2 quad, STS3215 in every knuckle | 3 fat segments 62 x 75 x 28 mm | STS3215 45.2 x 24.7 x 35 mm, 55 g https://www.seeedstudio.com/STS3215-30KG-Serial-Servo-p-6340.html [search-summary]; TAMS printed modular robots https://tams.informatik.uni-hamburg.de/research/3d-printing/pmr [search-summary] |
| O3 hexapod 3+3 | 6 arms, mixed servos | CMU modular snake https://ri.cmu.edu/publications/design-of-a-modular-snake-robot [search-summary] |
| O4 octopod 4+4 | 8 arms | SPIDAR rotors on legs https://www.hackster.io/news/spidar-s-leg-mounted-rotors-spin-to-loft-it-into-the-air-for-a-near-10-minute-flight-time-15d7280bfe90 [search-summary] |
| O5 self-locking N20 worm knuckles | holds without power | E-S Motor N20 worm https://www.robotshop.com/products/e-s-motor-micro-dc-worm-gear-motor-w-encoder-12v-78rpm [search-summary]; Pololu 298:1 https://www.pololu.com/product/5224/specs [search-summary] |
| O6 tapered hybrid (chosen) | fat STS3215 knee segment at the root, thin STS3032 outboard | Stanford Pupper 3 servos per leg https://arxiv.org/abs/2110.00736 [repo, cited in the old study]; Cephalo-2 hand3 knuckle [repo cephalo2/hand3e] |
| O7 2-axis knee knuckle | pitch + yaw at K1 | EPFL wings as legs https://spectrum.ieee.org/flying-walking-robot-turns-wings-into-legs [search-summary] |
| O8 tri, single rotor | 3 arms on the band, no coax | none cited |

### 2.2 Shell, rotor layout and drive (v2/shell_drive_sweep.py)
| Option | Gist | Prior art |
|---|---|---|
| O1 cap A + band B coax, hub motors, slip ring (rev6.1) | baseline | Ascent Spirit coax https://newatlas.com/drones/spirit-cylindrical-modular-drone [search-summary] |
| O2 same, no slip ring: pogo at the park index + rotor packs + radio (chosen) | removes the ring | Kuebler SRI085 contactless ring https://2022.kuebler.com/us/products/transmission/slip-rings/product-details/SRI085 [search-summary]; the pogo scheme is my own synthesis [guessed] |
| O3 motors in the body, belts to concentric tubes (chosen drive) | standard hobby parts | standard in hobby coax helicopters [guessed] |
| O4 rim / seam drive | | rim-driven fan study https://core.ac.uk/download/287589338.pdf [search-summary] |
| O5 single rotor + stator vanes | | US8348190 https://patents.google.com/patent/US8348190 [search-summary] |
| O6 counter-rotating hemispheres | | none found |
| O7 two bands at the equator | | Ascent Spirit https://www.janes.com/defence-news/news-detail/xponential-2020-ascent-aerosystems-promotes-cylindrical-design-of-its-spirit-suas [search-summary] |
| O8 monocopter | | SUTD F-SAM https://www.sutd.edu.sg/tech-listing/foldable-single-actuator-monocopter-f-sam/ [search-summary] |

### 2.3 Blade pitch and flat-blade aero (calc/pitch/)
| Option | Gist | Prior art |
|---|---|---|
| O1 canted exit hinge, fixed pitch | rev6 | [repo] |
| O2 feather hinge + wedge cam stop | | US4195966 https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/4195966 [search-summary] |
| O3 passive centrifugal twist | | US7857598 https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/7857598 [search-summary] |
| O4 active feather servo per arm (chosen) | real collective, plus a leg roll DOF | Stingray 500 https://flitetest.com/articles/stingray-500-review; ArduPilot heliquads https://ardupilot.org/copter/docs/heliquads.html [search-summary] |
| O5 root slider collective | | https://www.rchelicopterfun.com/3d-quadcopter.html [search-summary] |
| O6 knuckle camber / twist | | hand3 [repo] |
| O7 swashplateless cyclic (Paulos-Yim) | | https://www.modlabupenn.org/wp-content/uploads/paulos_flight_performance_ICRA_2015.pdf [search-summary] |
| O8 section aero | thick box sections cost FM | Pelletier and Mueller https://typeset.io/papers/low-reynolds-number-aerodynamics-of-low-aspect-ratio-thin-2jtrp6hdzi [search-summary] |

### 2.4 Locks and load paths (calc/locks/)
| Option | Gist | Prior art |
|---|---|---|
| O1 tapered pin in a hardened bush | rev6.1 park | US4284387 https://patents.google.com/patent/US4284387 [search-summary] |
| O2 printed Hirth face ring at the mast hub (chosen rotor park) | self-centring | https://en.wikipedia.org/wiki/Hirth_joint [search-summary] |
| O3 cam ring + wedge keys | | US4436483 [search-summary] |
| O4 spring-applied brake | | Ogura MCNB https://ogura-clutch.com/files/pdf/MCNB_1.pdf [search-summary] |
| O5 FOC hold only | | https://docs.simplefoc.com/angle_loop [search-summary] |
| O6 ball spring detents (chosen for stow) | | https://www.mcmaster.com/products/ball-nose-spring-plungers [search-summary] |
| O7 over-centre toggles (chosen for K2/K3) | | US5022609 https://patents.google.com/patent/US5022609 [search-summary] |
| O8 ratchet + pawl | | Plooij et al. https://filelist.tudelft.nl/me/Organisatie/Afdelingen/BmechE/DBL/PlooijLocking.pdf [search-summary] |

### 2.5 Walking legs (calc/legs/)
| Option | Gist | Prior art |
|---|---|---|
| O1 yaw turret + hip pitch + knee | | Solo12 leg https://raw.githubusercontent.com/open-dynamic-robot-initiative/open_robot_actuator_hardware/master/mechanics/leg_3dof_v1/README.md [read by sweep] |
| O2 roll yoke + hip pitch + knee (chosen) | roll = blade feather | Solo12 as above [read by sweep]; Petoi Bittle 2 servos per leg https://raw.githubusercontent.com/PetoiCamp/OpenCat/main/README.md [read by sweep] |
| O3 shell yaws the leg pairs, 2-DOF legs | | MorpHex https://spectrum.ieee.org/hexapod-robot-transforms-into-death-star [search-summary] |
| O4 spring-balanced hip | | arXiv 2411.18295 [search-summary] |
| O5 remote knee by pushrod | | Stanford Doggo https://raw.githubusercontent.com/nate711/StanfordDoggoProject/master/README.md [read by sweep] |
| O6 every knuckle STS3215 | | none |
| O7 hexapod tripod (backup) | | SPIDAR https://arxiv.org/abs/2301.04050 [search-summary] |
| O8 octopod wave gait | | DLR thesis https://elib.dlr.de/211636/1/Master_Thesis_Gaisser.pdf [search-summary] |

Key sweep finding: pitch + knee legs with no lateral DOF cannot move the body statically; a battery shift moves the CG only 2.5 mm against 76.6 mm needed. Every quad needs a lateral DOF per leg [calc, legs_sweep].

### 2.6 Flight control and rolling (v2/flight_control_rolling.py)
| Option | Gist | Prior art |
|---|---|---|
| 1 battery slide +-60 mm | 0.26 N m | weight-shift coax US10814968 https://patents.google.com/patent/US10814968 [search-summary] |
| 2 swashplate on rotor A | 2.64 N m at 6 deg | Ingenuity https://hackaday.com/2020/09/02/an-up-close-look-at-the-first-martian-helicopter [search-summary] |
| 3 torque-modulated cyclic | lag mode near 1P | Paulos and Yim (above) [search-summary] |
| 4 vanes in the downwash | needs about 490 cm2 | https://vtechworks.lib.vt.edu/handle/10919/34312 [search-summary] |
| 5 inner chassis on a 2-axis gimbal (chosen) | 0.305 N m, no net mass | single coax pendulum vectoring https://arxiv.org/pdf/2609.21099 [search-summary] |
| 6 auxiliary fans | holes break the sphere | LEONARDO https://spectrum.ieee.org/bipedal-drone-robot-caltech [search-summary] |
| 7 per-blade feather servo as cyclic | hobby servos cannot track 1P at about 33 Hz | Samarai https://assets.newatlas.com/archive/aircraftDesign.pdf [search-summary] |

Rolling in ball mode: the 1.2 kg chassis bob at 15 deg tilt gives 0.306 N m, enough for a 1.7 deg slope only [calc, flight_control_rolling_out.txt]. No variant rolls continuously as designed (section 6).

---

## 3. The 8 variants

All Round 1 numbers come from calc/Vn/rough.py and calc/scores_out.txt on the common basis [calc]. V2 and V4 are shown as rebuilt in Round 2. V3 is shown as corrected by its attack.

| Variant | What it is | Hover min 60 Wh | Thrust margin | Leg DOF | Hip servo N m (3 legs) | Worst hinge N | Build USD | Key risk | Score R2 |
|---|---|---|---|---|---|---|---|---|---|
| V1 rev6.1 baseline | cord-curled plate arms, canted hinge, battery slide | 2.59 | 1.15 | 1 | 3.28 | 1639 | 1676 | cannot step; slip rings over rpm | 3.04 |
| V2-R2 feather-yoke quad (PICK) | 4 tapered arms, hip roll = feather, Hirth, pogo, D3 belt drive | 1.74 | 1.29 | 3 | 1.17 | 2797 | 2580 | 1.74 min only; still air only | 6.38 |
| V3 twin-band quad (killed) | fixed caps, 2 bands, yaw turrets, pushrod knee | 1.80 | 0.99 | 3 | 0.91 (turret 2.04 N m, 2.08 x cont.) | 2227 | 2455 | slide does not fit; turret overloaded; frameless motor | 4.92 |
| V4-R2 hexapod 3+3 (BACKUP) | 6 arms, each rotor's 3 legs a tripod | 1.34 | 1.05 | 3 | 1.27 | 2190 | 2847 | hover below the 1.5 min gate | 6.31 |
| V5 swashplate | wide thin cambered blades, cyclic | 1.79 | 0.76 | 3 | 0.62 | 2860 | 1999 | torque 1.14-1.32 x limit | 5.93 |
| V6 rotor-yaw shuffle | 2-DOF legs, rotors yaw the leg pairs | 1.91 | 1.12 | 2 | 1.32 | 3059 | 2279 | 2-foot line stance | 5.61 |
| V7 worm / belt | N20 worm knuckles, wedge feather stop | 1.96 | 1.43 | 3 | 0.44 | 4188 | 1400 | 1:1 joints at 1.8 x continuous; lock SF 1.0 | 5.40 |
| V8 2-axis knee | knee yaw micro servo as lateral DOF | 2.30 | 1.08 | 3 | 0.78 | 2670 | 1966 | knee yaw at 3.25 x stall | 5.60 |

Sources: hover and costs [calc: scores_out, final_round2_out, V3 refine_out]. Thrust margins: V2-R2 and V4-R2 = min(torque, voltage, pack 45 C) [calc]; V3 = 18 deg index at loaded 3.4 V/cell gives -1 % thrust [repo-V3 refine]; others from the rough outputs [repo-Vn rough]. Hip servo = peak hip-pitch servo torque with the foot loads of a 3-foot stance [calc]. Worst hinge = root-pin centrifugal pull at hover [calc].

---

## 4. Criteria, weights, scores

### 4.1 Criteria [criteria, rules in calc/scoring.py]
| Id | Criterion | Weight | How it is measured |
|---|---|---|---|
| C1 | Hover endurance and thrust margin | 0.18 | 10 x clamp((t - 1.5)/2). 0 if torque > 1.0 x limit, capped at 3 above 0.9 |
| C2 | Walking with real control | 0.18 | 4 x clamp(margin/80) + torque points (3 at <= 0.8 x rated, 0 at 1.5) + DOF points (3 lateral, 1.5 collinear, 0) |
| C3 | Flight control | 0.11 | 5 x clamp(authority/0.56) + 2 collective + 2 if 1P error < half authority + 1 no launch cup |
| C4 | Buildability and cost | 0.15 | 10 - 2 per non-shelf part - tight fits - oversize - 1 per 300 USD over 1200 - 1 if > 30 actuators |
| C5 | Motor at every joint | 0.12 | 10 - 4 if not individual - 2 per joint over stall - 1 per held joint at 0.6-1.0 stall - envelope - 1 per 500 g over 500 g |
| C6 | Loads and rpm | 0.12 | 10 - 3 per part over rpm - 2 lock SF < 1.5 no fuse - 2 lug > 39 MPa - 1 root pull > 2 kN - 1 landing into gears |
| C7 | Fit to the sketch | 0.09 | 10 if stubby wide segments, stow flush, arms are blades and legs |
| C8 | Ball and rolling | 0.05 | closure points only in Round 2 (5 if step <= 1 mm with detents) |

Common basis for C1 [criteria]: air 1.2 kg/m3, g 9.81, 60 Wh usable, drive 0.83 (x 0.96 belt in Round 2), 30 W fixed load, coax factor 1.28, FM 0.45 / 0.40 / 0.33 by t/c 0.24 / 0.30, Cl 0.538 from rev6 [repo].

### 4.2 Round 1 common-basis scores [calc, calc/scores_out.txt]
| | C1 | C2 | C3 | C4 | C5 | C6 | C7 | C8 | Total |
|---|---|---|---|---|---|---|---|---|---|
| V3 | 4.04 | 6.63 | 3.31 | 7 | 8 | 8 | 10 | 6.15 | 6.46 |
| V4 | 0 | 8.90 | 6.72 | 7 | 7 | 8 | 10 | 6.16 | 6.40 |
| V2 | 0 | 5.52 | 6.72 | 9 | 7 | 8 | 10 | 6.36 | 6.10 |
| V5 | 0 | 6.59 | 10 | 7 | 4 | 8 | 10 | 5.00 | 5.93 |
| V6 | 2.07 | 5.45 | 2.31 | 7 | 7 | 8 | 10 | 6.18 | 5.67 |
| V8 | 3.98 | 4.14 | 2.31 | 7 | 6 | 8 | 10 | 6.27 | 5.66 |
| V7 | 2.28 | 4.14 | 2.72 | 10 | 6 | 6 | 10 | 3.25 | 5.46 |
| V1 | 5.44 | 0 | 1.15 | 0 | 5 | 3 | 8 | 5.37 | 3.06 |

The top three went to Round 2: V3, V4, V2.

### 4.3 Round 2 scores [calc, final/final_round2_out.txt]
| | C1 | C2 | C3 | C4 | C5 | C6 | C7 | C8 | Total |
|---|---|---|---|---|---|---|---|---|---|
| **V2-R2** | 1.19 | 7.41 | 6.72 | 6 | 9 | 8 | 10 | 5 | **6.38** |
| V4-R2 | 0 | 9.88 | 6.72 | 4 | 9 | 8 | 10 | 5 | 6.31 |
| V5 | 0 | 6.59 | 10 | 7 | 4 | 8 | 10 | 5 | 5.93 |
| V6 | 2.07 | 5.45 | 2.31 | 7 | 7 | 8 | 10 | 5 | 5.61 |
| V8 | 3.98 | 4.14 | 2.31 | 7 | 6 | 8 | 10 | 5 | 5.60 |
| V7 | 2.28 | 4.14 | 2.72 | 10 | 6 | 6 | 10 | 2 | 5.40 |
| V3 (corrected) | 1.49 | 3.70 | 3.12 | 3 | 8 | 9 | 10 | 5 | 4.92 |
| V1 | 5.44 | 0 | 1.15 | 0 | 5 | 3 | 8 | 5 | 3.04 |

C8 dropped for all variants to closure points only, because no variant rolls continuously as designed [repo-Vn attacks].

### 4.4 Hand figures for the pick (V2-R2) [calc, from final_round2_out unless tagged]
- Mass: core 3.833 kg (repo core 3.675, minus 2 RO80 hub motors 0.704 kg, plus 2 x 0.431 kg D3 drives [repo-V2/V4 refine, guessed]) + 2 x 573 g A arms + 2 x 510 g B arms + 527 g shell/body additions [repo-V2 refine] + 163 g Round 2 fixes = **6.688 kg**, W 65.6 N.
- Rotors: R_A 345 mm, R_B 346 mm, root r 103 / 160 mm, chord 90 mm, t/c 0.197 / 0.213, so FM 0.45 (rule).
- Disc A = pi (0.345^2 + 0.346^2)/2 = 0.3751 m2. P_shaft = 65.6^1.5 / sqrt(2 x 1.2 x 0.3751) x 1.28 / 0.45 = 1593 W.
- Bus = 1593 / (0.83 x 0.96) + 30 + 41.5 (rotor hold) = 2071 W. Hover = 60 x 60 / 2071 = **1.74 min**. Annulus outside R 150: 1.57 min.
- C1 = 10 x (1.74 - 1.5)/2 = 1.19.
- Rotor A 1964 rpm, Q 3.87 N m vs 4.56 N m continuous (0.85). Rotor B 2035 rpm, Q 3.74 N m (0.82).
- Continuous limit = 2 motors x 0.6 x 44.2 A x Kt 0.0298 N m/A x belt 3.0 x 0.96 [guessed 0.6 factor; search-summary 44.2 A 180-s rating, https://store.tmotor.com/goods.php?id=1113].
- C2 = 4 x 30.2/80 + 3 x (1.5 - 0.82)/0.7 + 3 = 1.51 + 2.90 + 3 = 7.41.
- C3 = 5 x 0.305/0.56 + 2 (collective) + 2 (1P error under half the authority) + 0 (no cup credit until a drift test) = 6.72.
- C4: BOM 2580 USD gives floor((2580 - 1200)/300) = 4 off; 29 actuators, no deduction; = 6.
- C5: no joint over 0.6 x stall (hip 1.17/4.9 = 0.24, roll 0.80/2.94 = 0.27, knee 0.81/2.94 = 0.28); outer motor 1398 g gives 1 off; = 9.
- C6: root pull 2797 N > 2 kN (-1), landing into gears (-1); = 8.

### 4.5 Hand figures for the backup (V4-R2) [calc]
- M 7.677 kg, W 75.3 N, R_A 313 / R_B 344 mm, 3 blades per rotor.
- Disc 0.3395 m2, P_shaft 2059 W, bus 2678 W, hover 1.34 min. C1 = 0 (below 1.5 min).
- Rotor B torque 5.47 N m vs 5.62 continuous (0.97). Thrust margin 1.05.
- Legs: tripod margin 77.5 mm, robust 69.4 mm, hip STS3250 1.27 N m (0.78 x rated), 39 mm/s. C2 = 9.88.
- BOM 2847 USD, 37 actuators: C4 = 10 - 5 - 1 = 4.

---

## 5. Sensitivity [calc, final/final_round2_out.txt]

| Case | 1st | 2nd | 3rd |
|---|---|---|---|
| base | V2 6.38 | V4 6.31 | V5 5.93 |
| C1 weight x0.7 | V4 6.72 | V2 6.72 (tie at 2 decimals) | V5 6.32 |
| C1 weight x1.3 | V2 6.04 | V4 5.89 | V5 5.54 |
| C2 weight x0.7 | V2 6.31 | V4 6.07 | V5 5.88 |
| C2 weight x1.3 | V4 6.54 | V2 6.45 | V5 5.97 |
| FM x0.85 | V4 6.31 | V2 6.16 | V5 5.93 |
| FM x1.15 | V2 6.60 | V4 6.34 | V5 5.93 |
| pack 80 Wh (+147 g) | V2 6.84 | V4 6.53 | V5 5.93 |
| pack 100 Wh (+293 g) | V2 7.26 | V4 6.31 | V5 5.93 |
| flight gate (C1 > 0 only) | V2 6.38 | V6 5.61 | V8 5.60 |
| flight gate, pack 80 Wh | V2 6.84 | V4 6.53 | V6 5.61 |

Pack mass uses 136 Wh/kg usable [guessed].

Hover of the pick under the same cases [calc]:
| Case | Mass kg | Hover min | Q / continuous | Thrust margin |
|---|---|---|---|---|
| FM x0.73 (FM 0.33) | 6.69 | 1.28 | 1.16 | 1.05 |
| FM rule (0.45) | 6.69 | 1.74 | 0.85 | 1.29 |
| FM x1.15 | 6.69 | 1.99 | 0.74 | 1.42 |
| 80 Wh pack | 6.83 | 2.25 | 0.87 | 1.51 |
| 100 Wh pack | 6.98 | 2.72 | 0.89 | 1.48 |

Reading:
- V2 and V4 trade first place when walking counts more (C2 x1.3), when hover counts less (C1 x0.7), or when the blades are worse than the FM rule (FM x0.85). Everywhere else V2 leads.
- If flight is a hard gate, V4 drops out on 60 Wh. On 80 Wh it is back in second.
- The pick's flight is fragile: at FM 0.33 (a blunt box section, V4 attack Cd 0.18-0.28 case) torque goes to 1.16 x continuous and hover to 1.28 min [calc]. That is why the first test is a thrust stand (section 10).

---

## 6. Round 2: refined leaders, attacks, fixes, what stays open

### 6.1 Who was attacked
- V3 (Round 1 leader 6.46), V4 (6.40) and V2 (6.10) were refined, then each was attacked by an independent reviewer [repo-Vn refine, repo-Vn attack].

### 6.2 V3: killed, next variant promoted
Accepted attack findings [repo-V3 attack, review in calc/V3/attack/attack_v3_out.txt]:
- The 807 g pack cannot travel +-60 mm in two axes in the bottom cap. The corner needs 157 mm where about 101 mm exists [repo-V3 attack].
- Corrected control budget is 0.387 N m = 0.92 of authority at only a 2 m/s gust [repo-V3 attack].
- The yaw turret axis is 15 deg from horizontal, so it works as hip abduction. Its STS3215 carries 2.04 N m = 2.08 x continuous. C2 falls to about 3.7 [repo-V3 attack].
- The frameless CubeMars RO100 + ODrive Pro is beyond hobby parts. C4 -2 [repo-V3 attack].
- Result: 4.92 [calc]. V3 is killed. The next variant in line, V5 (5.93), takes third place. V5 is not refined further because its own rough numbers already fail torque (1.14-1.32 x limit) [calc, scores_out].

### 6.3 V2: broken as specified, rebuilt as V2-R2
| Attack finding [repo-V2 attack] | Verdict | Fix in V2-R2 [calc unless tagged] |
|---|---|---|
| Blades of A and B collide: planes 27.2 mm apart, thick seg 1 needs 53 mm at 20 deg | Accepted (kills it) | A hinge moved from polar 54 to 36 deg. Plane spacing 82.5 mm. Gap 25.4 mm nominal, 15.9 mm at hover +6 deg with cone +1/-1, 14.1 mm with cone +2/-2, 11.2 mm at hover +10 deg. Gap rule raised to 15 mm per the V4 attack aim. Hard steel cone stops |
| Torque gate used a 180-s burst rating; T/W only 1.17 | Accepted | D3 drive: 2 x MN6007II per rotor on one HTD 3M belt, 8S. Gate on 0.6 x the 180-s current [guessed]. Thrust margin 1.29 (pack limited) |
| Wake-skew pitch moment exceeds the gimbal | Accepted | Modelled. 0.23-0.35 N m at 1 m/s. Attitude hold only to about 0.90 m/s. Flight is declared indoor, still air |
| Seg 2 too short for its STS3032; 32T knee pulley pokes out | Accepted | Seg 2 56 mm (28 mm full thickness = 23.2 + 2 x 2.4 walls). Knee pulley 12T -> 24T GT2 9 mm, outer r 7.39 mm under a 12 mm pin depth. B tip 30 -> 24 mm keeps B stow |
| Hip-pitch "toggle" at mid-travel is impossible; 5 deg cone puts 22 N m on the root | Accepted | No toggle. The hip-pitch servo holds the cone near the CF equilibrium (0.5 deg) against hard stops |
| Back-stop CF moment and band hoop load not checked | Accepted | Steel hub tie (spider) carries the root pull (3742 / 4466 N into the tie). K1 back stop: 655 N on a 90 x 4 mm face (4 mm band guessed) = 1.8 MPa |
| Rotor-borne parts at 659-1248 g, no ratings; 295 J arm release | Accepted, still open | Spin test before build (section 10). Cage or keep-out for all flights. Released A arm 289 J [calc] |
| Pole foot replaces the launch cup | Accepted | No cup credit until a drift test passes. Foot ring r 50 mm. See 6.5 for the new strike problem |
| Feather hold evaluated at 14 deg, not hover pitch | Accepted | At 18.4 deg: 1.25 N m + 0.15 aero, servo 0.52 N m = 0.53 x rated [calc, cycle_loads] |
| Knee margin was 0 deg | Accepted | 10 deg knee margin rule. Need 118 deg vs cap 128 deg |
| Knee belt rating not looked up | Accepted, open | Peak belt pull 211 N on a GT2 9 mm belt. Rating unknown [calc; not looked up] |
| Hirth "slip fuse" may self-lock (PETG friction near tan 15 deg) | Accepted, open | Use a PTFE-faced flank or a separate slip clutch [guessed] |
| Use duty 0.90 by default | Rejected | Duty 0.85 keeps 12 mm/s. Duty 0.90 gives 36.8 mm margin at 2/3 the speed [repo-V2 refine]; offered as a careful mode |
| Raise authority 3x with 1P cyclic through the feather servos | Rejected | Hobby bus servos cannot track 1P at about 33 Hz (1964 rpm / 60) [calc] |
| Thin seg 1 by moving the knee servo into the root yoke | Rejected | It turns the knee into a pushrod-driven joint with more play. Lowering the hinge fixed the gap without it |
| Continuous rolling by driving both shells with the Hirth open may be possible | Not scored | Not computed. C8 stays at closure points |

### 6.4 V4: survives as the backup
| Attack finding [repo-V4 attack] | Verdict | Fix in V4-R2 [calc] |
|---|---|---|
| Blade gap 8.1 mm at the 8 mm rule; contact at cone +2/-2 | Accepted | A hinge to polar 34. Gap 16.6 mm at +6 deg / +-1, 15.0 mm at +-2 |
| Coning pitch moment adds across the rotors | Accepted | Modelled as wake skew. Attitude hold to about 0.75 m/s |
| Hover rests on Cd 0.13-0.16; 1.17-1.48 min at Cd 0.18-0.28 | Accepted | Covered by the FM x0.73 case: 0.99 min |
| Seg 1 is 62 x 60 mm, longer than wide | Accepted | All segments 90 mm wide. Seg 1 64 x 90 x 30 mm |
| Hip toggle at mid-travel | Accepted | Same fix as V2 |
| 2.6-2.7 kN per root has no path | Accepted | Steel hub tie |
| Thrust margin is 1.4-1.56, not 1.81 | Accepted | Now 1.05 with the heavier R2 build: very thin |
| Servos at 500-860 g, fragments 55-169 J | Accepted, open | Spin test and cage |
| Cut the root chord to open the gap | Rejected | The knee servo envelope needs the chord; lowering the hinge works |

### 6.5 New problems found in Round 2 (by my own checks)
- Knee curl cap was quoted from a 28 mm seg-1 table. With the real 30 mm seg 1 and pin 9 mm it is 119 deg, not 123 [calc, re-coded repo-V2 max_curl]. Fix: pin 12 mm deep, palm reliefs 22/20 mm: 128 deg, with 0.7 mm clearance to the knee servo [calc].
- The deeper pin opens a 4.8 mm wedge on the outer face at the knee in ball mode (2.8 mm at a 7 mm pin) [calc, cycle_loads]. Ball closure gets a small slot at each knee. Open.
- Moving the A hinge down to polar 36 puts the A blades 17 mm above the floor on the old 3 mm foot. A tip would strike at 3.2 deg tilt [calc, cycle_loads]. Fix: a 40 mm telescoping pole foot (spring out, pulled in by the Hirth push rod, 20 g, 6 USD) [guessed mass and price]. Strike then at 10.3 deg tilt, close to rev6's 10.9 deg [calc; repo-V2 refine].
- With the 40 mm foot the CG sits 130 mm up, tip-over at 21.0 deg, and 0.43 m/s of lateral drift tips it [calc]. Touch-down drift must stay well under that.

### 6.6 What stays open (ranked)
1. Real FM and Cd of a 90 mm-chord box-section blade. Hover moves from 1.28 to 1.99 min across the plausible range [calc].
2. Continuous rating and heat of the MN6007II pair in a closed sphere. The 0.6 x 180-s factor is [guessed].
3. Bus servos and LiPos at 180-1400 g on the rotors [calc]. No ratings exist.
4. Indoor still-air flight only (attitude hold to 0.90 m/s) [calc].
5. Knee GT2 belt rating at 211 N [calc, not looked up].
6. Ball closure: 4.8 mm knee wedges, B stow margin only 8 mm [calc].
7. Hirth fuse friction and the PETG flank [guessed].

---

## 7. How the legs are made (the pick, V2-R2)

See fig_leg_walk.png. All numbers [calc, final_round2_out] unless tagged.

### 7.1 The flat segmented finger
- Each arm is a hand3-style finger: knuckles curl one way (palm side), each has a back stop on the outer face and a palm relief [repo cephalo2 hand3].
- Arm A (rotor A, 2 arms): seg 1 66 x 90 x 30 mm, seg 2 56 x 90 x 16.5, seg 3 and seg 4 40 x 90 x 16.5, toe seg 5 40 x 90 x 16.5. Total 242 mm [calc].
- Arm B (rotor B, 2 arms): 66, 56, 40 and a 24 mm toe. Total 186 mm [calc].
- Every segment is wider (90 mm) than long (24-66 mm). Thin segments are 16.5 mm thick, seg 1 is 30 mm [calc].
- Segment masses A: 121.2, 64.8, 54.4, 54.4, 24.4 g. B: 121.2, 64.8, 54.4, 16.0 g. Root group 253.5 g per arm [calc, repo-V2 refine].

### 7.2 Joints, motors, ranges
| Joint | Motor | Drive | A leg stance (deg) | B leg stance (deg) | Other modes | Peak servo N m | x rated |
|---|---|---|---|---|---|---|---|
| Hip roll (feather yoke) | STS3215 | printed 3:1, 51100 thrust + 2 x 6800ZZ | -37 to 42 | -23 to 19 | flight: blade pitch -3.9 to +24 [repo-V2 refine] | 0.80 | 0.82 |
| Hip pitch (swing hinge) | STS3250 | printed 2.5:1 | 9 to 43 | -36 to -9 | flight 0 (cone 0.5); stow 49 (A) / 88 (B) | 1.17 | 0.72 |
| Knee K1 | STS3215 in seg 1 | GT2 12T -> 24T, 2:1 | -122 to -9 (bend incl. lift) | -78 to -9 | flight straight on the back stop; curl cap 128 | 0.81 | 0.82 |
| K2, K3 | STS3032 each | 1:1 into a crank-rocker toggle | on the curled-end toggle | on the curled-end toggle | stow 15.3 [repo-V2 refine]; flight on the straight-end toggle | 0.028 [repo-V2 refine] | 0.19 |
| K4 toe (A only) | STS3032 | 1:1 | curls up 20-40 in swing [repo-V2 refine] | (B tip has no motor beyond K3) | stow 15.3 | not computed; carries no stance load [design] | - |

- Rated = stall/3: STS3215 0.98, STS3250 1.63, STS3032 0.147 N m [criteria; stalls repo actuators.json and search-summary].
- Joint peaks: hip 2.94 N m, knee 1.61 N m, roll 2.40 N m [calc].
- Hip pitch total travel: A 0 to 68 deg = 170 deg at the servo; B -36 to 88 deg = 309 of 360 deg at the servo [calc, cycle_loads]. B is near the servo's single-turn limit.
- **No hip yaw.** The lateral DOF is the hip roll about the arm's own axis. It swings the foot sideways under the body. It is the same joint that sets blade pitch in flight [design].
- Knee knuckle: pin 12 mm under the outer face, palm reliefs 22 / 20 mm, cap 128 deg. Knee bend needed 118 deg (A legs; B legs 103 deg), so 10 deg of margin [calc].
- Seg 2 keeps 28 mm of full thickness for its STS3032 (23.2 mm body + 2 x 2.4 mm walls) [calc; search-summary dims].
- The knee servo sits at the hip end of seg 1 and clears the 22 mm palm relief by 0.7 mm [calc]. The 24T knee pulley (outer r 7.39 mm) sits in a side pocket at the arm edge. It stands 2.9 mm proud of the seg 2 palm face inside that pocket [calc].
- Tibia: A uses segs 2-4 with K2 and K3 on their curled toggles. Chord 132.7 mm, turned 13.5 deg [calc]. B uses 56 + 40 + 24 mm straight, 120 mm [calc]. Femur (hip pin to knee pin) 81 mm [calc input, final_round2.py].

### 7.3 Stance, torque and stability
- Crawl on 4 legs at 45 / 135 / 225 / 315 deg to the walking axis. A legs at LF and RH, B legs at LH and RF [calc, legs_sweep].
- Foot circle r 210 mm, belly clearance 50 mm, stride 60 mm, duty 0.85, body sway up to 60 mm [calc].
- Static margin 31.7 mm geometric at the worst instant, 30.2 mm after the 1.5 mm CG error [calc, make_figs and final_round2].
- Robust margin with a 5 mm CG error and the swing-leg CG shift (0.8 mm): 26.0 mm [calc].
- Peak foot load 33.3 N, about W/2 [calc].
- Hip yaw torque into the Hirth while walking: 11.6 N m vs 196 N m capacity, SF 16.9 [calc on repo-V2 refine].

### 7.4 The step
- Lift order LH, LF, RH, RF. Before each lift the body sways toward the three stance feet [calc, legs_sweep].
- Swing: 2 x 0.222 s/60 deg x 1.3 load derate + 0.2 s settle = 0.78 s [search-summary servo speed, guessed derate] [calc].
- Cycle 0.78 / (1 - 0.85) = 5.18 s. Speed 60 mm / 5.18 s = 12 mm/s [calc].
- Foot lift 30 mm. Toe K4 curls up in swing [design].
- Turning: tangential foot moves of +-20 mm give about 6 deg per cycle [repo-V2 refine].

### 7.5 How the arms come down and fold back
- Down from ball: the Hirth stays locked. The hip pitch swings each arm out of its slot. K1 bends, K2 and K3 snap onto their curled toggles, the toe K4 extends. The feet touch, then the hip pitch lifts the body to the 50 mm belly height. Static lift on 4 feet: hip servo 0.45 N m (A) [repo-V2 refine].
- Up to ball: sit on the pole foot, lift each leg, hip pitch to stow (A 49 deg, B 88 deg), K1 to the stow curl 23.3 deg, K2-K4 to 15.3 deg, detents click [calc].
- Stow margins to the mast keep-out: A 55 mm, B 8 mm [calc].

### 7.6 Latches
- Rotor park: printed Hirth ring, 24 teeth = 15 deg index, 196 N m capacity, engaged by one STS3215 through an over-centre cam and a push rod in the mast [repo-V2 refine, v2 locks model].
- Arm stow: ball spring plungers (5 per arm, from the BOM count) [guessed] and the K2/K3 curled-end toggles [repo-V2 refine].
- Flight: knuckles straight on the hand3 back stops. Lift and the CF line act anti-curl, into the stops [repo-V2 refine sign; calc].
- Hard steel cone stops at the root set the coning band [design].

### 7.7 Full flight-walk-ball cycle (pick)
| # | Step | Actuators | Numbers | Lock and loads | Failure and answer |
|---|---|---|---|---|---|
| 1 | Ball, rest | none powered | closure step 0.72 mm [repo-V2 refine]; knee wedge 4.8 mm on the outer face [calc] | Hirth cam over-centre; detents; pogo mated | drop: Hirth flank slip as a fuse at 129 N separation [calc]; FOC re-index |
| 2 | Extend arms | 4 hip pitch STS3250 + all knuckle servos to the straight toggle | hip travel to 0 deg | arms on back stops | a toggle short of dead centre droops: check position before unlock |
| 3 | Foot out, unlock | Hirth STS3215 cam pulls both collars; foot springs out 40 mm | strike angle A 10.3 deg [calc] | pogo opens; rotor buses switch to the 2S packs + ESP32 | radio or pack not healthy: abort and re-lock |
| 4 | Spin up | 4 x MN6007II on belts, FOC; feathers at -3.9 deg (zero thrust) [repo-V2 refine] | 1964 / 2035 rpm at hover [calc]; about 3.9 s to speed in the refine [repo-V2 refine] | CF pull 2797 N per root into the steel tie [calc] | one ESC trips: brake both |
| 5 | Fly | gimbal (2 STS3215), feather servos for collective, rpm | Q 3.87 / 3.74 of 4.56 N m; hover 1.74 min; attitude hold to 0.90 m/s [calc] | feather servo 0.52 N m (0.53 rated) [calc] | gust over about 1 m/s: cannot hold attitude. Indoors only. Cage |
| 6 | Land | collective down, then regen brake | touch-down 0.5 m/s: 105 N into the mast; hard 1.5 m/s: 940 N; motor-cut 1 m drop: 8.2 kN [calc] | landing goes into the foot and mast bearing, never the Hirth | tilt over 10.3 deg strikes an A tip; drift over 0.43 m/s tips the foot [calc] |
| 7 | Spin down, index, lock | FOC park + Hirth cam | KE 711 J (A) / 926 J (B); stop in about 0.9 / 1.1 s [calc] | Hirth engages after stop; foot pulled in | FOC + encoder index to +-7 deg, the Hirth flanks centre the rest [repo-V2 refine]; tooth on tooth: nudge the rotor 7 deg and retry [repo-V2 refine] |
| 8 | Legs down, stand | hip pitch, knee, K2/K3 to curled toggles | belly 50 mm; 4-foot lift hip 0.45 N m [repo-V2 refine] | Hirth carries leg yaw, SF 16.9 [calc] | one foot high: level by servo current |
| 9 | Walk | 3 driven joints per leg | margin 30.2 mm, servos <= 0.82 x rated, 12 mm/s [calc] | 12 g leg drop: 45.6 N m on the Hirth, SF 4.3 [calc] | stumble: landing moment into hip and knee gears (C6 -1) |
| 10 | Fold and clasp | hip pitch to stow, knuckles to curled toggles | hip servo travel up to 309 of 360 deg (B) [calc] | detents click | B tip hits the mast keep-out if stack-up exceeds 8 mm |
| 11 | Roll | gimbal bob tilts the chassis | a 1.7 deg slope at most [calc, flight_control_rolling_out.txt]; about 79 mm, then it stops [repo-V2 refine] | Hirth locked | no continuous rolling (C8 = closure only) |

Pogo power on the ground: worst rotor draw 10 A at 12 V, 1.7 A per pin on a 16-way block [repo-V2 refine, guessed pin rating].
Rotor-side flight power 41.5 W total. One flight (hover + 1 min spin) uses 0.95 Wh per rotor vs 1.56 Wh usable in a 2S 300 mAh pack: 1.7 flights per charge [calc].

---

## 7b. Rough bill of materials (pick, V2-R2)

No price is [looked-up]: the proxy refused every vendor host (HTTP 403). Each price is [guessed], with the basis named. Total [calc, final_round2_out].

| Qty | Part | Unit USD | Line USD | Tag and basis |
|---|---|---|---|---|
| 4 | T-Motor MN6007II KV320 (2 per rotor) | 95.00 | 380.00 | [guessed]; spec search-summary https://store.tmotor.com/goods.php?id=1113 |
| 4 | FOC ESC, VESC class, 8S, >= 50 A, encoder input | 110.00 | 440.00 | [guessed] |
| 2 | AS5047P encoder board + magnet | 15.00 | 30.00 | [guessed] |
| 2 | HTD 3M 15 mm belt + 2 x 20T alu pulleys + idler | 26.00 | 52.00 | [guessed] |
| 11 | Feetech STS3215 12 V (4 roll, 4 knee, 2 gimbal, 1 Hirth) | 22.00 | 242.00 | [guessed]; repo buy-sheet quotes https://www.seeedstudio.com/STS3215-30KG-Serial-Servo-p-6340.html |
| 4 | Feetech STS3250 12 V (hip pitch) | 99.00 | 396.00 | [guessed]; search-summary openelab.io/products/feetech-sts3250-c001-ttl-servo |
| 10 | Feetech STS3032 6 V (K2-K4 on A, K2-K3 on B) | 41.66 | 416.60 | [guessed]; search-summary https://www.robotshop.com/products/feetech-6v-45-kg-serial-bus-servo |
| 5 | Waveshare / Feetech bus servo adapter | 4.99 | 24.95 | [guessed]; repo buy-sheet |
| 3 | ESP32 dev board (2 rotor + 1 body) | 8.00 | 24.00 | [guessed] |
| 4 | 2S 300 mAh LiPo (2 + 2 spare) | 7.00 | 28.00 | [guessed] |
| 2 | 2S charger IC board + fuel gauge | 6.00 | 12.00 | [guessed] |
| 3 | 12 V 3 A boost module | 6.00 | 18.00 | [guessed] |
| 5 | 6 V 3 A mini buck (one per arm + spare) | 3.00 | 15.00 | [guessed] |
| 1 | 12 V 20 A buck for the pogo rail | 20.00 | 20.00 | [guessed] |
| 2 | 16-way pogo pin connector pair, concentric pads (replaces the slip rings) | 10.00 | 20.00 | [guessed] |
| 4 | 51100 thrust bearing (feather yoke) | 2.00 | 8.00 | [guessed] |
| 8 | 6800ZZ radial bearing (feather yoke) | 1.50 | 12.00 | [guessed] |
| 40 | MR63 / MR85 knuckle bearings | 0.60 | 24.00 | [guessed] |
| 24 | flanged polymer bushes | 0.50 | 12.00 | [guessed] |
| 4 | GT2 9 mm belt + 12T / 24T pulleys (knee) | 5.00 | 20.00 | [guessed] |
| 1 | telescoping pole foot: spring, PTFE bush, steel guide pin | 6.00 | 6.00 | [guessed] |
| 1 | steel dowel pins 3-6 mm, hard cone-stop pins | 20.00 | 20.00 | [guessed] |
| 2 | M4 steel tie rods + nuts (hub spider) | 6.00 | 12.00 | [guessed] |
| 20 | ball spring plungers (detents) | 0.80 | 16.00 | [guessed] |
| 2 | main pack, 4S, 8S in series, 60 Wh usable class, >= 45 C | 55.00 | 110.00 | [guessed] |
| 1 | flight controller with IMU | 40.00 | 40.00 | [guessed] |
| 4 | rotor main bearings, 6806 / 6808 thin section | 6.00 | 24.00 | [guessed]; 61806 search-summary USD 6.45 zoro.com |
| 4 | gimbal bearings 688ZZ | 1.00 | 4.00 | [guessed] |
| 1 | Hirth cam springs, push rod, hardware | 8.00 | 8.00 | [guessed] |
| 1 | TPU filament 0.5 kg | 20.00 | 20.00 | [guessed] |
| 3 | PETG filament 1 kg | 20.00 | 60.00 | [guessed] |
| 1 | fasteners + heat-set inserts kit | 30.00 | 30.00 | [guessed] |
| 1 | silicone wire 20/22 AWG, connectors, polyfuses | 35.00 | 35.00 | [guessed] |
| | **Total** | | **2580** | [calc on guessed prices]; 29 actuators |

Printed parts (PETG unless noted) [design]:
- All arm segments (4 x seg 1, 4 x seg 2, 6 x 40 mm segments, 2 x A toes, 2 x B toes), knuckle lugs and back stops.
- K2/K3 toggle cranks and rockers (on steel pins and their own bearings).
- Root groups: hip-pitch 2.5:1 gear pair, feather 3:1 gear pair, yoke housings.
- Cap A, band B, upper body shell, meridian slot liners.
- Hirth tooth rings and sliding collars (PTFE-faced flanks suggested) [guessed].
- Gimbal ring and chassis frame, belt pulleys for the rotor hubs (or bought), mast clamps.
- Pole foot ring and toe pads in TPU.
Bought metal: steel dowels, hub tie rods, bearings, belts, motors, servos. No machined one-offs.

---

## 8. Decision

- **Pick: V2-R2, the feather-yoke quad.** It is the only variant that clears the flight gate (C1 > 0) and also walks with 3 driven DOF and a real margin [calc]. It leads in 8 of 11 sensitivity cases, ties 1 and trails V4 in 2 [calc].
- **Backup: V4-R2, the hexapod 3+3.** Choose it if walking stability matters more than flight. It walks 3 x faster with 2.6 x the margin, but it hovers 1.34 min and has a 1.05 thrust margin [calc]. It leads when C2 weight x1.3, C1 weight x0.7 (tie) or FM x0.85.
- Both share the same root group, drive, Hirth, pogo and gimbal. So a test rig for one serves both.

---

## 9. Questions only Forest can answer

1. Which matters more if they conflict: flight time or walking stability? This decides quad (V2-R2) against hexapod (V4-R2).
2. Is indoor, still-air hover of about 1.7 min a useful first flight? Real outdoor control needs cyclic (a swashplate on rotor A gives 2.64 N m at +-6 deg against the gimbal's 0.305) [calc, flight_control_rolling_out.txt].
3. May the pack grow to 80 Wh (+147 g, 2.25 min) [calc, guessed pack density]?
4. Is about 2.6k USD of bought parts reasonable? The 22 joint servos alone are about 990 USD [calc on guessed prices].
5. What is your printer's bed size? Each segment is 90 mm wide [calc]. The cap, band and body shells are 300 mm across [repo], so they must be printed in pieces on most beds.
6. Will you fly only in a cage or a net? Each arm carries about 290 J at speed [calc].
7. Is "nudge the ball by tilting the chassis" enough for rolling, or do you need continuous rolling?
8. Are 4.8 mm open wedges at the knees acceptable in ball mode, or should the knee pin go back toward the outer face (less curl)?

---

## 10. Next step and what it would prove

1. Thrust stand: one printed 90 mm-chord blade pair (seg 1 + thin segments, real knuckle gaps) on one MN6007II and belt. Measure thrust, torque and power at 1500-2200 rpm.
   - Proves the real FM and Cd. The pick keeps C1 > 0 down to about FM 0.39: hover needs 60 x 60 / (1999 x 0.45/FM + 71.5) > 1.5 min, and torque 0.85 x 0.45/FM < 1.0 needs FM > 0.38. At FM 0.33 it fails [calc, scaled from section 5].
2. Closed-box motor test: the MN6007II pair on the belt in a printed sphere section, 25 A each for 120 s.
   - Proves or kills the 0.6 x 180-s continuous factor [guessed].
3. Spin test: one complete A arm with its servos powered, on a test hub, to 1.3 x the hover CF (about 2240 rpm) behind a guard.
   - Proves the printed lugs (19.4 MPa), the K1 back stop (1.8 MPa), servos and wiring at up to 1400 g [calc].
4. Bench leg: one arm on a fixed root, foot loads to 33 N, run the stance and swing.
   - Proves the knee curl (128 deg cap), the 211 N knee belt and the K2/K3 toggles under the inboard-foot load [calc].
If tests 1 and 2 fail, switch to the 80 Wh pack or to V4-R2 as a mostly walking robot with short hops.

---

## 11. Files

- Study: /mnt/project-files/cephalo0/lift_study/v2/cephalo0-arm-frame-study.md (this file).
- Figures: /mnt/project-files/cephalo0/lift_study/v2/fig_variants.png, fig_top_variants.png, fig_leg_walk.png.
- Round 2: /mnt/project-files/cephalo0/lift_study/v2/final/final_round2.py, final_round2_out.txt, final_round2.json.
- Cycle loads: /mnt/project-files/cephalo0/lift_study/v2/final/cycle_loads.py, cycle_loads_out.txt.
- Figures script: /mnt/project-files/cephalo0/lift_study/v2/final/make_figs.py.
- Round 1: calc/scoring.py, calc/scores_out.txt; variants calc/V1..V8; attacks calc/V2/adv_review, calc/V3/attack, review/V4.
- Old study, now bannered as superseded: /mnt/project-files/cephalo0/lift_study/cephalo0-lift-transform-study.md.
