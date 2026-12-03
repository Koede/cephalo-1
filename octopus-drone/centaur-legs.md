# Equo-1 legs: design study

Subsystem `legs` of the centaur body study, 2026-11-14. Design study only: no CAD, no simulation.
Every number below is printed by `legs_study.py` (stdout saved in `run.log`, data in `legs.json`).
Sheets: `legs_1_architectures.png`, `legs_2_recommended.png`, `legs_3_torques.png`, `legs_4_kneel_stay.png`.
"(est.)" marks an estimate. Lengths in mm.

## 1. The recommended leg in short

- **Three-segment horse leg.** Femur 108.3, tibia 155, cannon tube 79.5, pastern 45. Two carbon push rods beside the tibia
  slave the hock to the stifle 1 : 1. This is the robot version of the horse's reciprocal apparatus. Two actuators drive
  three segments.
- **Sprung fetlock.** A 2 mm Dyneema "suspensory ligament" runs from a horn on the pastern to a coil spring inside the
  cannon tube. The hoof sinks 12.8 mm at the 183 N trot peak and stores 1.66 J. The hoof is a replaceable TPU shoe.
- **Stay apparatus in two layers.** A shock-cord offload spring on the stifle balances the standing load (knee torque
  3.80 to 0.30 N m). An over-centre stop 4 deg past straight then holds the leg with the knee motor off.
- **Hip pod.** Knee actuator on the femur with a 5M belt, 24T : 48T, 15 wide, 400 long. Hip-pitch actuator inboard.
  Abduction actuator ahead of the front legs and behind the hind legs, on an axis that passes over the foot, so the
  standing abduction torque is 0.
- **One module, used four times.** A front leg is a hind leg mirrored fore and aft: the front "knee" (carpus) bends
  forward, the hind hock points back. Front and hind differ only in two springs.
- **Actuators.** Recommended: 12 x RobStride 02 on a 12S bus (the horse's two packs in series). Fallback on a 6S bus:
  CyberGear, with AK70-10 on the front hips. See section 7.

Key numbers (front leg, 21.4 kg centaur, set R): trot knee 5.51 N m rms and 10.74 peak against 11.4 and 32.3;
hip 0.89 and 1.41 against 6.0 and 17.0 (3.82 and 12.80 with the conservative vertical-force model);
get up from the kneel 10.12 N m (5.3 with the offload spring); 2.5 g landing on a diagonal pair 19.0 N m;
leg 2.00 kg; four legs 8.02 kg and 1995 to 2103 USD.

## 2. Loads and method

| Load | Front foot | Rear foot |
|---|---|---|
| Stand on four feet | 65.3 N | 39.7 N |
| Trot, diagonal pair (also the lone front foot in a walk) | 130.6 N | 79.4 N |
| Trot peak (x 1.4) | 182.8 N | 111.1 N |
| 2.5 g landing on four feet | 163 N | 99 N |
| 2.5 g landing on a diagonal pair (design case for structure) | 326 N | 198 N |

Gaits: stride 140, foot clearance 50, hip height 361. Walk 0.25 m/s at duty 0.75. Trot 0.5 m/s at duty 0.5.
Speed check also at 0.8 m/s.

Two load models are reported everywhere:

- **M1, vertical force.** The first-pass convention: constant vertical force over the stance, peak factor applied to the
  stance maximum. It is conservative for the hip, because it puts the peak force at the stride ends.
- **M2, shaped and aimed.** The load peaks at mid stance (trot: 1 + 0.4 cos, same mean). In the walk the middle third of
  the stance carries the swinging partner's share. The force line aims at a point 480 above the ground over the hip (the
  CoM height). Swing inertia is added. The friction needed is 0.14 to 0.15.

Torques come from the numeric Jacobian of each mechanism (virtual work). The script reproduces the first-pass numbers for
the plain 2-link leg (knee 5.45 rms and 15.00 peak, hip 3.82 and 12.80), which checks the method.

Two reserve cases were added (both est.): a 0.25 g push in the trot, and walking up a 10 deg slope.

## 3. Decision 1: leg architecture

| | A: 2-link, belt down the thigh | B: 3-segment pantograph | C: coaxial 5-bar |
|---|---|---|---|
| What it is | Thigh 190, shank 190. Knee actuator at the hip, belt 2 : 1 | Femur 108.3, tibia 155, hock to ground 117.5. Hock slaved to the stifle by two push rods. Belt 2 : 1 on the femur | Two cranks 130, two links 255, two body-fixed actuators, no belt |
| Trot, M2: knee rms / peak | 5.60 / 10.94 N m | 5.51 / 10.74 N m | 4.33 / 8.44 N m on each actuator |
| Trot, M1: knee rms / peak | 5.45 / 15.00 | 5.24 / 13.58 | 4.45 / 13.50 each |
| Trot hip rms / peak, M2 (M1) | 0.88 / 1.41 (3.82 / 12.80) | 0.89 / 1.41 (3.82 / 12.80) | shared, see above |
| Walk, M2: knee rms / peak | 5.30 / 9.57 | 5.22 / 9.32 | 4.08 / 7.49 each |
| Stand, knee | 3.87 N m | 3.80 N m | 2.99 N m on both |
| Get up from hip 140 | 11.53 N m | 10.12 N m | 4.79 N m on both |
| 2.5 g landing on a pair, knee (mid stance / worst) | 19.4 / 26.8 N m | 19.0 / 24.2 N m | 15.0 / 24.1 N m each |
| Lowest hip height | 96 | 138 | 135 |
| Reach of the folded leg at hip 140 | 43 behind to 220 ahead | 87 behind to 124 ahead | 96 both ways, cranks rise 117 above the hip axis |
| Knee belt | 560 long, 1735 N m/rad | 400 long, 3043 N m/rad | none |
| Longest printed part | 276 (over the 240 limit) | 194 | 285 |
| Drive inertia felt at the foot (est.) | 1.48 kg | 1.78 kg | 0.38 kg |
| Mass and cost against A (est.) | 0 | +25 g, +9.5 USD per leg | not costed |
| Pros | Fewest parts. Folds deepest | Horse shape. Short stiff belt. All parts fit the bed. Lower leg has no drive parts. One lock holds three segments | Lowest torque per actuator. No belt. Low inertia |
| Cons | Thigh shell too long for the bed. Not a horse leg. Knee sticks 220 ahead in the kneel | Four more pin joints and two rods. Kneels to 138, not 96 | At direct drive the trot rms is 108 % of a CyberGear's rated 4 N m. Cranks rise above the back in the kneel. No single lock. Not a horse |

**What the third segment buys, honestly.** Nothing in torque. With a 1 : 1 slaved hock the leg is exactly a 2-link whose
thigh is 225.0 and shank 155. The script checks this: the torques of B and of that 2-link agree to 8.3e-09 N m. B's knee
numbers are a few percent lower than A's only because that virtual thigh is longer than the shank.
What B does buy: the horse geometry Forest asked for, a belt 160 shorter and 1.75 times stiffer, every part inside the
256 bed, a folded leg that stays within 124 of the hip line instead of 220, and a lower leg (cannon, pastern, hoof) that
is a cheap replaceable strut. It costs +25 g and +9.5 USD per leg (est.).

**Recommendation: B.**

Geometry of B. The femur length is set by the belt (400 loop, 24T and 48T: centres 108.3). The scan below shows the
torques hardly move with the other lengths, so three practical limits decide: the cannon tube must hold the fetlock
spring (at least about 78), the cannon tube should stand near vertical, and the leg must kneel to about 140.

| Cannon offset delta | Tibia | Cannon tube | Tube tilt at stand | Lowest hip | Trot knee peak | Get up |
|---|---|---|---|---|---|---|
| 0 deg | 155 | 78.6 | 0.6 deg | 123.9 | 10.74 | 10.12 |
| **-10 deg** | **155** | **79.5** | **-4.0 deg** | **137.5** | **10.74** | **10.12** |
| -10 deg | 165 | 69.1 | -4.8 deg | 128.8 | 10.84 | 10.77 |
| -20 deg | 155 | 82.1 | -8.4 deg | 151.8 | 10.74 | 10.12 |
| -30 deg | 155 | 86.7 | -12.4 deg | 166.8 | 10.74 | 10.12 |

Chosen: tibia 155, delta -10 deg. The offset makes the leg a horse-like zigzag at walking height: femur 20.2 deg forward,
stifle angle 137.7 deg, hock angle 147.7 deg, cannon tube 4.0 deg off vertical. Delta 0 kneels to 123.9 but the three
segments then line up as a straight stick when the leg is extended.

Push rods ("peroneus tertius" pair). Two 6 x 4 carbon tubes with M3 ball links, one each side of the tibia, on 32 horns.
They run in front of the tibia. Behind it they would hit the hip housing in the kneel.

| Case | Horn angle to the tibia | Rod pair force (+ compression) |
|---|---|---|
| Locked stand | 14.0 deg | -111 N |
| Stand | 55.0 deg | 52 N |
| Trot peak, mid stance | 55.0 deg | 145 N |
| Trot peak, foot ahead | 47.7 deg | 284 N |
| Trot peak, foot behind | 47.7 deg | -59 N |
| Kneel | 160.1 deg | 434 N |
| 2.5 g landing on a pair, worst | | 507 N |

Buckling load of one rod: 2097 N. The horn angle sweeps 14 to 160 deg, so the rods are weakest at both ends of the
travel. This is the price of using rods instead of a belt or tendon pair.

## 4. Decision 2: sprung fetlock, pastern and hoof

The fetlock must carry 6.4 N m at the trot peak with a rate of 12.2 N m/rad.

| | TPU 95A flexure pastern | Two steel torsion springs on the pin | Dyneema line + coil spring in the cannon (recommended) |
|---|---|---|---|
| Size | 30 wide, 25 long, 15 thick, strain 14 % (est.) | wire 3.2, 3.0 coils each, 25 wide in total | wire 3.2, OD 18.5, 9.5 coils, free length 51, inside the 20 bore |
| Mass | part of the hoof | 32 g at the foot | 40 g, up in the cannon |
| Energy back of the 1.66 J stored | 1.2 J (30 % lost, est.) | not computed | 1.5 J (10 % lost, est.) |
| Pros | No parts | Simple | Catalogue spring. Preload set by a nut. Spring out of the dirt. Unsprung mass 45 g |
| Cons | Creeps under the standing load. Lossy | Custom spring. No preload adjustment. Exposed | Line and plunger to assemble. Line stretch not checked |

**Recommendation: Dyneema line and coil spring.** The line leaves a 20 horn behind the fetlock pin, runs up through the
spring and pulls a plunger down against it. A TPU bump stop takes over at 193 N.

| | Front | Rear |
|---|---|---|
| Line spring rate | 30.5 N/mm | 18.5 N/mm |
| Foot load where it starts to move (preload) | 35 N | 21 N |
| Stand: sink / stored | 1.1 mm / 0.06 J | 1.1 mm / 0.03 J |
| Trot mean: sink / stored | 5.6 mm / 0.52 J | 5.6 mm / 0.31 J |
| Trot peak: sink / stored / line force | 12.8 mm / 1.66 J / 319 N | 12.8 mm / 1.01 J / 194 N |
| Bump stop: load / sink / stored | 193 N / 14.6 mm / 2.01 J | 117 N / 14.6 mm / 1.22 J |
| Stiffness at the foot, first to last | 32.2 to 5.7 N/mm | 19.5 to 3.5 N/mm |
| Spring wire, active coils, free length, mass | 3.2, 9.5, 51, 35 g | 2.6, 6.1, 35, 17 g |
| Spring stress, trot peak / stop | 504 / 554 MPa | 558 / 614 MPa |
| Dyneema (3500 N break, est.) safety at the stop | 10.0 | 16.4 |
| Fetlock pin load at the stop | 545 N | 331 N |

What it does:
- **Impact.** A foot touching down at 0.4 m/s (est.) hits with the drive inertia behind it, 1.78 kg at the foot (est.).
  Rigid hoof: 292 N spike, 17.0 N m on the knee gear. Sprung fetlock: 131 N and 7.6 N m (front), 96 N and 5.6 N m (rear).
  Unsprung mass is 45 g.
- **Peak actuator torque.** It does not change the quasi-static torques. A 2.5 g landing on a pair (326 N) puts the
  fetlock on its stop and still asks 19.0 N m of the knee.
- **Energy.** Four fetlocks driven to their stops hold 6.5 J, a free drop of 31 mm. In a trot they cycle 9.5 W that the
  knee actuators would otherwise absorb and return.
- The spring softens toward the end of its travel (the ground force lever grows as the pastern sinks). The bump stop sits
  just past the trot peak for that reason.

Hoof: PA-CF core with a TPU 95A shoe, 46 x 42 x 16, held by two screws. Contact sensing: use the knee actuator current
first. The knee lever is 58.2 at walking height, so a 0.2 N m torque error (est.) is 3.4 N at the foot. Optional: an
Adafruit AS5600 breakout (product 6357) on the fetlock pin reads load at 6.1 N per degree, 0.54 N per count, but only
above the 35 N preload, and it needs four wires down the leg.

## 5. Decision 3: stay apparatus

Standing power with the octopus on board. CyberGear constants (verified: 0.87 N m/Arms, 0.45 ohm line resistance,
standby 18 mA at 24 V). The same table with RobStride 02 constants gives 6.40 W at walking height and 0 W locked.

| | Hip height | Knee torque front / rear | Knee copper | Total with hip hold and standby |
|---|---|---|---|---|
| No stay, walking height (95 %) | 361 | 3.80 / 2.31 N m | 9.77 W | 15.6 W |
| No stay, stand tall (98 %) | 372.4 | 2.42 / 1.47 N m | 3.98 W | 9.8 W |
| Offload cord only (section 6) | 361 | 0.30 / 0.31 N m | 0.09 W | 5.9 W |
| S1: over-centre stop | 379.8 | 0.42 / 0.25 N m into the stop | 0 W | 5.8 W |
| S2: patella pawl, servo released | 361 | 3.80 / 2.31 N m on the pawl | 0 W | 5.8 W |
| S2 + splay stops ("sawhorse park") | 357 | 3.5 / 2.1 N m on the pawl | 0 W | 0 W, all 12 off |
| Non-backdrivable knee (T8 screw) | any | on the screw | 0 W | rejected: 67 mm/s against 561 mm/s needed in the trot swing |

The remaining 5.8 W is 5.2 W of driver standby for 12 CyberGears and 0.64 W for the hip and abduction hold (est.).
One hour of standing without a stay burns 9.8 Wh of knee copper, 4.4 % of the two packs.

**Recommendation: S1, the over-centre stop, working together with the offload cord.**

- How it works. The robot stands up to full leg length and lets each stifle go 4 deg past straight onto a padded stop.
  The body ends 0.22 mm below full height. The leg's own load then presses the knee onto the stop with 0.42 N m (front).
  An 8 x 3 magnet pair adds 0.35 N m (est.) and the offload cord a further 2.93 N m (front) or 1.64 N m (rear). The knee
  actuators switch off. The two push rods carry the hock, so one stop locks three segments. Rod pair force: 111 N tension.
- Release. The knee motor pulls back through centre: 3.7 N m with the cord, 0.77 N m without. No servo, no extra part.
- In a fall. The lock gives way to the motor at once and to a sideways push on the foot of 24 N (front) or 14 N (rear).
  It cannot jam under load. Stop force 12 N standing, 60 N in a 2.5 g landing.
- What it does not do. With the knees locked the body still stands on four pin-jointed struts. The hips must balance
  80 N m/rad of sway. They do it with a low-gain hold at near zero mean torque. So the stand is near zero motor power, not
  power-off safe. To switch the horse off, lie it down first.
- The over-centre lock cannot be combined with splayed legs: a raked leg puts a bending load on the knee that opens it.
  That is why the fully passive stand needs the pawl.

**Upgrade path, S2.** A spring-loaded hook on the femur drops into a notch on the stifle pulley rim (pawl force 106 N
front, 64 N rear at walking height). One micro servo per leg lifts it (about 20 g and 15 USD each, est.). With the hip
and abduction end stops placed at 20 deg of rake, the horse can stand as a rigid sawhorse with every motor off: hip stop
8.5 N m (front) and 5.2 N m (rear), holding a 0.36 g shove. Leave room for it on the stifle. Build it only if power-off
standing is wanted.

## 6. Decision 4: gravity offload

A parallel spring on the stifle that pushes toward extension. The best constant torque for the front walk and trot
together is 4.0 N m.

| Option | Size for the front leg | Mass / cost | Note |
|---|---|---|---|
| Steel torsion spring | wire 3.7, 25 coils, 95 wide | 208 g | too big |
| Gas spring | 117 N | about 60 g, 12 USD (est.) | flat force, not adjustable |
| Shock cord on a 30 sector (recommended) | 117 N: two strands of 6 mm (front); 67 N: one strand (rear) | 10 g, 1 USD | about 25 % hysteresis (est.), tune on the bench |

Chosen law: 3.5 N m at walking height plus 0.8 N m/rad (front), 2.0 N m plus 0.5 N m/rad (rear).

| Knee torque left to the motor | Front, without / with | Rear, without / with |
|---|---|---|
| Stand | 3.80 / 0.30 N m | 2.31 / 0.31 N m |
| Walk rms | 5.22 / 3.42 N m | 3.27 / 2.23 N m |
| Trot rms | 5.51 / 4.22 N m | 3.41 / 2.64 N m |
| Trot peak | 10.7 / 7.2 N m | 6.6 / 4.6 N m |
| Get up from the kneel | 10.1 / 5.3 N m | 6.1 / 3.3 N m |
| Swing peak, walk (the cost) | 3.6 / 7.0 N m | 3.6 / 5.6 N m |
| Swing peak, trot (the cost) | 1.7 / 5.0 N m | 1.7 / 3.6 N m |
| Horse alone standing, motor holds down | 2.4 N m | 0.6 N m |

Copper loss of all 12 actuators: walk 18.9 to 12.0 W and trot 20.7 to 15.1 W (set R); walk 28.9 to 18.4 W and trot
31.5 to 23.0 W (set G). **Recommendation: fit the shock cord.** It is the cheapest part on the leg and it also holds the
stay. No spring on the hip (its torque averages zero) and none on the abduction joint (the axis placement already makes
its standing torque 0).

## 7. Decision 5: actuators and transmission

Verified actuators:

| Part | Rated / peak | Mass | Size | Supply | Rated speed | Price |
|---|---|---|---|---|---|---|
| Xiaomi CyberGear | 4.0 / 12.0 N m | 317 g | dia 80.5 x 36.5 | 16 to 28 V | 240 rpm | 110 to 180 USD, end of life at one reseller |
| RobStride 02 | 6.0 / 17.0 N m | 405 g | 78.5 x 78.5 x 45.5 | 24 to 60 V | 360 rpm at 48 V | 136 to 145 USD |
| CubeMars AK70-10 | 8.3 / 24.8 N m | 521 g | dia 89 x 50.2 | 24 to 48 V | 148 rpm at 24 V | 399 to 549 USD |
| RobStride 00 (not used) | 5 / 14 N m | 310 g | 57 x 57 x 51 | 24 to 60 V | 260 rpm at 48 V | 125 USD |
| SteadyWin GIM8108-8 (not used) | 7.5 / 22 N m | 396 g | dia 92 x 55 with driver | 12 to 56 V | not verified at 24 V | 114 to 214 USD |

CyberGear: 0.87 N m/Arms, 0.45 ohm, 14.3 W of copper at rated torque. RobStride 02: 1.22 N m/Arms, 0.58 ohm, 21.0 W.

Bus voltage decides the family. Two 6S packs in parallel give 19.8 to 25.2 V: the CyberGear fits, the RobStride does
not. In series they give 39.6 to 50.4 V: RobStride and AK70-10 fit, the CyberGear does not.

Three sets, all with the 2 : 1 knee belt and direct hip and abduction drives. Margins are for the worst joint and leg.
Brief cases: stand, walk, trot, get up, 2.5 g landing. Reserve cases: 0.25 g push, 10 deg slope.

| | R: 12 x RobStride 02, 12S | G: 12 x CyberGear, 6S | GK: CyberGear + AK70-10 front hips, 6S |
|---|---|---|---|
| Brief cases, worst rms / peak margin | x1.57 / x1.33 | x1.05 / x0.94 | x1.38 / x1.20 |
| Same at the mass estimated here | x1.40 / x1.18 | x0.97 / x0.87 | x1.26 / x1.10 |
| With the reserve cases | x1.05 / x1.02 | x0.70 / x0.72 | x1.13 / x0.94 |
| Same at the mass estimated here | x0.93 / x0.91 | x0.65 / x0.67 | x1.04 / x0.86 |
| Knee speed margin: walk / trot / 0.8 m/s | x1.42 / x2.03 / x1.27 | x0.94 / x1.35 / x0.84 | as G |
| Leg mass front / rear | 2.00 / 2.00 kg | 1.74 / 1.74 kg | 1.94 / 1.74 kg |
| Four legs | 8.02 kg | 6.96 kg | 7.37 kg |
| Horse / centaur (est.) | 11.2 / 24.0 kg | 10.2 / 23.0 kg | 10.6 / 23.4 kg |
| Actuators | 1632 to 1740 USD | 1320 to 2160 USD | 1898 to 2898 USD |
| Four legs complete | 1995 to 2103 USD | 1683 to 2523 USD | 2261 to 3261 USD |

Front-leg margins of set R, joint torque rms / peak in N m (margin on rated, margin on peak):

| Case | Hip pitch (6.0 / 17.0) | Knee (11.4 / 32.3 through the belt) | Abduction (6.0 / 17.0) |
|---|---|---|---|
| Stand | 0 | 3.80 (x3.00) | 0 |
| Walk, M2 | 0.91 / 2.35 (x6.57, x7.24) | 5.22 / 9.32 (x2.18, x3.47) | 1.76 / 3.06 (x3.41, x5.56) |
| Walk, M1 | 3.31 / 10.97 (x1.81, x1.55) | 4.54 / 11.64 (x2.51, x2.77) | 2.21 / 3.06 |
| Trot, M2 | 0.89 / 1.41 (x6.76, x12.01) | 5.51 / 10.74 (x2.07, x3.01) | 1.87 / 3.56 (x3.21, x4.77) |
| Trot, M1 | 3.82 / 12.80 (x1.57, x1.33) | 5.24 / 13.58 (x2.18, x2.38) | 1.80 / 3.56 |
| Get up | 0 | 10.12 peak (x3.19) | 0 |
| Landing 2.5 g, four feet | 0 | 9.50 (x3.40) | 3.18 (x5.34) |
| Landing 2.5 g, pair | 0 | 19.00 (x1.70) | 6.37 (x2.67) |
| Trot + 0.25 g push (est.) | 16.65 peak (x1.02) | 4.25 | 12.73 for a side shove (x1.34) |
| Walk up 10 deg (est.) | 5.74 / 10.58 (x1.05, x1.61) | 3.05 / 5.49 | 0 |

Rear loads are 79.4 N against 130.6 N in the trot, so the rear legs never set a margin (rear trot M1: hip x2.58 and x2.19, knee x3.58 and x3.91).

Set G on the same front-leg cases: trot M1 hip x1.05 rms and x0.94 peak; knee x1.45 and x1.68; landing on a pair knee
x1.20; push: hip x0.72 and abduction x0.94; slope: hip rms x0.70.

**Recommendation: set R**, if the horse bus can be 12S. It is the only set that clears every brief case, it is in stock
at one price, and it does not depend on a part marked end of life. If the bus must stay 6S: set GK.

**The hip-pitch joint is the weak joint in every set.** It idles in a steady trot (0.89 N m rms) but a push or a slope
goes straight into it: x1.02 for a 0.25 g push with set R, x0.91 at the heavier mass. A hip reduction does not fit the
coaxial pod. The fix, if needed, is an AK70-10 on the front hips (it runs on 12S too).

Knee speed. Trot at 0.5 m/s needs 493 deg/s at the stifle, 164 rpm at the actuator. The walk at 0.25 m/s has a shorter
swing (0.187 s) and needs 706 deg/s, 235 rpm. Set R: 333 rpm rated at the pack voltage (est., scaled with voltage).
Set G: 222 rpm, so the walk swing sits at x0.94 of the rated speed, on low torque.

Electrical load for the overload monitor (front leg, trot M2, Arms rms / peak and copper): set R hip 0.7 / 1.2 A, 0.5 W;
knee 2.4 / 4.6 A, 4.9 W; abduction 1.5 / 2.9 A, 2.0 W. Set G hip 1.0 / 1.6 A, 0.7 W; knee 3.3 / 6.5 A, 7.5 W; abduction
2.2 / 4.1 A, 3.1 W. CyberGear limits (manual): 6.5 A rated and 23 A peak phase current, 28 s at 12 N m, 700 s at 6 N m, 1800 s at 5 N m.

### Knee belt

5M pitch, 15 wide, 80 teeth (400). Pulleys 24T (pitch dia 38.2) on the actuator and 48T (76.4) on the stifle, centres
108.3. Wrap on the small pulley 160 deg, 10.6 teeth in mesh. Belt named: Gates PowerGrip GT 5MGT-400-15 or equal.
Ratings: Gates recommended working tension for neoprene and fibreglass 5M GT, 420 N at 15 wide and 700 N at 25 wide
(5M HTD: 268 N). Tensile rating of a 15 wide 5M belt: 4786 N. A PU and steel-cord HTD 5M belt allows 588 N on the teeth
in mesh and 1500 N in the cords.

| Case | Knee torque | Belt tension | Against the 420 N working tension | To the tensile rating |
|---|---|---|---|---|
| Stand | 3.8 N m | 99 N | x4.22 | x48.1 |
| Trot rms | | 144 N | x2.9 | |
| Walk M2 peak | 9.3 N m | 244 N | x1.72 | x19.6 |
| Trot M2 peak | 10.7 N m | 281 N | x1.49 | x17.0 |
| Trot M1 peak | 13.6 N m | 356 N | x1.18 | x13.5 |
| Get up | 10.1 N m | 265 N | x1.59 | x18.1 |
| Landing 2.5 g, pair | 19.0 N m | 497 N | x0.84 | x9.6 |
| CyberGear stall | 22.8 N m | 597 N | x0.70 | x8.0 |
| RobStride 02 stall | 32.3 N m | 846 N | x0.50 | x5.7 |

The belt is the deliberate weak link. Limit the knee to 16.0 N m in normal running (the 15 wide working tension) and to
about 22 N m for rare peaks in firmware. A 25 wide belt raises the limit to 26.7 N m and adds 10 to the pod width per side.

Ratio. 36 : 24 gives a 57 stifle pulley but 375 N at the trot peak (x1.12). 48 : 24 gives 76 and 281 N (x1.49).
60 : 24 gives 95 and 225 N (x1.87) but a 95 pulley on the stifle. 2 : 1 is the choice. The tension is set by the big
pulley's radius, so a smaller ratio does not save the belt.

Tension is set by sliding the two stifle blocks 3 on the femur (no idler, no reverse bending). Pulleys are printed in
PA-CF or carbon resin; tooth shear 0.7 MPa at the trot peak. Knee drive stiffness 3043 N m/rad.

### Bearings (per bearing, against the static rating C0)

| Bearing | Trot peak | 2.5 g landing on a pair |
|---|---|---|
| Stifle, 2 x 6805-2RS (25 x 37 x 7, C0 2940 N) | 304 N, x9.7 | 543 N, x5.4 |
| Hock, 2 x 6800-2RS (10 x 19 x 5, C0 985 N) | 233 N, x4.2 | 417 N, x2.4 |
| Hip stub axle, 6802-2RS (15 x 24 x 5, C0 1260 N) | 91 N, x13.8 | 163 N, x7.7 |
| Abduction hub, 6810-2RS (50 x 65 x 7, C0 5800 N) | 212 N, x27.4 | 378 N, x15.3 |
| Abduction journal, 6802-2RS | 196 N, x6.4 | 349 N, x3.6 |

Shafts: stifle on a 25 printed boss clamped by an M5 through bolt; hock on a 10 shoulder bolt (M8); fetlock on a 6
shoulder bolt (M5) in two flanged bushings; rods on M3 ball links.

## 8. Decision 6: abduction joint and hip module

Layout (sheet 2). Leg-local, hind left leg, origin on the hip axis:

- Hip-pitch actuator inboard of the femur housing, bolted to the cradle's inboard cheek. Knee actuator outboard, bolted
  to the femur and turning with it; its 24T pulley sits inside the femur housing. Coaxial sandwich.
- A printed stirrup wraps the knee actuator and ends in a stub axle that runs in a 6802 in the cradle's outboard cheek.
  The femur is then held at both ends. The hip actuator's own bearing sees 163 N radial in the worst landing instead of
  326 N and 13.1 N m. The actuator makers do not publish a bearing rating, so the design does not lean on it.
- The cradle is a bridge over the top of the stack. It turns on the abduction axis, which lies along x at y 170 and
  z 390: over the foot, and 29 above the hip axis so that its journal clears the folded femur by 42.
- Abduction actuator on that axis, ahead of the front hips and behind the hind hips. It drives the cradle's hub through
  three pins in TPU bushes. The hub runs in a 6810 on a body outrigger, so the actuator carries torque only. A 6802
  journal on a second outrigger carries the other end.
- Standing abduction torque: 0, because the foot is under the axis. A 15 offset, as in the first pass, would cost 2.3 W
  standing (CyberGear).

| | Set R | Set G |
|---|---|---|
| Leg plane at the hip | y 160 | y 150 |
| Leg leans out to put the foot at y 170 | 1.47 deg | 2.94 deg |
| Pod, inboard to outboard face | y 89.5 to 235.5 | y 88.5 to 216.5 |
| Width over both pods | 471 (445 without the stub cheek) | 433 (407) |
| Length over the abduction actuators | 647 | 629 |
| Top of the abduction actuator | z 430 | z 430 |
| Inward abduction before the cheek meets the body side | 10.0 deg | 9.1 deg |
| Clashes between the 11 solids of the pod | 0 | 0 |

Joint travel: femur 5.1 to 39.8 deg in the gaits, 48.0 deg in the kneel, 3.6 deg locked; hip stops at -1 and 58 deg.
Stifle angle between femur and tibia: 1.2 deg locked to 147.3 deg in the kneel.

## 9. Decision 7: front versus hind legs

- **Same module, mirrored fore and aft.** On a front leg the upper joint (elbow) points back and the middle joint
  (carpus) points forward. On a hind leg the stifle points forward and the hock back. This is the horse arrangement, and
  it comes from turning one module end for end. Left and right are mirror prints.
- Front legs carry 62 %. They get the stiffer fetlock spring (30.5 against 18.5 N/mm) and two strands of shock cord
  instead of one. All margins are set by the front legs.
- With set GK the front hips also get the bigger actuator. With set R all twelve are the same.

Kneel with the octopus on the neck (sheet 4):

| | Walking height | Kneel |
|---|---|---|
| Hip | 361 | 140 |
| Belly / octopus plate underside above the ground | 310 / 534 | 89 / 313 |
| Stifle angle / hock angle | 137.7 / 147.7 deg | 32.7 / 42.7 deg |
| Front elbow to hind stifle, clear | 279 | 193 |
| Front carpus reaches ahead of the front hip line | 36 | 87 |
| Lowest leg part off the ground | 83 | 25 |

The leg can fold to a hip height of 138. The limit is the tibia tube meeting the hip housing at a stifle angle of 31.8
deg. Nothing on the leg rises above the pod in any pose, and the pod top is 104 below the octopus plate. One conflict:
the inboard rear corner of each front pod bridge is 104 from the neck axis, inside the collar radius of 118, and 4 above
the collar base. Chamfer that corner 18, or raise the collar base.

The kneel does not put the belly on the ground: it stays 89 up. To lie down and switch off, the body needs a keel or
skids about that tall, or the legs must tuck. That is for the body subsystem.

## 10. Decision 8: structure and print layout

Stress at the trot peak and in the 2.5 g landing on a pair:

| Part | Load (trot / landing) | Stress (trot / landing) | Allowed | Safety |
|---|---|---|---|---|
| Tibia tube 22 x 20 carbon, bending at the head | 13.6 / 24.2 N m | 41.0 / 73.2 MPa | 300 (est.) | x7.3 / x4.1 |
| Tibia tube in its 25 deep printed socket | 13.6 / 24.2 N m | 5.9 / 10.6 MPa | 60 | x10.1 / x5.7 |
| Femur box 30 x 40 x 3, printed PA-CF | 13.6 / 24.2 N m | 3.3 / 6.0 MPa | 80 | x24.0 / x13.4 |
| Cannon tube 22 x 20, bending at the hock | 6.7 / 12.0 N m | 20.3 / 36.2 MPa | 300 (est.) | x14.8 / x8.3 |
| Push rod 6 x 4 carbon, one of two | 217 / 254 N | 13.8 / 16.1 MPa | 300 (est.) | x21.7 / x18.6, buckling 2097 N |
| Rod horn 12 x 20 printed, root | 13.9 / 16.2 N m | 17.4 / 20.3 MPa | 80 | x4.6 / x3.9 |
| Hock pin, 10 shoulder bolt | 467 / 834 N | 3.0 / 5.3 MPa | 200 | x67 / x38 |
| Hock lug on the bearings | 467 / 834 N | 2.5 / 4.4 MPa | 60 | x24.4 / x13.7 |
| Fetlock pin in two 6 x 6 bushings | 545 / 678 N | 7.6 / 9.4 MPa | 60 | x7.9 / x6.4 |
| Pastern 10 x 16 printed | 6.4 / 11.9 N m | 15.0 / 27.9 MPa | 80 | x5.3 / x2.9 |
| Printed 24T pulley teeth | 356 / 635 N | 0.7 / 1.3 MPa | 40 | x54 / x30 |
| Stay stop face 8 x 12 | 12 / 60 N | 0.1 / 0.6 MPa | 60 | x482 / x96 |

Link sections: carbon tube with printed PA-CF lugs for the tibia and cannon (stiff, light, and the cannon tube houses the
spring); a printed PA-CF shell for the femur, because it must enclose the belt.

Print layout, one leg (bed 256 x 256; the largest part is 195 long):

| Part | Material | Qty | Mass each | Bounding box | Orientation |
|---|---|---|---|---|---|
| Cradle bridge with rear web and hub | PA-CF | 1 | 95 g | 150 x 160 x 62 | web on the bed |
| Cradle cheek, inboard | PA-CF | 1 | 30 g | 100 x 100 x 8 | flat |
| Cradle cheek, outboard (6802 seat) | PA-CF | 1 | 16 g | 70 x 70 x 11 | flat |
| Femur shell half | PA-CF | 2 | 50 g | 195 x 88 x 15 | split face down |
| Stirrup with stub axle | PA-CF | 1 | 30 g | 100 x 100 x 57 | open side up |
| Drive pulley 24T | PA-CF or carbon resin | 1 | 14 g | 42 x 42 x 20 | axis vertical |
| Tibia head: 48T pulley, bearing seats, socket | PA-CF | 1 | 62 g | 92 x 110 x 34 | pulley axis vertical |
| Stifle block | PA-CF | 2 | 12 g | 50 x 44 x 12 | flat |
| Tibia hock fork | PA-CF | 1 | 16 g | 48 x 34 x 40 | fork up |
| Cannon head with rod horn | PA-CF | 1 | 18 g | 62 x 46 x 30 | side down |
| Fetlock lug | PA-CF | 1 | 11 g | 36 x 28 x 30 | side down |
| Pastern with sesamoid horn | PA-CF | 1 | 12 g | 64 x 30 x 22 | side down |
| Hoof core | PA-CF | 1 | 8 g | 40 x 36 x 20 | sole down |
| Hoof shoe, bump stop, stop pads | TPU 95A | 1 | 17 g | 46 x 42 x 16 | sole down |

Layers lie in the leg plane for the femur halves, the pastern and the horn, so bending stays in-plane.
Printed mass per leg 453 g; four legs 1.81 kg of PA-CF and TPU.

Bought parts, one leg:

| Part | Qty | Mass each |
|---|---|---|
| RobStride 02 (or CyberGear) | 3 | 405 g (317 g) |
| Belt 5M, 15 wide, 400 long, Gates PowerGrip GT 5MGT-400-15 or equal | 1 | 28 g |
| Carbon tube 22 x 20: 125 (tibia) and 75 (cannon) | 1 + 1 | 13.2 g, 7.9 g |
| Carbon tube 6 x 4, 135, with two M3 ball links (push rod) | 2 | 7.4 g |
| Bearing 6805-2RS | 2 | 21 g |
| Bearing 6800-2RS | 2 | 5.5 g |
| Bearing 6802-2RS | 2 | 7 g |
| Bearing 6810-2RS | 1 | 52 g |
| Shoulder bolt 10 x 40, M8, ISO 7379 (hock) | 1 | 28 g |
| Shoulder bolt 6 x 25, M5, with two flanged bushings 6 x 8 x 6 (igus GFM-0608-06 or bronze) | 1 | 8 g |
| M5 x 45 through bolt and nut (stifle) | 1 | 10 g |
| Fetlock spring, music wire 3.2 (front) or 2.6 (rear), OD 18.5, with plunger | 1 | 39 g front |
| Dyneema SK78 line 2 mm, 0.3 m | 1 | 1 g |
| Shock cord 6 mm, 0.6 m | 1 | 10 g |
| Magnet 8 x 3 N42 | 2 | 1.1 g |
| Heat-set inserts M3 and M4, bolts, dowels | about 40 | 55 g |

Per leg (set R): structure and hardware 789 g, actuators 1215 g, leg 2004 g. From the tibia head down 180 g. Unsprung
45 g. Parts without actuators 91 USD (est., PA-CF at 60 USD/kg). Leg 499 to 526 USD.

## 11. Interfaces and requests to the other subsystems

- **Mass.** The legs come out heavier than the first pass: horse 11.24 kg with set R (+2.66 kg on 8.58 kg), 10.18 kg
  with set G (+1.60 kg). Centaur 24.0 or 23.0 kg. All loads grow by 12 % or 7 %. The margins above include a row at that mass.
- **Bus voltage (power, integration).** Set R needs the horse's two packs in series, 39.6 to 50.4 V. If the horse must
  stay on 6S, use set GK.
- **Body.** Two outriggers per leg out to y 170 at z 390: one for the abduction actuator, 81 from the hip line toward
  the body end, and one for the journal, 62 toward the belly. Pods occupy y 89.5 to 235.5 and z 317 to 430; front pods
  x -66 to 104, hind pods x -544 to -374. They overhang the body front by 44. Shoulder width 471.
- **Neck.** Front pod bridge corner against the collar: chamfer 18 or raise the collar base by 4.
- **Body, for lying down.** Belly at 89 in the kneel: a keel or skids are needed to rest on.
- **Octopus arms (integration).** Arms that hang low must clear the pods, which reach y 235.5 and z 430.

## 12. Open items, ranked

1. Bus voltage and actuator family (set R on 12S, or set GK on 6S). Everything else follows.
2. Hip-pitch reserve. x1.02 for a 0.25 g push even with set R; under 1 at the heavier mass. Decide whether the front hips
   get an AK70-10.
3. Centaur mass. 23 to 24 kg instead of 21.4 kg. Recheck the tip angles and the walking energy with it.
4. RobStride 02 unknowns: overload time at 17 N m, standby current, body shape and bolt pattern, speed at 44 V, output
   bearing rating. Buy one and measure before buying twelve.
5. Pod width 471. If the output bearing rating is confirmed, drop the stub cheek: 445.
6. Push-rod horn angle reaches 14 deg (locked) and 160 deg (kneel). Check pin play and rod-end travel in CAD; a tendon
   pair on sectors is the fallback.
7. Fetlock spring softens near the end of its travel. Check on the bench that the stop takes over cleanly; consider a
   cam-shaped sesamoid horn.
8. Shock cord stiffness, hysteresis and ageing. Bench test, then fix the strand count.
9. Stay stop: test how easily a bump opens it, with and without the cord. Decide on the pawl.
10. Walk swing time is 0.187 s at duty 0.75. A longer swing (lower duty) would cut the knee speed.

## 13. What is estimated, what is not checked

Estimated:
- All masses and costs of printed parts, and the total leg mass.
- Rotor inertia of both actuator types, so the 1.78 kg at the foot and both impact spikes. Touchdown speed 0.4 m/s.
- Peak factors 1.4 and 1.2, the 2.5 g landing factor, the 5 % side force, the 0.25 g push and the 10 deg slope case.
- The shaped load profile and its aim point (M2).
- RobStride 02 standby power, its speed at 44 V, and the meaning of its 0.58 ohm (taken as line to line).
- Carbon tube strength 300 MPa, Dyneema break 3500 N, spring wire limits, TPU modulus, shock-cord force and loss.
- The magnet's 0.35 N m and the 0.3 N m hip hold used for the standing power.

Not checked:
- Dynamics of any kind: no simulation, no controller, no foot slip, no turning gaits.
- The effect of fetlock sink on the foot path (the kinematics use the pastern at its trot angle).
- Out-of-plane loads on the leg: side force bending of the femur and tibia, torsion in the cradle, the stirrup's stiffness.
- Abduction torque in turns or on side slopes beyond the 5 % side force.
- Actuator output bearing ratings and mounting patterns (not published where I looked).
- Thermal limits of the RobStride 02. Belt life. Creep of printed PA-CF under the stay's static load.
- Clearance between the legs and the octopus arms. Cable routing through the hip and stifle.
- Collision is checked only as bounding boxes for the pod and as side-view geometry for the leg.

Sources for the verified parts: Xiaomi CyberGear user manual (aifitlab wiki); RobStride 02 and RobStride 00 listings
(aifitlab.com); SteadyWin GIM8108-8 listing (openelab.com); Gates belt tensile properties table (MIT fab reference copy);
AutomationDirect 5M belt data sheet; Elatech HTD 5M data sheet; Nachi deep-groove bearing catalogue pages 77 and 78; NSK
6805 data page; Adafruit AS5600 breakout (product 6357).
