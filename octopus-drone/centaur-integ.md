# INTEG: the octopus side of the centaur

How Cephalo-1 gets on and off the horse (Equo-1), what its arms do as the centaur's arms, and the behaviours of the pair.
Every number below is printed by `integ_study.py` (48 s run). Sheets: `integ_1_mount.png`, `integ_2_arms.png`, `integ_3_behaviours.png`.

## Read this first: the arm model is a stand-in

This session had no Projects tool, so `claude/code/cephalo4.py` and the hand, dock and tripod notes could not be read.
The arm is the stand-in from the task: 8 joints at 56 mm pitch from the plate rim (r 125, 20 above the plate underside), joint 0 yaws +-60 deg, joints 1 to 7 pitch +-100 deg, a hand or pod adds 100 mm, arm 0.75 kg spread evenly plus 190 g at the tip, STS3250 at joints 0 and 1 (1.63 N m rated, 4.90 stall), STS3215 beyond (0.98 rated, 2.94 stall).
Used here: arm 448 mm + hand 100 mm = 548 mm to the fingertip, arm with pod 0.94 kg, octopus core 5.29 kg with its CoM 80 mm above the plate underside (est.).
**Everything marked (S) rests on the stand-in** and must be re-run with the real kinematics, masses and joint limits.

Interface assumptions (others: please confirm or correct):
- Two adjacent arms carry hand3 and sit either side of the horse's forward axis (arms at +-22.5 deg). Names: L1/R1 front pair, L2/R2 at +-67.5 deg, L3/R3 at +-112.5 deg, L4/R4 at +-157.5 deg.
- Neck option B: plate underside at z 534, collar r 118. A neck pitch joint, if there is one, pivots at the body top under the collar (z 410).
- A breast bar (hand hold) sits across the chest at x 90, z 370, 30 mm ahead of the body front.
- Horse poses: stand (hips 361), bow (front hips 200), level crouch (all hips 200), lie (belly on the ground, hips 51).
- Horse parts for collision: body box, collar, hip clusters dia 80 from the body side to y 185, a leg sweep box per leg (est.).

## 1. Arm roles in centaur mode

### Reach of the hands (S)

| Arm, horse pose | Lowest hand point above ground, mm | Reaches the ground | Ground area both hands can pick from, cm2 | Pick zone x, mm | Reach at chest height x, mm |
|---|---|---|---|---|---|
| L1 stand | 64 | no | 0 | - | 544 |
| L1 stand, neck 15 deg | 14 | yes | 360 | 14 to 223 | 582 |
| L1 stand, neck 30 deg | 14 | yes | 1568 | -123 to 359 | 602 |
| L1 bow | 14 | yes | 3200 | -89 to 492 | 611 |
| L1 bow, neck 30 deg | 14 | yes | 3152 | -230 to 571 | 589 |
| L2 stand | 71 | no | 0 | - | 461 |
| L2 bow | 14 | yes | 2856 | -265 to 385 | 545 |

x is measured forward from the front hip line; the chest front is at x 60. "Pick" means fingertip within 35 mm of the ground with the hand axis within 60 deg of straight down. 14 mm is the clearance floor of the model, so it means "touches".
Side reach: L1 to y 588, L2 to y 661. Highest hand point 1045 mm.
Standing with an upright neck, the hands stop 64 mm short of the ground. A 15 deg neck pitch just reaches it. A 30 deg neck pitch or a bow makes the ground a working surface. Adding neck pitch to the bow adds nothing.

### Servo loads (S)

An arm held straight out and level, empty: joint 1 carries 2.09 N m (128 % of rated, 43 % of stall), joint 2 carries 1.65 N m (168 % of rated, 56 % of stall). With 0.5 kg in the hand joint 2 is at 129 % of stall. So the arms cannot work as cantilevers. They work close in and low, hanging from the shoulder.

Payload one arm holds at chest height (z 450), pointing straight ahead:

| Payload, kg | Reach inside rated torque, x mm | Reach inside stall torque, x mm |
|---|---|---|
| 0 | 442 | 548 |
| 0.25 | 305 | 548 |
| 0.5 | 249 | 476 |
| 1.0 | 153 | 347 |
| 1.5 | 108 | 285 |
| 2.0 | none | 242 |

Task poses (best shape found by local search, collision-free against the horse):

| Task | Horse pose | Arm | Payload, kg | Worst joint | % of rated | % of stall | Gap to horse, mm |
|---|---|---|---|---|---|---|---|
| Hold at the chest (x 220, z 450) | stand | L1 | 0 / 0.5 / 1.0 | j1, j1, j2 | 52 / 107 / 160 | 17 / 36 / 53 | 4 to 25 |
| Reach forward (x 400, z 450) | stand | L1 | 0 / 0.5 / 1.0 | j2 | 104 / 249 / 393 | 35 / 83 / 131 | 55 to 61 |
| High reach (x 250, z 750) | stand | L1 | 0 / 0.5 / 1.0 | j1, j2, j2 | 40 / 121 / 201 | 13 / 40 / 67 | 45 to 53 |
| Lowest front reach (z 74) | stand | L1 | 0 / 0.5 / 1.0 | j1, j2, j2 | 24 / 57 / 95 | 8 / 19 / 32 | 4 |
| Ground pick | stand, neck 30 deg | L1 | 0 / 0.5 / 1.0 | j5, j1, j1 | 16 / 42 / 53 | 5 / 14 / 18 | 10 |
| Ground pick | bow | L1 | 0 / 0.5 / 1.0 | j1 | 44 / 76 / 116 | 15 / 25 / 39 | 4 to 10 |
| Helper hand at the chest | stand | L2 | 0 / 0.5 | j2 | 87 / 180 | 29 / 60 | 34 to 38 |
| Side reach (y 500, z 350) | stand | L2 | 0 / 0.5 | j2 | 72 / 209 | 24 / 70 | 49 |

Picking 1 kg off the ground with a pitched neck is light work (53 % of rated). Holding 1 kg out at x 400 is not possible (131 % of stall).

### What the other six arms do

| Posture | What it is | CoM height, mm | Tips sideways at, deg | Worst arm hold, % of rated | Props ready | Nearest disc edge to the horse, mm | Top of the robot, mm |
|---|---|---|---|---|---|---|---|
| A crown | six in the flight tulip | 505 | 18.6 | 95 | 6 | 439 | 931 |
| B guard | six held steep, discs level | 523 | 18.0 | 72 | 6 | 494 | 1024 |
| C pack | L4/R4 lie along the back with the tip hanging behind the croup, L3/R3 hang down the flank and tuck under the belly, L2/R2 stay up as "ears" | 459 | 20.3 | 72 | 2 | 494 | 1024 |
| Wrap as ties | L3/R3 hug the girth (same shape as in C) | 459 | 20.3 | - | 2 | - | - |
| Outriggers | side arms to the ground | - | - | - | - | - | - |

- Hold torque per arm: tulip 95 % of rated, steep guard 41 %, working arm at rest (hand at x 200, y 100, z 320) 72 %, tucked flank arm 36 %. The tail arm needs 113 % if nothing supports it, so it must lie in a cradle with its servos relaxed.
- Pack lowers the CoM by 64 mm against guard and adds 2.3 deg of tip angle. Smallest arm gap to the horse in pack: 17 mm. The two tucked tips pass 101 mm apart under the belly.
- The arms are planar (one yaw at the root), so they cannot wrap the neck. A girth hug holds 6.3 N per arm at rated torque (18.8 N at stall). One latch pin holds 980 N (est.). Ties are pointless.
- Outriggers: standing, the side arms stop 71 mm above the ground. With the horse crouched one arm presses 7.7 N at rated torque; two give 4.3 N m against the 35.7 N m that tips the centaur. Pointless.
- In the take-off tulip (all eight) the discs sit 931 mm above the ground, 431 mm from the horse.
- The octopus's own CoM sits 131 mm above the plate in guard and 25 mm in pack. The brief's 60 mm lies between.

**Recommendation.** Two working arms (L1/R1, the hands). L2/R2 are helper arms and "ears". Two postures for the rest, switched by the brain: **pack** for travel (low CoM, servos relaxed, props locked out) and **guard** when thrust is wanted (leap, rear-up, rough ground, crowds). A neck pitch of 30 deg is worth having: it turns the ground into a working surface without a bow.

## 2. Mount and dismount

Geometry: the plate must first pass the collar top by 54 mm (hub 34 + 20 clearance), then come down.

| Horse pose | Collar top, mm | Plate must reach, mm |
|---|---|---|
| Stand | 534 | 588 |
| Level crouch (hips 200) | 373 | 427 |
| Lie (belly down) | 224 | 278 |

The octopus alone on eight feet on a 280 mm circle can hold its plate up to 462 mm (geometric limit), at 45 to 73 % of rated torque from 250 to 460 mm (S).

| | (a) Horse lies down, octopus walks on | (b) Fly in and land | (c) Fly in, two hands first, pull down | (d) Octopus stands tall, horse creeps under |
|---|---|---|---|---|
| Geometry | plate 278 needed, 462 possible | discs 931 up, 431 from the horse | hands reach the breast bar from 200 mm above the seat down to seated | plate 427 needed, 462 possible |
| Arm loads (S) | 77 to 119 % of rated on eight feet; 119 to 196 % of rated (65 % of stall) on six feet while the hands hold the bar | none | arm hold 32 to 58 % of rated; each hand pulls 2.0 to 3.4 N sideways and 4.8 to 11.3 N down inside rated | 55 to 192 % of rated (64 % of stall) on eight feet |
| Alignment | walking pace, camera on the back tag, then hands | station error 1 mm calm, 14 mm in turbulence, against a 7.6 mm cone capture | hands set the error: 4.4 mm (est.); a 5 m/s gust pushes 1.2 N (est.), two hands hold 4 to 7 N | horse must place its neck within the capture while crouched |
| Time | 30 s | as (c) less the hand steps | 21 s | not timed |
| Energy | small | hover 2538 W | 7.1 Wh | small |
| What can go wrong | a foot lands on a folded leg; arm servos warm on six feet | misses the capture in wind; eight props near the horse; wash | a hand misses the bar; drift while holding | legs and arms cross in a tight space; 35 mm of height margin |
| Abort | stop, stand still | climb away, T/W 1.69 | let go, climb away | horse backs out |

Flying in, the wash of the rear pair (L4/R4) lands half on the croup and rear hips: 15.8 N of download in hover (upper bound, est.). Ground effect is nil at this disc height (x1.0007 over ground, x1.0021 over the back).

**Recommendation.** Default: **(a) with the hand hold of (c)**. No prop turns near the horse and every step can stop. Second, for the scout's return in calm air: **(c)**. Plain (b) only if the neck gets a 20 mm funnel. (d) is the tightest and gains nothing over (a).

### Ground mount (recommended), 30 s

| # | Step | Seconds | Ends when |
|---|---|---|---|
| 1 | Horse lies down, legs folded | 3 | belly switches closed, knee currents near zero |
| 2 | Octopus walks astride the chest (450 mm) | 9 | back tag centred within 10 mm (belly camera) |
| 3 | Two hands take the breast bar | 2 | finger currents rise, both hands closed |
| 4 | Body lowers 54 mm onto the collar | 3 | three collar seat switches closed |
| 5 | Bars slide down 194 mm | 7.8 | elevator at full stroke, four latch pins clicked |
| 6 | Pull test, link check, arms to pack | 2 | collar CAN heartbeat, both IMUs agree |
| 7 | Horse stands up | 3 | hip height 361, roll and pitch under 2 deg |

The horse gets up with the octopus on board: front knee 12.2 N m, 161 % of rated and 54 % of peak, allowed for 496 s on the CyberGear overload table. Alone it needs 3.4 N m.

### Air mount (fast option), 21 s

| # | Step | Seconds | Ends when |
|---|---|---|---|
| 1 | Horse stands square and holds still | 1 | horse IMU quiet, link by radio |
| 2 | Octopus flies in, hovers 200 mm above the seat | 5 | back tag centred within 20 mm |
| 3 | Descends to 100 mm, two hands take the breast bar | 3 | both hands closed, arm loads steady |
| 4 | Arms pull in while thrust eases; plate onto the collar | 2 | three seat switches closed |
| 5 | Props stop; bars slide down 194 mm | 7.8 | four latch pins clicked |
| 6 | Pull test, link check, arms to pack | 2 | collar CAN heartbeat, both IMUs agree |

### Dismount

Default: the ground mount run backwards. Fast: take-off from the horse's back on the eight arm props, 14 s:

| # | Step | Seconds | Ends when |
|---|---|---|---|
| 1 | Horse stands square, legs stiff; all eight arms to the tulip | 1.5 | arm angles in the tulip set, discs clear |
| 2 | Two hands back on the breast bar; props to idle | 1.5 | eight ESC rpm reports |
| 3 | Release ring pulls the four pins | 0.3 | four pin-out switches |
| 4 | Bars slide up 194 mm | 7.8 | elevator at stow, bar-stowed switch |
| 5 | Thrust ramps to 90 % of weight | 1 | horse knee currents fall by the octopus's share |
| 6 | Lift 54 mm, hands guide, then let go | 0.5 | seat switches open, hub clear of the collar |
| 7 | Climb away | 1 | 300 mm above the horse |

Lift-off clears the collar in 0.23 s at 2.0 m/s2 (6.7 m/s2 available). The bore leaves 8 mm around the hub parts, which is why the hands guide the first 54 mm. Prop discs stay 431 mm from the horse. The horse's load drops by 126 N to 84 N within the spin-up, so the legs must hold position through a step unload. Flight energy 1.8 Wh.

## 3. Behaviours (modes to build and film)

| Mode | First-pass numbers | Verdict |
|---|---|---|
| Walk | 140 mm stride: 0.19 m/s at 1.0 Hz, 0.28 m/s at 1.5 Hz | yes |
| Trot | 0.56 m/s at 2 Hz, 0.84 m/s at 3 Hz; swing 0.25 to 0.17 s, hip 89 to 133 deg/s | yes; hip peak needs help (section 4) |
| Turn in place | 29 deg per cycle, 48 deg/s at 1.25 Hz, full turn 7.5 s | yes |
| Bow and pick | 3200 cm2 of ground in reach; 1 kg pick at 116 % of rated in the bow, 53 % with a 30 deg neck (S) | yes |
| Carry | see table below; the arms limit it, not the horse | 1 kg per hand close to the chest |
| Rear-up | see below | yes with thrust, short without |
| Pegasus leap | see below | yes, small |
| Step | 161 mm with the body level (geometric), 120 mm recommended; house stairs (32 deg) need 275 mm of leg length difference | kerb yes, stairs no |
| Scout and return | hover on the arm props 2538 W, 4.2 min in all; a 2 min sortie is 85 Wh, 48 % of the octopus's usable energy | yes, short sorties |
| Lie down, rest, charge | standing costs 10 W in the knees (est.), lying 0 W; putting 85 Wh back takes 23 min at 10 A and costs the horse 45 min of walking | yes |

Horse alone walks on 62 W (172 min, same rule as the first pass). The pair walking on all four packs: 170 min.

**Carry.** Load held at x ahead of the front hip line, pack posture:

| Payload, kg | x, mm | Front foot, N | Change | Tips forward at, deg | Neck moment, N m |
|---|---|---|---|---|---|
| 1 | 150 / 250 / 400 | 72 / 73 / 75 | +11 / +13 / +15 % | 18.2 / 17.7 / 16.9 | 2.6 / 3.5 / 5.0 |
| 2 | 150 / 250 / 400 | 79 / 81 / 84 | +21 / +25 / +30 % | 16.7 / 15.7 / 14.3 | 5.1 / 7.1 / 10.0 |
| 4 | 150 / 250 / 400 | 92 / 96 / 103 | +41 / +48 / +59 % | 14.1 / 12.3 / 9.4 | 10.2 / 14.1 / 20.0 |

8.8 kg at x 400 would tip the centaur forward. The arms give up long before: 1 kg per hand inside rated only to x 153, 0.5 kg to x 249 (S).

**Rear-up (levade).** Model: body pitches about the rear hips, hind feet stand under the CoM, thrust acts above the front arm roots (only the front props have arm planes that can keep their discs level). "Counterweight" = rear four arms held straight back (168 % of rated, so seconds only; S).

| Pitch, deg | Thrust, % of hover | Arms | Hind foot ahead of hip, mm | Hind hip, N m per leg | Hind knee, N m | Allowed, s |
|---|---|---|---|---|---|---|
| 30 | 0 | guard / counterweight | 160 / 149 | 16.8 / 15.6 | 16.1 / 15.6 | 0 / 0 (over the 12 N m peak) |
| 30 | 50 | guard / counterweight | 111 / 94 | 8.1 / 6.9 | 9.8 / 9.3 | 147 / 339 |
| 40 | 0 | guard / counterweight | 109 / 106 | 11.5 / 11.2 | 14.0 / 13.8 | 36 / 42 |
| 40 | 25 | guard / counterweight | 92 / 89 | 8.2 / 7.9 | 11.2 / 11.1 | 139 / 167 |
| 40 | 50 | guard / counterweight | 68 / 64 | 5.0 / 4.7 | 8.5 / 8.3 | 1759 / 2169 |
| 50 | 0 | guard / counterweight | 55 / 61 | 5.8 / 6.4 | 11.5 / 11.8 | 681 / 511 |
| 60 | 0 | guard / counterweight | -1 / 14 | -0.1 / 1.4 | 8.6 / 9.4 | 2416 / 1862 |

- A classical 30 deg levade overloads the hind hip (CyberGear at 1:1, 12 N m peak) unless half the octopus's hover thrust helps. At 40 deg it holds 42 s alone and 167 s with 25 % thrust. Steeper is easier.
- Getting up: from the bow to 45 deg takes 49 J with the counterweight (55 J in guard). That is 77 % (86 %) of the 64 J the two front knees can deliver at peak torque. With 50 % thrust it is 23 J, 36 %.
- Props alone cannot lift the forehand from a square stance: 119 to 136 N needed, 112 to 128 % of what the four front props give.

**Pegasus leap.** Vertical jump from the crouch (hips 200), knees only (CyberGear, 2:1 belt, torque falling to zero at 296 rpm), front legs set the limit, eight props:

| Thrust, % of octopus hover | Effective weight, N | Prop power, W | Battery, A per pack | Take-off, m/s | Rise, mm | Air time, s | Burst, Wh | Landing force, N |
|---|---|---|---|---|---|---|---|---|
| 0 | 210 (100 %) | 0 | 0 | 1.13 | 66 | 0.23 | 0 | 295 |
| 25 | 178 (85 %) | 318 | 7 (1C) | 1.21 | 88 | 0.29 | 0.08 | 276 |
| 50 | 147 (70 %) | 898 | 20 (4C) | 1.30 | 122 | 0.38 | 0.26 | 259 |
| 75 | 116 (55 %) | 1650 | 37 (7C) | 1.39 | 178 | 0.51 | 0.54 | 243 |
| 100 | 84 (40 %) | 2540 | 57 (11C, sag 1.1 V) | 1.47 | 276 | 0.75 | 0.99 | 229 |

Knee peak 22.8 N m and 156 W per knee in the push. At a 0.84 m/s trot the 50 % leap covers 317 mm. All eight props flat out give 212 N, 1.01 times the centaur's weight, at 5566 W and 125 A per pack: it leaps, it cannot fly.

## 4. Thrust assist

Wash: in guard the rear pair (L4/R4) drops 47 % of its wake on the croup and rear hips, L2/R2 4 %, L3/R3 none. Six props lose 17 % of their thrust to the horse, eight in the tulip 13 % (upper bound, est.).

| Thrust, % of octopus hover | Props | N per prop | Net lift, N | Legs carry | Power, W | Minutes on the octopus packs | Trot knee rms margin | Trot hip peak margin | W per N | Noise against hover, dB (est.) |
|---|---|---|---|---|---|---|---|---|---|---|
| 5 | 6 | 1.0 | 5 | 98 % | 33 | 325 | x1.42 | x0.96 | 6.3 | -32 |
| 10 | 6 | 2.1 | 10 | 95 % | 93 | 115 | x1.45 | x0.99 | 8.9 | -24 |
| 25 | 6 | 5.2 | 26 | 88 % | 367 | 29 | x1.58 | x1.07 | 14.1 | -13 |
| 50 | 6 | 10.5 | 52 | 75 % | 1037 | 10 | x1.84 | x1.25 | 19.9 | -5 |
| 75 | 6 | 15.7 | 78 | 63 % | 1905 | 6 | x2.20 | x1.49 | 24.4 | 0 |
| 100 | 6 | 20.9 | 104 | 50 % | 2933 | 4 | x2.75 | x1.86 | 28.1 | +3 |
| 25 | 8 | 3.9 | 27 | 87 % | 318 | 34 | x1.59 | x1.08 | 11.6 | -17 |
| 50 | 8 | 7.9 | 55 | 74 % | 898 | 12 | x1.87 | x1.27 | 16.3 | -8 |

- Lift costs 6 to 28 W per newton; the legs carry a newton standing for almost nothing. Walking takes 125 W.
- The smallest assist that matters: 13.1 N net (15.8 N of thrust, 131 W) brings the trot hip peak (12.8 N m in the first pass) inside the 12 N m limit. That doubles the walking power, so fix the hip in the leg design instead.
- Worth it for bursts: rear-up, leap, getting up from lying, a step, a fall catch. Not worth it for cruising.
- Roll: guard props on one side at full thrust give 16.5 N m, 46 % of the 35.7 N m that tips the standing centaur.
- Noise: the hover level of eight 7.5 in props is not measured. The table gives only the change with thrust (est.). Expect it to be loud above 25 %.

## 5. Sensing and control when docked

- **Brain:** the octopus. It has the cameras and decides modes, arm postures and prop state. The horse runs its own leg controller (gait, balance reflexes, foot loads from actuator currents, its own IMU) and keeps standing with no brain.
- **What each senses:** octopus: four eyestalks, tip cameras, its IMU, arm joint angles and loads, a belly or tip camera on the back tag while mounting. Horse: body IMU, 12 actuator angles and currents, three collar seat switches, four latch-pin switches, a distance sensor in the collar bore for the last 200 mm.
- **State of the pair:** latched, the two bodies are rigid, so the two IMUs must agree. A steady difference means a loose dock and stops walking. The octopus sends its arm posture every cycle; the horse needs it as feed-forward because the arms are 7.5 kg of the 21.4 kg and move the CoM by 64 mm in height between pack and guard.
- **Link:** contacts on the collar seat ring (power, CAN) plus radio when apart. Power pins: two per pole for 10 A of charging.
- **Link drop while latched:** no heartbeat for 0.2 s: horse stops, stands square, lies down after 5 s. Octopus freezes its arms and stops its props. The latch holds without power.

| State | Condition | What is allowed |
|---|---|---|
| APART | no link, or radio only | each body runs alone; horse may follow by radio |
| SEATED | seat switches closed, pins not in | props may idle; horse holds still; no walking |
| LATCHED, LINK UP | four pins in, CAN heartbeat | centaur modes; prop state set by arm posture |
| LATCHED, NO LINK | four pins in, no heartbeat for 0.2 s | horse stops and lies down after 5 s; arms freeze, props off |
| LATCHED, UNPOWERED | either pack off | lock holds; horse actuators limp, so only when lying |
| GUARD | six arms in the guard set, link up | props armed for assist and catch |
| PACK | any disc within 150 mm of the horse or below the plate | props locked out in the arming logic |

## 6. Falls (sideways, about the feet of one side)

| | Guard | Pack |
|---|---|---|
| CoM height, mm | 523 | 459 |
| Tips at, deg | 18.0 | 20.3 |
| Shove that tips it from a square stance (no step) | 1.21 rad/s, 18.0 N s | 1.45 rad/s, 19.2 N s |
| Shove it survives with its props (six / two) | 34.0 N s | 22.5 N s |
| From the tip point at 0.5 rad/s: past 30 deg / past 45 deg / first strike | 0.33 / 0.52 / 0.74 s | 0.28 / 0.48 / 0.70 s |
| Slow tip (0.1 rad/s): first strike | 1.15 s | 1.09 s |
| Hard shove (1.0 rad/s): first strike | 0.56 s | 0.53 s |
| Energy at the strike, J | 61 to 65 | 51 to 54 |

Response times (est.): detect 0.05 s, props to full thrust 0.25 s more (0.30 s in all), arms tucked 0.67 s, an arm swung out to brace 0.89 s, unlatch 0.3 s plus bars out 7.8 s.

- **Fly off: no.** The bars need 8.1 s to come out. A fall lasts 0.5 to 1.2 s. The octopus stays latched; the pins have a margin of x13.9 in a 3 g hit (first pass).
- **Props catch: yes, in guard.** Six armed props nearly double the shove the centaur survives (18 to 34 N s). At 1.3 times the tipping shove the guard centaur does not go over. In pack only two props are up, the gain is small, but they cut the strike energy from 55 to 19 J.
- **Arms brace: no.** One arm pushes 12 N at stall; three arms absorb 9 J of 50 to 65 J. The arms tuck instead (0.67 s, in time for all but the hardest shove).
- **Order:** 1 legs step and crouch (not modelled here). 2 props on the low side to full thrust if armed. 3 past 45 deg: props off, arms tuck to the high side, legs fold. 4 afterwards: unlatch at leisure, octopus walks off, horse rights itself, remount.

## 7. Components

| Part | Use | Spec | Price | Source | Checked |
|---|---|---|---|---|---|
| Adafruit BNO085 IMU breakout, product 4754 | horse body IMU | I2C / SPI / UART-RVC, 25.6 x 22.7 x 4.6 mm | $29.50 | adafruit.com/product/4754 | yes |
| Adafruit CAN Pal, TJA1051T/3, product 5708 | CAN to the 12 leg actuators and across the collar | 3.3 V logic, about 1 Mbit/s | $3.95 | adafruit.com/product/5708 | yes; out of stock on the day |
| Mill-Max 08xx series spring pin | collar power contacts, 2 per pole + 1 spare | 9 A continuous at 10 C rise, stroke up to 2.28 mm | - | mill-max.com/new_products/detail/79 | rating yes; exact part number and price no |
| Adafruit DIY magnetic connector, 8 contacts, 2.2 mm pitch, product 5469 | collar signal contacts | spring contacts with magnets; current rating not listed | $9.95 | adafruit.com/product/5469 | yes; signal only |
| Adafruit VL53L4CD distance sensor, product 5396 | collar bore, last 200 mm | about 1 to 1300 mm, I2C | $14.95 | adafruit.com/product/5396 | yes |
| Hall switch US5881LUA, Adafruit product 158, x3, with 6 x 3 magnets | collar seat switches, 120 deg apart | 3.5 to 24 V, unipolar | $2.00 each | adafruit.com/product/158 | yes |
| AprilTag 36h11, 80 mm, printed | fiducial on the horse's back | 100 x 100 x 2 plate | about $1 | printed | est. |
| Carbon tube dia 16 x 14, 170 long | breast bar | stock tube | about $6 | hobby stock | est.; diameter to suit hand3 |

CyberGear figures used (maker's manual, re-read): 4 N m at 240 rpm, 12 N m peak, 296 rpm no load, 0.87 N m/Arms, 0.45 ohm line resistance, overload 12 N m 28 s, 8 N m 160 s, 6 N m 700 s, 5 N m 1800 s. One reseller page lists it as end-of-life and sold out.

Loads for the overload monitor: arm joints as in section 1; hind hip 4.7 to 11.5 N m and hind knee 8.3 to 14.0 N m in the rear-up; front knee 12.2 N m getting up; knee 22.8 N m and 156 W in the leap; 57 A per octopus pack at 100 % thrust; collar pins 10 A when charging.

## 8. Print layout

| Part | Material | Box, mm | Orientation | Note |
|---|---|---|---|---|
| Breast bar bracket, x2 | PA-CF | 40 x 30 x 45 | flat on the bolt face, bar bore vertical | 2 x M4 into heat-set inserts in the chest |
| Tag plate | PETG, two colours | 100 x 100 x 2 | flat, tag face down | 2 x M3 |
| Arm cradle, back, x2 | TPU 95A | 120 x 50 x 30 | flat | L4/R4 lie in it |
| Arm cradle, flank, x2 | TPU 95A | 60 x 50 x 40 | on its back | clips L3/R3 to the body side |
| Contact carrier (on the collar top, neck part) | PETG | 60 x 24 x 14 | flat | 5 spring pins and the 8-way connector |
| Contact pad block (octopus plate underside) | PETG, brass M4 pan screws as pads | 60 x 24 x 6 | flat | at r 100 to 118 between two arm roots; the only octopus change |

## 9. What the other subsystems need to provide

- **Neck:** a pitch joint of 30 deg if at all possible. A 20 mm funnel at the collar top, or accept that the hands always register first. Room for the contact carrier, three seat switches and the bore sensor. A lead-out chamfer on the bore (8 mm gap today).
- **Legs:** bow to front hips 200; lie down and get up with 21.4 kg (front knee 12.2 N m); hold position through a 126 N step unload. Hind hip pitch: 11.5 N m holds a 40 deg rear-up for only 36 s at 1:1, so a 2:1 stage there would make the rear-up a leg move. Trot hip peak is over the limit without assist.
- **Body:** the breast bar and its two brackets on the chest front; cradles on the back and flanks; the tag plate on the back; the flank and belly between the front and rear legs kept clear for the tucked arms (L3 tip at x -110, the two tips 101 mm apart); nothing tall on the croup under the L4/R4 wash.

## 10. Open items, ranked

1. Re-run everything marked (S) with the real `cephalo4.py` kinematics, masses and limits. The conclusions that could flip: ground reach when standing (64 mm short), arm loads on six feet (196 % of rated), tulip hold (95 %).
2. Which two arms carry hand3, and can hand3 close on a 16 mm bar. If the hand arms are opposite each other, the centaur has one hand in front and the roles change.
3. Arm roots at the plate rim against the collar (not modelled; open item in the brief too).
4. Elevator speed (7.8 s for 194 mm is a guess) and prop spin-up (0.25 s is a guess). Both set the mount time and the fall catch.
5. Hover with the belly rotor is cheaper than 2538 W; that number was not available here and would lengthen the scout sorties.
6. Front props staying level in a rear-up: L2/R2 must stagger behind L1/R1; not checked for disc overlap.
7. Octopus walking speed on its arms (0.05 m/s guessed) and whether it can step over the folded legs.

## 11. Estimated or not checked

- Arm model, arm masses, servo "rated = stall / 3": stand-in. Core mass split and core CoM: est.
- Arm against arm collisions: not checked. Only arm against horse, ground, octopus body and itself.
- Poses come from sampling plus local search: they are feasible shapes, not proven optima. Reach areas are from 150 000 samples on a 20 mm grid.
- Horse solids are the brief's boxes and cylinders; the leg sweep is one box per leg (est.).
- Wash: wake radius 0.75 R, all momentum lost on what it hits: an upper bound.
- Rear-up: static, planar, rigid; thrust point assumed above the front arm roots; hind foot reach 200 mm (est.).
- Leap: one-dimensional, knees only, torque-speed line through the two published CyberGear points, front legs carry 62 % throughout.
- Falls: rigid body about a fixed foot line, no stepping, no slip, inertia from point masses (7.78 kg m2 about the foot line in guard), discs kept level by the arms.
- Gait speeds are stride times step rate; no dynamics. Energy rules are the first pass's.
- Durations in the sequences are estimates; only the bar stroke and distances are fixed numbers.
- No dynamics sim, no CAD, nothing written to the project.
