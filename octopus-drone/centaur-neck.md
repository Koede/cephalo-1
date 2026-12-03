# Neck / withers: the receiver for the octopus's four bars (Equo-1 design study)

Design study, no CAD. Every number below is printed by `neck_study.py` (also in `neck.json`). Frame: origin at the centre of the octopus plate underside, +z up, mm. "(est.)" marks an estimate. Sheets: `neck_1_receivers.png`, `neck_2_latch.png`, `neck_3_articulation.png`, `neck_4_recommended.png`.

## Recommendation in short

1. **Receiver D, deep collar with four draw horns.** The plate sits on eight TPU pads (r 100 to 112). The four bars slide the full 194 mm stroke into four tapered sheaths and are buried 188 mm. Four horns stand 25 mm above the seat and enter the octopus's own guest sockets, where the octopus's own latch pins snap into them.
2. **Mutual lock.** The octopus holds the horse's horns with its pins. The horse holds the octopus's bars with four bolts through the bar eyelets. Each side holds the other's tongues, and both must let go. It stays locked with no power.
3. **One key shaft does everything on the horse side.** One STS3215, two cams, eight spring bolts. 0 deg locked, 45 deg un-cinched, 80 deg bolts withdrawn, in 0.6 s. A T-key under the belly does the same by hand (1.4 N m).
4. **Capture.** The bars lead as probes at the 108 dock stroke. The sheath mouths catch +-20 mm, the sheaths steer the hub between the horns, the horns enter the guest sockets, four rim posts finish at +-0.4 mm.
5. **Neck fixed.** The legs already bow, level and lean the body, and they do it better than a neck joint. A pitch "bow hinge" is the only articulation worth a later look.

Nothing touches the rotor hub. The rotor motor carries no joint load (the first-pass option B put 9.0 N m on its 6 mm shaft in a 3 g tip-over). Octopus change: none. Neck mass 0.89 kg (est.), bought parts about $95 (est.).

## 0. Geometry facts derived from the brief

| Fact | Value | Note |
|---|---|---|
| Bar at the full stroke | tip z -224, eyelet z -163, head z -7 to -2, shank z -51 to -7 | shank taken as 44 mm below the head |
| Shank showing under the trunnion | 21 mm | 16 mm if the 44 mm includes the head |
| Octopus guest latch pin | z +9 | a partner tip reaches z +70, its eyelet is 61 lower |
| Trunnion corner radius | 87.9 mm | brief says 84; the cup clears both |
| Blade, tip | chord 26.0, thickness 2.9, pitch 3.0 deg, radial envelope 4.2 | pitch 9 to 3 deg is an estimate |
| Blade, eyelet | chord 29.5, thickness 4.0, pitch 5.1 deg, radial envelope 6.6 | pitch 9 to 3 deg is an estimate |
| Blade, at the deck when docked at 108 | chord 32.0, thickness 4.9, pitch 6.6 deg, radial envelope 8.5 | pitch 9 to 3 deg is an estimate |
| Blade, airfoil root | chord 36.0, thickness 6.5, pitch 9.0 deg, radial envelope 12.0 | pitch 9 to 3 deg is an estimate |
| Check of the pitch estimate | envelope 7.5 mm at 82 mm from the tip | fits the 9.6 mm guest socket; with 9 deg all along it would be 9.2 mm |
| Rotor motor T-Motor MN605-S | 626ZZ bearings (C0 950 N each; two assumed), 6 mm shaft, max thrust 84 N | maker's page; closes part of the open item |
| Rotor motor allowables used | axial 238 N, moment 8.5 N m | 0.25 C0; shaft at 400 MPa; bearing spacing 20 mm (all est.) |

## 1. Receiver type

| | A dummy belly | B deep collar | C B + powered horse bars | **D B + draw horns (pick)** |
|---|---|---|---|---|
| Idea | neck top copies a drone's guest side | plate on a collar, bars to the full stroke | B, and four horse bars rise 104 mm into the octopus's guest sockets | B, and four short horns stand in the cup; the octopus sits down onto them |
| Stroke, bar buried | 108, 104 mm | 194, 188 mm | 194, 188 mm | 194, 188 mm |
| Seat | hub pad r 47.5 (on the rotor) | 8 TPU pads r 100 to 112 (on the plate) | as B | as B |
| Ties | 4 bars through the elevator belts | 4 bars through heads, trunnions, hub, motor | 4 bars + 4 horse bars | 4 horns to the octopus body; 4 bars as a slack second lock |
| Preload | 60 N (elevator, est.) | 0 | 0 | 72 N (wedges) |
| Seat starts to rock at | 2.4 N m | 6.7 N m | 6.7 N m | 11.8 N m |
| Tips about the seat edge at | 8.8 N m | 14.1 N m | 14.1 N m | 22.1 N m |
| 1 g hard stop: rotor shaft | 9.1 N m, 427 MPa | 0.0 N m, 0 MPa | 0.0 N m, 0 MPa | 0.0 N m, 0 MPa |
| 3 g tip-over, arms low: worst tie | 245 N | 129 N | 99 N | 89 N |
| 3 g, arms low: rotor shaft | 18.3 N m (over) | 9.0 N m (over) | 6.9 N m | 0.0 N m |
| 3 g tip-over, arms high: worst tie | 485 N | 278 N | 155 N | 234 N |
| 3 g, arms high: rotor shaft | 35.4 N m (over) | 20.0 N m (over) | 10.9 N m (over) | 0.0 N m |
| Yaw held by friction up to | 3.5 N m | 8.0 N m | 8.0 N m | 12.6 N m |
| Yaw key | hub cones only; the body turns on the motor | none on the body (bars hold the hub, the body can turn on the motor) | horse bars in the body's sockets | horns in the body's sockets, +-0.8 deg |
| Octopus change | none | none | none | none |
| Mass, bought parts (est.) | 0.30 kg, $40 | 0.76 kg, $88 | 1.11 kg, $130 | 0.89 kg, $95 |
| Verdict | rejected: every load goes through the 6 mm rotor shaft | works for walking; a tip-over overloads the rotor shaft; no yaw key | works; needs a second elevator | **recommended** |

Load model (replaces the first pass). The plate is rigid. The seat is a set of compression-only TPU springs. Each tie is a tension-only spring with its own slack and preload. The push direction is swept and the worst value kept. Stiffness values are estimates (TPU 40 MPa, seated bar 2 kN/mm, horn 3 kN/mm, elevator belts 40 N/mm). The first pass gave 71 N for B in a 3 g tip-over; with 0.1 mm of play in the latch one bar takes 129 N, because the far bar loads up before the others. The arms-high rows use a CoM 150 mm above the plate (est.).

Recommended option D, all cases (CoM 60 mm above the plate unless "arms high" or "arms working", which use 150 mm):

| Case | Moment N m | Worst horn tie N | Bar tie N | Rotor shaft N m | Peak pad pressure MPa | Gap at the pads mm |
|---|---|---|---|---|---|---|
| trot, 0.5 g sideways | 3.8 | 21 | 0 | 0.0 | 0.08 | 0.00 |
| hard stop, 1 g | 7.5 | 24 | 0 | 0.0 | 0.10 | 0.00 |
| arms working + 0.5 g | 21.4 | 51 | 0 | 0.0 | 0.20 | 0.01 |
| horse on its side | 7.5 | 32 | 0 | 0.0 | 0.07 | 0.00 |
| 3 g tip-over, arms low | 22.6 | 89 | 0 | 0.0 | 0.21 | 0.03 |
| 3 g tip-over, arms high | 56.5 | 234 | 0 | 0.0 | 0.55 | 0.09 |
| lift-off with the latch closed | 0.0 | 30 | 0 | 0.0 | 0.01 | 0.00 |

Ratings against these loads: octopus latch pin and eyelet about 980 N (est., brief), so the worst horn tie has a margin of 4.2. Horn slot bearing 1944 N, shear-out 3456 N (PA-CF, est.). TPU pads: 0.039 MPa under the weight alone, 0.062 MPa cinched. Shear: friction holds 119 N (1 g is 126 N); above that the four rim posts carry it, 1.0 MPa on the plate edge at 3 g. Lift-off with the latch closed: the arm props can pull 84 N more than the octopus weighs (limited by the horse's weight), which is 30 N per horn including the preload.

Same cases for B (bars are the only ties), to show why the horns are worth having:

| Case | Worst bar tie N | Axial pull on the motor N | Rotor shaft N m | Shaft stress MPa |
|---|---|---|---|---|
| trot, 0.5 g sideways | 0 | 0 | 0.0 | 0 |
| hard stop, 1 g | 0 | 0 | 0.0 | 0 |
| arms working + 0.5 g | 55 | 57 | 3.8 | 180 |
| horse on its side | 79 | 102 | 5.7 | 271 |
| 3 g tip-over, arms low | 129 | 149 | 9.0 | 425 |
| 3 g tip-over, arms high | 278 | 379 | 20.0 | 943 |
| lift-off with the latch closed | 21 | 84 | 0.0 | 0 |

Why D:
- The horns tie the horse to the octopus **body** (its guest sockets are in the plate and dome, not on the rotor). Weight goes plate to pads, tension goes horn to octopus pin to plate. The rotor hub, its trunnions and the 6 mm motor shaft carry nothing.
- The horns are a positive yaw key on the body. In B and A the bars hold only the rotor hub, and the body could turn on the motor bearings; only seat friction and the push rods would resist.
- It is the mutual lock without a second elevator. The octopus comes to the horse's bars instead of the horse sending them up.
- D contains B. If the guest sockets turn out to be unusable, the horns are left off and the neck is B.

What the octopus must change or confirm for D:
- Change: none in hardware.
- Confirm: the guest socket mouths are open at the plate underside (r 65.0 to 74.6, 36 wide), the latch pin sits at z +9 and comes from the outboard wall, and the pin and its seat can carry the cinch and tie loads above.
- Confirm: the plate underside is free at r 100 to 112 over +-9 deg at the eight pad positions (0, 45, 90 ... deg in the horse frame, all between arm roots), and the rim is bare over +-9 deg at the four post positions. The arm roots are not modelled.
- Software: a mount routine (park the hub, bars to 108, descend, bars to 194 on the horse's signal) and the reverse.

## 2. Latch, cinch and release

### 2.1 How the horse holds the bars

| | Ramp snap pin (copy of the octopus latch) | **Fired bolt, dia 4 (pick)** |
|---|---|---|
| What | 6 mm pin, 45 deg nose, snaps as the eyelet passes | spring bolt held back by the key shaft, released when the bars are seated |
| Height error it accepts | +-0.1 mm (6 mm pin in the 6.2 eyelet) | +-1.1 mm |
| Error to expect | 0.54 mm (root sum square), 1.28 mm worst case, est. | same; a one-time shim brings it to 0.76 mm, margin 1.4 |
| Force on the entering bars | 38 to 47 N for four pins; the elevator cinch was taken as 60 N (est.) | 0 N |
| Works with the horse unpowered | yes | no (the horns still latch, so the octopus can sit and hold) |
| Strength | pin stronger than the eyelet | eyelet bearing about 653 N (est.), bolt bending 390 MPa at 980 N, shear capacity 7.5 kN |

At the full stroke the bar heads sit on hard shoulders, so the eyelet height is fixed by the whole stack. A 6 mm pin cannot be relied on to find a 6.2 mm hole there. The dia 4 bolt can. A 15 mm long tighter zone in the sheath (0.4 mm clearance) holds the blade sideways at the bolt.

### 2.2 How the play is taken out (cinch)

| | Elevator pulls the bars back up | Jacking collar (cam ring or 3 screws) | **Draw horns with wedge bars (pick)** |
|---|---|---|---|
| Force the actuator must make | 60 N, held by the servo | lifts the octopus too: 9.5 N m on a cam ring, or 0.21 N m on three T8 screws | none: four 8 N springs |
| Holds with no power | no (belts and servo) | yes | yes (8 deg wedge) |
| Load path of the preload | bars, hub, motor bearings | through whichever ties are latched | horns to the octopus body |
| Each tie takes up its own tolerance | no | no | yes |

### 2.3 The mechanism (sheet 2)

- **Draw horn** (4): PA-CF, 34 x 8.4, slides 1.0 mm in a slot through the deck. Tip +25, tapered over the last 10 mm to 22 x 3. Slot 8.2 wide x 7.0 high for the octopus's 6 mm pin. The pin overlaps the horn by 5.4 mm.
- **Wedge bar** (4): flat top under the core roof, 8 deg underside through a cross-slot in the horn foot. A spring of 8 N (wire 0.7, mean dia 6.3, 13.5 turns, 0.70 N/mm, 759 MPa at 14 N) pushes it outward. That pulls the horn down with 18 N at friction 0.15 (11 N at 0.3, 23 N at 0.1). Total preload 72 N (42 to 93 N). It locks because 8 deg is below twice the friction angle in all three cases. Take-up 1.0 mm needs 7.1 mm of the 8.5 mm stroke.
- **Bar bolt** (4): CF-resin slider 30 x 10 x 8 with a pressed dia 4 x 20 hardened dowel. Stroke 7.5 mm. Spring 4 N home, 6.3 N back (0.31 N/mm, 801 MPa).
- **Key shaft**: dia 8 on the neck axis, from the deck to the belly. Upper cam pulls the four wedge bars in over 0 to 45 deg. Lower cam pulls the four bolts in over 45 to 80 deg. Both cams are one-sided: they can only pull, so every bolt is free to go home on its own spring and nothing back-drives the shaft.
- **Torque**: un-cinch 0.73 N m (0.81 N m at friction 0.3), bolts 0.40 N m. One STS3215 through a GT2 2:1 gives 1.86 N m rated and 5.59 N m stall at the shaft: margin 2.6 on rated, 6.9 on stall. Servo load 0.38 N m of 0.98 rated.
- **Manual release**: a T-key on the bottom of the shaft, under the belly. 1.4 N m including the servo back-drive (est.), 14 N per hand on a 100 mm handle.
- **Octopus pins over the horn tips**: about 59 N for four pins (8 N springs assumed, est.) against 126 N of weight.

### 2.4 Sequences

Mount: (1) horse levels the collar with its legs and turns the key to 80 deg (armed). (2) Octopus parks the hub, pushes the bars to 108 and descends. (3) Plate on the pads; the octopus's four pins snap into the horn slots; seat switches close. (4) Octopus pushes the bars to 194; heads seat. (5) Key to 45 deg: bolts fire through the eyelets, four Hall switches confirm. (6) Key to 0 deg: wedges cinch, servo off.

Dismount: key to 45 deg (un-cinch), then 80 deg (bolts out). Octopus retracts its bars, spins up the arm props, pulls its own four pins and lifts off.

Horse without power: the octopus can still sit down and latch onto the horns. It is held, not cinched, and the bars are not bolted.

### 2.5 Lock-confirm sensing

- One Hall switch per bolt and per wedge bar: US5881LUA (Adafruit 158), 3.5 to 24 V, open collector. A dia 3 x 2 N35 magnet gives 55 mT when the bolt is home and 5.3 mT when its nose rests on the blade (switch points: on by 30 mT, off below 9.5 mT). Margins 1.8 and 1.8 (field values est.).
- A wedge bar that travels to its end stop means no octopus pin is in that horn: its Hall switch flags it.
- Two lever micro switches in the collar confirm the plate is down on both sides. The key servo reports its angle and load.

## 3. Capture and alignment

The horns stand 25 mm above the seat and the rotor hub hangs 34 mm below the plate, so the hub must already be centred when it passes the horn tips. That is why the bars go first.

| Stage | Height above the seat | What meets what | Catches | Leaves, or needs |
|---|---|---|---|---|
| 1 | 103 mm | bar tips (108 stroke) enter the sheath mouths, 66 x 44 | +-19.9 radial, +-19.9 tangential | funnel 21 mm deep |
| 2 | 103 to 59 mm | blades in the tapered sheaths | steers | play 4.0 mm at 59 mm |
| 3a | 59 mm | hub and trunnions pass the horn tips | needs 5.6 mm with tolerances | free: 11.3 mm to the hub, 14.5 mm to a trunnion |
| 3b | 25 mm | horn tips (22 x 3) enter the guest sockets | +-6.3 radial, +-10 tangential | needs 5.0 and 7.3 mm |
| 4 | 15 mm | full horn section in the socket | | +-0.6 radial, +-1.0 tangential |
| 5 | 12 to 8 mm | plate rim between four posts (R 125.4) | +-4 mm | +-0.4 mm |
| 6 | 0 | plate on the pads, pins in the horn slots, cinch | | offset +-0.4 mm, yaw +-0.8 deg, then clamped |

- Capture of stage 1 alone: offset +-19.9 mm, or yaw +-16 deg, or tilt +-5.7 deg (the tips hang 198 mm below the octopus CoM). Combined: 17.5 mm with 2 deg yaw, 13.0 mm with 2 deg tilt, 14.0 mm with 2 deg yaw and 1 deg tilt, 9.4 mm with 3 deg yaw and 2 deg tilt.
- From the air: margin 20 in calm air (1 mm station keeping), 1.4 in turbulence (14 mm) with no yaw or tilt error. In turbulence with tilt the first stage has no margin. A miss puts the tips on the deck and pushes the bars back against the elevator servo, which the octopus can feel; it lifts and tries again. Settling from a stand is the calm case.
- Tolerances assumed (mm, est.): print 0.3, bar tip position 1.0, hub parking 1 deg = 1.2 at r 70, horn 0.3, guest socket 0.3.
- Clearances with the octopus seated: deck 1.5 mm under the hub pad, 5.5 mm under the trunnions, cup wall 4 mm outside the followers, horn to trunnion 13 mm (11 deg of hub parking error).
- If the blade pitch is 9 deg all along, the play at stage 3a is 2.9 mm instead of 4.0 mm. The chain still closes.
- Four headings: the bars sit at 45 deg to the body axis, the horns on the axes. The octopus can sit at 0, 90, 180 or 270 deg. The arm roots (22.5 + 45 i deg) land on the same eight directions at every heading, so pads and posts always fall between them.

## 4. Electrical contacts across the joint

| | None (radio) | Data only | **Data + power share (pick, optional stage)** | Data + charging |
|---|---|---|---|---|
| Contacts | 0 | 3 (CAN H, CAN L, heading ID) | 7 (2 + 2 power, 3 signal) | 7 + a charger stage |
| Current | 0 | mA | 6.3 A walking on the octopus's packs at 19.8 V; 1.8 A to feed the octopus's electronics | 5 A at 0.5 C, 10 A at 1 C |
| Parts | none | signal spring pins, or Adafruit 5358 magnetic 4-pin (rating not stated on its page) | Mill-Max 08xx rugged spring pins, 9 A each, 2 per pole, derated to 12.6 A | as left + a current-limited charger |
| Margin | | | 2.0 on the walking current; drop 0.13 V, 0.8 W in the pins (20 mOhm per pin, est.) | 1.26 at 1 C |
| Benefit | no octopus change | wired link, heading known | walking time 85 to 170 min (first-pass energy number) | the horse refills the octopus once |
| Octopus change | none | 4 pad blocks under the plate | 4 pad blocks + a switched feed | as left |

- Place: one spring-pin block on the collar at the nape (180 deg), r 113 to 123, outside the seat pads. The hub face spins in flight, so nothing sits there.
- Keying for the four headings: four identical pad blocks under the octopus plate, one at each guest-socket direction, wired in parallel. Whatever the heading, one block lands on the pins. A different ID resistor in each block tells the horse the heading.
- Wipe: the pins lean 20 deg, so a 2 mm stroke drags the tip 0.73 mm across the pad.
- Protection: both sides keep their power pads dead until the seat switches are closed, the bolts are home and a CAN handshake has passed. Ground pins are longer and mate first. Two packs 3 V apart tied straight through the pins would drive about 61 A, so the power path needs ideal diodes (load sharing only) or a current-limited stage. The part for that is not selected. A current monitor on the feed (Adafruit INA260 class) goes on the overload list.
- Recommendation: build the mechanical neck with the pocket for the pin block. Start with radio. Add data + power share when the octopus gets its pad blocks.

## 5. Should the neck articulate?

Loads on a neck joint: holding 15.8 to 21.4 N m at 30 deg lean with the arms working (CoM 60 to 150 mm above the pivot), 3 g hit 23 to 57 N m, plus 1.4 N m to reach 60 deg/s in 0.3 s.

| | Fixed (pick) | Pitch: bow hinge | Pitch + roll: withers gimbal | Pitch + yaw |
|---|---|---|---|---|
| Mechanism | receiver bolted into the body | hinge at the front of the body top, one screw strut behind | U-joint ring around the cup, two struts as a small parallel platform | bow hinge + turntable |
| Range | legs: pitch 23 deg, roll 30 deg, height 198 mm (est.) | 0 to 30 deg forward | +-20 deg both ways | 30 deg, +-45 deg |
| Real actuator | none | T8x2 lead screw + STS3215: 195 N at a 110 mm lever, 0.20 N m, self-locking, 0.8 deg/s. T8x8: 3.1 deg/s, does not lock. Actuonix L16 150:1: 4.2 deg/s but back-drives at 102 N, below the 195 N needed | screw struts lock but are far too slow to stabilise. Fast: 2 x AK70-10 through 3:1 (296 deg/s; needs 2.6:1 to hold, 2.3:1 for the hit) or 2 x CyberGear through 6:1 (240 deg/s; needs 5.4:1). Both need power to hold | as pitch, + a turntable drive |
| 3 g hit | into the body | 514 N in the strut; at rest the cartridge sits on hard stops, closed by 8.8 N m of its own weight | through the actuators | through hinge and turntable |
| Added mass (est.) | 0 | 0.35 kg | 0.90 kg (screws), 1.64 kg (AK70) | 0.80 kg |
| Plate raised | 0 | 0 (nests in the body) | 45 to 60 mm | 30 mm |
| Sideways tip angle | 19.5 deg | +0.0 deg | -0.9 to -1.1 deg | -0.6 deg |
| How the sheaths ride | fixed in the body | the whole cartridge (cup, sheaths, latch) swings up and back out of a pocket | the buried sheaths swing like a pendulum: +-57 mm at 20 deg, a 257 mm slot through the body | the sheaths sweep a 159 mm circle; the body is 150 wide |
| Verdict | **recommended** | possible later | not worth it | no |

What a hand can reach (arm 450 + hand 80 (est.), arm root at the plate rim, plate underside at 534). Positive = reach to spare, mm:

| Strategy | Arm root height | ground 200 ahead of the front feet | ground beside a front foot |
|---|---|---|---|
| fixed neck, standing | 554 | -59 | -63 |
| neck pitch 30 (pivot 60 under the plate) | 486 | +13 | -1 |
| neck bow hinge 30 (hinge at the body top, front) | 512 | +0 | -29 |
| plate 86 lower (keel or dock stroke) | 468 | +21 | +16 |
| legs: play bow (front hips to 45 %) | 362 | +133 | +108 |
| legs: crouch on all four (45 %) | 364 | +114 | +109 |
| legs: lie down on the belly | 244 | +214 | +207 |

- Standing with a fixed neck the hands do not reach the ground (-59 mm). A 30 deg neck pitch gains 72 mm. A leg bow gains 193 mm and lying down 273 mm. The legs do this job, plainly.
- Balance: a 30 deg neck lean moves the octopus CoM 60 mm and the centaur CoM 36 mm (8 points of front/rear share). The legs can shift the body further than that.
- The bow hinge moves the octopus CoM 101 mm forward at 30 deg and puts 76 % of the weight on the front legs.
- What the legs cannot do for free: hold a bow. A play bow costs about 11 N m at the knee against 7.6 N m rated (5.8 N m at the CyberGear, which its maker allows for about 700 s). Lying down costs nothing. A self-locking bow hinge would hold forever, which is its one real argument.
- Yaw: the octopus has eight arms around it and four headings, so a torso twist adds little. The rotor motor could turn the body on the latched hub (B only, not with horns), but it makes about 1.1 N m at 20 A (from KV 170), far below the 12 N m of arm work.
- A free gain worth more than any joint: sit the octopus lower. With the sheath ends allowed 86 mm below the belly (a keel), or with the bars at the 108 stroke, the plate drops 86 mm, the tip angle goes from 19.5 to 21.6 deg and the hands reach the ground standing. This is a body-level choice for the integrator; the receiver is the same part.

## 6. Structure, sealing, print layout

The receiver is a bolted cartridge of three printed bodies. It stands 124 mm above the body top and runs through the body to the belly. The bolt level is 39 mm below the body top. Inside the body the sheaths need a half-width of 68 mm of the 75 available (71 mm at the shank level, which is above the body).

Sheath inner section (radial x tangential, 0.8 mm clear of the seated blade): 13.3 x 37.8 under the funnel, 8.2 x 31.4 at the bolt, 5.8 x 27.7 at the tip. Wall 2 mm. The taper means the blade runs free on the way in and is held along its whole length when seated.

| Printed part | Qty | Material | Box mm | Orientation | Mass each g (est.) |
|---|---|---|---|---|---|
| Crown ring (collar, cup wall, pad seats) | 1 | PA-CF | 236 x 236 x 33 | seat face up, flat on the bed | 105 |
| Throat (deck, 4 funnels, upper sheaths, horn guides, wedge channels) | 1 | PA-CF | 192 x 192 x 89 | deck down on the bed, sheaths vertical | 215 |
| Sheath block (lower sheaths, bolt bores, cassette bay, body flange) | 1 | PA-CF | 150 x 150 x 104 | sheaths vertical | 165 |
| Draw horn | 4 | PA-CF | 34 x 8.4 x 95 | flat on the 34 face (layers along the pull) | 19 |
| Wedge bar | 4 | CF resin | 46 x 10 x 7 | flat | 3 |
| Bar bolt (slider + pressed dia 4 x 20 dowel) | 4 | CF resin + steel | 30 x 10 x 8 | flat | 5 |
| Cam disc | 2 | PA-CF | 92 x 92 x 5 | flat | 15 |
| Rim post | 4 | PA-CF | 32 x 14 x 48 | on its side | 6 |
| Seat pad | 8 | TPU 95A | 34 x 12 x 3 | flat | 1.5 |
| Belly cap with key handle | 1 | PETG | 120 x 120 x 20 | flat | 28 |
| Withers cap (storage, rain) | 1 | TPU 95A | 236 x 236 x 30 | upside down | 60 |

| Bought part | Qty | Spec | Mass each g | USD each (est.) |
|---|---|---|---|---|
| Feetech STS3215 servo (key shaft) | 1 | 0.98 / 2.94 N m, 12 V, 45.2 x 24.7 x 35 | 55 | 20 |
| GT2 pulleys 20T + 40T (bore 8), closed belt 6 mm | 1 | 2:1 to the key shaft; belt length from CAD | 14 | 8 |
| Key shaft: carbon tube 8 x 6 x 200 | 1 | stock tube, cams pinned with M3 | 8 | 4 |
| 688ZZ bearing 8 x 16 x 5 | 2 | key shaft | 4 | 1.5 |
| Dowel pin dia 4 x 20, hardened (ISO 8734) | 4 | bolt noses | 2 | 0.3 |
| Compression spring 0.5 x 6 OD x 35, 0.31 N/mm | 4 | bar bolts (catalogue part to pick) | 0.5 | 0.5 |
| Compression spring 0.7 x 7 OD x 33, 0.70 N/mm | 4 | wedge bars (catalogue part to pick) | 1 | 0.5 |
| Hall switch US5881LUA | 8 | Adafruit 158, 3.5 to 24 V, open collector | 0.1 | 2 |
| Magnet dia 3 x 2 N35 | 8 | one per bolt and wedge | 0.1 | 0.3 |
| Lever micro switch | 2 | seat confirm, opposite sides | 2 | 1.5 |
| Mill-Max 08xx rugged spring pin, 9 A | 4 | power, 2 per pole (part number from the PR 617 sheet) | 1 | 4 |
| Signal spring pins | 3 | CAN H, CAN L, heading ID | 0.3 | 1 |
| M3 x 8 shoulder / cap screws (cam followers) | 8 |  | 0.6 | 0.2 |
| M4 x 12 + heat-set inserts | 16 | crown to throat, throat to sheath block | 2.2 | 0.3 |
| M5 x 16 + inserts (body flange) | 8 | neck to the horse body | 4 | 0.4 |
| Wire, connector, conformal coat | 1 |  | 20 | 5 |

- Mass: printed 687 g (without the storage cap), bought 202 g, total 0.89 kg (est.). The first pass allowed 0.35 kg for the neck. Part of the difference replaces body structure, because the sheath block is the body's centre block.
- Stress: the hardest-loaded pad carries 218 N in the worst case, which puts 3.3 MPa in a 2 mm collar wall (PETG across layers 20 MPa, est.). Horn net section 4.9 MPa at 980 N. Wedge bar 36 MPa bending and 11.7 MPa bearing at 980 N. Bolt bore edge bearing capacity 1920 N.
- Water and dirt: the sheaths are open tubes from the deck to the belly, so rain and grit fall through and the blade pushes debris out ahead of it. The cup floor slopes into the four mouths. The pin block sits on the collar above the drain level. Bolt bores open into the sheaths, so the centre column needs a drain hole in the belly cap, the Hall switches a conformal coat and the servo a splash cover. No IP rating is claimed.
- Cap: a TPU lid over the cup for storage and rain, with clearance pockets for the horns. It is not needed for walking.

## For the overload monitor

| Item | Rating | Load |
|---|---|---|
| Key servo STS3215 | 0.98 N m rated, 2.94 N m stall, 12 V | 0.38 N m for 0.6 s per move; 0 at rest |
| Horn tie / octopus latch pin | about 980 N (est.) | 21 N trotting, 51 N arms working, 234 N worst |
| Bar bolt / bar eyelet | about 653 N (est.) | 0 N unless the horns fail |
| Rotor motor shaft (octopus) | 8.5 N m, 238 N axial (est.) | 0 in D |
| TPU pads | a few MPa (est.) | 0.062 MPa cinched, 0.55 MPa worst |
| Power pins, per pole | 12.6 A | 6.3 A walking share |
| Hall switches, 8 | 3.5 to 24 V, a few mA each | 5 V rail |

## Interfaces assumed

- Neck axis at x = -110, plate underside at z = 534 above the ground, body top at 410, belly at 310 (first pass, unchanged).
- Four sheaths pass through the body at (x, y) = (-110 +- 49.5, +- 49.5), turned 45 deg, to z = 306 (4 mm proud of the belly). The belly needs four open slots under them and a 120 mm access hole for the belly cap and T-key.
- The cartridge bolts to the body top with 8 x M5 and is steadied at the belly. The centre column (r 58) is taken by the key shaft, cams and servo.
- Supply: 12 V servo bus for one STS3215, 5 V for eight Hall switches and two micro switches, CAN to the horse computer.
- The horse levels the collar to about 2 deg before a dock from the air.

## Open items, ranked

1. Guest socket facts on the octopus: mouth flush and open at the plate underside, pin level +9, pin from the outboard wall, pin spring force, pin offset from mid chord. Option D stands on these.
2. Plate underside free at the eight pad positions and rim bare at the four post positions (arm roots are not modelled).
3. Plate height: 534 as now, or 86 lower by a keel or by docking at the 108 stroke. Gains 2.1 deg of tip angle and ground reach. Integrator's call.
4. Real blade twist and section along the span, for the sheath shape.
5. Wedge friction: bench test on printed parts to fix the spring and the preload (42 to 93 N over friction 0.3 to 0.1).
6. Rotor motor: bearing spacing, shaft steel and how the bell is retained in pull, to firm up the allowables (matters for B, for drone-to-drone docking, and as the backup path in D).
7. Elevator: force it can hold while the bars act as probes, and hub parking accuracy.
8. A dead octopus cannot be taken off by the horse alone: the octopus needs a manual release for its own pins.
9. Contacts: pad blocks on the octopus and the ideal-diode stage are not selected.

## What is estimated or not checked

- All loads come from a rigid-plate spring model with estimated stiffness. No FEA, no CAD, no collision check in 3D.
- Octopus CoM heights (60 and 150 mm), arm work moment (12 N m), eyelet capacity (980 N), elevator cinch (60 N) are the brief's estimates.
- Blade pitch along the span is my estimate; only "up to 9 deg" is given.
- Rotor motor allowables rest on an assumed 20 mm bearing spacing and a 400 MPa shaft allowable.
- Friction values (TPU 0.6, wedge 0.1 to 0.3), spring designs and Hall field values are calculated, not tested. Springs are sized by formula; catalogue parts are not picked.
- Masses are volume guesses. Prices other than the Hall switch and the Adafruit connector are guesses.
- The Mill-Max part number, the Adafruit magnetic connector rating and the STS3215 back-drive torque were not verified.
- Print strength across layers and creep of TPU and PA-CF under the standing preload are not checked.
- Leg pose ranges and the knee torque in a bow come from the first-pass leg numbers, not from the leg study.
- The Actuonix L16 figures are read from its datasheet table; the stroke and gear pairing should be confirmed before ordering.
- The 3D sketches are simplified stand-ins. The 2D sections are drawn to scale from the script's dimensions.

## Sources for the real parts

- MN605-S: https://store.tmotor.com/product/mn605-s-kv170-motor-navigator-type.html
- 626-2Z: https://www.mrosupply.com/bearings/2066941_626-2z_skf-bearing/
- L16: https://cdn.robotshop.com/media/F/Fir/RB-Fir-111/pdf/ActuonixL16Datasheet.pdf
- Hall: https://www.adafruit.com/products/158
- US5881: https://core-electronics.com.au/attachments/localcontent/US5881_rev007_451519e801f.pdf
- Mill-Max: https://www.mill-max.com/new_products/detail/79
- Adafruit 5358: https://www.adafruit.com/product/5358
