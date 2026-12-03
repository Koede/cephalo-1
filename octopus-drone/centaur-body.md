# Equo-1 body: spine frame, balance trim, power and electronics

Design study, not CAD. Every number here is printed by `body_study.py` (run it: about 3 s) and stored in `body.json`.
Sheets: `body_frame.png`, `body_trim.png`, `body_power.png`, `body_layout.png`.
Frame: x forward, y left, z up, origin on the ground under the front hip line. "d" is the distance behind the front hip line. Lengths in mm.

## Recommendation in short

- **Frame K, a keel ladder.** Two carbon tubes 25 x 22 x 490 run side by side under the whole body at y = +-68, z = 280. Two printed PA-CF girdles (shoulder and croup) stand on them and carry the hip modules. The neck block sits on a cradle and two saddles. Both tubes come out of one 1 m tube.
- **Rigid spine.** A waist joint would have to hold 7.7 N m just standing and costs about 1.1 kg. Kneel, walk and trot do not need it.
- **Ballast sled.** The two packs ride between the keel tubes on four split shoes. A Tr8x2 lead screw and one STS3215 move them 180 mm in 40 s and hold with no power. Alone the horse balances at 50.0 % front. Docked the front legs carry 61.3 %.
- **The docked target of 52 to 58 % cannot be reached by moving two packs.** It needs four packs on the same sled (58.1 %) or the neck 40 mm further back (55.8 %). No active tail.
- **Power: 6S direct bus**, two packs in parallel (the octopus packs), fuses per pack, per leg and main, an XT90-S loop key as the tail plug, Teensy 4.1 with two CAN buses of six actuators at 250 Hz.
- Horse 9.16 kg (est.), centaur 21.97 kg. Walk 114 W for 94 min, trot 209 W for 51 min on two packs.

## Interface assumptions

Taken as given: neck axis at d = 110, four sockets on r 70 turned 45 deg, bar tips at z 310, octopus 12.81 kg with its CoM at z 594, hips 440 apart at z 361, feet at y = +-170, leg option G (12 CyberGear, knee through a 2:1 belt).

Assumed leg mass: 1.34 kg per leg (0.30 structure + 0.06 belt + 3 x 0.317 actuators + 0.03 foot). If the legs get heavier the shares barely move (legs are symmetric fore and aft), the loads scale with total mass.

What the body offers and needs:

| To | Interface |
|---|---|
| Legs | Hip module face on each girdle end at y = +-115, z = 361, face normal along y, 4 x M5 through-bolts on a 44 mm square. Worst load on a face: 330 N vertical with the foot 55 mm outboard, 18.2 N m roll and 23.1 N m pitch (est.). Body half width 85.5 at the tubes, 115 at the yokes. One fused 14 AWG trunk and one CAN pair arrive at each hip. Chain abduction, hip, knee with XT30(2+2) leads and put a 120 ohm plug on the knee's free port. |
| Legs | Keep clear: the sled tray between the tubes, y within +-53, z 254 to 303, d 123 to 464 (four packs: d 36 to 532). Skids are the lowest point at z 252. Kneeling at 45 % leg length leaves 62 mm under them. |
| Neck | The neck block lands on four saddle tops at d = 55 and 150, y = +-68, z = 306, 8 x M5. Nothing of the neck below z 306: the tray passes under the sockets. The block must tie the two rear saddles together (there is no cross beam there): 798 N up on one side and down on the other in a 3 g side hit. Offered: 12 V at 3 A for the latch servo, CAN3 or a UART for a wired dock link. |
| Integration | Belly is now at z 252 (the brief's box ended at 310). Tubes run from x = +24 to -466. Packs slide out through a tail door. Each 10 mm of neck setback lowers the docked front share by 1.33 points. I do not know which radio the octopus carries. |

## Decision 1: frame architecture

Loads used (model mass 21.97 kg, front share 61.3 %): octopus weight x 1.4 at the withers; a trot on one diagonal with the front foot at 132 N and the rear at 83 N, both x 1.4; a 2.5 g landing on four feet and on one diagonal (front foot 330 N); a 3 g side hit, which puts 22.6 N m on the neck seat and 109 N m about the keel.
Method: a small 3D beam model in the script (12 x 12 frame elements, inertia relief so every load set is in balance, checked against the cantilever formulas). Printed members are box sections with E = 5 GPa (est.). Tube E = 90 GPa, G = 4.5 GPa (est.: the seller gives no values).

| Option | What it is | Frame mass (est.) | Twist stiffness | Neck sag, 2.5 g landing | Neck roll, trot | Worst stress (diagonal 2.5 g landing) | Cost | Pros | Cons |
|---|---|---|---|---|---|---|---|---|---|
| A printed monocoque | Three PA-CF box sections 150 x 100, 2 mm wall, bolted at flanges | 956 g | 2017 N m/rad | 0.50 mm | 0.01 deg | shell 1.6 of 20 MPa across layers; hip yokes 15.3 of 80 MPa | filament only | no fairings needed; stiff in twist | heavy; sockets cut the shell; hatches cost twist stiffness; no rail for a sled; three bolted joints |
| B dorsal + keel tube | Two 25 x 22 carbon tubes on the centreline, one above the other, through the middle of the neck block | 818 g | 846 N m/rad | 0.48 mm | 0.49 deg | carbon 84 of 250 MPa (est.), shear 16.3 of 30 MPa (est.); printed 15.3 of 80 MPa | one 1 m tube, about USD 37 | narrow body; lightest | needs the middle of the neck block; softest in twist; tube shear highest, and the seller says the tube is not made for torsion |
| C plate sandwich | Top and belly carbon plates 150 x 2, printed bulkheads between | 1043 g | 2750 N m/rad | 1.67 mm | 0.01 deg | carbon 47 of 250 MPa (est.), shear 6.1 of 30 MPa (est.); printed 15.3 of 80 MPa | CNC-cut plate, price not checked | stiffest in twist | heaviest; plate 530 long needs a cutting service; softest in bending between bulkheads; packs boxed in |
| K twin keel tubes | Two 25 x 22 carbon tubes side by side under everything, two printed girdles, withers cradle and saddles | 854 g | 1418 N m/rad | 0.26 mm | 0.36 deg | carbon 96 of 250 MPa (est.), shear 10.1 of 30 MPa (est.); printed 9.4 of 80 MPa | one 1 m tube, about USD 37 | tubes clear the neck sockets and the hip actuators; they are the sled rails; twist goes into the tubes as bending, not shear | body bottom drops to z 252; relies on the neck block to tie the rear saddles |

**Recommendation: K.** All four are stiff and strong enough, so the choice is packaging. K is the only one whose tubes miss both the neck sockets (they pass under them) and the hip actuators, and it gives the sled a straight rail for free. It also takes body twist as differential bending of two tubes 136 mm apart, which suits a 0/90 tube that its seller says is not made for torsion.

Frame K under each load case:

| Load case | Neck sag | Octopus CoM sideways | Neck roll | Tube bending | Tube shear | Girdle yoke | Clamp force / moment |
|---|---|---|---|---|---|---|---|
| stand x 1.4 | 0.14 mm | 0.00 mm | 0.00 deg | 12 MPa | 1.5 MPa | 2.5 MPa | 71 N / 0.8 N m |
| trot diagonal x 1.4 | 0.14 mm | 1.74 mm | 0.36 deg | 54 MPa | 5.7 MPa | 5.3 MPa | 262 N / 7.2 N m |
| landing 2.5 g, four feet | 0.26 mm | 0.00 mm | 0.00 deg | 21 MPa | 2.7 MPa | 4.5 MPa | 127 N / 1.5 N m |
| landing 2.5 g, one diagonal | 0.26 mm | 3.11 mm | 0.65 deg | 96 MPa | 10.1 MPa | 9.4 MPa | 468 N / 12.9 N m |
| side hit 3 g | 0.00 mm | 1.84 mm | 0.36 deg | 40 MPa | 4.4 MPa | 2.4 MPa | 98 N / 8.1 N m |

Joints of K (hand checks in the script):

- **Tube clamps.** Split PA-CF clamps 40 long, 2 x M4 through-bolts with nyloc nuts at 1.5 N m: 1875 N per bolt (est.), 3.75 MPa on the tube. With the worst load on top: 6.1 MPa against an estimated crush limit of 15 MPa. Friction holds 29.5 N m about the tube and 2356 N along it (mu 0.2, est.); the worst demand about the tube is 11.4 N m. If a clamp did turn, the pair of clamps still carries the roll as an up and down couple. Bolt head bearing 38 MPa of 60.
- **Hip faces.** 4 x M5 through-bolts: 469 N tension and 83 N shear per bolt in the diagonal landing, against 6390 N proof load (A2-70). Washer bearing 8.3 MPa of 60. No heat-set inserts in this load path (pull-out about 1200 N, est.).
- **Yoke root.** 33.7 N m from the diagonal landing gives 9.9 MPa in a 40 x 30 box with 3 mm walls. Limit 80 MPa in the layer plane.
- **Neck block bolts.** 8 x M5: 39 N each in the landing, 95 N in a 1 g stop, 200 N in the 3 g side hit.
- **Print splits.** Nothing is longer than 240 mm. Each girdle is one flat print, so yoke and posts are loaded in the layer plane.

## Decision 2: spine articulation

The body is a beam on two hip lines. Standing, it carries up to 11.5 N m at d = 110 and 7.7 N m at a waist placed at d = 250.

| Option | What it buys | What it costs |
|---|---|---|
| Rigid (recommended) | Kneel, walk and trot need no spine joint. Full stiffness at the neck. | Nothing. A rear-up to 30 deg puts the hind feet 176 mm ahead of the hips and needs 18.9 N m held at each hind hip (24.9 N m at 15 deg, 11.7 N m at 45 deg). The CyberGear peak is 12 N m, so a rear-up is a leg limit, not a spine limit. The body only balances over the hind hips at 67 deg. |
| One powered waist pitch joint | About +125 mm of stride in a bound with +-10 deg of flexion. Can lift the forehand. | About 1.07 kg (AK70-10 class actuator, bearing block, split frame; est.). Holds 7.7 N m all the time while standing and 25.4 N m to lift the forehand (16.8 kg at 154 mm). Cuts the sled rail. A bound loads each front foot to 297 N, 1.6 times the trot peak of 185 N, which the legs cannot give. |
| Passive compliant spine (roll) | Keeps four feet loaded on uneven ground: one foot on a 20 mm bump swings 71 N per foot on stiff position-controlled legs (mean foot load 54 N). | Not needed with torque-controlled actuators: legs set to 3 N/mm cut the swing to 14 N. Loses neck stiffness. |

**Recommendation: rigid.** The honest gain of a waist is a bounding gait, and the front legs rule that out first.

## Decision 3: centre-of-mass trim

The horse without packs is 7.41 kg with its CoM at d = 224, almost mid body. So the packs set the balance of the horse alone, and the octopus sets the balance of the centaur.

| Option | What it is | Docked | Alone | Trot foot load front / rear | Front hip pitch peak in a trot | Added mass | Actuator |
|---|---|---|---|---|---|---|---|
| F1 fixed, mid body | 2 packs fixed where the horse alone balances | 64.6 % | 50.0 % | 139 / 76 N | 13.6 N m | 0.00 kg | none |
| F2 fixed, croup | 2 packs fixed fully aft, no mechanism | 61.3 % | 42.2 % | 132 / 83 N | 13.0 N m | 0.00 kg | none |
| S2 sled, 2 packs | 2 packs on the keel sled | 61.3 % | 50.0 % | 132 / 83 N | 13.0 N m | 0.35 kg | STS3215 + Tr8x2 |
| S4 sled, 4 packs | 4 packs on the same sled (2 are octopus spares) | 58.1 % | 51.3 % | 135 / 97 N | 13.2 N m | 2.05 kg | STS3215 + Tr8x2 |
| T1 counterweight tail | F2 plus 0.5 kg on a boom 250 mm behind the rear hips | 58.7 % | 37.1 % | 129 / 91 N | 12.7 N m | 0.55 kg | none |
| T2 packs in a swing tail | 2 packs on a 250 mm arm at the croup: back when docked, folded forward alone | 54.8 % | 48.2 % | 118 / 97 N | 11.6 N m | 0.35 kg | CyberGear + 3:1 belt, holds 4.2 N m |
| S2 + neck at 150 | S2 with the neck axis 40 mm further back (integration change) | 55.8 % | 49.6 % | 120 / 95 N | 11.8 N m | 0.35 kg | STS3215 + Tr8x2 |
| S4 + neck at 150 | S4 with the neck axis 40 mm further back | 53.1 % | 50.9 % | 123 / 109 N | 12.1 N m | 2.05 kg | STS3215 + Tr8x2 |

Travel needed for the targets (c is the sled position, the centre of its shoe base):

| | 2 packs | 4 packs |
|---|---|---|
| Share change per 100 mm of travel, docked | 1.81 points | 3.31 points |
| Share change per 100 mm of travel, alone | 4.34 points | 7.22 points |
| Position for 50 % alone | d 203 | d 220 |
| Position for 58 % docked | d 566 (126 mm behind the rear hips) | d 387 |
| Position for 52 % docked | d 898 | d 569 |
| Travel from 50 % alone to 58 % docked | 363 mm (not possible inside the body) | 167 mm (fits the 180 mm rail) |
| Share at the two stops, docked | 64.6 to 61.3 % | 64.1 to 58.1 % |
| Share at the two stops, alone | 50.0 to 42.2 % | 51.3 to 38.3 % |

Other ways to move the share:

- **Neck setback** (integration's choice): docked share with the sled aft is 61.3 % at 110, 58.6 % at 130, 55.8 % at 150. At 150 the front hip-pitch peak in a trot falls from 13.0 to 11.8 N m, under the CyberGear's 12 N m.
- **Moving the front hip line forward** by 20 / 40 / 60 mm (longer wheelbase): 58.7 / 56.2 / 54.0 %.
- **Stance offset by the legs** (all feet 30 mm ahead of their hips): 54.5 % for only 1.8 N m held at each front hip while standing, but the hip-pitch peak in a trot rises to 16.4 N m in the first-pass leg model. Good for standing work, not for gaits.

What the sled can and cannot do: its whole travel is worth 2.9 N m of trim with two packs and 5.7 N m with four. The octopus landing shifts 7.6 N m, two arms working forward 12.0 N m (brief), a 10 deg slope 18.1 N m. So the sled is a slow trim for dock and undock, and the legs do the rest by shifting the body.

**Recommendation: S2 now, with the tray and rail sized for S4.** With two packs the sled buys the horse alone a level balance (50.0 % instead of 42.2 %) and docked it sits where fixed croup packs would (61.3 %). That is a modest gain for 0.35 kg and one servo. It becomes a real trim device with four packs (58.1 % docked), and the extra two packs are spares for the octopus. The four packs add weight almost only to the rear feet: trot foot load front 135 N against 132 N.

### The sled mechanism

- **Rails:** the keel tubes themselves. Four split PETG shoes, 20 long, two per tube, 50 apart. The shoes run between the rear withers saddle (d 134 to 166) and the croup clamp (d 420 to 460): d 168 to 238 forward, d 348 to 418 aft. They never cross a clamp, so the clamps are plain and the tubes are not drilled.
- **Tray:** two packs side by side between the tubes, z 254 to 303, under the neck sockets. Sled mass 1.75 kg with two packs, 3.45 kg with four.
- **Screw:** Tr8x2, one start, stainless, brass nut on a bridge over the packs, at y = 0, z = 318, d 190 to 452. Lead angle 5.2 deg against a friction angle of 8.8 deg (mu 0.15, est.): it locks for any mu above 0.088. Efficiency 0.36. Fixed end in two 608 bearings at the croup girdle; the nut floats sideways so the shoes take all side load.
- **Drive:** STS3215 in wheel mode at the croup, GT2 belt 60T to 20T. Screw 135 rpm, 4.5 mm/s, full travel in 40 s (90 turns). Direct drive would take 120 s. Force to move: 8.7 N (two packs, 15 deg slope, shoe friction 0.25 est.), 17.2 N with four; servo torque 24 / 48 mN m. Limit the servo to 0.5 N m in firmware: 181 N of thrust (stall would be 1065 N, more than the nut should see). Two end switches and turn counting; the turn count exceeds the servo's multi-turn range.
- **Loads (2 / 4 packs):** 2.5 g landing 43 / 85 N on the rails; kneeling 23 deg in that landing 17 / 33 N on the screw; 3 g side hit 52 / 101 N on the rails; 1 g stop 17 / 34 N and 3 g nose-on crash 52 / 101 N on the screw. Capacities: nut 825 N (est., 5 MPa on the thread), screw buckling 4511 N, 608 static 1370 N (catalogue), shoe pressure 0.04 MPa in the landing and 0.10 MPa in the side hit against 5 MPa (est.).
- **Cables:** the only cable that moves is the pack pair, 2 x 12 AWG silicone in a rolling loop of 20 mm radius, 193 mm long and 44 mm high, in the lane between the pack tops and the deck. Pack fuses ride on the sled.
- **Pack change:** drive the sled aft and pull the packs out through the tail door. With flat packs the sled cannot move, so the croup has an XT60 port that powers the bus from a fresh pack, and the screw end has a hex for a hand crank.

### Tail verdict

- **Counterweight tail (T1):** 0.5 kg on a 250 mm boom moves the docked share 2.6 points and leaves the horse alone at 37.1 %. Dead mass. No.
- **Packs in a swing tail (T2):** the strongest single mechanism on paper (54.8 % docked, 48.2 % alone) but it hangs both LiPo packs 250 mm behind the croup where a fall hits them first, and its joint holds about 4.2 N m all the time. No.
- **Active tail, one joint:** 0.2 kg at 300 mm (0.33 kg with an STS3250 and boom, est.). Swinging it 180 deg turns the body 3.8 deg (yaw inertia 0.83 kg m2, est.); the feet can make about 32 N m of yaw moment (est.). Swung fore and aft it shifts the share 1.2 points. Its pitch moment is 0.59 N m against 41.5 N m from the octopus about the rear hips. As a kickstand it carries nothing in a rear-up, because the centre of mass is ahead of the hind feet. No.
- What the tail is for instead: a TPU lanyard on the XT90-S loop key, so pulling the tail is the hard power cut.

## Decision 4: power and electrical architecture

**Bus voltage: 6S direct, 19.8 to 25.2 V.** The CyberGear manual gives 24 V rated, 16 to 28 V operating and 28 V maximum. Sag at the trot peak is 0.56 V (14.5 mOhm source: two 19 mOhm packs in parallel plus 5 mOhm for loop, key and fuses, est.), so the bus stays between 19.25 and 25.3 V. CubeMars lists the AK70-10 as 24/48 V rated without an allowed range; a 6S bus would run it below its 24 V rating at low charge (not checked further). The STS servos get 12 V from a buck.

**Packs:** two 6S 5000 mAh packs in parallel, the same packs the octopus uses, so they swap. Assumed XT90 on the packs, because the octopus draws far more than an XT60's 30 A per pack in hover; check the real connector. Packs must be within 0.1 V of each other before they are paralleled (hobby rule, not computed). Each pack has its own 30 A fuse on the sled.

**Currents** (verified Kt 0.87 N m/A rms and 0.45 ohm line; torques from the first-pass leg model at 21.97 kg and 61.3 % front):

| Gait | Copper | Work | Idle | Total | Bus current | Peak | Runtime 2 packs | Runtime 4 packs |
|---|---|---|---|---|---|---|---|---|
| stand | 13 W | 0 W | 20 W | 33 W | 1.5 A | 33 W, 1.7 A | 320 min | 607 min |
| walk 0.5 m/s | 62 W | 32 W | 20 W | 114 W | 5.1 A | 425 W, 21.8 A | 94 min, 2.8 km | 172 min, 5.1 km |
| trot 1.2 m/s | 82 W | 106 W | 20 W | 209 W | 9.4 A | 745 W, 38.7 A | 51 min, 3.7 km | 93 min, 6.7 km |

- Assumptions: copper loss from the rms joint torques; positive work = 0.25 x m g v (walk) and 0.35 x m g v (trot) at 85 % drive efficiency, no credit for regeneration (all est.); idle 20.3 W = 12 actuators at 18 mA standby (verified) plus 1.0 W each when enabled (est.), Teensy, sensors, radio, bucks; usable energy 178 Wh = 80 % of two packs. Peak = one diagonal with all joints at their peak torque at once plus 2.5 x the mean work, which is conservative.
- This lands close to the brief's guess (125 W, 85 min): total cost of transport 1.05 walking, 0.81 trotting.
- Get up from a kneel: 146 W, 7.4 A for 1.5 s.
- Each pack in a trot: 5.9 A rms, 19.4 A peak. Front leg trunk: 3.7 A rms, 20.6 A peak. Rear: 2.1 / 8.5 A.
- Stall: one actuator at 12 N m draws 179 W, 9.0 A from the bus; a stalled leg 27 A; all twelve 108 A.

**Wiring and protection:**

| Item | Choice | Rating | Load |
|---|---|---|---|
| Pack connector | XT90 | 45 A continuous, 90 A burst (Holybro table) | 5.9 A rms, 19.4 A peak in a trot |
| Pack fuse | 30 A blade, one per pack, on the sled | 30 A | as above |
| Pack loop | 2 x 12 AWG silicone, 0.35 m, rolling | 3.6 mOhm | 0.14 V drop at the peak, 0.50 W |
| Hard disconnect and pre-charge | XT90-S anti-spark loop key at the croup | 45 A (XT90) | inrush about 4.5 A for 10 ms through its resistor (5.6 ohm and 1.8 mF of actuator input capacitance, both est.) |
| Main fuse | 40 A | 40 A | 11.8 A rms, 38.7 A peak in a trot; 42.9 A peak with four packs aboard |
| Leg fuse | 20 A blade, one per leg | 20 A | front 3.7 A rms, 20.6 A peak; a stalled leg (27 A) blows it |
| Leg trunk | 2 x 14 AWG silicone, 0.6 m | 9.9 mOhm | 0.20 V drop at the peak, 0.14 W |
| Actuator connector | XT30(2+2), power and CAN in one lead (CyberGear manual) | 15 A continuous, 30 A peak (not verified) | whole front leg through the first connector: 3.7 A rms, 20.6 A peak |
| Aux rails | buck 24 to 12 V 5 A; buck 24 to 5 V 3 A | not verified | sled servo 0.3 A moving, 2.7 A stall (est.); 3 A spare for the neck latch |

**E-stop, two levels.** Level 1: a latching button on the croup, or loss of the radio heartbeat, makes the Teensy command a damped crouch and then send motor-off frames. Level 2: pulling the tail plug cuts the bus. The actuators then coast and the robot drops onto its skids (about 24 J). The CyberGear has no hardware enable line, so a hardware cut means cutting the bus. I looked at a Flipsky 120 A anti-spark switch for a button-operated cut and rejected it: it switches itself off after 20 minutes unless the output voltage moves, and it only takes a push button. Choosing a hardware power switch that an e-stop loop can open is an open item.

**Regeneration.** Braking current goes back into the packs: 10 A lifts the bus 0.10 V, to 25.29 V on full packs, under the 28 V limit. Nothing may open the bus while actuators brake under control: with the packs gone, the bus capacitance alone would be driven far past 28 V (the script gives 164 V for a full collapse, est.), so the drives would trip on over-voltage first. The manual names an over-voltage fault but no threshold. A 30 V TVS on each leg trunk is a cheap backstop for a blown leg fuse (est.).

**CAN.** 1 Mbit/s, 29-bit extended frames, 8 data bytes: 146 bits typical, 160 worst with stuffing; one command and one reply per actuator per cycle.

| Topology | Bus load, typical | Bus load, worst stuffing |
|---|---|---|
| 1 bus x 12 nodes @ 250 Hz | 88 % | 96 % |
| 2 bus x 6 nodes @ 250 Hz | 44 % | 48 % |
| 2 bus x 6 nodes @ 500 Hz | 88 % | 96 % |
| 3 bus x 4 nodes @ 500 Hz | 58 % | 64 % |
| 4 bus x 3 nodes @ 500 Hz | 44 % | 48 % |
| 4 bus x 3 nodes @ 1000 Hz | 88 % | 96 % |

Chosen: two buses of six nodes at 250 Hz (CAN1 front legs, CAN2 rear legs), which keeps the load under 60 %. The CyberGear closes its own position and damping loop, so 250 Hz is the outer loop only (to be confirmed in sim). CAN3 (the Teensy's CAN FD port) is spare for a wired dock link. Each bus runs knee to knee through the two hips of its pair; the Teensy taps it mid-bus on a short stub with its terminator switched off, and a 120 ohm plug sits on each knee's free port. Bus length about 1.3 m. For 500 Hz use four buses of three (44 %), which needs a fourth controller.

**Controller.** PJRC Teensy 4.1 (three CAN ports, one with CAN FD, no transceivers on board) with three Adafruit CAN Pal boards (TJA1051T/3, runs from 3.3 V, switchable 120 ohm). It is the horse's spinal cord: gaits, balance, sled, monitor. The octopus is the head and sends speed and posture. A Raspberry Pi with a CAN hat was the alternative: two buses, Linux timing jitter, several watts and a boot time, with nothing on the horse that needs Linux. Sensors: Adafruit BNO085 IMU on the deck; Adafruit INA228 (85 V, 20 bit) on the bus with a 1 mOhm external shunt across its 15 mOhm on-board shunt, which is good for only 10 A (bench-calibrate; est.); INA260 on the 12 V rail; two pack thermistors; the actuators report their own torque and temperature.

**Radio link to the octopus.** An ESP32-S3 board on a Teensy UART, ESP-NOW at 2.4 GHz (not verified, and I do not know the octopus's radio). Docked, a wired link through the collar is better; that needs two contacts from the neck agent. The heartbeat feeds e-stop level 1.

**Charging.** Swap packs through the tail door and charge them off the robot on the octopus's charger. Charging in place and topping up the octopus through the dock are possible later; neither is designed here.

## Decision 5: ratings table for the overload monitor

Loads are for two packs, sled aft, docked. "Knee" torque is on the motor side of the 2:1 belt. Frame stresses scale with the vertical load factor.

| Channel | Unit | Rating | Stand | Walk | Trot | Other cases | Source |
|---|---|---|---|---|---|---|---|
| bus voltage | V | 16 to 28 (CyberGear range) | 19.8 to 25.2 | sag 0.32 | sag 0.56 | regen +0.10 at 10 A | CyberGear manual (verified) |
| pack current, each (rms / peak) | A | 45 cont / 90 burst (XT90); 30 fuse | 0.8 | 3.2 / 10.9 | 5.9 / 19.4 | get up 3.7 | Holybro connector table (verified); fuse chosen here |
| main loop: XT90-S key, 40 A fuse, 12 AWG | A | 40 fuse; 45 cont (XT90) | 1.5 | 6.4 / 21.8 | 11.8 / 38.7 | get up 7.4; all stalled 108 | computed here; XT90 verified |
| leg trunk, front (rms / peak) | A | 20 fuse; 15 cont / 30 peak (XT30, not verified) | 0.4 | 2.0 / 12.7 | 3.7 / 20.6 | 3 stalled 27 | computed here |
| leg trunk, rear (rms / peak) | A | 20 fuse; 15 cont / 30 peak (XT30, not verified) | 0.3 | 1.1 / 4.9 | 2.1 / 8.5 |  | computed here |
| front abduction torque (rms / peak) | N m | 4 rated / 12 peak | 1.0 | 2.7 / 5.2 | 3.1 / 6.1 | get up 1.0 | CyberGear manual (verified); loads from the first-pass leg model |
| front hip pitch torque (rms / peak) | N m | 4 rated / 12 peak | 0.0 | 3.4 / 11.1 | 3.9 / 13.0 | get up 0.0 | CyberGear manual (verified); loads from the first-pass leg model |
| front knee (motor side of 2:1 belt) torque (rms / peak) | N m | 4 rated / 12 peak | 2.1 | 2.5 / 6.8 | 2.9 / 8.0 | get up 5.9 | CyberGear manual (verified); loads from the first-pass leg model |
| rear abduction torque (rms / peak) | N m | 4 rated / 12 peak | 0.6 | 1.7 / 3.3 | 1.9 / 3.9 | get up 0.6 | CyberGear manual (verified); loads from the first-pass leg model |
| rear hip pitch torque (rms / peak) | N m | 4 rated / 12 peak | 0.0 | 2.1 / 7.0 | 2.4 / 8.2 | get up 0.0 | CyberGear manual (verified); loads from the first-pass leg model |
| rear knee (motor side of 2:1 belt) torque (rms / peak) | N m | 4 rated / 12 peak | 1.3 | 1.6 / 4.3 | 1.8 / 5.0 | get up 3.7 | CyberGear manual (verified); loads from the first-pass leg model |
| front abduction winding heat (copper W at rms) | W | 14.3 at rated torque | 0.9 | 6.4 | 8.5 | trot peak allowed 640 s | Kt 0.87, 0.45 ohm line (verified); overload curve (verified) |
| front hip pitch winding heat (copper W at rms) | W | 14.3 at rated torque | 0.0 | 10.0 | 13.4 | trot peak allowed 0 s (over 12 N m) | Kt 0.87, 0.45 ohm line (verified); overload curve (verified) |
| front knee winding heat (copper W at rms) | W | 14.3 at rated torque | 3.8 | 5.6 | 7.5 | trot peak allowed 161 s | Kt 0.87, 0.45 ohm line (verified); overload curve (verified) |
| rear abduction winding heat (copper W at rms) | W | 14.3 at rated torque | 0.3 | 2.5 | 3.4 | trot peak allowed no limit | Kt 0.87, 0.45 ohm line (verified); overload curve (verified) |
| rear hip pitch winding heat (copper W at rms) | W | 14.3 at rated torque | 0.0 | 4.0 | 5.3 | trot peak allowed 145 s | Kt 0.87, 0.45 ohm line (verified); overload curve (verified) |
| rear knee winding heat (copper W at rms) | W | 14.3 at rated torque | 1.5 | 2.2 | 3.0 | trot peak allowed 1735 s | Kt 0.87, 0.45 ohm line (verified); overload curve (verified) |
| actuator temperature (front hip pitch, rise over air) | C | 75 warn / 80 fault |  |  | +35 K, leg moving (est.) | still air +69 K (est.) | CyberGear manual (verified); film coefficients est. |
| CAN bus load, each of 2 buses | % | 60 (rule of thumb); 1 Mbit/s | 44 | 44 | 44 | worst stuffing 48 | computed here |
| 12 V rail (sled servo, neck spare) | A | 5 (buck, not verified) | 0.1 | 0.1 | 0.1 | sled moving 0.3; servo stall 2.7 (est.) | est. |
| sled screw, axial | N | 825 nut (est.); 4511 buckling | 0 | 9 moving | 0 | kneel landing 17 (4 packs 33); 3 g crash 52 (101) | computed here |
| sled screw thrust bearing 608 | N | 1370 static (catalogue) | 0 |  |  | 3 g crash 101 (4 packs) | catalogue C0, not fetched |
| sled shoe pressure (4 shoes) | MPa | 5 (est.) | 0.01 |  |  | landing 0.04; side hit 0.10 (4 packs) | computed here |
| keel tube bending stress | MPa | 250 (est.) | 12 |  | 54 | landing 21; diagonal landing 96; side hit 40 | beam model here |
| keel tube shear (torsion + shear) | MPa | 30 (est.) | 1.5 |  | 5.7 | diagonal landing 10.1; side hit 4.4 | beam model here; seller: tube is not made for torsion |
| girdle and cradle stress (PA-CF, in the layer plane) | MPa | 80 | 3 |  | 5 | diagonal landing 9; side hit 4 | beam model here; project strength value |
| tube clamp pressure on the tube | MPa | 15 (est. crush limit) | 3.8 preload |  |  | worst case 6.1 | computed here |
| hip face bolt tension (4 x M5 through) | N | 6390 proof (A2-70) |  |  |  | diagonal landing 469 | computed here |
| neck block bolts (8 x M5) | N | 6390 proof (A2-70) | 16 |  |  | landing 39; 1 g stop 95; 3 g side 200 | computed here |
| carry handle | N | 450 (est.) |  |  |  | horse alone 180; whole centaur 431 | computed here |
| pack temperature | C | 60 (est.) |  |  |  | pack heat in trot 0.7 W each | est. |

Two channels are already over or near their rating in a trot, both from the first-pass leg model, which is conservative:

- Front hip pitch: 3.9 N m rms (rated 4) and 13.0 N m peak (limit 12). Neck at 150 brings the peak to 11.8 N m.
- Its winding makes 13.4 W. As a bare can that is +69 K in still air (h = 10 W/m2K, est.) and +35 K on a moving leg (h = 19 W/m2K from a cross-flow formula at 1.5 m/s, est.). The warning is at 75 C. In still air a bare can sheds only 9.7 W for a 50 K rise, which is 3.3 N m continuous, less than the 4 N m rating. Printed mounts do not help. Thermal time constant about 817 s (est.).

## Decision 6: mass, CoM, stability and the look

Docked, sled aft:

| Item | kg | d behind front hips, mm | z, mm | Source |
|---|---|---|---|---|
| legs front (2) | 2.682 | 0 | 310 | 0.30 structure + 0.06 belt + 3 x 0.317 + 0.03 foot each (baseline G) |
| legs rear (2) | 2.682 | 440 | 310 | same |
| keel tubes (2) | 0.174 | 221 | 280 | 25 x 22 x 490, 178 g/m (verified) |
| girdle front | 0.150 | 0 | 340 | PA-CF, est. |
| girdle rear | 0.150 | 440 | 340 | PA-CF, est. |
| withers cradle + 2 saddles | 0.100 | 103 | 295 | PA-CF, est. |
| neck socket block | 0.350 | 110 | 420 | brief (neck agent's part) |
| deck + lid | 0.080 | 305 | 350 | PETG, est. |
| handle tube + mounts | 0.040 | 320 | 425 | 16 x 14 tube, est. |
| fasteners | 0.080 | 220 | 330 | est. |
| sled tray, shoes, nut | 0.130 | 383 | 285 | PETG, est. |
| sled drive | 0.221 | 430 | 325 | screw 76 g, nut, 2 x 608, STS3215, belt, mount (est.) |
| electronics | 0.250 | 310 | 360 | est. |
| wiring + connectors | 0.250 | 220 | 330 | est. |
| fairings + skids | 0.200 | 220 | 360 | PETG 1.2 mm + TPU, est. |
| packs (2) | 1.620 | 383 | 280 | 6S 5000 mAh, 0.81 kg each (brief) |
| octopus | 12.810 | 110 | 594 | brief |

Totals: horse 9.16 kg, centaur 21.97 kg with the CoM at d = 170, z = 477. The brief's first pass had 8.6 kg and 21.4 kg; the difference is the sled and its drive, the fairings and more wiring.

| State | Mass | CoM d / z | Front share | Tip side / forward / back | Braking limit | Stand load per foot front / rear | Sway before a front foot lifts |
|---|---|---|---|---|---|---|---|
| docked, sled aft | 21.97 kg | 170 / 477 mm | 61.3 % | 19.6 / 19.6 / 29.5 deg | 0.36 g | 66 / 42 N | 50 mm |
| docked, sled forward | 21.97 kg | 156 / 477 mm | 64.6 % | 19.6 / 18.1 / 30.8 deg | 0.33 g | 70 / 38 N | 59 mm |
| alone, sled forward | 9.16 kg | 220 / 313 mm | 50.0 % | 28.5 / 35.1 / 35.1 deg | 0.70 g | 22 / 22 N | 20 mm |
| alone, sled aft | 9.16 kg | 254 / 313 mm | 42.2 % | 28.5 / 39.1 / 30.7 deg | 0.81 g | 19 / 26 N | -1 mm |
| docked, 4 packs aft | 23.67 kg | 184 / 463 mm | 58.1 % | 20.2 / 21.7 / 28.9 deg | 0.40 g | 68 / 49 N | 42 mm |
| alone, 4 packs forward | 10.86 kg | 214 / 308 mm | 51.3 % | 28.9 / 34.8 / 36.2 deg | 0.70 g | 27 / 26 N | 23 mm |

"Sway" is how far the body must shift toward the support triangle, with a 20 mm margin, before a front foot can lift in a slow walk. Lifting a rear foot needs no sway when docked (the CoM is 30 mm inside the triangle).

Where things live:

- **Packs:** on the sled between the keel tubes, the lowest heavy items on the robot.
- **Deck** (PETG tray at z 349, between the neck block and the croup girdle): power board with fuses, shunt and bus bar; Teensy and CAN Pals; IMU near the centre; the two bucks; radio. A lid closes it.
- **Wiring:** leg trunks run along the keel tubes to each girdle. The pack loop is the only moving cable.
- **Cooling:** the deck is open at both ends under the barrel shells; electronics dissipate about 3.1 W. Pack heating in a trot is 0.7 W each. The actuators are the thermal problem (see above): leave them in the airflow, no covers over the hips.
- **Handle:** a 16 x 14 carbon tube from the neck block to the croup girdle, top at z 440. Lifting the horse alone with a x2 jerk is 180 N and 65 MPa in the tube; the whole centaur 431 N and 155 MPa. Not counted in the frame stiffness.
- **Look:** chest shell, two barrel sides and a croup shell with the tail door, about 200 g together in 1.2 mm PETG, clipped to the girdles and tubes. TPU sternum skids under both girdles. The lanyard on the loop key is the tail.

## Components

Rough total without the twelve leg actuators: USD 589.

| Qty | Part | Line cost, USD (rough) | Status |
|---|---|---|---|
| 1 | Carbon tube 25 x 22 x 1000, roll wrapped (Easy Composites) | 37 | verified: 178 g/m, 0/90, GBP 29.20; both keel rails from one tube |
| 1 | Carbon tube 16 x 14 x 300 (handle) | 12 | not verified |
| 1 | Tr8x2 lead screw 300 + brass nut (VXB pack of 2) | 50 | verified: 1 start, 2 mm lead, SUS304; cut to 250 |
| 2 | 608 bearing | 4 | catalogue part |
| 1 | Feetech STS3215 (sled) | 25 | project standard servo; price est. |
| 1 | GT2 pulleys 60T + 20T, 6 mm belt loop 200 | 12 | est. |
| 2 | 6S 5000 mAh LiPo (same as the octopus) | 140 | brief; price est. for two |
| 1 | PJRC Teensy 4.1 (Adafruit 4622) | 32 | verified: 3 CAN (1 FD), no transceivers on board; price est. |
| 3 | Adafruit CAN Pal TJA1051T/3 (5708) | 12 | verified: 3.3 V supply, switchable 120 ohm; price est. |
| 1 | Adafruit BNO085 IMU (4754) | 25 | not verified |
| 1 | Adafruit INA228 power monitor (5832) + 1 mOhm shunt | 20 | verified: 85 V, 20 bit, 15 mOhm on board (10 A); external shunt est. |
| 1 | Adafruit INA260 (4226) on the 12 V rail | 10 | not verified |
| 1 | XT90-S anti-spark loop key + XT90 pack leads | 15 | XT90 45 A cont / 90 A burst verified; resistor value est. |
| 1 | Fuses: 2 x 30 A pack, 1 x 40 A main, 4 x 20 A leg, holders | 25 | sizes chosen here |
| 1 | Buck 24 to 12 V 5 A, buck 24 to 5 V 3 A | 30 | not verified |
| 1 | ESP32-S3 board for the radio link (ESP-NOW) | 18 | not verified |
| 1 | E-stop: latching mushroom button + lanyard | 12 | est. |
| 1 | Silicone wire 12 / 14 AWG, XT30(2+2) leads, twisted pair | 35 | est. |
| 1 | M4 / M5 A2 bolts, nyloc nuts, washers, M3 inserts | 20 | est. |
| 1 | Filament: PA-CF 0.6 kg, PETG 0.5 kg, TPU 0.05 kg | 55 | est. |

Second source for the tube if the 0/90 one is not liked in twist: Rock West PBRT-2022 pullbraided 20 x 22 mm, 2 m long, listed at USD 97.49 on clearance. It would need new section numbers.

## Print layout

About 927 g of prints (est.). Everything fits a 256 mm bed with parts under 240 mm.

| Part | Material | Bounding box, mm | Orientation | Mass each (est.) |
|---|---|---|---|---|
| Girdle (x 2: shoulder, croup) | PA-CF | 240 x 132 x 40 | flat, x up: yoke and posts load in the layer plane | 150 g |
| Withers cradle, front | PA-CF | 176 x 46 x 36 | flat, x up | 50 g |
| Withers saddles, rear (x 2) | PA-CF | 46 x 40 x 32 | flat | 25 g |
| Tube clamp caps (x 12) | PA-CF | 46 x 40 x 16 | flat | 6 g |
| Sled tray, 2 packs | PETG | 164 x 110 x 52 | floor down | 90 g |
| Sled shoes, split (x 4) | PETG | 36 x 36 x 20 | bore vertical | 5 g |
| Nut bracket + loop arm | PA-CF | 60 x 40 x 50 | flat | 15 g |
| Screw bearing block + servo mount | PA-CF | 90 x 60 x 50 | flat | 30 g |
| Deck (electronics tray) | PETG | 236 x 124 x 30 | floor down | 60 g |
| Deck lid | PETG | 236 x 124 x 12 | top down | 20 g |
| Chest fairing | PETG | 200 x 130 x 90 | nose up | 50 g |
| Barrel side (x 2) | PETG | 240 x 115 x 30 | outside down | 40 g |
| Croup fairing + tail door | PETG | 200 x 130 x 80 | tail up | 40 g |
| Sternum skids (x 2) | TPU 95A | 150 x 30 x 18 | flat | 15 g |
| Handle mounts (x 2) | PA-CF | 50 x 30 x 30 | flat | 10 g |

## Open items, ranked

1. **Neck block interface.** The frame assumes the neck block sits on four saddles at z 306 with nothing below, and ties the rear saddles together. If the neck agent's sockets or latch reach below z 306, the tray height or the tube height must change.
2. **Front hip pitch in a trot** is over its peak torque and near its thermal limit. This is the legs' problem, but the body can help: neck setback is worth 1.33 points per 10 mm.
3. **Hardware power cut.** No device chosen that an e-stop loop can open under load at 25 V and 40 A. Today the hard cut is the tail plug.
4. **Tube properties.** E, G and strength of the 25 x 22 tube are estimates; the seller publishes none and says the tube is not made for torsion. Bench test: clamp two tubes in printed girdles and twist the pair.
5. **Clamp crush and slip** on a 1.5 mm wall tube: bench test the 1.5 N m bolt torque before trusting it.
6. **Four packs.** The tray then reaches from d 36 to 532: it passes under the front cradle, whose cross beam must become two saddles and a belly strap, and it sticks out behind the croup.
7. **Screw self-locking under vibration.** Static numbers say it holds; a trot shakes it. If it creeps, add a detent or hold the servo.
8. **Octopus radio and pack connector** are unknown to me.
9. **Shoes on carbon:** wear and stick-slip of PETG on a ribbed roll-wrapped surface, not checked. An igus-type liner is the fallback.

## Estimated, and not checked

- All masses of printed parts, electronics and wiring; the leg mass; all prices except where the BOM says verified.
- Tube E, G and allowable stresses; PA-CF modulus; clamp friction; crush limit; insert pull-out.
- The beam model is a stick model. Printed parts are single box beams. No local stress at holes, clamps or layer lines. No buckling of the thin tube wall at the clamps. No fatigue. No dynamics.
- Leg torques are the brief's first-pass model (vertical foot force only). Mechanical work in the gaits is a cost-of-transport guess. Actuator idle power when enabled, input capacitance and the XT90-S resistor are guesses.
- Film coefficients for actuator cooling; actuator thermal mass.
- Not checked: collisions with the legs' final geometry and the neck's final geometry; cable routing through the hips; EMC; the sled's end switches; water and dust; what happens to the packs in a belly landing on a rock (skids only).
- Not verified by search: XT30 rating, BNO085 and INA260 listings, the buck converters, the ESP32 board, the handle tube, prices marked est.
- Note for legs and integration: the CubeMars page I fetched lists the AK70-10 at 621 g; the brief says 521 g.

## Sources (fetched 2026-11-14)

- Xiaomi CyberGear manual (voltage range, Kt, resistance, currents, standby, overload curve, CAN, connector): https://aifitlab-wiki.super.site/xiaomi-cybergear-docs/xiaomi-cybergear-micro-motor-user-manual
- CubeMars AK70-10 (24/48 V rated, no range given): https://www.cubemars.com/goods-1031-AK70-10.html
- Connector ratings XT60, XT90 (Holybro): https://docs.holybro.com/power-module-and-pdb/power-module/connector-and-wire-rating
- Easy Composites 25 mm roll wrapped tube (25 x 22, 178 g/m, 0/90, GBP 29.20, not for torsion): https://www.easycomposites.co.uk/25mm-roll-wrapped-carbon-fibre-tube-metric
- Rock West PBRT-2022 pullbraided tube: https://www.rockwestcomposites.com/pbrt-2022.html
- PJRC Teensy 4.1: https://www.pjrc.com/store/teensy41.html
- Adafruit CAN Pal (reseller listing): https://shop.pimoroni.com/products/adafruit-can-pal-can-bus-transceiver-tja1051t-3
- Adafruit INA228 guide: https://learn.adafruit.com/adafruit-ina228-i2c-power-monitor
- VXB Tr8x2 lead screws with brass nuts: https://vxb.com/products/two-300mm-tr8x2-lead-screws-with-t8-brass-nuts-for
- Flipsky anti-spark switch (rejected): https://flipsky.net/products/anti-spark-switch-v1-0
