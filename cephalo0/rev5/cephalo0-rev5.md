# Cephalo-0 rev 5: arm geometry of record, group A exit hinge, stance change, features, MuJoCo arm models

Date 2026-12-06. Folder `cephalo0/rev5`. Originals (`cephalo0/`, `arms/`, `body/`, `cephalo3/`) were copied, never edited.
Run commands and a file list are in `README.md`. The numbered requests to the other engineers are in `changes_for_others.md`.
Tags: [CAD] measured on the solids, [calc] hand number, [sim] MuJoCo run, [repo] read from a repo file, [assumed], [recall]. No part numbers are invented; servo data are the repo table.

## 1. Result in six lines

1. Group A (arms 0 and 2) now has ONE exit hinge (joint 2, polar 54 deg, on the rev 4 tie plane z = -85.52 mm). It swings 60 deg for the propeller and 134 deg for the leg. Joint 3 is an ordinary knuckle. Group B (arms 1 and 3) keeps its two hinges.
2. In the MuJoCo model arms 0 and 2 now work: the crank swings the leg to -133.95 deg (target -134.0), stand-up lifts a quarter of the robot (11.6 N) by 55.6 mm with 12.0 N in the foot, the servo peaks at 2.47 N m (50 % of stall), and the leg holds unpowered with 0.24 mm sag [sim]. In rev 4 the same arm ended at -145.2 deg and lifted 0.0008 mm with 6.0 N in the foot [repo arms/sim_results.json].
3. Biggest open problem: the coupler slot cut into A segment 2 breaks the 1.2 mm skin rule at the hinge-end rim by a notch of 66 to 68 mm3 (wall 0.03 mm). The ball is still flush (no vertex outside R150), but one rule is broken locally. It is the one OPEN line in the CAD suite (153 of 154 pass). See section 5.
4. The body check suite passes with the rev 5 pocket parts: 53 body checks PASS, 4 of 4 ARMS-IF PASS, after moving the A crank servo, the A lock selector and the B lock selector (section 7).
5. Upstream numbers barely move: seams 63.8 and 86.6 deg, tie planes, rotor planes and B blade are unchanged; A blade inner radius 107.7 to 102.7 mm; propeller diameter 726.7 to 726.3 mm (section 6).
6. Not done or not proven: lock cams and bolt housings (only the bores are cut), the old `arms_checks.py` (replaced by 44 new sim checks), any bench test, and the strength of the printed lugs (section 10).

## 2. The choice for group A, and why

Problem in rev 4 [repo arms/sim_results.json, arms/cephalo0-arms.md]: A had two hinges, the propeller exit (joint 2) and then the leg exit (joint 3). In leg mode joint 2 was held by a lock with 0.3 mm of play, and that play sat in the ground loop of the crank-rocker. With 0.3 mm of play the leg ended at -145.2 deg (target -157), the table error was 16.7 deg, the stand-up lift was 0.0008 mm and the foot carried 6.0 N instead of 11.6 N. A 0.1 mm preload still gave only 7.6 mm of lift. Nothing held joint 3 against the cord either.

Options I looked at:

| option | what it needs | result |
|---|---|---|
| swap the hinge order (leg hinge first, propeller hinge second) | the propeller hinge moves to joint 3 at polar 66 deg | 66 deg is 2.2 deg past the cap seam at 63.8 deg [CAD], and the A rotor plane moves up from z = -85.5 mm to about -61 mm (-150 cos 66 deg [calc]). That changes the blade radii and the seam, which are flight and body inputs. Not built here. Rejected on upstream cost. |
| ONE exit hinge for both swings | one wide hinge, 134 deg of swing | CHOSEN. No hinge in the ground loop, so no lock play there. |
| zero-play wedge lock on joint 2 | a third lock motion and a preload to 0.1 mm or better | The rev 4 sim shows a 0.1 mm preload still gives only 7.6 mm of stand-up lift [repo arms/sim_results.json, key -0.1], about 7 times short of the 55.6 mm that rev 5 reaches [calc]. A printed part will not hold 0.1 mm. Not built. Rejected. |
| ground the crank on the segment between the hinges | the 74.5 g servo rides on the blade segment | The servo is 24.7 mm thick and the segment is 21.4 to 22.6 mm thick [CAD joint table]. It also adds 0.0745 kg x w^2 x 0.135 m = 274 N of root pull at hover and 469 N at 2060 rpm [calc]. Rejected. |

The swap and the wedge were judged from hinge positions, seams and the rev 4 sim numbers; I did not build or simulate them. The single hinge was built, checked on the solids and simulated.

The new hinge (`rev5_joints.py`, kind `exit`) [CAD]:

* pin axis 4.5 mm below the skin, barrel radius 15 mm, steel pin Ø4, brass bush OD 6, clearance 0.3 mm to the socket.
* The downstream (swinging) segment has one wide outer lug, y 23.9 to 40 mm (16.1 mm). The coupler slot, the lever pin, the stop insert and the lock bores all live in that lug.
* Free over the whole 134 deg swing (zero overlap, 1 deg steps). First contact between the barrel and the neighbour is at 152.5 deg, so the margin is 18.5 deg. Group B joint 1 first contact is at 133.0 deg (84 deg swing, margin 49 deg).
* Cost: wall under the barrel is 3.1 mm (limit 1.2) [CAD joint table], the pin shear is 31.8 MPa and the bush bearing 24.9 MPa at the joint-table load [calc].

Leg posture (stance change in `rev5_joints.py`): palm relief 0 (was 18 deg), leg curl 12 deg per knuckle (was 6), back stop 0.5 deg (was 2.0), flexion stop = the stowed end faces. First leg heading A 74.0 deg, B 84.0 deg. Result [CAD]: feet level within 0.1 mm, lowest point z = -210.2 mm, belly clearance 60.2 mm, foot circle radius 267.8 mm (arms 264.7 and 271.0), tip angle 42.0 deg, maximum reach 303.5 mm. The flexion stop seats 2.5 deg past the curl with 48 to 391 mm3 of overlap per knuckle (smallest at the tip knuckle), so the load presses the faces together and the cord is not needed in stance.

## 3. What is cut in the CAD (all in `rev5_features.py`, applied through the hook in `rev5_joints.build_group`)

| feature | A (arms 0, 2) | B (arms 1, 3) |
|---|---|---|
| cord channel Ø1.6, wall >= 1.2 | joints 2 to 6, straight, y = 0, lever 15.5 at the exit hinge and 10.5 at knuckles | joints 0 to 4, lever 3.9 at the root hinge, 10.9 at the swing hinge, 10.5 at knuckles |
| cord guide | Ø1.6 channel in segment 1 to the fairlead G (86.1, -92.4); Ø2 radial hole in the body floor to 8 mm under it | Ø2 hole in the body from the hinge face point (133.5, -59.4) toward (104.2, -49.7) |
| coupler | crank radius 12.10, coupler 50.67, lever pin 13.3 mm from the hinge at -5 deg, crank axis (74.0, -58.0) | crank radius 9.78, coupler 51.77, lever pin 10.0 mm, crank axis (99.1, -25.8) |
| coupler slot and floor slit | slot in segment 2 (plate 5.0 mm at y = 27.9, 0.3 mm clearance), slit in the body floor | slot in segment 0 (plate 6.0 mm at y = 0), slit in the body floor, and the plate path cut through the body's centre ear at the proud hinge (ear keeps two parts 4.7 mm wide) |
| lock bores Ø4.4 for Ø4 bolts | L2: two bores (stowed and propeller) at 10.5 mm from the pin, y 34 to 40 | L0: two bolts, +y and -y, blind bores in segment 0 at 24 mm, y 32 to 40. L1: two bores (stowed, propeller) at 6.2 mm, y 23.9 to 31.9 |
| hard up-stop pad | steel insert Ø6 in the propeller bore of the exit hinge lug | the existing arc-groove stop of the swing hinge, unchanged from rev 4 (no pad added) |
| bolt bores in the body wall | Ø4.4, y 40 to 62, at (109.2, -79.4) | Ø4.4 at (126.5, -39.4) both sides and (136.3, -29.0) |
| torsion spring seats on tail knuckles | joints 7, 8, 9 | joints 5, 6 |
| pin retention | ring groove 0.4 deep, 0.7 wide, 1.2 mm from each pin end, every pin | same |

Checks: `rev5_checks.py` is a copy of `cephalo0_checks.py` with every applicable old check kept and the feature checks added: 154 output lines against 112 in the old file (`cephalo0_checks_out.txt`), a net 42 more. Some old lines were replaced because their subject changed: the palm-relief-closes checks (relief is 0, now flexion-stop seating checks) and the A joint 3 leg-swing range (joint 3 is a knuckle now). No limit was loosened. The line-by-line mapping of old to new was not tabulated. Result: 153 pass, 1 OPEN (section 5). Output in `rev5_checks_out.txt`, `rev5_checks.json`.

Includes: flush ball (no vertex outside R150, only the proud B root hinge ears), wall >= 1.2 mm, 0.3 mm running clearance, one piece per segment with every feature, no overlap of pins, bushes, lever pins and stop inserts with any segment, coupler plate swept through the whole leg swing against all posed segments and the body, bolts extended and retracted against segments and body, joints swept in 1 deg steps, rotor sweep rings, level feet, deployment in three joint orders.

## 4. MuJoCo arm models (`mjcf_gen.py`, `arms_sim.py`; `mjcf/*.xml`, `sim_traces/*.npz`, `sim_results.json`)

Joints move only by actuator commands and loads. Nothing is posed by script except the initial stowed state; the tendon geometry check (`arms_tendon_check.py`) sets angles by hand on purpose and says so. Hinges sit on the real pin axes; stops are joint ranges measured on the solids; the cord is one spatial tendon with wrap cylinders at the lever radii; the winch is a slide joint with the STS3215 torque-speed line and the spool inertia; the crank servo is the STS3250 line; the coupler is a connect constraint to the lever pin; the lock bolts are slide joints with capsules against jaw boxes with 0.3 mm of play.

Group A, propeller cycle [sim]:
* stowed hold: max |q| 0.014 deg. Bolt L2 retracts (8 mm). The crank swings the exit hinge from 0 to -59.99 deg (stop at -60.1) with a peak crank torque of 0.27 N m while the winch pays out in step. L2 extends into the propeller bore. The crank servo is then switched off for the rest of the cycle (zero volts, only its back-EMF damping left), so the bolt and the stop carry everything. The crank stays at 76.03 deg at hover and 76.02 deg at 2060 rpm (linkage value 76.17 deg), held by the stop through the coupler. The coupler carries 10 N at hover and 18 N at 2060 rpm in flight [sim, `prop_cycle_A.hover.coupler_F_N`]: that is the centrifugal load of the crank and coupler links (9 g in all, as in the parts list [assumed]). By the linkage geometry it is 0.1 to 0.2 N m on the crank axis (11.6 mm lever arm at the propeller pose [calc]). It is small, but it is not zero, so the crank servo is NOT what keeps the blade out; the stop and bolt do.
* 200 rpm with the cord taut: cord tension 76.8 N; the swing hinge j2 gives 1.4 deg (-58.6) and knuckle j3 yields to -11.9 deg because the cord is elastic (EA 2.5e4 N [assumed]); j4 to j6 stay curled (0.0, 0.1, 0.1 deg). The tail knuckles j7, j8, j9 are not on the cord and open against their torsion springs at this speed (-12.6, -11.8, -2.9 deg). Payout of 29.0 mm lets j3 to j6 open to the back stops (-12.5 deg) at t = 14.4 s. With the rotor at rest the tail knuckles settle at -2.6, -1.0 and -0.2 deg (spring against gravity), and they go to the stops again at hover (-12.5 to -12.6 deg).
* Hover 1575 rpm: exit-hinge pin load 1177 N against the hand number 1169 N (0.7 % over). The stop carries 0.49 N m, the L2 bolt 0.0 N, the cord is slack by 3.8 mm. Max rpm 2060: pin load 2014 N against 2000 N hand (0.7 % over), stop torque 0.75 N m, pad force 68 N at 11 mm radius. Worst pin-load error over all 8 joints 0.7 %. The pad stays sized for the task's 1.77 N m and 2.1 kN, which is 2.4 times the sim stop torque. Open: the hand net moment about the exit pin (centrifugal offset, lift, gravity) is -2.8 N m at hover [calc, `loads.json`], 5.8 times what the stop carries in the sim (0.49 N m); rev 4 had the same gap (hand -2.8, sim 0.42 N m [repo arms/sim_results.json]). I did not reconcile the two, so the 1.77 N m pad is the conservative number and the sim stop torque is not proof of a lower load.
* Return: cord reel-in curls the knuckles in 1.3 s, the bolt retracts, the crank swings the hinge back with the winch in step, the bolt re-extends. Max |q| 0.09 deg, last segment max radius 149.38 mm (skin 150).

Group A, leg cycle [sim]: bolt L2 retracts, the crank drives the exit hinge to -133.95 deg in 4.4 s (table error 0.14 deg), crank torque peak 0.29 N m, winch 48.5 N. Servo unpowered for 1 s: -133.94 deg. Stand-up (quarter of the robot, 11.6 N on the floor, rotor mass 0.854 kg): first foot contact at swing -111.2 deg, body up 55.6 mm, foot force 12.0 N, servo peak 2.47 N m, coupler force peak 375 N, unpowered sag 0.24 mm. Crank backlash 0.5 deg gives a swing error of 0.051 deg at the leg end, 0.066 deg at the stowed end and 0.46 deg mid-swing [calc from the linkage]. That is the toggle: the leg end no longer depends on any lock play.

Group B [sim]: propeller cycle as in rev 4 (swing 84.13 deg to the stop, latch L1, pin loads at every joint within 0.6 % of hand at 1805 and 2060 rpm, cord slack 4.0 mm). The B body-hinge bolts carry 1047 N and 807 N at hover (44.5 N m at 24 mm) and 1369 N and 1050 N at 2060 rpm (58.1 N m). The task's hand numbers are 41 to 53 N m, so the model is 8 to 10 % above the hand numbers at hover and at max rpm. With 0.3 mm of play the body hinge opens -2.29 deg at hover; with zero play -1.58 deg; 0.3 mm over 24 mm is 0.72 deg of that, the rest is the soft contact of the model. Leg: swing -155.88 deg (target -156.0), servo peak 1.10 N m, unpowered hold -155.94 deg. Stand-up: first contact at -130.5 deg, lift 55.8 mm, foot 12.2 N, servo peak 2.82 N m (58 %), coupler force peak 1279 N (657 N peak during the unloaded swing), unpowered sag 0.52 mm.

Lock-play sensitivity (`lock_gap_sensitivity` in sim_results.json): A L2 bolt force at hover is 0.0 N with 0.3 mm of play, 13.5 N at 0.05 mm, 35.3 N at 0.00 mm; the hinge angle moves by 0.01 deg. B body-hinge bolts: 1047 and 807 N at 0.3 mm, 1043 and 809 N at 0.05 mm, 1046 and 807 N at 0.0 mm. Play does not change the loads; it changes the blade tilt (0.72 deg per 0.3 mm).

Checks of the model: `rev5_sim_checks.py` gives 45 of 45 PASS lines, that is 44 checks plus one INFO line that only records the CAD result (tendon length versus lever x angle within 0.03 mm; cord length change within 0.07 mm; pin loads versus hand; bolt moments; stand-up; unpowered holds). The old `arms_checks.py` was NOT carried; it tested rev 4 conclusions. `mjcf/smoke_test.py` passes for the four models.

## 5. The open item: skin notch at the A hinge-end rim

The A lever pin sits in the swinging segment. At the leg end the segment has turned 134 deg, so the crank axis is on the skin side of the segment. The coupler therefore leaves the slot through the hinge-end rim of segment 2 at polar 48 to 52 deg (y 25 to 31 mm, radius 145.5 to 147.8 mm in the plane), where the wall to the skin is 0.03 mm. Volume cut into the 1.2 mm skin layer: 66 to 68 mm3. I swept the linkage over 7,670 candidate crank axes and lever positions (and the final 3,872 with the servo placed inside the pocket) and over the coupler bar width (2.5 down to 1.5 mm): every candidate with a real solid test gave 56 to 68 mm3. It comes from the 134 deg swing, not from one choice of numbers. B does not have it (its slot is 0 mm3 in the skin and passes).

Options: (a) accept it for the prototype, the ball stays flush and the notch is 5.6 mm wide; (b) cover it with a 0.8 mm printed bridge (breaks the 1.2 mm rule more evenly); (c) move the lever pin to the upstream segment, which needs a different linkage and a new search. Recommendation: (a), then look at the first print.

## 6. Upstream numbers for flight, body and electronics (full list in `changes_for_others.md`)

| quantity | rev 4 | rev 5 | source |
|---|---|---|---|
| seams (polar) | 63.8, 86.6 | 63.8, 86.6 | [CAD] |
| A tie plane / exit hinge | z = -85.52, rho 117.71 | same | [CAD] |
| B tie plane | z = -30.25 | same | [CAD] |
| A blade radius, inner / outer | 107.7 / 361.7 mm | 102.7 / 361.5 mm | [CAD] |
| B blade radius | 132.3 / 325.3 mm | 132.3 / 325.3 mm | [CAD] |
| A rotor plane, z of blade | -90.8 to -67.5 mm | same | [CAD] |
| B rotor plane, z of blade | -35.5 to -11.6 mm | same | [CAD] |
| propeller diameter | 726.7 mm | 726.3 mm | [CAD] |
| blade mass A / B | 185 / 142 g | 189 / 141 g | [CAD x 40 % fill, assumed] |
| hover root pull A / B (CAD mass) | 1161 / 1144 N | 1169 / 1136 N | [calc] |
| arm mass with servos A / B | 352.6 / 343.4 g | 357.7 / 345.7 g | `mass_table.md` |
| A deploy order | cord payout and spin | crank swings the hinge with the rotor at rest, then spin and payout | [sim] |

## 7. Body check with the rev 5 pocket parts

`body_check/` is a copy of the body engineer's suite, pointed at `rev5/stl/parts` (path edit in `body_check/body_checks.py` and `body_params.py` only). First run: 4 ARMS-IF FAIL (the A crank servo top at z = -26.7 mm, above the free zone limit of -32.8 mm; the A lock selector touching `motor_A_bell` by 222 mm3; the crank servo out of the pocket zone by 3842 mm3 and sweeping into spokes). I searched the A crank axis again with the servo box inside the zone (final O = (74.0, -58.0), servo top z = -41.4 mm) and moved the lock selectors. Final: body 53 PASS, 0 FAIL; ARMS-IF 4 PASS, 0 FAIL (touch no body part parked; inside the pocket zone; below z = -32.8 for rotor A and +6.0 for rotor B at r 86 to 125; turned 360 deg meet no fixed or other-rotor part, 2072 pairs at 4 deg steps).

Pocket parts (arm frame, mm): A S_L shaft (74.0, -58.0) y 2.5 to 37.5, top z -41.4. A W shaft (61.6, -78.8) y -35.5 to -0.5, top z -48.3. A Lk shaft (86.6, -72.6) y 17.4 to 42.7, top z -59.9. B S_L shaft (99.1, -25.8), top z -11.7. B W shaft (70.7, -70.7), top z -38.1. B Lk shaft (101.7, -21.6) y -32.7 to -7.3, top z -9.0. No pocket part overlaps another (0 mm3, booleans).

Note: the body suite uses the body engineer's own body solids. The slit, hole and bolt-bore cuts of section 3 are in my CAD of the body parts (`rev5_joints.body`) and are NOT yet in `body_design.py`; that is a body change.

## 8. Figures (`figures/`)

* `rev5_fig_exit_hinge_sections.png`: sections of the A exit hinge at y = 0 (cord), y = 27.9 (coupler slot and lever pin) and y = 37 (lock bore and stop insert), stowed, propeller (-60) and leg (-134).
* `rev5_fig_leg_cycle.png`: A and B leg cycle from the CAD solids, five poses each.
* `rev5_fig_propeller_cycle.png`: A and B propeller cycle from the CAD solids, four poses each.
* `fig1_propeller_cycle.png`, `fig2_pin_loads_sim_vs_hand.png`, `fig3_stance_standup.png`, `fig4_linkage.png`: MuJoCo traces and the crank-rocker advantage.
The CAD figures turn the segments about their pins (a cross-check drawing). The motion itself is in the MuJoCo runs.

## 9. Model fidelity

* Rigid bodies. Printed parts have no flex; segment masses are solid x PETG density x 40 % fill [assumed].
* Cord: one-sided linear spring (EA 2.5e4 N, CORD_K 6e4 N/m [assumed]); no cord friction or capstan loss over the 15.5 mm exit-hinge lever (rev 4 used mu 0.15 [assumed] in a hand check; not added here); no creep.
* Bush friction: mu 0.15 x pin radius x pin reaction [assumed], applied as a load-dependent friction loss per joint.
* Servos: DC motor torque-speed line from the repo table (STS3215 2.94 N m, STS3250 4.9 N m "rated stall/3 assumed in the repo", SCS0009 0.23 N m), ratio 1:345 [recall], no thermal, no current limit except the torque range, no gear backlash in the dynamics (backlash is a hand calc from the linkage).
* Locks: slide joints with capsule against jaw boxes, 0.3 mm of play, soft contact (solref 0.002). Not the real bore, not the cam, not the housing.
* Lift: applied forces at the segment CGs scaled with rpm squared; no aerodynamics, no blade flapping. The rotor is a single hinge on the mast with a speed servo.
* Stand-up: one arm on a vertical slide with a quarter of the robot mass; floor friction 0.6; one foot contact mesh. Not four arms, not the tip-over.
* The coupler is a rigid link with a connect constraint at the lever pin; the plate, its slot and its friction are not modelled. The crank and coupler links are 4.5 g each (9 g in all, the parts-list value [assumed]), each with its mass at the crank-pin end and inertia 1e-6 kg m2 (a number chosen for solver stability, not computed from a drawing). A first run used 30 g placeholders for both links; that inflated the in-flight coupler load to 67 and 117 N, the stop torque to 1.14 and 1.84 N m and the A pin-load error to 4.7 %, and made the stand-up foot force 12.5 N instead of 12.0 N. It was found and fixed after the first draft of this note; every sim result, check and figure was rerun and the numbers here updated.
* The lock selector servos (SCS0009) and the winch and crank servo bodies are not parts of the MuJoCo arm models except through the winch and crank joints; their masses sit in the pocket on the rotor, not on the arm, and were moved in the CAD (section 7) without any change to a sim number.

## 10. Untested hardware / unproven (ranked)

1. A coupler lug slot breaks the skin rule at the segment 2 hinge-end rim (66 to 68 mm3, wall 0.03 mm). Needs a print and a look, or a decision (section 5).
2. Lock cams, cam housings and the B three-bolt selector: only the bores are cut. The cam rise angle (under 8 deg), stroke and force are [assumed]. Nothing was designed for jamming, dirt, or the 6 V supply of the SCS0009.
3. Printed hinge lugs under load: A exit hinge has a 16.1 mm lug with a 5.6 mm slot, a Ø6 steel insert and a Ø4.4 bore, with 2.0 kN on the pin at 2060 rpm (2014 N [sim], 2.1 kN design value [task]). Wall under the barrel is 3.1 mm. No FEA, no print test. Pin shear 31.8 MPa is from the joint-table formula.
4. The A exit-pin moment: hand net -2.8 N m at hover against 0.49 N m on the stop in the sim (section 4). The pad is sized to the larger number, but I could not say which is right.
5. The A crank servo is now a single point for the propeller deploy as well as the leg. A jam leaves the arm half out. In propeller flight the model switches this servo off and the stop holds the crank through the coupler (links 9 g [assumed]); the real servo gears, horn and wiring at 2060 rpm (351 g on the mount [calc]) were not modelled.
6. Crank-rocker transmission: mid-swing transmission angle up to 53 deg (A) and 47 deg (B), coupler force peaks at stand-up 375 N (A) and 1279 N (B), and 657 N for B in the unloaded swing [sim]. The lever pin is a Ø3 steel pin in double shear (27 and 90 MPa). Bench test the toggle and the over-centre stop.
7. B body-hinge blade tilt: 0.72 deg from 0.3 mm of bolt play at 24 mm, 2.3 deg in the model including soft contact [sim]. Flight needs to say if that is acceptable.
8. Deploy at spin: with the cord taut at 200 rpm the first A knuckle j3 yields to -11.9 deg and the uncorded tail knuckles j7, j8 open to -12.6 and -11.8 deg against their torsion springs; B yields at most 4.1 deg (swing hinge) and 3.2 deg (j5) [sim, cord stiffness and spring rate assumed]. The real cord and the winch table decide the safe speed.
9. Servo data are the repo table; the STS3250 stall is "rated stall/3 assumed in the repo". Gear efficiency 0.65 [assumed].
10. Torsion spring rate 0.5 N m/rad and the E-clip groove size (0.7 wide, 0.4 deep) are [assumed]; no part numbers were chosen.
11. Wall checks use the CAD; the printed shell (1.2 mm perimeter plus ribs at 40 % fill) was never weighed or cut open.
