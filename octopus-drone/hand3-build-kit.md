# hand3 build kit, hub C2 (Cephalo-1 standard hand), 2026-11-15

One hand3: a 9 in hand-prop whose four fingers (3 phalanges each) are the rotor blades. It replaces the tip pod on one XL arm.
- **Finger drive:** two rings sliding on a cage under the hub. Two Feetech STS3215 servos pull them down through stationary yokes.
  - The **base ring** spreads the fingers into two pairs, then folds K1.
  - The **curl ring** folds K2 and K3 on one cord. The tip wraps last.
- **Return springs:** O-rings in a small spring box on top of each finger's lag tube. Nothing sticks out into the airflow.
- **Heel:** a V30 saddle that cradles a handle.

Files in this kit:
- `parts.json`: size, mass and watertight check for each part.
- `BOM.csv`: every part file and every bought item.
- `hand3_kit_sheet.png`: picture of all the parts.
- `hand3_kit_e.py`: regenerates everything from the design folder `hand3e`.

This kit supersedes the 10-servo drum kits (rev C and rev D). Don't mix parts between kits.

Mass per hand (design module and harness agree): **396.4 g**, centre of mass **58.6 mm** from the spigot face. The blade plane is 96 mm from the spigot face. The envelope is Ø81.6 mm; the frame is 49 × 36 mm.

## 0. Measure first
| What | Value used | Where it is set |
|---|---|---|
| STS3215 case, L × W × H | 45.2 × 24.7 × 35.0 | `hand3_hubc.SERVO` |
| STS3215 output position along y (assumed at mid-width, 12.35 mm) | spool face at y 18.0 | `hand3_hubc.SPOOL_Y` |
| STS3215 25T spline OD | about 5.9 (not published) | No need to measure: every spool is printed in three bores (5.6 / 5.8 / 6.0). Keep the one that presses on firmly. |
| SE 2816 can length | 31 (assumed) | `hand3_design.MOTOR["can_L"]` |
| Arm tip tube OD | 32.0 (collar bore 32.2) | `hand3_kit_e.COLLAR` |

If a value is off by more than 0.2 mm, change it and re-run, in order:
1. `python3 hand3_design.py`
2. `python3 hand3_hubc.py`
3. `python3 /home/claude/octodrone/tests/hand3_tests.py ../hand3e`
4. `python3 hand3_kit_e.py`

## 1. Order (1-2 weeks lead time, so order first)
- **order_metal/:** AlSi10Mg SLM (JLC3DP, PCBWay, Craftcloud or Xometry), bead blast.
  - root grip ×5 (4 + 1 spare). One grip fits all four fingers.
  - hub lower ×1 (the four Ø2 lag-spring pegs are part of it)
  - hub upper ×1
- **order_nylon/:** PA12 MJF.
  - phalanx 1, 2, 3: ×5 each
  - spring tray 1, tray 2 and lid, each in L and R: ×3 each
- **order_tpu/:** TPU 88-95A, MJF, or FDM TPU 95A at home.
  - pads ×5 of each
  - V30 heel ×2
  - series links: base ×6, curl ×6
- **Buy:** the `buy` rows in BOM.csv.
  - Motor, 2 × STS3215, 60 A ESC.
  - 8 carbon rods Ø3 × 80.5 mm, 7 MR63 bearings and their 3 × 6 axles.
  - Knuckle dowels and brass tube.
  - 5 × 1 stainless tube for the lag pivots.
  - 5 m of 0.6 mm Dyneema.
  - O-rings (4 sizes plus tuning sizes), Ø1.5 posts.
  - M2 and M3 screws, nuts and inserts.
  - Hall switch and magnet.

## 2. Print at home (resin)
CF resin for everything structural. Wash and cure fully, then ream every pin and rod bore by hand.
| Part | Qty | Orientation and notes |
|---|---|---|
| frame | 1 | Base plate down. Keep supports off the servo bays, rod sockets and motor column top. |
| cage | 1 | Upright. Sand the outside smooth where the rings slide. |
| ring_in, ring_out | 1 each | Flange down. Tap the lug holes M2 (trim screws). |
| yoke_out_near / far, yoke_in_near / far | 1 each | Flat. Ream the rod bores to 3.05. Keep the four halves labelled. |
| tie_ring | 1 | Flat. |
| spool, bore 5.6 / 5.8 / 6.0 | 2 each | Servo face down. Test one of each on a servo and keep the bore that presses on firmly. |
| arm_collar | 1 | Flange down (11.3 g). |
| hall_holder | 2 | Standard resin. |
| bench_root_grip + bench_phalanx1-3 | 1 each | **Print these first:** a CF resin finger for hand-pulled tests only. It must never spin. |

**reference/** holds the drilling templates for the lag tubes. These are bought tube; don't print them.

## 3. Lag tubes (bought 5 × 1 stainless tube, 4 off)
1. Cut 4 × 12.5 mm from the tube and deburr.
2. **Blade-plane window:** 5.0 mm from the lower end, mill or file a slot 2.5 mm tall through the outboard half of the wall (the side facing the fingertip). This is where the curl cord and the three return cords leave the tube.
3. **Base-cord side hole:** Ø1.0 at 11.0 mm from the lower end (6 mm above the blade plane), at 150° from the outboard direction.
   - **L tubes (2):** turned towards LAG_SIGN −1. For fingers 1 and 3.
   - **R tubes (2):** turned towards +1. For fingers 2 and 4.
   - Use the STL templates in reference/ to check the hand of each.
4. Break all edges where a cord passes. The base cord wraps round the outside of the tube; that wrap is its 2.8 mm spread lever.

## 4. Fingers (×4)
1. **Bushings:** press the brass bushings into the root grip and phalanges, Ø4 at K1 and K2 and Ø3 at K3, with CA on the outside only.
2. **Knuckle pins:** fit the dowel stubs, 3 × 8 at K1 and K2 and 2 × 6 at K3, two per knuckle. Put epoxy on the cheek side only.
   - Each knuckle should fold to 90° (85° at K3).
   - The stop tooth should seat at −2°.
3. **Pads:** glue them in with flexible CA.
4. **Base cord:** 0.6 mm Dyneema, about 300 mm.
   1. Anchor it in the K1 sector with a knot and CA.
   2. Run it back along the grip's channel to the lag eye.
   3. Down the tube, it comes out of the side hole and wraps the outside of the tube.
5. **Curl cord:** about 350 mm.
   1. Anchor it in the K3 sector.
   2. Run it back over the K3 fairlead and along phalanx 2's slot.
   3. Take it over the K2 sector groove. It must slide freely at K2: don't glue it there.
   4. Take it down the centre channels into the blade-plane window of the tube.
6. **Return cords:** 3 per finger, about 110 mm each.
   1. Tie each cord to its saddle on the back of its knuckle (K1, K2, K3).
   2. Run it along its on-axis channel into the stacked slot at the root of the grip.
   3. Pass it into the tube window and up out of the tube's top.

## 5. Hub and spring boxes
1. **Ream** the hub plates and grips: Ø5.0 for the lag tubes, Ø5.2 for the shaft.
2. **Tap** the four Ø1.6 holes at r 13 in the upper plate to M2.
3. **Stack the hub:** hub_lower, then the 4 grips on their tubes, then hub_upper. Each finger must swing freely from 0 to 47°. The grip's rim relief clears the lower plate by 0.2 mm at 47°.
4. **Lag springs:** one 5.5 × 0.8 silicone O-ring per finger, from the Ø2 peg on the lower plate to the post in the grip's recess. The hub plate gap holds it.
5. **Spring boxes:** use L boxes on fingers 1 and 3 and R boxes on fingers 2 and 4. On each box:
   1. Press three Ø1.5 × 4 posts into tray 1.
   2. Tie each return cord to a 2 mm hook pin.
   3. Put the O-ring for that knuckle between the post and the hook:
      - K1: 3 × 2 NBR
      - K2: 3 × 2 silicone
      - K3: 3.5 × 1.5 NBR
   4. Add tray 2 and the lid, then fit one M2 × 12 screw down into the upper plate.
6. **Check the preloads** (designed: K1 0.020 N·m, K2 0.004 N·m, K3 0.016 N·m, lag 0.0054 N·m). With the finger straight and no cord pull, each knuckle should spring back firmly to its stop.
   - To tune, move the cord tie point: 1 mm changes the K1 preload by about 1.4 N.
   - Or swap a ring from the tuning set: K3 3 × 1.5 is stronger, 4 × 1.5 is weaker.
7. **Magnet:** epoxy the Ø5 × 3 N52 magnet in a pocket drilled in the underside of the lower plate's rim, under finger 1.

## 6. Drive
1. **Motor:** mount it on the frame's column top with 4 × M3 × 6 button heads from below. Do this before the servos go in. Run the phase wires out of the side gap.
2. **Servos:** put the two STS3215 servos in the frame's bays, curl servo below and base servo above, output shafts at the spool side.
3. **Spools:** press a spool onto each output (the bore you chose) and fix it with the M3 horn screw. Each spool has two grooves: near cord and far cord.
4. **Idlers:** fit 7 MR63 bearings on 3 × 6 dowel axles in the frame's idler bosses (curl 3, base 4).
5. **Rods:** glue the 8 carbon rods (Ø3 × 80.5) into the frame sockets.
   - Slide the four yoke halves on before the tie ring goes on: out-yoke near / far, in-yoke near / far, each on its own pair of rods.
   - Then glue the rod tops into the tie ring. The rods must be held at both ends: at stall the cord pulls each half 3.5-8 mm off its lip.
6. **Drive cords:** tie each yoke half's cord to its eye, run it over its idlers and into its spool groove, and anchor it through the spool's cord hole.
   - Wind so that one direction of the servo pulls both halves of a yoke down equally.
   - Near cord: top of the spool. Far cord: bottom of the spool.
7. **Cage and rings:** put the cage on the hub, with ring_in and ring_out on it. The curl and base lugs and hangers run in the cage's wide slot per finger; that slot keys the rings.
8. **Links and trim:**
   1. Hang a TPU link on each finger cord coming out of the tube bottom: base links on the base cords, curl links on the curl cords.
   2. Put an M2 × 8 trim screw up through each ring lug, with its nut on the link's bottom block.
   3. Turning the nut moves the link 0.4 mm per turn (range about 6 mm). 0.3 mm of error is about 8 N of cord tension, so trim carefully.
   4. With the servos at park, set every cord just taut: the link starts to stretch within 0.5 mm of ring travel.
   5. The nuts are only reachable with the hub off the motor.
9. **Final assembly:** fit the hub on the motor shaft, then the prop nut, then the V30 heel over the nut. The grooves run along the grip axis.
10. **Clearance check:** turn the rotor by hand with both rings parked. Nothing may touch. The smallest designed gap is 0.79 mm, ring to yoke lip.

## 7. Electronics and firmware
- **Servos:** both STS3215 are on the arm's 12 V servo bus. No extra regulator is needed. Stall draw is 2.7 A each.
- **ESC:** 60 A in the body, with the **current limit set to 55 A**. The rotor at the high-thrust estimate would otherwise draw 60 A.
  - Extend the motor's phase leads with 14 AWG down the arm.
  - They never go through the bayonet pins (rated 5.2 A).
- **Hall parking:** the US5881 sits in its holder on the stationary side, facing the magnet's path.
  - To park: spin slowly until the switch triggers, then brake.
  - The rotor must park within ±5° so the grip axis points the right way.
- **Ring order:** pull the **base ring first** (spread, then K1), then the **curl ring**. Don't pull both rings at once: in the shovel test that walked the handle out of the hand.
- **Hold:** 0.7 × rated per ring, about 24 N per finger.
- **Empty-hand interlock (firmware, required):**
  - While the base ring is past 7.02 mm (K1 > 45.1°), the curl ring travel must stay ≤ 1.79 mm.
  - While the curl ring is past 1.79 mm, the base ring travel must stay ≤ 7.02 mm.
  - Without it, an empty fist drives the fingertips into the hub plate and into each other at stall force. On an object the fingers stop at contact first.
- **Strokes:** base 13.7 mm, curl 12.7 mm.
- **Closing times:** 0.78 s (base) and 0.73 s (curl) with no load; 1.7 s and 1.4 s near peak force.

## 8. Mount on the arm
1. Remove the tip pod.
2. Epoxy 3 M3 knurled inserts into the collar's flange.
3. Slide the collar onto the arm tube.
4. Fit the frame onto the collar with 3 × M3 × 10 countersunk screws down through the frame's base plate.
5. Tighten the 2 × M3 × 20 pinch screws.
6. Drill Ø3 through the tube at the collar's cross hole and fit the 3 × 40 pin.
7. **Clock the hand 45° on the wrist.** That keeps the arm joints within their range in the shovel task.
8. **Shovel grip points:** upper hand (arm 2) at (0.0994, 0.2335, −0.2265) m; lower hand (arm 6) at (0.2105, −0.1273, −0.3255) m, in the body frame.

## 9. First tests, in order
1. **Bench finger:** pull the cords by hand. Check the fold angles, the return springs, and cord friction.
2. **Spring staging, on the real hand:** pull the base cord with a spring scale.
   - The finger should start to spread at about 2.1 N, before K1 starts to fold at about 3.3 N.
   - On the curl cord, K2 should move (about 1.0 N) before K3 (about 5.3 N).
3. **Servos only, motor off:** run each ring through park, full stroke and park. Check the interlock in firmware with an empty hand.
4. **Parked grasp:** close on a Ø28 bar (base, then curl) and hold for 10 s. Pull the bar off by hand: it should hold well over 12 N.
5. **Spin test:** on the bench, behind a guard, motor only, fingers out and rings parked. Ramp up to 50 % throttle and watch for vibration.
6. **Flight check:** see Verified.

## Verified (simulations and CAD checks, 2026-11-15; estimates, no hardware tested yet)
- **Geometry and loads harness, 9 / 9 PASS** (`tests/hand3_tests.py`, `--grasp 55,60,50`). It checks:
  - every part is one watertight body
  - finger fold sweeps
  - spread 0-47° and the grasp, fist-limit poses
  - flight, full turn (smallest gap 0.79 mm)
  - ring strokes (stack margin 1.14 mm)
  - loads at 14,260 rpm proof speed (all PA12 ≥ 1.25, metal ≥ 1.9)
  - drive force margins 1.89 / 2.11
  - mass 396.4 g ≤ 400 g
  - knuckle drag 4.2 % below rev D
- **Thrust** (BEMT plus NeuralFoil, knuckle drag measured from the solids, hub C body r 40.8):
  - Low estimate: 21.48 N at 12,472 rpm, 54.4 A, 1,283 W.
  - High estimate: 24.76 N, current-limited at 55.2 A.
  - Hover at 11 N: 373 / 277 W.
  - Requirement: ≥ 20.0 N. PASS.
- **Grasp bench** (contact model, stiff friction, worst case over ±1.5 mm offset, ±3° skew and friction 0.6):
  - Pull-off 12.3 / 17.6 / 17.9 N on Ø20 / 28 / 38 bars; lever 0.46 N·m on Ø28.
  - Cords stay under rated. PASS.
- **Shovel in flight** (two hands, six dig cycles, V30 heel + new grip points):
  - Slip 3.0 / 2.8 mm (impratio 10 / 1000; limit 12).
  - No drop, no prop saturation.
  - Wrist servo thermal ≤ 1.10 on the hand arm. PASS.
  - Margins: position error is the thinnest, at 3.6-3.9 cm against the 4 cm limit. With the rotor parked 5° off, creep sits at the 1 mm / 1° limit.
- **Flight** (full-robot day mission, 12.32 kg, 5 perturbed runs per level): all pass.

  | Thrust level | Flight legs (limit 0.95) | Hover | Time at ≥ 0.98 of the ceiling (limit 0.5 s) |
  |---|---|---|---|
  | Low | ≤ 0.79 | 0.56-0.61 | ≤ 0.23 s |
  | Mid | ≤ 0.73 | 0.52-0.57 | ≤ 0.10 s |
  | High | ≤ 0.68 | 0.49-0.53 | ≤ 0.07 s |

  Flight legs and time at the ceiling are fractions of the hand's thrust ceiling.
  - Tilt in the air ≤ 3.3°, lowest bus voltage 22.1 V, hand ESC ≤ 0.93 of its 60 A rating.
  - Margin case 400 g / 59 mm also passes all 15 runs.
  - Thrust file: `hand3e/hand3_thrust_cad.json` (body r 41: 21.48 / 24.76 N).

## Still open
- **Hall sensor placement:** not modelled in CAD. The nearest stationary part to the hub rim, the tie ring, is about 10-15 mm from the magnet path. Bench-check that the US5881 triggers. If it doesn't, use a bigger magnet or a linear Hall (DRV5053) with a threshold.
- **STS3215 output position:** measure it (it sets the spool position); see §0.
- **Motor can length:** still assumed (31 mm).
- **Spin test:** all thrust and flight numbers are estimates until a spin test behind a shield confirms them.
