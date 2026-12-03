# Cephalo-2 arm on real parts: links, tip bay, desk stand, power, and the desk test rerun (2026-11-19)

Ask (Forest): "Real parts, do all of that in parallel" after the single-tentacle desk test (`arm-desk-test.md`, `arm-desk-full-sim.md`) had only block-style links. Five jobs ran in parallel; each CAD job did a short option study and built its own recommendation without waiting for a choice (Forest has not reviewed the choices). Nothing is printed or measured.
Related docs: `arm-power-wiring.md` (power parts), `hand3-mass-study.md` (hand mass options). Viewer: artifact "Cephalo-2 arm desk test" (replay on the real solids).
**Code is NOT in the Project yet** (sent to Forest as `cephalo2_arm_real_parts_code.zip`): `arm_links_cad.py`, `arm_links_checks.py`, `desk_base_cad.py`, `desk_base_checks.py`, `tip_bay_cad.py`, `tip_bay_checks.py`, `arm_real.py` (test on the real parts), `exact.py` (solid-on-solid interference check). STL sets: `cephalo2_arm_links_stl.zip`, `desk_stand_stl.zip`, `tip_bay_stl.zip`.

## 1. Arm links (architecture D: monocoque, slide-in servo)
- One printed part per link. The servo slides in from the joint end and is held by two dia 2 x 28 hardened dowel pins. Stops, fork and idler journal are in the same print. Even and odd mid links are mirror images.
- Horn side: horn, clutch cam, printed hub plug carrying a 6800ZZ (6802ZZ at j0 / j2) in the driven link's fork ring. Idler side: printed dia 10 hollow journal + 6700ZZ (6800ZZ at j0 / j2). j1 (rigid): printed disc bolted to horn and fork. Winch line: floor groove and a dia 3.1 bore for a brass tube through the journal.
- Servos: j0 STS3250, j1 STS3215, **j2 STS3250 (new)**, j3-j7 STS3215.
- 13 STLs, all single watertight bodies, inside an ASSUMED 190 x 120 x 200 mm build volume. Print in carbon-fibre resin: worst factor 2.48 at normal loads, 1.65 at the stop peak (link 3 horn-side bulkhead); standard resin fails (1.02 at the stop peak).
- Mass (carbon resin, printed + servo + clutch + hardware), g / COM x mm from the link's proximal joint: L0 115.8 / 33.4, L1 141.5 / 29.6, L2 118.8 / 37.8, L3 136.3 / 29.0, L4-L7 116.4 / 32.9, L8 47.8 / 12.9. **Arm 1026 g; printed 298 g against the 129.5 g in `cephalo4.py` (2.3 x).** `cephalo4.py` not updated.
- Neighbouring links: 0 collisions over each joint's range (range math), smallest in-plane gap 0.5-0.97 mm, stops meet at the design angles.
- **Does not fit / open:**
  1. **Clutch rocker v1 does not package** (overlaps its own link's bulkhead by 3.5-10.7 mm, sticks 31-42 mm out). A compact rocker ("clutch v2") is needed. Links carry only its pivot hole.
  2. **Next-neighbour interference beyond about 92 deg** (found afterwards with exact solids, `exact.py`): the following joint's clutch cam meets the link body at j3 +93, j4 -95, j5 +95, j6 -95 deg. The stop lugs are still at 100 deg in the CAD. **The test below uses +-90 deg stops for j2-j7; the CAD needs the same change or the cam moved.**
  3. Printed links exceed the simulations' capsule envelope by 5.5-15.1 mm at every joint (the fork stack is +-31 mm along each joint axis).
  4. Link 8's dia 32 tube can only start at 462.5 mm, not 454 (servo 7 ends at 453.4).
  5. MEASURE: the real STS3215 drawing could not be read (horn height, horn bolt circle, shaft offset, case radii, rear axle, connector position). Line routing only provisioned. No FEA.

## 2. Tip bay (design B: plug in the tube bore + 22 mm nose)
- Resin nose with a dia 26.8 plug 22.5 mm into the tube bore, 3 x M3x6 through the tube wall into square nuts; coupler socket on its face (3 x M3x20 into square nuts; heat-set inserts do not work in resin); ventral door with the ToF (Pololu #3692) and camera. XIAO ESP32S3 Sense and IMU (SparkFun SEN-20176) in the bore; three 14 AWG phase leads pass.
- **Hand base is now 46.1 mm beyond the spigot (was 9.9): +36.2 mm.** A one-piece nose replacing the tube would be +14.2 mm but changes link 8.
- 14.0 g printed, 32.8 g with boards and leads, COM 37.1 mm from j7.
- **The rotor ESC does not fit and must not be enclosed** (iFlight BLITZ E55, 35 x 13 mm): it goes on the outside of the last link; lead loop through j7 not designed. 55 A rating against a 54.4-55.2 A motor maximum.
- Strength at 5 N m: 2.8 single event, **1.4 repeated** at the plug step (below 2). Several clearances under 0.5 mm; side leads bend at R 4.5 mm.

## 3. Desk stand (option B: steel slab)
- 12 x 12 x 1/2 in A36 plate (9.26 kg) on four 3M SJ5023 feet, printed hollow column to a flange 180 mm above the desk, printed bay (82 x 125 x 46 inside). Stand 10.18 kg, 305 mm square, about $103 (+$52 for two optional bar clamps).
- Static limits free-standing: tip factor 4.7 in the reach, shove at 0.82 m tips at 18.9 N, horizontal thrust tips at 24.4 N (1.13 x full thrust: clamp for rotor runs).
- Column must be carbon-fibre resin (standard fails nut bearing). Flange: 4 x M3x12 into DIN 562 square nuts, 0.25 N m. Owner drills six dia 5.5 holes in the plate.
- Open: main switch (use the power doc's MOSFET switch), bus-adapter bosses, thick resin sections not assessed.

## 4. Desk test on the real parts (`arm_real.py`)
Model: link masses and COM from the link CAD, tip bay, hand at the new position, STS3250 at j2 (stall current 4.2 A), steel stand as a free body, j2-j7 stops at +-90 deg. Collision shapes: pieces cut from the real solids (8 mm slabs, each connected piece hulled) + hulls of the bought parts; rocker left out. Moving mass 1.37 kg (was 1.10).

| Mode | worst joint / rated | / stall | hold (heating est.) | clutch margin, firm |
|---|---|---|---|---|
| Stand tall | 0.00 | 0.00 | no limit | - |
| Balanced S | 0.28 (j2) | 0.09 | no limit | 9.7 |
| Z-park (-59, 90, -90, 90) | 0.53 (j0) | 0.18 | no limit, needs no power | 5.7 |
| Look down at desk | 0.77 (j0) | 0.26 | no limit | 3.5 |
| Lean 20 | 0.87 (j0) | 0.29 | no limit | 4.1 |
| Question mark | 1.06 (j4) | 0.35 | 134 s | 2.6 |
| Cobra | 1.64 (j4) | 0.55 | 28 s | 1.65 |
| Reach + yaw | 2.16 (j0) | 0.72 | 15 s | 1.65 |
| Side lean | 2.24 (j1) | 0.75 | 13 s | 1.67 |
| Reach flat out | 2.31 (j0) | 0.77 | 12 s | 1.54 |

- All eleven modes clean on the exact solids. Z-park: smallest gap 1.9 mm (link 4 to link 6).
- Power cut: Z-park and the exactly vertical stand do not move (all friction cases); every other mode falls and the hand hits the desk (1.8-3.1 m/s); worst gear load 1.03 x the assumed limit (balanced S, high friction), clutch slip <= 3.3 deg. Standing tall holds only within 0.5 / 2.0 / 5.5 deg of vertical.
- Stand: no tip or slide in any run. Shove on the hand: a servo stalls at 8.3 N (tight line) before the stand moves. Thrust to 21.5 N is fine standing tall, lean 20 and question mark; a servo stalls at about 13 N in cobra and the reach.
- Hold-up fold energy from the worst mode: 252 J, peak 11.9 A (was 201 J, 9.2 A). On the selected 5 x 60 F bank with the bus falling and torque falling with it: reaches Z-park from every mode when new (lowest bus 9.4 V); **at end of life (7.6 F, 2 x resistance) it fails from reach + yaw** (bus 5.6 V, hand lands on the desk).
- Random joint sets: 8.1 % collide with fingers out (desk 3.6, base 5.0, self 2.9), 5.0 % as a fist.
- Demo run (66 s): no contact; peak 0.99 x stall; bus peak 11.2 A / mean 5.3 A; heating index ends at 1.12 (limit 1.0).

## 5. What has to change next
1. Link CAD: stops to 90 deg (or move the cam), clutch v2 rocker, link 8 tube start, ESC seat and lead loop on link 7.
2. Mass: links are 2.3 x the budget; the reach is back at 2.31 x rated on j0 even with the STS3250 at j2. Options: lighter links (wall thickness, skeleton), one-piece nose (-22 mm of hand lever), hand packages in `hand3-mass-study.md`.
3. Power: re-size the feed and the hold-up for 11.9 A / 252 J (the bank is marginal at end of life); 15 A brick still covers the 11.2 A demo peak + 1.2 A charging.
4. Resin conflict: stand column and links want carbon-fibre resin; the tip-bay plug wants a tough resin (repeated-load factor 1.4).
5. Update `cephalo4.py` masses and the full-robot sims (hand 36 mm further out, arm 1026 g + tip bay) before trusting any Cephalo-2 flight or walk result.
6. Forest to review the three design choices (monocoque links, plug-in nose, steel slab) and confirm the printer's build volume.
