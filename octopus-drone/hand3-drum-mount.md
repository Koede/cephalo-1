# hand3 servo drum v2 and arm mount (2026-11-14)

Ask (Forest): "Design those": the two open hand3 items, the servo mounts in the drum and how the hand attaches to the arm. Materials: Forest's resin printer (standard + CF resin); metal grips and hub plates are ordered (`standard-hand.md`).
Code: `claude/code/hand3_pack2.py` (single source of truth for the drum frame v2, servo keepers and arm collar; imports the rev C `hand3_cad.py` for everything else) → `hand3_pack2_stl/`, `hand3_pack2.json` (checks), `hand3_pack2.png`.
Status: **true solids, fit-checked against the rev C hand (servo boxes, spools, claw bars at both ends of their stroke, cords, cage, motor). Servo sizes are maker outline sizes: measure the servos and set `SV_DIM`. No forces simulated.**

## Servo mounts
- **Snip the two mounting ears off each micro servo, flush with the case.** In the drum the servos lie with their 23.2 mm length along the pod axis, and the ears (typical micro-servo tabs, est. 32 mm over both) would run into the tier plates. The mount does not use them, so it does not depend on their hole pattern.
- Each servo slides in **radially from outside** between two rails (case width + 0.3 mm, rails 1.2 mm, over the outer 10 mm) until its inner end meets a stop wall on the spoke (cable notch in the middle). The tier plates hold it top and bottom (0.7 / 0.9 mm total play).
- A **keeper plate** (resin, 0.37 g, one design for all 14) goes across the shaft-end face and is held by **2 × M2 × 6** screws into bosses on the rails. A window lets the spool through, and its top is open where the claw bar comes down at full stroke.
- Loads: the cord pull (up to ~70 N, along the pod axis) goes into the plates, the spool torque (≤ 0.25 N·m) into the rails, and the keeper only holds the servo on its stop.

## Arm mount: the hand replaces the arm's tip pod
- **Not through the bayonet connector.** The motor needs 55 A on three phase wires, and the connector has five 5.2 A spring pins. Its Ø32 ring is also far smaller than the Ø110 drum. The bayonet stays for the light tool hands (`hand-connector.md`).
- **Spine:** Ø20 with a Ø14 wire bore from the bottom plate to the motor plate, Ø24 over the bottom 9 mm for **3 × M3 knurled inserts (epoxied) at r 9.5**. Plate centres solid to r 18. The load path is motor → top plate → spine → collar → arm.
- **Motor:** 4 × M3 × 6 from below on the 19 × 19 pattern. Fit them **before** the servos go in, using an L-key through the empty upper tier. The motor wires pass through a slot in the top plate at 90°, between the channels, and down the spine.
- **Collar (CF resin, 18.2 g):** a split clamp on the arm's Ø32 tip-bay tube (bore 32.2, OD 40, 22 mm long). It has **2 × M3 × 20 pinch screws** with nuts in hex pockets, a **Ø3 cross pin** through collar and tube against the motor's reaction torque (0.63 N·m; drill the arm tube on assembly), and 3 × M3 × 10 button heads up into the spine inserts.
- Bending at the mount (est.): 3 g on the 570 g hand at its COM 45 mm out + 0.4 N·m gyroscopic = 1.15 N·m (the arm coupler target is 5 N·m). That is 81 N per insert. Thrust is along the axis.
- Wires down the spine bore: 3 motor phases (from the 60 A ESC, as on the XL arms), the servo bus (data + 7.4 V + GND) and the Hall index sensor for rotor parking. Servo cables enter the spine through one window per servo. All 14 servos stalled would draw ~18 A (est.), so the 7.4 V supply needs firmware torque limits; proposal: a 7.5 V step-down per hand (e.g. Pololu D36V50F7, 5.5 A) in the tip bay. Not checked.

## Checks (`hand3_pack2.py`, all on the true solids)
| Check | Result |
|---|---|
| Frame | one watertight body, 75.8 g in CF resin (rev C frame 57.4 g) |
| Servo cases vs frame / each other | 0 overlap (all 14) |
| Servo slid out radially 30 mm (insertion path) | 0 overlap |
| Spools vs frame / keepers | 0 |
| Claw bars at 0 and 13.5 mm stroke vs frame / keepers | 0 |
| Keepers vs frame, servos, each other, cords | 0 |
| Motor, cage vs frame; collar vs frame | 0 |
Mass change per hand: frame +18.4 g, collar 18.2 g, keepers 5.2 g, screws and inserts ~6 g (est.): **about 618 g per hand** (rev C 570 g). The flight check used 570 g.

## Assembly order
1. Inserts into the spine bottom (epoxy). 2. Motor onto the top plate (L-key through the empty upper tier), wires through the slot. 3. Servos: snip ears, set ID and centre on the bench, slide in, keeper + 2 × M2, spool on. 4. Cords, claw bars, cage and rotor as in `hand3-design-study.md`. 5. Collar on the arm tube, drill the Ø3 cross hole, pin, then 3 × M3 into the spine.

## Bought parts added (per hand)
28 × M2 × 6 (pan head, or self-tapping for plastics), 3 × M3 knurled inserts + 3 × M3 × 10 button head, 2 × M3 × 20 + 2 × M3 nuts, 1 × Ø3 × 40 steel dowel, 4 × M3 × 6 (motor), epoxy.

## Open
- Measure the servo cases (and where the cable leaves), the motor can length and its wire exit, then re-run `hand3_pack2.py`.
- Hall sensor and magnet positions for the rotor index; bus wiring board.
- Add the +48 g to the hand mass in the flight check (`hand3_fly.py`) and to `cephalo4.py`.
