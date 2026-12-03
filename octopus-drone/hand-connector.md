# Modular hand connector: one socket on the arm, one shared base on every hand (draft CAD v1, 2026-11-12)

Ask (Forest): the fiddlehead is too coarse to pick screws off the ground, so make the hand detachable: keep the fiddlehead in storage and swap in other hands. Start with the connector. It must carry hand servo power, winch power and a signal line through the joint. Chosen: fixed mount (no powered roll), bayonet with three lugs, spring detent, O-ring, five spring pins, the same printed base on every hand.
Status: **draft CAD, fit-checked on the true solids. Not printed, no forces simulated, not yet in `cephalo4.py` or `cephalo1-design-state.md`.** The hands, the tip pad, the board files and the 12 V switching are in `hands.md`.
Code: `claude/code/handmount.py` (**single source of truth**), `handmount_checks.py` (→ `handmount_checks.json`, ~4 min), `handmount_render.py`. STLs: `handmount_stl/` (in print orientation). Render: `handmount_cad.png`. Video: `cephalo1_hand_connector.mp4` (1280×720, kinematic).
Pipeline: `python3 handmount.py` → `python3 handmount_checks.py` → `python3 handmount_render.py sheet | still <t> | chunk <i> <n> | join <n>` (needs `geom.py`, `render.py`).

## What it is
Connector frame: z is the connector axis, +z up into the arm, z = 0 is the socket mouth; x is the arm axis. The socket hangs under the tip bay (ventral side); the hand goes on from below.

| Item | Value |
|---|---|
| Ring | Ø32 mm socket ring, 10.9 mm tall, with a 46 × 32 mm mount plate (4.5 mm thick) |
| Mount | 4 × M3 × 10 button head (ISO 7380) at x ±19, y ±9 mm into M3 heat-set inserts in the tip-bay floor. **The tip bay needs a flat 46 × 32 mm pad with those inserts and a wire hole** (tip-bay CAD not done yet) |
| Lock | bayonet: 3 lugs at 120° on a Ø19 plug, lug radius 12.0 mm. Lug 0 is 40° wide, the others 30°: the hand goes on **one way only** |
| Twist | **60°**, clockwise seen from below the arm |
| Seat | 45° cone on cone (lug underside on lip top): centres the hand and lets both parts print without supports |
| Draw-in | each lip starts 0.5 mm low at its slot and rises over 25° (6° ramp): the twist pulls the hand in the last 0.25 mm against the O-ring, then the lugs sit on a level part and on their end stops |
| Latch | printed spring latch on the hand base: an 18.6 mm arc beam (1.2 × 9.5 mm section) with a square tooth that rides over a 1.5 mm keeper on the socket rim and drops behind it in the last 1° of twist. Pull the thumb tab out 1.5 mm to release |
| Seal and preload | O-ring 27 × 1.5 mm, silicone 50 Shore A, in a face groove in the hand flange; 0.25 mm squeeze (17 %). It presses the lugs onto their seats, so the hand does not rattle |
| Contacts | arm side: 5 × Mill-Max 0906-2-15-20-75-14-11-0 spring pins (5.0 mm tall, 1.4 mm max stroke, 0.71 mm working stroke, 60 g, 6.5 A) on a Ø21 mm round PCB in a pocket at the socket top. Hand side: Ø14 mm PCB with **five concentric ring pads** in a well in the plug |
| Lines, centre → out | DATA (Feetech STS half-duplex bus), ID, AUX, GND, 12 V. Pin radii 0 / 2.3 / 3.6 / 4.9 / 6.2 mm (azimuths 0 / 0 / 144 / 288 / 72°); rings 0.8 mm wide, 0.5 mm copper gap; centre dot Ø2.4 mm |
| Hand side of the base | flat Ø32 face with 4 × M3 heat-set inserts on a Ø23 circle (at 45° + 90°·k), Ø9 wire bore through the middle |
| Stack height | socket 10.9 mm + base 9.7 mm = 20.6 mm below the tip-bay floor |
| Mass (CAD volume, PETG 1.27 g/cm³, solid) | socket 9.3 g, hand base 10.6 g; + pins, boards, O-ring, screws ≈ 5 g (est.) |

## What changed from the spoken spec, and why
| Spoken spec | Built | Reason |
|---|---|---|
| Quarter turn | 60° twist | three lugs at 120° leave 120° per lug; after the entry slot there is room for a 60° turn, not 90° |
| Spring-loaded ball detent | Spring latch with a square tooth | a ball detent (≈10 N spring) holds about 0.2 N·m (est.). The fiddlehead campaign applies up to 1.0 N·m. A square tooth is a positive lock; it also needs no bought part |
| Pins: 12 V, GND, servo data, servo return, ID | 12 V, GND, DATA, ID, AUX | the STS bus is one half-duplex data wire; there is no return line. The fifth pin is a spare signal (pump switch, sensor) |
| Flat pads | Concentric ring pads | during the twist each pin stays on its own ring. With flat pads the 12 V pin would sweep across the data pads |
| Flat lug seats | 45° cone seats | a flat lug underside is a 2.5 mm overhang on the printer; the cone prints clean and centres the hand |
| Winch servo in the tip bay (`fiddlehead-hand.md`) | Servo rides in the hand | each hand brings its own actuator; the fiddlehead's 100 N cable tension then stays inside the hand and the connector only sees the tool loads |

12 V is next to GND only (outer rings), so a metal chip across the outer rings shorts the supply, not 12 V into a signal line.

## Checks on the true solids (`handmount_checks.py`)
- Both printed parts are single watertight bodies.
- **Locked:** no overlap (0.003 mm³ of facet noise at the cone seats); seats touch (0.05 mm lower overlaps); lugs on their stops (0.3° further overlaps); flange to mouth 0.2 mm; lug to groove roof 0.4 mm; barrel in bore 0.2 mm radial.
- **Push in** at the entry angle, 16 mm → seated on the O-ring: no overlap, smallest gap 0.2 mm; lug to slot side 0.34 mm.
- **Twist** −60° → 0° in 1° steps: no overlap. Draw-in runs from 15° to 27° of turn. The latch starts riding the keeper at 27°, is pushed out 1.5 mm at most (57°), and is free again at 59-60°.
- **Locked against turning back:** the tooth meets the keeper after 1.25° of backlash (0.36 mm gap, left for print tolerance). With the tab pulled 1.5 mm the hand turns free.
- **Wrong way round:** with the lugs level with the lips the plug passes only within ±2° of the entry angle. The other two clockings are blocked by the wide lug.
- **Contacts:** pins touch their rings before the twist (0.46 mm compressed on the uncompressed O-ring), 0.71 mm at home, 1.40 mm allowed. Pin bodies to the plug ≥ 0.2 mm through the whole twist. A pin would have to wander 0.9 mm to reach the next ring; radial play before seating is 0.2 mm.
- **Printing:** socket prints top face down, hand base underside down. Down-facing surfaces flatter than 45°: only the 0.9 mm pin-board ledge (socket) and the four Ø4 insert-hole roofs (base). No supports.

## Loads (statics on CAD dimensions)
Design load: 100 N pull + 1.0 N·m bending + 1.0 N·m about the axis, all at once. PETG strengths assumed: 45 MPa in the layer plane, 22 MPa between layers (both est.).

| Where | Stress | Factor |
|---|---|---|
| Worst lug force | 94.8 N | |
| Lug root, shear between layers | 3.8 MPa | 5.8 |
| Lug root, bending | 6.2 MPa | 7.3 |
| Lip bending | 7.5 MPa | 6.0 |
| Cone seat bearing | 7.3 MPa | 6.2 |
| Plug barrel, tension between layers | 2.0 MPa | 10.9 |
| Latch at 1.0 N·m unlocking torque: 59 N | beam tension 5.2 MPa; tooth bending between layers 6.5 MPa; tooth shear 4.5 MPa | 8.7; 3.4; 4.9 |
| Latch spring | 1.27 N/mm, 1.9 N to ride the keeper, 0.78 % strain | PETG yields near 4 % (est.) |
| Mount screws | 38 N each | insert pull-out ≈ 300 N (est.) |
| Pins | STS3215 stall 2.7 A at 12 V (Feetech figure) against 6.5 A per pin (5.2 A derated) | |
| Twist torque by hand | 0.2-0.5 N·m for an O-ring force of 20-50 N (est.) | |

These are hand formulas on the nominal sections: no FEA, no stress concentrations, no fatigue. The robot's fall loads (`falls-and-recovery.md`) on a hand are not covered.

## Hardware list (one arm + one hand)
| Qty | Part |
|---|---|
| 1 | `arm_socket.stl` (PETG, 0.2 mm layers; iron the mouth face, the O-ring seals on it) |
| 1 per hand | `hand_base.stl` (PETG; the beam bends in the layer plane, keep the print orientation) |
| 5 | Mill-Max 0906-2-15-20-75-14-11-0 spring-loaded pin (Mouser / DigiKey) |
| 1 | pin board: round 2-layer PCB Ø21 × 1.6 mm, five Ø0.55 mm holes at the pin positions, five Ø1.0 mm wire holes at r 8.3 mm (fab files: `handmount_pcb.zip`) |
| 1 per hand | pad board: round 2-layer PCB Ø14 × 1.6 mm, ENIG (gold) finish, centre dot Ø2.4 + four rings, vias to wire pads inside r 4.5 mm (fab files: `handmount_pcb.zip`) |
| 1 per hand | O-ring 27 × 1.5 mm, silicone 50 Shore A, lightly greased |
| 4 | M3 × 10 button head screw + 4 M3 heat-set inserts in the tip bay |
| 4 per hand | M3 × 4 mm heat-set insert (hole Ø4.0 × 5.0) in the base, for the hand |
| 1 per hand | ID resistor between ID and GND (proposal: fiddlehead 10 kΩ, screw picker 22 kΩ, suction 47 kΩ; no hand = open), read by the tip XIAO through a 10 kΩ pull-up |

## Not done / open (ranked)
1. **Print one pair and try it:** twist feel, click, real backlash, whether the latch drops (the 0.36 mm tooth gap is a guess for a 0.4 mm nozzle; file the keeper if it does not).
2. ~~The two PCBs~~ done: Gerber + drill files from `handmount_pcb.py` (`hands.md`).
3. ~~Power switching~~ done on paper: Pololu #2811 high-side switch gated by the hand ID (`hands.md`). Firmware not written.
4. **Tip-bay pad:** a printed saddle with the inserts now exists (`tip_pad` in `hands.py`, clamps onto a 32 mm tube for the bench). The tip-bay shell itself is still not drawn; the plate is longer than the 24 mm tip bay, so it reaches back under the last link.
5. ~~The hands~~ drafted in `hands.md`: fiddlehead with its winch in the hand, magnetic screw picker, suction hand. The fiddlehead puts 1.74 N·m of bending on the connector (sized for 1.0); factors stay ≥ 4.9 on the lugs and lips.
6. O-ring force, latch spring rate and PETG strengths are estimates: measure on the print. Spring-pin wear on the rings (Mill-Max rates 100,000+ cycles at mid-stroke) is not a concern at this use.
7. Clearance of the connector and a mounted hand in the stand, walk, take-off and landing poses (`states4.py`), tip camera and ToF placement beside the socket (`tipcams.md`), and the masses in `cephalo4.py` (+25 g per hand arm before the hand itself, est.).
8. Dust seal only: the wire path into the tip bay is open.

## Sources for bought-part data
- Mill-Max 0906-2-15-20-75-14-11-0 data sheet: https://www.mill-max.com/products/datasheet/0906-2-15-20-75-14-11-0
- Adafruit P75-B1 needle pogo pins #2430 (considered; 16 mm long test probes with a needle tip and no current rating, so not used): https://www.adafruit.com/products/2430
