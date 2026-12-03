# Tool hand (four tool fingers, selector cam, spinning wrist), built as real parts — 2026-11-20

Chosen in `claude/tool-hand-study.md` (layout 2). CAD and checks by an agent; code in `tool_hand_code.zip` (tool_hand_cad.py, tool_kin.py, tool_hand_checks.py/.json, tool_hand_bom.md, tool_hand_wiring.md, tool_anim.json, arm_tool.py), STLs in `tool_hand_stl.zip` (sent in chat; not yet saved file by file in the project). Nothing is a bench result.

Movement viewer: artifact "Tool hand movements" (slug 33ded45d-4dc7-4911-839c-d6c4055c8a33). The hand alone, posed by the CAD's own cam law (tool_anim.json fold table) at real speeds: cam 45°/s, spin 106 rpm, roll 180°/s. Demo loop (select each tool, drive / socket / drill with a plate at the tool tip, roll to aim the hook, park) plus manual station buttons, spin, roll slider and a see-inside toggle. Built from `/home/claude/toolview` (build_data.py packs the station meshes; finger and drum rotation senses checked against the station files).

## Design
- **Stator:** hand base of coupler rev B unchanged; stator_lower with the spin servo (Waveshare ST3215-HS, 1.96 N·m stall, 106 rpm); deck plate with the slip-ring socket tube; tower with gear chamber and bearing seats (2 × 6706ZZ).
- **Rotor:** one printed part (12-tooth gear, journal, cup, four ear posts), driven 1:1 (12:12, module 2) so the servo encoder is the hand's roll angle; endless rotation. Adafruit 775 slip ring on the axis.
- **Selector:** Feetech STS3032 upright on the axis turning a drum cam directly; Pololu D24V22F6 6 V regulator on the rotor.
- **Fingers:** four identical prints on 3 × 32 dowels, hinge radius 25.5 mm at z 108, fold 180°. Three pegs per finger hub run in drum grooves; each finger moves only within ±44° of its station, so only one finger ever moves. Stations: tool 1 at 0°, 2 at 90°, 3 at 180°, 4 at 270°, parked at −45°. The cam is single-turn (−45° to 270°), so going from tool 4 back to park passes every other station and raises each tool briefly.
- **Raised lock:** pinch on the drum's upper wall (lock tooth inside, adjustable M3 stop screw outside, 4° wedge pad); self-locking, back-drive safety factor 3.8 at friction 0.12. Folded hold: hub peg in a ring groove, safety factor 6.3.
- **Tools** (every fingertip is the same 1/4 in hex receiver): 1 Wera 893/4/1 K magnetic bit holder; 2 Wera 870/1 hex → 1/4 in square drive; 3 pin chuck LB-94EC3 (0.3–3.2 mm; holds a scriber or an ISO 12757 type D pen refill, 2.3 mm); 4 magnet (≈ 13 N pull, est.) + hook / pry key.
- 10 different printed parts, 13 pieces, each one watertight body.

## Numbers
| | Value |
|---|---|
| Mass, four tools fitted | 322.5 g (target 325, cap 340); 340.5 g with a 25 mm bit, 8 mm socket and a drill. About 46 g of it estimated |
| Centre of mass from base face | 58.0 (parked) to 62.6 mm (tool 1 up) |
| Tool tips from base face | screwdriver nose 158.5 (25 mm bit 169, 50 mm bit 194); socket square 141.5 (8 mm socket 157.5); chuck 158.5 (2 mm drill 188.5); magnet 181.0 mm |
| Proud of everything else | 13 to 52.5 mm (highest other part 128.5 mm) |
| Swept diameter spinning | 117 mm |
| Drive torque | 1.0 N·m sustained (arm governs), 1.96 N·m stall for seconds; 0.3 N·m with tool 4 up |
| Tool change | 1.1 s to/from park, 2.1 s between neighbours, 6.2 s worst (tool 1 ↔ 4) |
| Pin current | 3.09 A both servos stalled (margin 1.68) |
| Slip ring | 0.34 A per wire (margin 5.8), drop ≈ 0.06 V |
| Rotor | inertia 1.6–2.3e-4 kg·m², unbalance 0.04–0.18 N at 106 rpm |
| Tightest clearances | gear flank 0.057 mm; peg running clearance 0.08 mm; folded 8 mm socket to stator 2.8 mm |
| Bought parts | 166.73 USD (119.33 read on pages) |

## Misses and limits (known)
1. Selector torque margin thin: lifting the heaviest finger (50 mm bit, worst attitude) needs 169–302 N·mm (friction 0.12–0.35): below stall (margin 2.6–1.5) but above the servo's rated torque for about 0.7 s per lift.
2. Gear flank at stall: safety factor 1.5 at 1.96 N·m; 2 only up to 1.10 N·m. Fine at the 1.0 N·m sustained limit.
3. Tool change slower than the study's "about 1 s" (see table).
4. Chuck 0.3–3.2 mm; a G2 pen refill does not fit.
5. Bearings: static safety factor 1.69 at stall + 8 N side load (2.7 at 1 N·m).
6. The magnet cannot hand a screw to the screwdriver bit (one finger up at a time).
7. Tip deflection 0.83 mm under 8 N side load; run-out 0.8–1.2 mm (est.).
8. Long: a 50 mm bit tip is 194 mm from the base face.
9. Sockets over 12 mm outside diameter must come off before that finger folds.
10. 1 Mbps bus through the slip ring while turning: no data. Mitigation: talk to the selector only at zero spin, torque off while spinning.

## On the arm (desk test `arm_tool.py`, screwdriver finger up, 340 g counted; collision shape = 58.5 mm radius cylinder to 128.5 mm + raised tool)
| | Tool hand | Finger hand | hand3 |
|---|---|---|---|
| Moving mass | 1.32 kg | 1.255 kg | – |
| Flat reach, joint 0 ÷ rated | 2.15 (hold 15 s) | 1.94 | 2.31 |
| Side lean | 2.09 (16 s) | 1.89 | – |
| Cobra | 1.49 (36 s) | 1.27 | – |
| Look down | 0.72 | 0.66 | – |
| Z-park | 0.51, nothing moves on power cut | 0.51 | – |
| Random poses that collide | 5.6 % / 6.1 % with a 25 mm bit | 5.1 % | – |
| Demo run | peak 0.92 × stall, 10.43 A peak / 4.93 A mean, heating 0.97 of 1.0 | 0.83, 9.31 / 4.5, 0.80 | – |
| End-of-life bank fold from reach + yaw | **fails** (bus 5.7 V, hand lands on the desk) | reaches park | failed |
| End-of-life bank fold from look down | reaches park (8.7 V) | – | – |

Drive test: 8 N push-back, torque reaction to 1.96 N·m in five poses: nothing gives (twist ≤ 1.0°). All named poses clean on exact solids.

## To measure before printing
- Slip ring: flange (24 × 2 assumed), shaft length, lead gauge (page and data sheet disagree), contact resistance.
- STS3032 and ST3215-HS shaft / ear / horn geometry (drawn from outlines); STS3032 "on demand" at RobotShop.
- Wera 893 and 870/1 shank lengths and masses; chuck shank; magnet pull.
- Stop screw set per finger so the selector meets the wedge 1–2° before the station.
- Magnet passes ≈ 26 mm from the spin servo shaft when folded: roll error up to ≈ 1° there (est.).
- Resin properties, 6706ZZ mass and price, snap rings.

## Open
- Power-loss fold with this hand at end of bank life (bank sized for lighter loads; see `claude/arm-power-wiring.md`).
- Fingers do not animate in the arm desk-test replay (they do in the separate movement viewer).
- cephalo4.py does not know this hand.
