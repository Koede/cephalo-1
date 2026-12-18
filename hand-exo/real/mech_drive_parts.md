# Parts list, sketches, print rules, open numbers (R3a)

Frame: x along the finger from the MCP axis, y toward the thumb, z up, mm. Boxes are `box(x0,x1,y0,y1,z0,z1)` as in `handexo_cad.py`; `cylY(y0,y1,cx,cz,r)` is a cylinder along y. All dimensions (guess) for fit until a coupon is printed; checks are in `mech_drive_spec.md` and `calc/`. PETG unless noted. Walls ≥ 1.2 mm everywhere.

## Numbered parts list
| # | Part | Material | Qty | Source / note |
|---|---|---|---|---|
| 1 | plate_boss (new features on dorsal_plate) | PETG | 1 | printed |
| 2 | hinge_arm | PETG | 1 | printed |
| 3 | splint_ledge, shelf, W1, W2, posts (changes to splint) | PETG | 1 | printed with the splint |
| 4 | tendon_B (block with fork) | PETG | 1 | printed |
| 5 | tendon_S (shuttle, was tendon_shuttle) | PETG | 1 | printed |
| 6 | pawl lever + lift slider LS | PETG | 1+1 | printed |
| 7 | peg_gate | TPU 95A | 1 | printed |
| 8 | coupler sleeve | brass or steel | 1 | custom turned (guess) |
| 9 | bit carrier, thrust collar, bit holder | steel/brass; collar PETG | 1 each | custom (guess) |
| 10 | cup end wall 4.0 mm, cap pad, friction sleeve (changes to cup) | PETG, TPU 95A | 1 | printed |
| 11 | near pads 2 × 40 × 29, strap slots (changes to plate) | EVA | 2 | existing material |
| 12 | M3×12 ISO 7380, shim 3.1/4.0×0.5, M3 ISO 4032 nut, spacer sleeve 1.4 long (OD 4.0, ID 3.1) | A2 steel | 1 set | bought |
| 13 | MR63ZZ | steel | 2 | bought (bom_verified.md S16) |
| 14 | M2.5×10 screw, M2.5 insert, spacer tube 4.2 (OD 3.4, ID 2.6) | A2 / brass | 2 sets | bought; spacer buy or turn |
| 15 | 693ZZ sheave + M3×10 axle + M3 nut | steel | 1 | bought |
| 16 | Ø2 steel posts: stop (x 75.0), anchor A (x 82), pawl pivot | steel | 3 | bought |
| 17 | return spring + Ø2×50 rod | 302 SS / steel | 1 | spring custom (guess) |
| 18 | cartridge spring + piston Ø3.2×3 + M3×10 set screw | steel | 1 | spring custom (guess) |
| 19 | K&S 3/16 in hex tube, 41.9 long | brass | 1 | bom_verified.md S12 |
| 20 | F3-8M thrust bearing | steel | 1 | **unverified size** |
| 21 | Pololu 997, Dyneema Ø0.38 | | 1 | existing BOM |

## Dimensioned sketches (model from these)
**1 plate_boss** (add to `dorsal_plate`, replacing the old boss, web and flange). Wing `box(-24,-5,16,23,16,18.5)` joined to the plate at y 16. Web `box(-24,0,20.6,23.0,-13,18.5)`. Core `cylY(20.6,23.0,0,0,14)`. Drum ring `cylY(17.0,20.6,0,0,14.0)` with groove: subtract the annulus r 12.8..14.0 over y 18.2..19.4. Anchor pocket: radial hole Ø2.2 × 3.0 deep at 45° behind the top (point (−9.2, 9.2) in x,z) at y 18.8. Bores: `cylY(17.0,18.0,0,0,2.3)` (Ø4.6) and `cylY(18.0,23.0,0,0,3.025)` (Ø6.05). Nut seat: add a boss ring `cylY(23.0,26.0,0,0,5.5)` around the pin axis with a hex pocket (AF 5.7, y 23.5..26.0) and a Ø3.2 through hole; the shim sits at y 23.0..23.5. Fillet R2 where the web meets the wing (guess).
**2 hinge_arm.** Hub `cylY(12.8,16.6,0,0,4.8)`, bore Ø3.2, counterbore Ø6.2 × 1.9 from y 12.8. Link `box(0,14.6,12.8,16.6,-5,5)`. Jog `box(14.6,17.4,12.8,21.0,-5,8.5)`. Strap `box(17.4,52,17.2,21.0,0.5,8.5)` with two obround slots (3.7 wide in z, 13.7 long in x) centred (27.0, z 4.5) and (41.0, z 4.5), through y. Tower `box(17.4,22.4,17.2,21.0,8.5,21.0)` with a Ø1.2 hole along x at y 18.1, z 19.4 and R1.0 entry fillets. The cord must clear the strap: nothing above z 8.5 for x > 22.4. Eyelet z 19.4 matches the B bore axis.
**3 splint changes.** Slider ledge `box(17.8,52,12.1,17.0,0.5,8.5)`; M2.5 insert holes Ø3.7 × 4.4 deep along −y from y 17.0 at (x 27.0, z 4.5) and (x 41.0, z 4.5). Shelf `box(24,86,12.1,22.6,13.0,15.5)` (locally to y 23.6 at x 78..86 for post A). W1 `box(24,90,13.5,14.7,15.5,17.0)`; W2 `box(24,90,21.4,22.6,15.5,17.0)`. B rear stop `box(22,24,12.1,22.6,15.5,23.0)` with a Ø1.4 cord hole at y 18.1, z 19.4. Spring seat `box(24.0,25.5,8.4,13.4,15.5,29.5)` with a Ø2.0 hole at y 10.9, z 27.0 (rod seats here). Post holes Ø2.0 × 5 deep in the slab at (75.0, 10.9) and (82, 22.1; in the shelf). Pawl bracket `box(76,92,8.4,13.4,29.5,34)` with a Ø2.0 pivot hole along y at (x 90, z 32.0), as a first layout (guess).
**4 tendon_B.** `box(24,54,15.1,21.1,15.8,23.0)`, bore Ø3.6 along x from x 24.0 to 50.0 at y 18.1, z 19.4, rear wall Ø1.4 cord hole, front wall M3 tapped hole (tensioner screw), plus fork: lower plate `box(54,64,15.1,21.1,15.8,17.4)`, upper plate `box(54,64,15.1,21.1,21.4,23.0)`, vertical Ø3.2 hole at (60.0, 18.1) through both. Stowed. Travel +13.6 mm. 693ZZ between the plates at z 17.4..21.4.
**5 tendon_S.** Bar `box(45,84,8.4,13.4,15.5,29.5)` stowed (+s). Rod bore Ø2.4 along x from the rear face, depth 33, at y 10.9, z 27.0. Stop slot on the underside: width 2.4 (y 9.7..12.1), z 15.5..17.9, S-frame x 1.8..31.0. Peg pocket from the inboard face y 8.4: Ø3.2, 3.0 deep, centred S-frame x 26.2, z 22.5, with a front opening to the peg gate (7). Pawl notch in the top: 2.4 (x) × 2.4 (z) × 3.0 (y 9.4..12.4) at S-frame x 5.0..7.4, and a stowed lockout notch at S-frame x 31.4..33.8. Lug `box(S-frame 18,24,13.4,14.8,19.0,21.0)` carrying LS, 4.0 mm slot, Ø1.0 cord hole at y 14.1, z 19.4.
**6 pawl.** Lever `box(78,92,9.0,12.0,31.0,33.0)` pivoting about the Ø2 pin at (x 90, z 32), tooth = Ø2.0 × 3.0 steel dowel along y at x 78.4 (extended), 2.4 below the lever. Torsion spring not specified; a 0.5 N leaf from the bracket (guess). LS: `box(0,6,13.4,14.8,19.0,21.0)` in the lug slot with a 30° wedge, 1.4 rise.
**7 peg_gate.** TPU `box(3.0 long, 3.2 wide, 2.4 thick)`, on S's front opening with a 35° ramp outside.
**8 coupler sleeve.** Hex AF 4.00 × 8.0, bore Ø3.0 with a 0.5 deep D flat, bonded in the tube end. **9 carrier.** Hex AF 4.00 × 33.2; shoulder Ø6.0 × 1.0; spindle Ø3.0 × 3.5; holder Ø7.0 × 7.0 with hex socket AF 4.0 × 6.0 and a 5 mm bit stub (guess). Collar PETG: ring OD 11, ledge under the Ø8 housing washer, peg D3 × 4 at y 0..4 (peg centre x 71.2, z 22.5 stowed).
**10 cup changes.** End wall x 96..100 (4.0). Cap pad: TPU, inner = finger skin (zero gap), x 86.5..96, outer fills the cup. Friction sleeve TPU x 76.5..86.5, 0.3 mm interference (guess). **11 pads.** `box(-94,-54,-14,15,12,16)` and `box(-45,-5,-14,15,12,16)`; strap slots 30 × 2.5 at the ulnar edge y −62..−60.

## Print, support, tolerances
| # | Orientation | Support | Walls | Tolerance |
|---|---|---|---|---|
| 1 | plate flat, z up | web overhang under wing: yes | web 2.4, ring 1.2 | bores +0.05, groove ±0.1 |
| 2 | plate on its y-face (y up) so z loads are in layer | none | 1.8 min | slots +0.2, bore +0.15 |
| 3 | splint on its side, x along the bed | ledge and shelf: yes | 1.2 | insert holes Ø3.7 ±0.05 |
| 4 | x along bed, z up | fork: none (bridges 6) | 1.8 | bore +0.2 |
| 5 | on its side (y up), load in layer | none | 1.3 | slide +0.2 |
| 6 | y up | none | 1.2 | pivot +0.1 |
| 7 | flat | none | n/a | ±0.1 |
| 10 | end wall: splint on its side | gussets and window | 4.0 | pad zero gap |

## Numbers I could not fix
1. MR63ZZ, F3-8M, 693ZZ load ratings and inner-race shoulder diameter (clamp shim OD 4.0 is a guess).
2. Axis mismatch between the exo hinge and the real MCP (drives the slider error, about 2 mm assumed).
3. D-flat depth 0.5 mm, shaft length, thrust bearing size and where to buy a 5 mm bit stub.
4. Return and cartridge spring wire data, rate 0.06 and 1.0 N/mm, spring stress 1306 MPa (too high), custom spring source.
5. PETG Z strength: 13.4 vs 42.8 MPa depending on the sheet; coupon test needed.
6. Peg gate force (6.4 N, E 26 MPa guess) and the forward hold against the 3.1 N spring.
7. Lockout latch geometry, servo relocation and pawl spring.
8. Module rear x0 = −0.9, hyperextension limit, and the 3D clearance of lanes S, B, W1, W2 and the tower in CAD.
9. Sleeve friction share (μ 0.5, 8 kPa) and the 1.3 peak factor; 4.27 kPa pad target unmet.
10. Yaw load path (0.34 N·m at 3 N side load) and the palm strap slots.
11. Whether the E-clip groove size is needed; none is used, the pin is nut-captured (DIN 6799 table not obtained).
