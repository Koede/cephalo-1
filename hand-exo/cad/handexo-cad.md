# Pointer Half-Gauntlet: CAD (study concept C2), first build, 2026-12-17

CAD for the concept Forest picked from `../study/hand-exo-options-study.md`: a back-of-hand plate, a finger splint hinged at the MCP, a fingertip cup with closing petals, a dovetail seat for swappable modules, and a driver module whose hex bit extends 27 mm past the fingertip. Everything here is parametric and uses a typical adult hand (estimate). Replace the numbers in `HAND` in `handexo_cad.py` with Forest's measurements and re-run.

| File | What it does | Output |
|---|---|---|
| `handexo_cad.py` | Builds all solids (manifold3d) | `handexo_parts.json`, `stl/*.stl` (44 parts + the laser and tester modules) |
| `handexo_checks.py` | Interference, sweeps, hand fit, loads, mass, electrical | `handexo_checks.json` |
| `handexo_render.py` | Renders with the project rasterizer | `handexo_1..6_*.png` |

Frame: x along the index finger from the MCP axis (the fingertip is at x 94), y toward the thumb, z up from the finger centreline. mm, g, N, N·m. Tags: (calc) from the CAD or a formula, (looked up) datasheet, (est.) estimate.

![stowed](handexo_1_stowed.png)
![extended](handexo_2_extended.png)
![module off](handexo_3_module_off.png)

## What the CAD shows
- **No hard overlaps at rest, none in any sweep.** Soft parts (pads, straps, petals) may touch skin only; every other pair must be clear. Finger flexion from -20° to 90° is clear with the bit stroke coupled to the angle (27.2 mm at 0°, fully stowed at 60°). The module slides forward off the dovetail with no contact, checked every 0.5 mm over 100 mm. The laser and tester modules slide on and off the same way (calc, `handexo_checks.py`).
- **Fit on the assumed hand:** splint to skin 0.6 mm, cup to skin 0.8 mm, plate to the back of the hand 0.5 mm, splint to the middle finger 1.9 mm (calc, seeded samples). The hand is an estimate; measure the real one before printing.
- **Bit reach:** the tip stops at x 112.2, 18.2 mm past the fingertip (limit 20, calc). The bit axis sits 22.5 mm above the finger centreline, 15.5 mm above the fingertip top.
- **Dovetail:** 15 mm wide at the floor, 12 mm at the face, 3 mm deep, matched slopes, 0.15 mm side gap at every height. Sideways shifts up to 0.14 mm are free and 0.2 mm touches. Lifting the module 0.4 mm touches the undercut, so it is retained (calc). The module sits on the spine top. A rear stop and a latch detent are not modelled yet; rearward the module has only 15.5 mm of free travel before the plate, so it must be fitted from the front.
- **Swap:** six pogo contacts at 2.54 mm pitch on the seat floor. The collar peg (D3) has to push past the front wall of the shuttle pocket for 1 to 3.5 mm of module travel; that is a designed TPU snap jaw whose force is not sized yet.

![stowed](handexo_1_stowed.png)
![extended](handexo_2_extended.png)
![module off](handexo_3_module_off.png)
![laser](handexo_4_laser.png)

## Loads (calc, from the CAD geometry unless tagged)
| Check | Value | Limit |
|---|---|---|
| Twist 0.157 N·m (1.1 A cap) is reacted at the hinge, 13.7 mm from the finger axis: 11.5 N, which the near pad row carries as 13.9 N over 1512 mm² | **9.2 kPa** | 8 kPa continuous; 16 kPa for short bursts (attach study). **Fails the continuous limit** |
| The far pad row for the same torque | 2.4 N, in tension | needs the palm strap, which is not linked to the plate yet |
| Dovetail flank bearing (184 mm² flank) | 0.06 MPa | 15 MPa printed (est.) |
| Hex tube Bredt shear (K&S 3/16 in brass, 0.36 mm wall) | 13 MPa | 100 MPa (est.) |
| Hex flats bearing, 9.8 mm engaged at full extension | 0.6 MPa | far below brass |
| Fingertip pressure at 30 N on the cap pad (148 mm² contact patch from the CAD, unloaded) | **202 kPa** | 200 kPa design limit. **Marginal fail** (182 kPa if the whole 165 mm² fingertip carried it) |
| Pitch couple from the push at a 22.5 mm bit height | 0.675 N·m, 7.2 N at the fingertip | 6.5 % of the index flexion force (110.7 N) |
| Shuttle peg pocket (D3 × 2.5 mm) at 30 N / 90 N overload | 4.0 / 12.0 MPa | 15 MPa printed (est.) |
| Pawl face 2.2 × 6 mm (nominal, solid not modelled) at 30 N / 90 N | 2.3 / 6.8 MPa | 15 MPa printed (est.) |
| Hinge pin Ø3, double shear at 11.5 N | 0.8 MPa | 150 MPa (est.) |
| Cell current at 1.1 A motor, 6 V boost, 85 % | 2.1 A, 7 C | 30 C |
| Pogo pin current / drop at 50 mΩ | 1.1 A / 55 mV | 2 A rating (looked up: CCP Contact Probes 6-pin) |
| Mass, printed volumes plus bought parts | **46 to 62 g on the finger, 133 to 175 g total** (slicer fill 60 % to solid) | study: 57.3 / 129 |

The motor cap, the pad area, the fingertip cap and the mass range are the things to tune first. Options for the two limit misses: cap the motor at about 0.135 N·m (0.96 A) to bring the pads under 8 kPa, or add a radial support through the thumb saddle. For the fingertip, a deeper cap or a softer TPU raises the contact area.

## Review and what changed
An independent reviewer attacked the first version. Accepted and fixed: the motor pocket and wrist pod were sealed (now open at the top with lids), there was no torque path from the round motor shaft to the hex tube (a D-to-hex coupler is added), the dovetail had zero clearance at the bottom (profile rebuilt, with real sideways and lift tests), the pad check used the wrong lever (it now uses the hinge as the only rigid path), the fingertip pressure ignored the CAD (the end wall is now a cap pad and the contact patch is measured), the soft-part filter hid collisions (soft parts may overlap skin only), the mass fill was too low (range shown), the electronics board footprints floated over plate windows (windows moved), the peg pocket was too shallow (4.0 MPa now), and the renders showed a straight finger with the bit stowed, which the mechanism cannot do (render 1 is now curled, render 2 straight). Still open from the review: the tendon, drum, return spring and pawl solids, hinge arm to splint screws and the passive slider, a rear stop and latch detent, the thumb saddle and palm strap attachment to the plate, and a guide for the shuttle bar past the end of the seat. The reviewer's full report is `review_cad.md`.

## Findings that changed the design (first version)
1. **The module cannot sit where the study drawing put it.** A module riding on the splint sits at z 15.5 or higher, so the bit is a pen held 15.5 mm above the fingertip top, not along the finger. Tilting the bit down a few degrees is the next thing to test.
2. **The module slides off forward, not back.** The plate blocks a rearward slide, so the seat runs over the finger to the cup and the splint and cup are one rigid printed part.
3. **The bit holder did not fit the hex tube.** The sliding member is now a 14 mm hex extension rod and a 28 mm H4 bit with a thrust collar at the tube mouth.
4. **Engagement limits the tip play.** Only 9.8 mm of the rod stays inside the tube at full extension, which gives about 0.3 mm of tip play for 0.09 mm of hex clearance (est.).
5. **Finger flexion shaped the splint.** Its palm-side walls are cut away for the first 14 mm and it starts 9 mm out, so the finger reaches 90° and extends 20° clear.
6. **The pawl and peg pocket were too small** and have been enlarged.

## Not done yet
- Tendon, drum, return spring, pawl and lockout latch solids; shuttle guide; peg snap jaw force.
- Hinge arm to splint screws, M3 nut capture and the passive 10 mm slider.
- Rear stop and latch detent for the module; thumb saddle and palm strap attachment to the plate.
- Wiring across the hinge, the FSR trigger electronics and the petal linkage.
- Hand size is a typical-hand estimate. Print nothing until the real hand is measured.
- No FEA; the loads above are hand formulas.
- Wrist pinch at 32 to 35° of wrist flexion is not swept.
