# Pointer Half-Gauntlet, rebuilt on a real-proportioned hand

What changed: the first CAD (`hand-exo/cad/`) was drawn around a typical-hand box. This one is built around an anatomical hand model made from published male 50th-percentile data, and every part was re-fitted to it. Frame: mm, x along the index finger from the knuckle (MCP) axis toward the tip, y toward the thumb, z up, right hand.

## Read this first: what "real hand" means here

- **No scan or photo of Forest's hand exists.** The hand is `hand_model.py`, a lofted model (genus 0, watertight, fingers, thumb, palm, wrist, forearm) from published anthropometry: hand length 193, breadth 88, fingertip at x 83.8, bones 39.6 / 22.8 / 17.0 plus 4.4 pulp.
- The ANSUR II tables could not be downloaded in this session (network block), so hand length, breadth and a few finger lengths are published; **most joint breadths and depths are estimates, about ±10 to 15 %** (`hand_data.md`, tags L / C / G).
- Two ruler measurements from Forest fix most of the error: hand length (wrist crease to middle fingertip) and hand breadth (across the knuckles, flat hand). `hand_model.scaled_params(HL, HB)` rescales everything and the checks re-run. A flat-hand photo on a ruler is a good second input.
- Every number below that came from a web-search summary (supplier pages were blocked) is marked unverified in `bom_verified.md`.

## What the hand forced to change

| Mock design | Real-hand design | Why |
|---|---|---|
| Fingertip at x 94 | Fingertip at x 83.8 | 94 was beyond the male 95th percentile |
| 250 mm² fingertip contact | 109 mm² dome section | the real fingertip is smaller; push capped at 20 N in firmware |
| Flat plate | Plate warped to the back of the hand (conformal), on three EVA pads | the hand is curved, widest at the knuckles |
| Pads y -14..15 | Near pad y -10..9.5 | the real radial edge of the hand is only y 11 |
| Pogo pins in the seat floor | Six pins axial in a rear stop block | only 2.9 mm of material under the seat |
| One servo closes three petals | One radial TPU petal against a fixed ulnar wall | a 2.2 g servo cannot close three petals |
| Closed fingertip ring | C-shaped cup, open on the radial/palm side | a closed ring cannot admit a finger |
| Module block 26.4 wide | 21.2 wide, shifted ulnar; two detent plungers on the ulnar side only, drop-latch bar at the front | the radial half of the seat is the shuttle lane; the old block could never slide off |
| Middle finger straight | Middle finger spread about 5° at rest | the index-middle gap is about 2 mm, the splint wall plus ring need more |
| Single toggle switch | Two Omron D2F micro-switches in a ring on the middle finger | the NKK rocker is rated only 0.1 A |
| Boost U3V16F6 | U3V40F6 candidate, DRV8833 driver | the 16F6 is too weak |

## Mechanism in one paragraph

A dorsal plate on three EVA pads carries a wrist pod (cell, charger, controller, 3 A fuse). An MCP hinge on the radial side (M3 screw, two MR63ZZ bearings, retainer ring) carries a splint that follows the finger. Finger flexion pulls a Dyneema tendon (drum Ø26 on the hinge) that drives a 2:1 movable sheave and a bit shuttle; one-way pawl and a return spring. A 6-pin pogo seat plus a dovetail carries the module. The driver module has a Pololu 997 150:1 gearmotor current-capped at 1.1 A (0.157 N·m, first build 0.135), a 3/16 in hex tube, a 4 mm hex rod and a 1/4 in bit; the laser (Class 2, DI650-1-3) and battery-tester modules sit on the same seat. A fingertip FSR plus a thumb dead-man (two D2F switches on the middle finger) must both agree before the motor runs.

## Checks (python3 exo_checks.py; output in `checks_output.txt`)

Hard collision = interpenetration above 3 mm³. A skin-on-part overlap under 12 mm³ (a skin dimple about 2 mm deep) counts as soft. Nothing else is exempt. The sweep, slide, wrist, loads, mass, bed-fit, bearing and finger-gap checks all assert, so they stop with an error if they fail.

| Check | Result |
|---|---|
| Whole assembly at rest, about 90 parts, hand included | 0 overlaps |
| Index flexion sweep with the coupled bit stroke | clear from -8° to 58°. Extension stops at -10° (rear stop wall hits the plate front; a real finger hyperextends 0 to 20°, so this is tighter than the hand). Flexion stops at 60° (splint ulnar corner presses into the palm). The bit is still 7 mm out at 56° |
| Wrist -50° to 60° | 0 overlaps |
| Module dovetail, three modules | lift 1 mm and move sideways 1 mm both collide (rail captured). Latch up: the rail stops at the latch bar within 1 mm. Latch pressed down 3.2 mm: leaves with no hard contact to 110 mm |
| MR63ZZ bearings | each goes in from the outside through the open bore, 0 mm³ contact |
| Splint between index and middle finger | no contact with the middle finger spread from 0° to 5° (the data rest gap is about 2 mm) |
| Hinge force at the 1.1 A cap | 10.0 N, near pad 7.9 kPa (6.8 kPa at the first-build 0.135 N·m cap). The 8 kPa target has no source; capillary closing pressure is about 4.3 kPa |
| Fingertip cap | 109 mm² dome section: 25 N push = 230 kPa, 20 N = 184 kPa. Firmware push cap set to 20 N |
| Mass estimate (PETG 55 %, TPU 70 %, EVA foam, catalogue masses for bought parts) | hand side 57 g, driver module 29 g, wrist pod 43 g, total about 130 g |
| Printed parts on a 220 x 220 x 250 bed | all fit; largest is the dorsal plate 109 x 90 x 34.5 |

## Found by an independent review and fixed

- **The module rail was empty** (polygon wound the wrong way, so the module had no dovetail at all and the earlier slide check was passing for nothing). Fixed, with a volume assertion. With the rail in, the old "gate button" did not hold the module either, so the latch is now a drop-latch bar (key and button are one piece, spring-up, 3.2 mm of travel).
- **The hinge bearings could not be installed** (nut pocket narrower than the 6 mm bearing). The screw head is now outside, the nut is captured in the finger-side hub, and a pressed-in steel retainer ring holds the outer rings.
- **The splint wall did not fit the real index-middle gap.** Wall 2.0 to 1.6 mm, skin gap 0.6 to 0.5 mm.
- **Checks were too forgiving** (soft-contact rule used a bounding box, several checks asserted nothing). Rule now uses overlap volume and the checks assert.
- Pawl tooth moved to the notch position (x 78.4) and its width into the notch.
- The dead-man ring is now a split 1.2 mm TPU snap ring that clips on from above (it was a closed 1.1 mm hoop that could not pass the knuckle).

## Found earlier this round and fixed

- Module block could not slide off (shuttle lane at y 8.4..14.8 was inside its footprint). Block shifted ulnar, radial plunger removed, second ulnar plunger added.
- Sheave rim touched the cord lug on the shuttle (0.7 mm). Sheave radius 4.0 to 3.2.
- Pad edge poked into the plate. Pad now has the plate subtracted.
- Module top lowered to 29.4 and latch top to 15.8 to clear the pawl bracket.
- Tendon block and rear stop moved to x 29.5 so the hinge-slider tower travel is clear.

## Not done, not verified

- **Open from the review, not fixed:** the thumb was only checked in its neutral pose (a 15° CMC extension hits the plate tab and the palm-strap slit is the neutral thumb silhouette); middle-finger flexion is not tested; the latch has no ramp or spring modelled (insertion without pressing needs a chamfer); the Omron D2F size in the ring housing is from memory (6.8 x 6.0 x 5.0 pockets may be too small, check the datasheet); pod lid has no fasteners; the USB-C cutout is 9 x 3.5 and the receptacle is about 4 mm behind the outer face; the 14-wire harness is not modelled; the hand has no first-web tissue; donning the splint over the finger relies on soft tissue (about 0.7 mm at the cup lip); the working range is smaller than the 0 to 20° of finger hyperextension.
- The check for the cord is partial: cord length is constant within 0.2 mm from 12° to 56° but the 2:1 reeving breaks below 5 mm of stroke (flexion above 61°), which the working range does not reach.

- Nothing FEA'd or bench-tested. PETG Z-direction strength sources disagree (13.4 vs 42.8 MPa), design uses 13.4.
- Spring rates, thrust bearing F3-8M, servo torque, lockout latch (only an intent, not modelled), tolerances and detent force are guesses.
- The harness drum from the interface spec is not modelled (conflicts with the hinge boss ring). Cords are drawn for the finger frame only.
- The hand is a model. Fit on Forest's actual hand is unknown until the two measurements arrive. Fingers other than the index are rigid.
- The wrist axis location is an estimate.

## Files

`hand_model.py` hand · `exo_core.py` primitives · `exo_plate.py` plate, pads, straps, pod · `exo_finger.py` splint, tendon, cup · `exo_module.py` modules, seat, rocker ring · `exo_assembly.py` poses and STL export · `exo_checks.py` checks · `exo_render.py` renders · `stl2/` print files (driver set; laser and tester shells) · `renders/` · research notes `hand_data.md`, `bom_verified.md`, `mech_*_spec.md`, `calc/`.
