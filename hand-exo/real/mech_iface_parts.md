# Dimensioned new parts P1 to P20 (R3b, part 3)

Frame and tags as `mech_iface_spec.md`. Boxes are `x0..x1, y0..y1, z0..z1`. FT = fingertip x (CAD 94). Material PETG unless stated. All sizes are design values (calc or guess); where a bought part's size is unverified it says so. "Dovetail slot" = CAD profile: half width 6.15 at the face z 15.5, 7.65 at the floor z 12.5, cut along x.

**P1 Rear stop and pogo block** (one print with the splint spine, which keeps x 9 to FT+7)
- Tail: 3.0..9.0, ±10.6, 12.5..15.5. Wall: 3.0..9.6, ±10.6, 15.5..21.0. Dovetail slot starts at x 9.6.
- 6 holes Ø1.52 along x from x 9.6 to 5.5, z 18.6, y -6.35, -3.81, -1.27, +1.27, +3.81, +6.35.
- Rear pocket 3.0..5.5, ±8.2, 16.4..20.8, closed by a snap cap 3.0..3.9 with a 6 x 2.5 wire slot at the bottom. Pogos Mill-Max 0906-3, 5.51 long, barrel Ø1.5, plunger Ø1.07, tips at x 11.0 free (guess).

**P2 Front gate** (part of the splint)
- Lug 96.0..103.0 (FT+2..FT+9), y -16..+12.6, z 10.0..16.0, minus the dovetail slot for z 12.5..16.
- Key: stainless 2.0 (x) x 4.0 (z) x 14.4 (y), x FT+2.5..FT+4.5, z 12.0..16.0, y -15.2..-0.8 engaged; slides in a 2.1 x 4.1 bore, y -16..-7.65 plus the slot. 45 degree V notch 1.5 deep on its top face at y -11. Return spring Ø3.2 x 8, 2 N (guess), in a Ø3.4 counterbore y -16..-12 with an M2 stop.
- Button: stainless Ø4.0 vertical at (FT+3.5, -11), bore Ø4.2 from z 12.0 to 17.5, cone tip 45 degrees; top z 17.2; return spring Ø3 x 6 (guess).

**P3 Module datum block** (all modules)
- Block 10.0..32.0, y ±13.2, z 15.9..29.9, hollow as needed. Rail below the underside z 15.9: depth d 0..2.7, half width 6.0 + 0.5 d, x 10.4..FT+2 (86 mm for FT 94).
- 2 heat-set M3 inserts (OD 4.6, L 5.7, hole 4.0; looked up: bom S15) in bosses Ø7.6 at (24.0, ±9.4), from z 18 to 24; M3 ball plungers (TE-CO 69301X01, L9) protrude 0.9 below the underside.
- Pad pocket in the rear face: 10.0..11.4, ±7.9, 17.2..20.0. Pad board (P19-matched) 1.0 FR4 with six pads 2.0 (y) x 2.4 (z) at the pogo y and z 18.6; surfaces at x 10.0 (GND), 10.15 (3V3, ID, DET), 10.30 (M±), made by a stepped board or shims (guess).

**P4 Spine detent lands:** two grooves in the spine top z 15.5, along y, centres (x 23.9, y ±9.4), y length 3.0, depth 0.35, flat bottom 0.2, flanks 35 degrees from horizontal (top width 1.0).

**P5 Cup frame and ulnar wall** (CAD cup, x FT-23..FT+6)
- Outer ±10.3 (y), ±9.8 (z), wall 2.0, end wall FT+3..FT+6. Radial window x FT-17..FT-3, z -6..+4. Volar window x FT-15..FT-4, y ±6.5 for P8.
- Ulnar wall: TPU 95A pad x FT-17..FT-3, z -5..+5, 2.0 thick, inner face at y -(B/2 + 0.2), B = fingertip breadth 15.0 (guess from hand_data), so y -7.7.
- 4 heat-set M2 inserts (hole 3.2, looked up: bom S15) at x FT-31..FT-17, y 10.3 for the servo bracket.

**P6 Radial petal:** TPU 95A beam x FT-17..FT-3 (14), y 9.0..10.8 open (1.8 thick), root z -6.0, tip z +4.0. Root clamp 14 x 3.0 x 2.0 into the cup. Pin boss Ø3.5 x 1.6 on the outer face at z 0, pin Ø1.6 along x, centre y 12.4 open, 9.0 closed. Pad face y 9.0 open, 5.6 at the tip when closed (stroke 3.4).

**P7 Servo mount and crank:** servo 16.5 (x) x 8.2 (y) x 16 (z), x FT-32..FT-15.5, y 13.6..21.8, z -12..+4, shaft at (y 17.7, z -8) along x (guess; the shaft position on the real body is unverified; HobbyKing size, looked up: bom S6). PETG bracket y 11.4..13.6 with 2 M2 screws. Horn r 8, angle 0 = +z, working -12.2 to +12.2 degrees. Rod: stainless 0.8 x 2.0 strip, 7 mm between eyes, joggled 2.5 in x. Pull pin: Ø1.2 stainless through the horn eye, 6 x 8 red tab on 25 mm cord.

**P8 Floating FSR floor:** plate x FT-15..FT-4 (11), y ±6.5 (13), z -7.8..-6.6; Ø4.0 x 1.0 TPU puck under its centre (x FT-9.5, y 0); FSR 400 below (active Ø5.08, body about 7.6 x 7.6 x 0.3, guess); TPU skirt 0.8 around the rim; floor stop leaves 0.3 mm. Wires out the rear along the splint floor.

**P9 Plate pads** (plate x -95..-5, y -63..16, z 16.0..18.5, 4 mm EVA below)
- Near pad x -92..-8, y -10..+16, minus reliefs R1 x -90..-76, y -10..+4 and R2 x -20..-6, y +2..+16 (guess positions: trace on the hand). The plate gets matching windows. Far pads 2 x (x -94..-58 and -41..-5, y -63..-39, 24 wide).
- Strap slots in the plate: 3.2 wide, x -76..-26 (50), at y -62.5..-59.3 and y +10.8..+14.0.

**P10 Palm strap:** hook-and-loop 50 x 220 mm, 1.5 mm thick, with a D-ring at each plate slot and an elastic tell-tale section 20 mm long (rate not chosen).

**P11 Thumb saddle wedge:** plan triangle (x, y) (-62, 14), (-30, 14), (-30, 24), z -1..8, PETG core with a 1.5 mm TPU skin; two M3 posts Ø6 x 8 (z 8..16) at (-58, 14) and (-34, 14) up to the plate.

**P12 Wrist strap and ears:** 25 mm strap; pod ears 3 mm thick at x -165..-140 each side with 27 x 3 slots.

**P13 Wrist pod:** shell x -223..-119, y -44..0, z 16..29, walls 2.0, floor 1.6; lid 1.6 at z 27.4..29 with 4 M2 screws; front top edge chamfer 8 x 30 degrees; USB-C cutout 9 x 3.5 at the rear face, y -22, z 19..22.5 (guess). Row A (radial, y -4 to -19): cell with its board stacked, boost 15.2 x 15.2, fuse. Row B (ulnar, y -21 to -40): charger 24 x 19, XIAO 21 x 17.5, DRV8833 20.3 x 12.7, shunt.

**P14 Rocker ring:** CAD ring r 8.7..9.9 about (y -22.5, z 0), x 20..40, split. Switch housing 22..38, y -19.5..-11.5, z -12..-5.5 holds two Omron D2F side by side (size not verified); rocker arm 12 x 4 x 1.5 on a Ø1.5 pin at x 30.

**P15 Harness and hinge drum:** drum core r 13, flanges r 15 at y 19.6..20.4 and 23.2..24.0, core y 19.6..24.0, fixed to the boss; sleeve OD 3.5, 1.5 turns; finger-end clamp at (x 14, y 14.6, z 8).

**P16 Laser module:** datum block, body 10..50 x ±8 x 15.9..25.9 beyond x 32, rail as P3; diode bore Ø5.3 at (y 0, z 20.5) x 38..50; board with a 2-diode OR, 3.3 V LDO and ID chip in the datum block.

**P17 Tester module:** body 10..54 x ±8 x 15.9..26.9; two 0906-1 pogos axial in the front face at y ±3, z 20.5, 6.25 long, tips about x 56 (guess); divider 27 k/100 k on the board.

**P18 Driver module:** CAD driver body with the P3 datum block, plunger bosses and pad pocket; motor pocket and tube unchanged; wall behind the pad pocket 0.6 mm. Collar peg and shuttle snap jaw as the mock: the peg-over-jaw force is still not sized.

**P19 Seat pogo carrier board:** FR4 1.6 at x 3.9..5.5, y ±8.2, z 16.4..20.8, six plated holes (size guess) at the pogo positions, six AWG30 pads on the rear.

**P20 ID board:** 6.5 x 5 x 1.0 inside each datum block, 1-wire ID chip (part not chosen), 1 k series and 10 k DET resistor.
