# Real force and motion chain, Pointer Half-Gauntlet (R3a)

Frame as in the CAD: x along the index finger from the MCP axis, y toward the thumb (right hand), z up. mm, g, N, N·m. Tags: (calc) from `calc/*.py` (output saved beside each script), (looked up: source + URL), (guess). Sources were read through search summaries only (page loads were blocked), so every "looked up" value should be re-checked on the page. Part dimensions are in `mech_drive_parts.md`. Scripts: `calc/hinge_pads_tip.py`, `tendon.py`, `drive_chain.py`, `printed_strength.py`.

## 0. Findings that change the first CAD
1. **The 250 mm² fingertip contact in refine/C2.md cannot exist.** The fingertip section is π·7.5·7.0 = 165 mm² (calc). Best case is 182 kPa at 30 N, not 120.
2. **The 2:1 tendon needs a motion multiplier, not a bigger drum.** Cord length change is exactly R·θ (calc, the eyelet moves with the drum), so a 13 mm drum gives 13.6 mm at 60°. The 27.2 mm bit stroke needs a movable sheave (cord fixed at A, round the sheave on block B, to shuttle S).
3. **The module must grow rearward.** With a rotating coupler, a sliding hex rod that stays 6 mm engaged at full stroke, and a thrust stack at the front, the tip at x 85 forces the module rear to x −0.9 (calc, `drive_chain.out`). First CAD had x 10. Hyperextension past about −15° will touch the plate pads (guess, sweep in CAD).
4. **The slider costs bit accuracy.** The cord measures arm angle, then runs along x to the splint, so a slider offset δ moves the bit 2·δ (calc). A 2 mm axis mismatch gives about 4 mm of bit position error (guess). The stops and the over-travel spring absorb it; do not trust the bit position to better than about ±4 mm.

## 1. MCP hinge
Load path of the twist (calc): bit torque T 0.157 N·m at the 1.1 A cap (0.235 stall, looked up: bom_verified.md S1 https://www.pololu.com/product/997) → splint → slider strap (two screws, 14 mm apart) → hinge arm → M3 pin → two MR63ZZ in the plate boss → boss web → plate wing → plate → pads. The only rigid force line is the arm shank contact, y = 15.65, so F = T/0.01565 = **10.0 N** (15.0 N at stall). Tension and compression both close through the plate wing (x −24..−5, y 16..23, z 16..18.5, 2.5 thick) into the dorsal plate.

| Item | Spec |
|---|---|
| Pin | M3×12 ISO 7380 button head, A2-70, head recessed in the arm (Ø6.2 × 1.9 counterbore). Shank through arm, a 1.4 mm spacer sleeve, both bearings. |
| Retention | Nut capture: M3 ISO 4032 nut in a hex pocket on the boss outboard face, shim 3.1/4.0 × 0.5 under it, blue thread-lock (guess). No E-clip needed. |
| Bearings | 2 × MR63ZZ 3×6×2.5 (looked up: bom_verified.md S16 https://aimsindustrial.com.au/products/ezo-ball-bearing-metal-shields-mr-series) in a slip bore **Ø6.05** with retaining compound. A press fit of 0.10 mm gives about 17 MPa mean hoop stress and will creep in PETG (calc), so no press fit. |
| Bearing loads | A 24.5 N, B 14.4 N at 1.1 A; 36.6 / 21.6 N at stall (calc). Pin bending 27 / 40 MPa, shear 2.2 / 3.3 MPa against 450 MPa yield (guess: recalled ISO 3506-1, not re-opened). MR63ZZ rating not found; loads are small (guess). |
| Boss | r 14.0. Drum ring y 17.0..20.6, web y 20.6..23.0, bores y 17.0..23.0 (web hole Ø4.6 for y 17.0..18.0, then Ø6.05). Arm hub y 12.8..16.6, gap 0.4 to the boss. |
| Slider | Obround slots 3.7 × 13.7 (±5 mm of travel) in the arm strap at x 27.0 and 41.0, z 4.5. M2.5×10 screws into M2.5 heat-set inserts (OD 4.0, hole 3.7, looked up: bom_verified.md S15 https://www.3djake.com/ruthex/threaded-insert-m3-100-pieces covers M3; M2.5 values are generic, guess) in the splint ledge, with a 4.2 mm stainless spacer tube (OD 3.4, ID 2.6, guess, buy or turn) so the strap slides on 0.2 mm clearance. Slot bearing 3.7 MPa at 10 N (calc). |
| Arm to splint | Strap on the ledge face (y 17.0), screws as above. Roll, pitch and yaw of the strap are held by the planar contact plus the two screws; only x is free. |

Free hinge, so the finger flexors, not the pads, hold the push pitch couple (0.675 N·m at 30 N, 6.5 % of 110.7 N index flexion force, from handexo-cad.md). Yaw (3 N side load, 0.34 N·m) is not carried by this hinge; it needs the radial flange (open, section 7).

## 2. Tendon
Chain (calc, `tendon.out`): drum on the plate boss, groove y 18.2..19.4, cord-centre r 13.0 → cord C1 (Liros DC 35 SK75 Dyneema Ø0.38, 350 N, looked up: bom_verified.md S14 https://www.liros.com/catalog/en/dc-35-p3399/) → eyelet E on the arm tower → block B (spring cartridge) → sheave on B → cord C2 → shuttle S. A cord anchor knot sits in a Ø2.2 pocket on the drum at 45° behind the top.

| Item | Value |
|---|---|
| Stroke law | S moves 2·13.0·θ = 0.454 mm/deg; full 27.2 mm at 59.9°. Lost motion 4.0 mm = 8.8° (the pawl lift). Over-travel 6.8 mm of cord from 60° to 90° goes into the cartridge spring. |
| Guide channel | Only E slides: Ø1.2 hole through a 5 mm tower, 1.0 mm entry radius. Cord turns 17.1° = 0.30 rad there. The drum arc rolls and the sheave is a 693ZZ (3×8×4, looked up: bom_verified.md S16) on an M3 axle, so they add no capstan loss. |
| Capstan | e^(μφ) at μ 0.05 / 0.085 / 0.15 / 0.25 = 1.015 / 1.026 / 1.046 / 1.077 (calc; μ 0.085 is Dyneema on an aluminium drum, looked up: Practical Sailor tech guide via search summary https://www.practical-sailor.com/?p=818467; others are guesses, no measured UHMWPE-on-printed-PETG value found). Friction is not a problem. |
| Return spring (on S) | Rod Ø2 steel, spring wire 0.30, mean Ø2.7, 59 active coils, free 71.7, rate 0.06 N/mm (guess: custom). 1.5 N extended, 3.13 N stowed (stowed length 19.5 is 1.2 mm over solid). Stress 927 MPa (calc). |
| Extend / retract forces | Retract tension at the drum 3.1 N extended, 6.4 N stowed (μ 0.085); MCP moment 40 to 84 N·mm. Extension keeps the cord taut: 2.34 N at the drum side at μ 0.085 and 2.23 N at 0.25. |
| Cartridge (in B) | Piston and spring: preload 7.0 N (> 6.55 N needed at μ 0.15), rate 1.0 N/mm, wire 0.45, 18 active coils, free 23.8. Peak 13.8 N at 90° = 180 N·mm, 19 % of the 0.96 N·m MCP capacity quoted in refine/C2.md (guess). Spring stress 1306 MPa is too near the limit for music wire (guess ~1900 MPa tensile): treat as open. |
| Tensioner | The M3×10 set screw is the piston's front stop: 0.5 mm per turn, 4 mm of range; turning it in shortens the effective cord. Set it so S just reaches its front stop at θ = 3°. Terminations: figure-8 stopper knot plus a drop of cyanoacrylate in a Ø2.4 × 2 pocket (guess), at the drum, the piston, the anchor post A (Ø2 steel, x 82) and the S lug. |
| Stops | Rear (stowed) and front (extended): a Ø2 steel post at x 75.0, y 10.9 in the slab, running in a 2.4-wide, 29.2-long slot under S (S-frame x 1.8..31.0). B has its own rear stop block at x 22..24. |
| One-way pawl | Spring-loaded lever above S. Tooth is a Ø2.0 × 3.0 steel dowel (a PETG tooth bends at 24 MPa under 90 N, SF 1.3, so steel). It rides S's top face and drops into a 2.4 × 2.4 notch at S-frame x 5..7.4 when S reaches the front stop. Notch face is vertical on the push side. The lift slider LS on the S lug moves 4.0 mm before it picks up S; a 30° wedge on LS raises the tooth 1.4 mm. Point = spring extends and the pawl drops; curl = LS lifts it, then S retracts. |
| Lockout | **Open.** Fail-safe intent: a second (stowed) notch for the same tooth, lifted only by the lockout servo, so power off or module off keeps S locked stowed. The servo (16×8.2×16.5, looked up: bom_verified.md S6) moves to the rear of the shelf with a Ø0.8 steel push wire to the pawl tail. Geometry is a first layout only. |
| Peg gate | The module peg D3 enters a TPU 95A gate (2.4 thick, 3.2 wide, 3.0 long) in S. Deflection 0.6 mm needs about 6.4 N (calc, E 26 MPa guess); removal pull about 10 N. Forward hold must exceed 3.1 N spring force, bench-test. |

## 3. D-to-hex coupler and thrust (`drive_chain.out`)
- **Chain, x from the rear:** motor body 1.1..26.6 (Pololu 997, 25.5 long, shaft Ø3 D, 9 long, looked up: bom_verified.md S1/S3) → shaft enters a brass coupler sleeve (hex AF 4.0, bore Ø3.0 D, 8 mm) inside the tube 26.6..34.6 → K&S 3/16 in hex tube (AF 4.76, wall 0.36, inside 4.04, looked up: bom_verified.md S12 https://industrialmetalsupply.com/hobby-metals-ks274; part number unconfirmed), x 26.6..68.5 → sliding hex rod AF 4.00, 33.2 long (x 35.3..68.5 stowed) → shoulder → thrust bearing → bit holder → bit tip x 85.
- **Torque:** D-flat chord 2.24 mm, bearing 7.8 MPa at 1.1 A and 11.7 MPa at stall on a retaining-compound joint, shaft shear 30 / 44 MPa, tube Bredt shear 13 / 19 MPa, hex flats 1.9 / 2.8 MPa (calc; flat depth 0.5 mm is a guess).
- **Thrust path:** bit → holder → thrust bearing → collar → peg D3 → S → pawl tooth → splint → cup. The rod's rear end stops 0.7 mm short of the coupler sleeve, so the gearmotor bushing sees no axial load. Thrust bearing: F3-8M style (3×8×3.5, **size and rating not verified**). The PTFE washer alternative fails pv: 0.047 MPa·m/s at 30 N and 0.141 at 90 N against about 0.04 (guess).
- **Tip play:** 0.04 mm hex clearance over 6.0 mm engagement, 43.7 mm overhang → 0.29 mm (calc).
- Bit protrudes only 5 mm beyond the holder face (guess); recessed screws need a slimmer holder.

## 4. Strength fix for the two limit misses
**Near pad row (9.2 kPa vs 8):** near row widened from y −8..13 to **y −14..15**, length 36 → **40** (x −94..−54 and −45..−5), area 1512 → 2320 mm². With the new hinge lever (15.65), near row 12.98 N = **5.60 kPa** (limit 8, 1.43× margin). Stall burst 8.4 kPa (16 kPa limit, guess). The far row carries 2.95 N in tension, which the palm strap takes through two 30 × 2.5 slots in the ulnar plate edge. The sourced capillary figure 4.27 kPa (looked up: https://mdpi.com/2313-7673/10/8/519) is not met (0.76×); duty is seconds, and meeting it would need 3040 mm².
**Fingertip cap (202 vs 200 kPa):** move the cap rim from x 90 to the dome equator x 86.5, zero gap to skin, TPU 95A 2.5 thick, plus a 10 mm TPU friction sleeve behind the rim (x 76.5..86.5). Projected area 165 mm² → 181.9 kPa; with 1.8 N of sleeve friction (μ 0.5, p 8 kPa, guess) **170.8 kPa**, 1.17× under 200. A 1.3 peak factor (guess) gives 222 kPa, above the 188 kPa discomfort value (looked up: https://mdpi.com/2313-7673/10/8/519), so also cap the push at 25 N in firmware (150 kPa mean).

## 5. Printed strength (`printed_strength.out`)
PETG 31.9 MPa in layer, 13.4 MPa across layers (looked up: https://polymaker.com/wp-content/uploads/lana-downloads/PolyLite_PETG_TDS_EN_V5.4.pdf, V5.2 values via search summary; V5.4 lists 50.8 / 42.8, so the sheets disagree and I used the worse pair). A Weibull study gives 47 / 50 / 30 MPa (X/Y/Z, https://espace2.etsmtl.ca/32374/1/83%20-%20Weibull%20analysis%20of%20the%20effect%20of%20d.pdf). Plate formula for the end wall is recalled (guess).

| Part | Load | Stress | SF |
|---|---|---|---|
| Cup end wall, 3.0 → **4.0 mm** | 90 N overload | 6.8 → 3.8 MPa across layers | 2.0 → **3.5** |
| Pawl tooth and S notch | 90 N | PETG tooth 24 MPa (SF 1.3); steel dowel on notch 15.0 MPa; S behind notch 3.4 MPa | 2.1 (in layer) |
| Boss web 2.4 mm | stall, R_A 36.6 N | 4.7 MPa across layers | 2.9 |

At 30 N working load the SFs are 10.5, 6.4 and (1.1 A) 4.3.

## 6. Print and tolerance rules
Orientation, support and walls are per part in `mech_drive_parts.md`. General: all walls ≥ 1.2 mm; clearance holes +0.15; slide fits +0.20; bearing bores +0.05 with compound; heat-set holes Ø3.7 (M2.5). Tolerances are guesses until a coupon is printed.
