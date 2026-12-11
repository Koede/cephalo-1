# Revolver tool hand R2-lite: CAD, checks, loads (2026-12-11)

R2-lite is the R2 "all N20" build (see "R2 first build" at the end) with the two choices Forest made on 2026-12-11:
**option B** (three spin motors instead of four, plus lightening) and **option L1** (the plunger is a linear extender in the middle of the cylinder magazine
and pushes from inside). Same function as rev 1: five printed cartridges in a 5-chamber printed cylinder, one fed 69 mm into a spinning barrel.
Every motor is a Pololu 12 V HPCB micro metal gearmotor (12 x 10 mm, 3 mm D shaft); the transmissions are printed.

| | rev 1 (built) | R2 first build | **R2-lite (this)** |
|---|---|---|---|
| mass | 347 g | 287.5 g | **257.2 g** (solid about 261 g before the lightening pockets; 254.2 g before the review fixes added a home-stop rail, a thicker flange and a bigger arm head) |
| tool tip above the hand base | 205 mm | 147 mm | **149.7 mm** (cylinder raised 2.7 mm for the arm park) |
| widest reach from the tool axis | 54 mm | 44.3 mm | **52.3 mm** (selector motor now points to -y) |
| body top (without tools) | 202 mm | 122.1 mm | 124.8 mm |
| feed | belt carriage on two rods, outside | same | **lead screw on the cylinder axis, arm through slits** |
| spin motors | 1 servo | 4 N20 | **3 N20 at 0/120/240 deg (no net gear side force)** |

## How the central feed works
- **Column**: a stationary slotted printed tube (r 3.7..4.6) on the cylinder axis, part of `feed_base`, with a 683ZZ in its top.
- **Sleeve**: the cylinder rotates on the column through a printed sleeve (r 4.8..6.0). Lightening keeps the sleeve only at the worm wheel, a hub ring at the middle web and the top 6 mm.
- **Screw, nut, arm**: a printed screw (dia 4, 2 mm lead as a 2-start 1 mm-pitch thread; modelled as a plain cylinder at the major radius) inside the column. The nut (4.4 long, 0.6 mm above gear A when parked) carries a radial arm (root 3 x 3.5 starting inside the nut, head 5 wide, r 8.8..13.5) that leaves through slits in the column, the sleeve, the worm wheel and the chamber's inner wall and pushes the cartridge flange's rear face from below (0.2 mm gap in the CAD). The arm's width in the column slot keeps the nut from turning.
- **Drive**: Pololu N20 30:1 with encoder standing on the rear plate, shaft down into a printed train in pockets in the plate: z10 (on the screw) - z10 - z10 - z12 (on the motor), centres on a line at azimuth 84 deg from the cylinder axis, covered by `feed_base` (4 x M2 x 3, blind holes with a 0.5 mm floor).
- **Parking**: the arm parks under the wheel (arm top z 7.8) for every cylinder turn, so the cylinder and wheel moved up (z_cyl0 22.7, wheel z 10.7). Arm travel park to fully fed: 77.3 mm (8.3 rise + 69 stroke).
- **Pull-back**: the arm can only push. Two 3 x 1.5 mm N52 magnets (arm head, and a pocket in each cartridge's flange rear face, opposite poles) bring the cartridge home; a second printed ring, `rail_low`, 0.3 mm under the stored flanges, is the home stop (the review found that without it the magnet drags the cartridge down with the arm). The upper C-rail stops ejection. Estimated pull 3.5 N face to face, 1.4 N at the 0.4 mm ready gap, against about 0.3 N needed. **This is an estimate and the weakest new idea: test it on the bench before trusting it.** A mechanical alternative would need an outer slot in each chamber wall and a C-shaped arm that cannot rise past the flange, so it was not taken.
- **Keyed cartridge**: the -y groove is 4.0 wide and the -y rib 3.4 (the +y pair is 3.0 / 2.4), so a cartridge loads one way only. That also fixes the barrel to one homing angle (0 deg): at 180 deg the keyed cartridge cannot re-enter its chamber, so the homing hall/magnet is single-angle.
- **Rejected**: a hook or cup arm (the flange r 7.5 is wider than the neck, so a cup cannot rise past it); belt drive inside the column (width, no tensioning); L3 bought micro actuator (does not fit); a screw on the barrel (the cartridge only reaches the barrel after 45 of 69 mm).

## Layout facts found while building it
- The central column (r 5.7) is only free z 5.2..81.5; the arm's radial path hits the selector worm, so the worm moved to az 180 deg (-x side) and its motor points toward -y (selector assembly modelled toward +y and mirrored by `my()`); the worm sits midway between two slit angles (slits every 72 deg) so it always meshes full teeth.
- The three spin motors at 0/120/240 deg stay at least 19 mm from the column axis.
- Hand-base screws: the gear-train pockets, the post bosses and the feed screws blocked every clocking, so one rear post moved from 20 to 40 deg, the feed-base screws moved to the two ends of the cover, and DELTA is 133 deg. Only 132..134 deg work (a 1-3 degree window): it is a calculated, not a tolerant, clocking.

## Checks (toolhand_r2_checks.py -> toolhand_r2_checks.json), all pass
Static overlaps with the arm parked and with the arm at the stored flange; cylinder turn sweep -144..144 deg (3 deg steps, arm parked); feed sweep 0..69 mm (1 mm) for each of the five chambers with the arm pushing; arm travel from park to the flange at each index (0.5 mm steps); barrel spin sweep for each tool; every printed part is one solid. Cylinder turn sweep again with every cartridge dropped 0.3 mm onto `rail_low` (hits none). Arm slits tolerate +-2.75 deg of index error (bulkhead bore tolerates 2.4). "All pass" means the collision sweeps; gear meshes (gears are tip cylinders), the worm across a wheel slit and printed fits are not checked, and 3c/5d are reported, not gated (5d: rigid sideways offsets of 0.75 mm overlap). Tightest gaps (mm): neck to C-rail 0.49, sleeve to column 0.2, arm in column slot 0.2, screw to column 0.2, feed motor to worm tower 0.2, parked arm to thrust ring 0.29, arm to bulkhead 0.4, ring gear / pinion to housing_top 0.4.

## Loads (same file, "loads")
- **Feed**: screw lead angle 10.3 deg, self-locks only above friction 0.18 (a dry printed pair is about 0.25; a lubricated one may back-drive, so keep the hall/encoder check and do not count on a zero hold current). Gear A and the screw foot ride on the plate pocket floor, so the collar friction (mu 0.2, r 4) counts: **thrust at motor stall is 18.3 N, not the 36.7 N the thread alone gives**. Advance under the 8 N push plus 2 N friction takes 55 % of stall (0.41 A, 4.8x the heat at 25 % torque, short move). **The printed 3.0 mm core buckles at 12.9 N (E 2 GPa), 19 N (3 GPa) or 32 N (5 GPa) over its 78 mm free length at full stroke**, so the feed needs a software current cap of about 12 N (66 % of stall, 0.49 A): thin margin over the 10 N advance. Bench-test a printed screw; fallbacks are a thicker core or a bought T4x2 lead screw in the same envelope, or hanging the screw from the top bearing so it is in tension. Arm root bending 15 MPa at the 12 N cap (23 MPa at stall; allowed 30). Feed gear tooth z10 19 MPa at stall (z10 and z12 gears undercut at full addendum: profile shift or stub teeth are open).
- **Spin, three motors**: barrel stall torque 1.27 N m (coupler design twist 1.9), no-load 94 rpm. Drill 0.15 N m gives 82 rpm (100 wanted, misses), screw 0.30 N m gives 69 (60 wanted, ok), seat 1.0 N m gives 11 rpm (40 wanted, misses) with each motor at 88 % of stall (0.72 A, 8 W: short moves only; speed, current and heat now use the same 0.85 efficiency). Two of three pinions sharing the seat move: 0.86 of the gearbox limit. Net gear side force on the barrel bearings is zero only for equal sharing; with pinion shares 1 / 0.8 / 0.8 it is 5.7 N, 1 / 1 / 0.5 gives 14 N, one pinion alone 28 N (6704s are rated far above).
- **Selector wheel torque path (review finding)**: the five 3.8 mm slits cut the wheel into sectors and leave five 3.0 x 1.2 mm sleeve strips, 11.5 mm long, between wheel and first web. Bending in a strip is 51 MPa at motor stall, 21 MPa at a 40 % current limit, 5 MPa at the 0.02 N m the cylinder needs. With a slit centred on the worm only 2.2 of its 6 mm face is engaged (59 MPa at stall, 24 MPa at 40 %). **The selector needs a software current limit of 40 % of stall (0.30 A).** The wheel has no real teeth in the CAD, so the worm engagement across a slit is a hand calculation, not a collision check.
- **Tooth stress**: spin pinion at one-motor stall 27.7 MPa vs 30 allowable (tightest), ring 15.4, selector wheel 25.8.
- **12 V pin**: all five motors stalled 3.75 A of 5.2; typical screw driving about 0.8 A.
- **Coupler**: 5 N side load at the tip plus hand weight 0.95 N m (design 9.4); spin stall twist 1.27 of 1.9.
- **Lightened parts**: spindle tube wall 2.1 mm shear 1.3 MPa; ring-gear web (2 mm) shear 0.7 MPa.

## Lightening (toolhand_r2_lighten.py)
Isogrid pockets (rib 1.6, pitch 9) in the underside of the rear plate outside the hand base's contact disc and clear of bosses, pockets and the selector (-1.3 g); the spindle tube thinned from r 11.5 to 9.8 and 2 mm-web pockets in the ring gear (-3.1 g); the cylinder sleeve trimmed to three bearing/hub zones (-1.1 g). Bulkhead and housing_top pockets were tried and dropped (nothing to gain: bores, bosses and motor feet take the area). Cartridges not lightened (magnet pocket and walls). Cartridge rear bore is now r 1.2 (the magnet pocket moved to 3.3 mm off the axis). `R2_NOLIGHTEN=1` gives the solid build.

## Open items (not collision problems)
- Pull-back magnets are an unproven estimate; the arm touches or nearly touches the flange while the cartridge spins in the barrel (needs a 0.3 mm back-off during spin, one more control state).
- Hand-base screws: with everything fitted the free driver access is 10 / 37 / 10 / 5 mm; the cylinder, cartridges and rails must be lifted off to drive them (57 mm free then).
- Selector backlash margin 4 % (one-sided approach and the bore lead-in cone are required); printed walls under 1.2 mm (chamber 0.8, column 0.9, sleeve 1.2 with 5 slits of 3.8 mm, tower walls); no screw bosses for cap, housing_top, housing, bulkhead; no D-flats; gears and screw modelled as plain cylinders; wires, hall switches, magnets not modelled as solids; gears are exposed in the plate pockets (debris); the arm must be parked before any cylinder turn (software interlock).
- **From the independent review (6 agents; confirmed or partly confirmed), still open**:
  - Magnet pull-back: 1.4 N at the ready gap, 1.2 N at the 0.3 mm home gap (est.); magnet pockets open toward each other so retention is glue only, polarity is unkeyed in the pocket (mark it), pocket walls 0.55-0.8 mm; no extraction capability and no "cartridge home" detection (add a hall or an encoder check before any turn).
  - The 0.3 mm rail gap is the stop; the two lunes at the station catch the flange at its +x side only, so the magnet pull tilts it slightly (chamber play limits that).
  - Selector unit: cradle width 12.2 vs motor 12.0 and a 0.05 mm strap, motor has no floor; tower, cap and arm-head walls 0.25-0.45 mm; needs a lid and a shelf.
  - Printed fits have no tolerance budget (0.2 mm gaps, a 0.1 mm screw-in-nut gap, zero bearing-journal allowance): print a coupon per fit.
  - Arm on a 4.4 mm nut: push offset 10.65 mm is 2.4x the nut length, so tilt friction is large; add a second guide or a longer nut if the bench shows binding. The slotted 0.9 mm column twists about 5 deg at 10 N, so the sleeve slit (0.4 mm per side) is the real torque reaction.
  - Park end of travel has about 0.4 mm of margin at the top (hall + encoder limit, hard stop not modelled).
  - Assembly order is strictly bottom-up and the hand-base screws need a full teardown; cap, housing_top, housing and bulkhead have no screw bosses; coupler DELTA window is +-0.24 mm and the frame mapping is a mirror, so test-fit a printed plate on the real hand base.
  - Arm-magnet stray field is about 12 mT at 5 mm and 2 mT at 10 mm: place the hall switches at least 15 mm from the arm's path.
- Dynamic sim of the new feed and spin (times, currents over a tool change) not done; the viewer's timeline is illustrative (feed speed from the no-load 44 mm/s at 85 %).

Files: toolhand_r2_cad.py, toolhand_r2_checks.py/.json, toolhand_r2_coupler_fit.py/.json, toolhand_r2_lighten.py, toolhand_r2_render.py + toolhand_r2_1..4.png, toolhand_r2_viewer.py + _viewer_template.html + toolhand_r2_site/, toolhand_r2_plots.png, toolhand_r2_parts.json, toolhand_r2_stl/, toolhand_r2_plunger_study.py/.png/.json (the L0..L3 options study), toolhand_r2_min_study.* (the B/C/D/E study; it was run on the first build).

## R2 first build (history; git 79c53ad)
Belt-driven carriage on two rods outside the cylinder, four spin motors, 287.5 g, tip 147 mm, reach 44.3 mm, DELTA 312. An independent three-reviewer pass found and fixed: the barrel was three disconnected solids, the pin socket was refilled, the worm sat on the plate, the lead-in cone was too small; open items it left were all belt-feed assembly problems (pulley could not be installed, no belt clamp or tensioner, roller axle) that the central screw makes moot.

- The plunger options study (toolhand_r2_plunger_study.*) predates the review: its L1 figures (42 N, self-lock above mu 0.14, 2.7 s) ignore the thrust-collar friction and the screw buckling limit found afterwards; use the numbers in "Loads" above.
