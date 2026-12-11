# Revolver tool hand R2 (all N20): CAD, checks, loads (2026-12-11)

R2 is the "all N20" option of the shrink study (toolhand-revolver-shrink-study.md), taken into parametric CAD.
Same function as rev 1 (five printed cartridges in a 5-chamber cylinder, one fed into a spinning barrel), but every servo is a
Pololu 12 V HPCB micro metal gearmotor (12 x 10 mm, 3 mm D shaft) and the transmissions are printed.

| | rev 1 (built) | R2 study estimate | R2 CAD (this) |
|---|---|---|---|
| mass | 347 g | 260 g | **288 g** |
| tool tip above the hand base | 205 mm | 141 mm | **147 mm** |
| widest reach from the tool axis | 54 mm | 41 mm | **44.3 mm** |
| body top (without tools) | 202 mm | | 122.1 mm |
| feed stroke | 90 mm | | 69 mm |

Differences from the study and why: the cylinder sits 6 mm higher (z 20) so the worm and selector motor fit under the stored
cartridge flanges; the posts moved out to r 25.5 so the swept chamber walls clear them; the printed parts came out heavier than the
study's estimate (no lightening pockets yet).

## Drive train
- **Selector**: N20 30:1 with encoder + printed 1-start worm (PD 8, m 1) on a printed z 15 wheel under the cylinder (15:1, lead angle 7.1 deg, printed efficiency about 0.37, so self-locking). 144 deg turn about 0.5 s.
- **Feed**: N20 100:1 + printed 16T GT2 pulley (PD 10.19) + 3 mm belt to a printed roller at the bottom; belt carriage with a finger rides on a 3 mm steel rod and a 3 mm carbon rod.
- **Spin**: four N20 100:1, four z 12 m 0.8 pinions on a printed z 42 ring gear that is part of the barrel (3.5:1), barrel on 2 x 6704-2RS.
- **Electronics** (boxes only, not designed): XIAO RP2040, 3 dual motor drivers, hall switches.

## Checks (toolhand_r2_checks.py -> toolhand_r2_checks.json), all pass
Static overlaps at park, cylinder turn sweep -144..144 deg (3 deg), feed sweep 0..69 mm for each chamber (1 mm), barrel spin sweep
for each tool (10 deg): no overlap anywhere. Tightest gaps: carriage to belt at park 0.2 mm, cylinder wheel to worm tower 0.3,
ring gear to plate 0.4, pinion to housing top 0.4, cylinder to selector motor 0.72.

## Loads (same file, "loads")
- Spin: four N20 stall 1.52 N m at the barrel (coupler design twist 1.9), no-load 94 rpm. Working points: drill 0.15 N m gives 85 rpm (want 100), screw 0.30 N m gives 76 rpm (want 60, ok), seat 1.0 N m gives 32 rpm (want 40), each motor then at 66 % of stall torque, about 5 W heat each, short moves only.
- Pinion tooth stress at one-motor stall 27.7 MPa vs 30 MPa printed allowable (the tightest tooth); ring gear 15.4 MPa; selector wheel 25.8 MPa at stall.
- Feed: belt force 25 N at stall; holding the 8 N work push takes 32 % of stall torque, above Pololu's 25 % continuous guideline (0.92 W vs 0.56 W): needs a printed latch or a duty limit.
- Selector: worm axial thrust 28.7 N at stall (carried by collars). Backlash about 0.3 mm, about 2.3 deg on the wheel, versus 2.4 deg allowed by the bulkhead bore, so approach each chamber from one side and give the bore a lead-in cone.
- 12 V pin: all six motors stalled 4.5 A of 5.2 A; typical screw driving about 1.0 A.
- Coupler: 5 N side load at the tip + hand weight = 0.96 N m, design 9.4; spin stall twist 1.52 of 1.9 N m.

## Coupler fit (toolhand_r2_coupler_fit.py)
Only 8 clockings (deg) leave all four M3 seats in solid plate with no fused feature over a head; DELTA = 312 is built in.
Screw heads need the cylinder (and stored cartridges) removed to reach: free driver access with everything fitted is 0 / 2 / 13 / 37 mm.
The rear plate overhangs the collar (r 28.3) out to r 44, so the grip-room metric of rev 1 (100 deg free) is 0 deg for R2.

## Independent review (3 read-only reviewers) and what was fixed
Fixed: the barrel was three disconnected solids (ring gear not joined to the journals; now one hub tube, and a check that every printed part is one solid);
the pin socket in the rear plate was refilled by the ring above it (pin overlapped the plate, hidden by an exemption, now cut last, exemption removed);
the worm crest sat on the plate surface (relief cut, 0.6 mm gap); barrel lead-in cone enlarged to 3 mm deep, mouth r 9.2.
Checks tightened: peak torque at gear efficiency 0.95 (stall 1.70 N m, coupler 0.89 of 1.9), hex-shank arm 1.86 mm (11.9 MPa),
net gear-mesh side force on the barrel bearings (49 N at stall, front bearing 39 N, still well under the 6704 rating), worm self-lock only above friction 0.125
(below that it backdrives), 2-of-4 and 1-of-4 pinion sharing (0.86 and 1.71 of the gearbox limit), rod-bushing friction in the feed (11.5 N advance, 3.4x the continuous heat guideline),
speed targets flagged (drill 100 rpm exceeds the 94 rpm no-load speed; seat reaches 32 rpm vs 40 wanted), cartridge sideways offset: 0.5 mm clean through the bulkhead and lead-in, 0.75 mm hits the bulkhead bore (so +/-0.5..0.6 mm, about 2.0 to 2.4 deg).

Open design gaps the review found (geometry is collision-free but this is not yet an assemblable design):
- Feed pulley cannot be installed: it sits between the motor sleeve and the bearing tower, both fixed in housing_top. Needs a removable tower or split housing_top.
- Belt: no clamp on the carriage, no tensioner, length not a whole tooth count, roller axle cannot be inserted past the pedestal.
- No retention for the cap, housing_top, housing and bulkhead (no screw bosses), no axial retention or M1.6 face-screw features for the six N20 motors, selector motor cannot slide past its strap.
- No D-flats on printed hubs (worm, pulley, pinions) and bearing seats at nominal size.
- Hand-base screws: 3 of 4 heads are unreachable with the hand assembled; the plate must be bolted on first, and removal needs a full teardown.
- Hall switches, magnets, wires and screws are not modelled; a few printed walls are under 1.2 mm (chamber wall 0.8, worm tower, pedestal).
- Backlash margin 4 %: relies on one-sided approach and the home magnet; tolerances not budgeted.

## Not done yet
Assembly features pass (items above); dynamic sim of the R2 motors (torque-speed, times, currents over a tool change); lightening pockets; real wire routing; feed latch;
electronics board design (off-the-shelf boards only).

Files: toolhand_r2_cad.py, toolhand_r2_checks.py/.json, toolhand_r2_coupler_fit.py/.json, toolhand_r2_render.py + toolhand_r2_1..4.png,
toolhand_r2_viewer.py + _viewer_template.html + toolhand_r2_site/ (viewer), toolhand_r2_plots.png, toolhand_r2_parts.json, toolhand_r2_stl/.

## Further minimisation study (2026-12-11): toolhand_r2_min_study.py -> toolhand_r2_min_study.png
Variants come from the `R2_OVERRIDE` hook in toolhand_r2_cad.py (`n`, `pitch`, `ch_r`, `motor_ang`; default build unchanged, 287.5 g) via toolhand_r2_variant_export.py.
- B R2-lite (3 spin motors at 110/180/250 deg, printed parts lightened 20 %, est.): 273 g CAD, about 251 g; collision-free (static, turn sweep, feed sweep at 3 mm steps; spin sweep not rerun). Seat 1.0 N m takes 88 % of stall per motor (8 W each), side force on the barrel bearings 48 N (same as 4 motors; only a 120 deg layout cancels it, and that collides with the carriage side).
- C = B + 4 chambers: 258 g CAD, about 238 g; 4 tools; rear plate overlaps the electronics boxes (needs rework).
- D cartridge spins in its own chamber (concept, not checked): about 244 g, reach 47.6 mm, tip 128 mm, 3 pinions give 0.61 N m stall (no 1.0 N m seat). Needs the chamber bore wider than the gear (pitch 21 mm).
- E magazine in the arm, through the connector: does not fit. A 3-tool magazine reaches 28 mm from the arm axis; the tip bay face is dia 40 (20 mm). It would also move the shared coupler pin board.
- Screw feed from the barrel (earlier idea): dropped. The cartridge only reaches the barrel after 45 of the 69 mm stroke, so a barrel thread can feed the last 24 mm only.
The widest reach (44.3 mm) is set by the rear plate and the selector motor, not by the feed.

## Plunger rethink: central linear extender (2026-12-11)
Forest: make the feed "like the linear extender", in the centre of the cylinder magazine, pushing from inside. `toolhand_r2_plunger_study.py` slices the real R2 meshes and checks a central column by boolean.
- **Clearance maths.** A column of r 5.7 on the cylinder axis is free only z 5.2..81.5 (rear plate below, bulkhead above); above that the housing, barrel bearing, spindle and the as-built 150/210 deg spin motors (11.6 mm from the axis) are in the way. The arm path (radial, station side) hits the selector worm (z 3.4..12.6), so the worm has to move off the station azimuth. Spin motors at 100/220/340 deg stay 14 mm or more from the axis (and balance the gear side force).
- **Free circle** between the chamber walls is r 5.86: rotating sleeve (r 4.8..5.7, 5 slits), stationary slotted tube (r 3.7..4.6), screw dia 4 or a belt loop.
- **Arm** parks below the wheel (z 5.3), so the cylinder and wheel go up 3.1 mm and the stroke is 83 mm.
- L1 central screw, 2 mm lead: self-locks (mu > 0.14), 42 N at stall, 2.7 s per stroke. L2 central belt: 0.9 s, 8 N hold is 20 % of stall (0.64x heat guideline), no self-lock, belt cannot be tensioned inside the tube. L3 bought micro actuator (PQ12 class): does not fit.
