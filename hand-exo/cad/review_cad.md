# Independent CAD review: Pointer Half-Gauntlet

Both scripts re-run and reproduce the JSON (fit numbers jitter: `tm.sample` is unseeded). Scratch: /tmp/claude-0/review_scratch/. `cad` = handexo_cad.py, `chk` = handexo_checks.py.

## Kill

**1. The motor cannot be installed and the pod is sealed.** `motor_pocket` (cad:359) is an enclosed void. Its only opening is the r2.95 bore (cad:360), so the 12x10 motor cannot go in. `wrist_pod` (cad:171) is also sealed (genus -1), and its lid (cad:173) is built and discarded. Fix: add a lid to both.

**2. There is no torque path from motor to tube.** The shaft is a round r1.5 rod (cad:366) in a 4.04 AF hex bore, with a 0.52 mm gap to the flats. The `hex_drive` figures test a path that does not exist. Stowed, the rod touches the shaft tip (x=41.0) while the collar has a 0.2 mm gap, so thrust loads the gearmotor bushing. Fix: add a D-to-hex coupler, and make the collar the first stop.

**3. The module can be neither retained nor removed.** A rearward slide hits the plate and servo at 20 mm, and no x-stop or latch is modelled. Forward, the collar peg interferes with the shuttle's 1.3 mm front wall for d≈0.3-3.5 mm. The check hides this with a pair exemption (chk:42, chk:108) and 20 mm sampling steps. Fix: 0.25 mm steps, no exemption, plus a detent, a front stop and a front-open peg slot.

## Major

**4. The dovetail has zero clearance at the bottom.** Rail slope is 1.5/2.7 and slot slope is 1.5/3.0 (cad:254, 264), so the side gap falls from 0.15 mm at the top to 0.000 at z=12.8. A 0.05 mm lateral shift already interferes (1.5 mm³). The "lift" test (chk:114) moves the module down, so it does not test retention, and `retained_in_z` is a literal string. Fix: use matching slopes, and test +/-y and +/-z shifts.

**5. The pad check uses the wrong lever.** chk:164-170 treats T as a pure moment: 0.157/53.5 mm=2.93 N, 2.33 kPa. The only rigid path is the hinge, 17.3 mm from the axis, so F=0.157/0.0173=9.1 N acts outside the pad rows. The near row then carries 9.1x(17.3+51)/53.5=11.6 N over 1260 mm², i.e. 9.2 kPa, above the 8 kPa limit, for the worse torque sign. The far row goes into tension, which only the (unattached) strap can carry. Fix: anchor the strap, and enlarge the near pads to at least 1450 mm².

**6. The push-path check cannot fail.** 182 kPa is 30/(pi·7.5·7.0) and ignores the CAD. The end wall is a flat box 3.0 mm from the fingertip, and the "contoured 250 mm²" claim (cad:336) is not modelled. A flat wall on a dome gives about 394 kPa at 2 mm indent. The pawl uses a 90 N push (chk:189), the finger 30 N. The 22.5 mm bit offset gives an unchecked 0.675 N·m pitch couple. Fix: model a cap-shaped pad, compute the area from the CAD, and use one push value.

**7. The hinge is not closed.** chk:192 uses `Fh = ... if False else 14.0`, a magic number. The pin ends only 0.2 mm past the boss face (y 19.8 vs 19.6), so no clip fits. `hinge_arm` meets the splint face to face with no fasteners, so the whole MCP load goes through an unmodelled joint. Fix: model screws, a pin groove and the bearing.

**8. The tendon and pawl are absent, and the renders contradict.** `tendon_pawl` is built (cad:408) but never added to the assembly (cad:454). No drum or pulley exists. `tendon_stroke_mm` = 2x13x60° is tautological, and a 90° sweep needs 40.8 mm vs 27.2 mm. Renders 1 and 2 are the same flex=0 pose, yet render 2 is captioned "finger straightened, bit paid out". My flex sweeps are clear to 90° for s=0, 27.2 and coupled. The peg's 1.0 mm pocket bears 13 MPa at 30 N, 39 MPa at 90 N (limit 15).

**9. The mass is understated.** `fill=0.55` (chk:147) is wrong for 2.0-2.5 mm walls, which are solid at 3 perimeters. At fill=1.0 the on-finger mass is 59.7 g and the total 160.9 g, against 41.8 g and 115.8 g reported. The study's 57.3 g matches; chk:158 never asserts it.

**10. Parts are floating or unsupported.** The XIAO footprint equals window 1 exactly, so 0% of it sits on plate (boost 53%, DRV8833 57%). `thumb_saddle` is detached and penetrates the hand by 678 mm³. `palm_strap` passes through the thumb box by 1566 mm³ and is not linked to the plate.

**11. The SOFT filter hides real collisions.** chk:35 and chk:44 exempt any pair that includes a SOFT part, whatever the partner. `petal_p` sits 1.0 mm into the cup's palm wall (270 mm³), because the window at cad:292 cuts only the side walls. `petal_r/l` overlap 14 mm³ each. All three are labelled "vs skin". Fix: allow SOFT only against `HANDN`.

## Minor
- `ROD_LEN`=16 but the comment says 20 mm (engagement 11.8 vs 15.8 mm).
- Only the driver module is swept (the laser diode overlaps its body by 587 mm³). No wall is under 1.2 mm.

## Top 3 fixes
1. Make the module and pod assemblable: openable pocket and lid, a D-to-hex coupler, and a latch and stop. Remove the peg exemption and sample slides at 0.25 mm.
2. Rework the dovetail with matching slopes and real +/-y, +/-z tests. Redo the loads: pads with the hinge lever, push area from CAD, the eccentric couple, and the pin from T.
3. Make the checks able to fail. Restrict SOFT to skin, drop the hard-coded values, assert mass with a realistic fill, and sweep every module with s coupled to flex. Model the tendon, pawl and fasteners so the load path is closed.
