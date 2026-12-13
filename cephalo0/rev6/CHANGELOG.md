# Cephalo-0 rev 6.1: what changed from the stage 6 version

Written 2026-12-06 by the rev 6.1 arm and joint engineer.  Folder `/home/user/cephalo-1/cephalo0/rev6`.  The stage 6 version is the rev 6 note as first delivered (140 of 154 CAD lines, S2 only with a rigid coupler).
Tags: [CAD] [calc] [repo] [datasheet] [recall] [assumed] [sim].  Nothing outside `rev6/` was edited.

## Result

| Item | Stage 6 | Rev 6.1 |
|---|---|---|
| CAD lines that pass | 140 of 154 | 158 of 160 (the 154 old lines: 152 pass; 6 new lines, all pass) [CAD, `rev6_checks_out.txt`] |
| Cants set to zero (regression) | 153 of 154 | @@CANT0@@ |
| Lines still not passing | 13 FAIL, 1 OPEN | 1 FAIL (the hull-method ring line of rotor A, 780.2 mm3, a method artefact), 1 OPEN (the coupler lug notch, 66.6 mm3) |
| S2 coupler problem | "24 N on each A foot, 1.5 N on each B foot at any play; cause not found" | cause found and fixed in the model: the coupler `connect` equality was 685 times softer in the slot model than in the rigid model, and the slot limit was soft.  Feet 17.3 / 8.4 N at the design play of 0.02 mm [sim] |
| Tolerated coupler lost motion | not known | 0.05 mm total, with rigid links; 0.02 mm plus a chain stiffness of 30 kN/mm or more [sim, `coupler/coupler_analysis_out.txt`] |
| Pose table | none | `pose_table.json`: 4 arms x 4 poses |

## CAD (the 14 stage 6 lines)

| # | Stage 6 line | Value | Cause | Fix in 6.1 | Now |
|---|---|---|---|---|---|
| 1, 2 | B pins and bushes against segments | 16.948 mm3 | the steel L0 and L0n inserts (riding on segment 0) overlapped segment 1 in the stowed pose; the canted hinge moves segment 1 against them (found by the pins-in-bores line) | L0 rho 24.0 -> 23.5 mm, bolt direction 50 -> 56 deg (`L0_ANGLE_DEG`).  Two new lines: inserts against segments 1 to 6 swept through 87 deg of the swing (59 steps), and the stowed gap to segment 1 | 0.0 mm3; gap 0.435 mm (limit 0.3) |
| 3 to 8 | deploy A (ball to propeller and ball to leg, three orders each): arm against body or eye | 0.029, 0.389, 0.029, 3 x 0.047 mm3 | the swing pocket was built only from the lateral overhang beyond |y| = 40 mm, sampled every 3 deg, clearance 0.4 mm: grazing points were missed | pocket from the whole surface of every segment and moving part (1.0 mm point spacing), joint step 1 deg, clearance 0.5 mm; three joint orders as before | 0.0 mm3 in all six |
| 9 | rotor A swept ring against the fixed body, the other rotor and its arms (hull of the blade outline) | 1138.094 mm3 | no collision: the hull of the (r, z) outline bridges the concave notch of the trimmed root.  Two further facts found on the way: zero-thickness fins on the trimmed segment touched the B band (see `rev6_joints.py` below) | exact ring (`rev6_ring.py`, per-slice annuli of the solid) and an independent brute-force test (`rev6_ring_bruteforce.py`: blade turned through 360 deg in 1.5 deg steps) | hull line still FAIL (780.2 mm3: a hull artefact, line kept); exact ring 0.0 mm3, clearance 2.89 mm (A) and 1.40 mm (B); brute force 0.0 mm3 at 240 angles, smallest gap 3.00 mm (A against the band) and 1.49 mm (B) |
| 10 | A coupler plate swept over the leg swing against body parts | 75.511 mm3 | real: the canted plane moves a +y plate 8.1 mm toward the tip, over the seam into rotor B | plate and lever pin on the -y side (`COUP_Y["A"] = -27.9`, `LEVER_PIN_Y["A"] = (-32.7, -24.0)`): the canted plane moves a -y plate toward the root | 0.0 mm3 |
| 11, 12 | A bolt L2 extended (ball, propeller) against segments | 7.767 mm3 each | the canted bolt runs 1.5 mm past the lug barrel into segment 1 | clearance hole for the bolt in the upstream segment (`A_UPSTREAM_BORE`) | 0.0 mm3 |
| 13 | B bolt L0 extended (ball) against segments | 0.6 mm3 | the same L0 bolt and insert (cause not traced separately) | closed by the same L0 move (rho 23.5, 56 deg) | 0.0 mm3 |
| 14 | OPEN: A lug slot breaks through the skin | 66.474 mm3 | unchanged: the 135 deg leg swing of a flush hinge driven from the body | not closed: needs the snap cover decision (`decisions_for_forest`) | OPEN, 66.583 mm3 |

Also in 6.1: the lock bore wall line of stage 6 (B L1 rho 6.79) stays as it was.

## Files changed

* `rev6_features.py`: `COUP_Y`, `LEVER_PIN_Y` (A on -y); B L0 rho 23.5; `L0_ANGLE_DEG = 56` (was a hard-coded 50 in `lock_axis`); `A_UPSTREAM_BORE`; `POCKET_CLR` 0.5, `POCKET_STEP` 1.0; `_surface_points` vectorised; `swing_pocket` samples the whole surface.
* `rev6_joints.py`: `seam_relief` now cuts with the cutter (sphere minus wedge) mapped to the stowed frame, not with the cut-out piece of the segment itself.  The cut-out piece coincided with the segment faces to 1e-13 mm and left zero-thickness fins on the trimmed segment (A segment 2, B segment 1).  They have zero volume, so no overlap line saw them, but `min_gap` to the B band read 0.0 mm at 24 to 48 deg of relative rotor angle.  Segment volumes and `RELIEF_LOG` are unchanged (3439.7 and 273.9 mm3).
* `rev6_checks.py`: 6 new lines (exact ring and exact clearance per rotor, L0 insert swept, L0 insert stowed gap); the old hull line is kept and still reported.  160 lines in all.
* `rev6_ring.py`, `rev6_ring_bruteforce.py`: new.
* `rev6_pose_table.py`, `pose_table.json`: new.
* `coupler/static_test.py` (one-arm static test against the analytic linkage), `coupler/coupler_analysis.py` (plot and tolerated lost motion): new.  Results: `coupler/static_test_stage6_out.txt`, `coupler/static_test_rev61_out.txt`, `coupler/coupler_analysis_out.txt`, `coupler/coupler_lost_motion.png`.
* `phys6/arm_gen.py`: the coupler `connect` gets `solref 0.0004 1`, `solimp 0.9999 0.9999 0.0005` (stage 6: default solref, `0.99 0.999 0.0005`); the slot limit gets `solimp 0.9999 0.9999 0.0002` (stage 6: `0.95 0.99 0.0002`); optional elastic slide `cstretch` (`REV61_STRETCH_K`, N/m); `SLOT_HALF` default 0.01 mm (design play of the cone seat; stage 6 default 0.15).  `REV61_CONNECT_OLD=1` gives the stage 6 values.
* `phys6/s2_play.py`: more plays (0.001 to 0.86 mm) and the elastic cases.  `phys6/build_phys.py`: unchanged; `cephalo0_phys.xml` is now the 0.02 mm model and `cephalo0_phys_slot0p3.xml` the 0.3 mm one.
* `arms_deliver.py`: no longer needs `sim_results.json` (it was not used).  `rev6_patch_actuators.py`: new, applies the rev 6 text fields after `arms_deliver.py`.
* Regenerated on the canted geometry: `actuators.json`, `arms_actuators.json`, `parts_list.csv`, `parts_spec.json`, `loads.json`, `loads_out.txt`, `cad_out.txt`, `cord_paths.json`, `tendon_check.json`, `stl/arm_*_cord.stl`, `cephalo0_stl/`, `mjcf/`, `rev6_checks.json`, `rev6_checks_out.txt`.
* `cephalo0-rev6.md`: section 6.1 on top.  `README.md`, `changes_for_others.md`, `mjcf/INTERFACE.md`: updated.

## What did not change

Cants (A +16.860 deg, B -14.335 deg), propeller stops (A -63.233, B -87.453 deg), A leg end -134.515 deg, B leg end -156.0 deg, detent set, lock bolt sizes other than B L0 (rho, angle), the OPEN notch.
