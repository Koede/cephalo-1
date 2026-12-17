# Cephalo-3 chain leg, round 3: bushed wrist, even teeth, elbow sleeve

Status 2026-12-12. CAD (manifold3d solids) and hand calculation only. Nothing is built, printed or measured. Tags: [CAD] solid model, [calc] hand calculation, [assumed] my number with no source, [repo] from the repo, [web] from a web page.
Builds on `cephalo0-claws-chain-fixes.md` (round 2, leg_cad4, commit 63e0698). Code: `leg_cad5/` (imports leg_cad4 read-only and patches it; run with `ZV=10 N1=40 N2=28`). Figures: `leg_cad5/figures/fig1_wrist_journal.png`, `fig2_elbow_sleeve.png`.
3D viewer (added 2026-12-16): `leg_cad5/z12_export3d.py` bakes the 41 poses of the same solids (dome and lunes with the relief cuts) into a JSON, `z13_build_viewer.py` embeds it in `leg_cad5/viewer/viewer_template.html` (three.js r147 from a CDN) to give one self-contained page: `ZV=10 N1=40 N2=28 python3 z12_export3d.py model3d.json && python3 z13_build_viewer.py model3d.json index.html`. The chain is a solid band there, not links.

## Outcome

Forest said "keep improving", so this is round 3 on the chain leg. It fixes what the round-2 check called major, and an independent check of round 3 again found the first draft too kind. What stands now:

| Round 2 problem | Round 3 change | Result after the independent check |
|---|---|---|
| Wrist pin in a 3 mm PETG link-2 plate: 50-145 MPa vs 19 | Link 2 gets a boss r 7 mm, so the journal is 11.1 mm long, with a pressed bush (OD 6 / ID 4.1) on the Ø4 steel pin, which is fixed in the claw. The claw gets a pocket r 7.3 for the boss. | Pocket and boss clear by 0.30 mm with 0 overlap at every wrist angle [CAD]. The bearing stress is **not** solved for a bronze bush: realistic bush ID bearing is 8-23 MPa on four legs (up to 27 MPa on three) [calc]. That is above the 13.8 MPa catalogue limit the skeptic quoted for an oil-bronze bush [web, one catalogue, not rechecked by me]. A polymer bush with a high static rating fits: igus iglidur G lists 80 MPa static at 20 C ([igus data](https://www.igus.co.uk/info/plain-bearings-g1-material-data), [igus wiki](https://www.igus.eu/plain-bearing/wiki/load)). PETG boss behind the bush 4-15 MPa (18 on three legs) vs 19 allowable. Pin bending 79-114 MPa on four legs, up to 138 on three, in a steel pin I assumed at 450 MPa. |
| Fixed pads over odd (9-tooth) sprockets: chain length moves 0.196 mm p-p | 10-tooth sprockets, 40 and 28 links (both even), centres C0 = p(N-Z)/2 = 95.25 and 57.15 mm, built 0.075 mm short. | For even tooth and even link counts the two sprocket polygons are translates of each other, so the chain hull length is Z p + 2 C exactly, at every rotation. Numerically 8.5e-14 mm p-p [calc, reproduced by the skeptic]. A half-pitch phase error changes the length by only 2.6-4.2 micrometres. **But** pads still see the strand height ripple, (1 - cos 18 deg) RP = 0.50 mm, which moves the path 0.127 mm (stage 1) and 0.160 mm (stage 2) p-p; with an assumed chain stiffness of 100-1000 N/mm that is a tension swing of roughly 13-180 N p-p [assumed]. So "set once" still fails with pads. Recommendation: no pads, one slotted take-up (see below). |
| Elbow Ø4 stud cannot replace the servo output screw | Hollow aluminium sleeve OD 8 / ID 3.4 clamped to the horn, the servo's own M3 screw (about 34 mm long, head on the sleeve end) runs through it. Spool and plate bores 8.4 mm. | Sleeve bending 12-15 MPa if the plate shares the load, but **the plate carries about nothing**: the 0.2 mm bore gap is 14 times the 0.014 mm sleeve deflection [calc]. The realistic case is a cantilever off the STS3215 horn: root moment 1.9 N m (4 legs) / 2.3 N m (3 legs) at stance, 2.3 / 2.7 at mid-travel, 2.5 / 3.1 closed; sleeve bending 40 / 48 MPa (aluminium ok); root shear 78-120 N. **I found no STS3215 output radial or moment rating**, so this is unproven. |
| Cage posts embedded 0.5 mm, 0.30 mm fits | Posts at radius RP + PLATE_H/2 + 2.8, embed 3.5 mm in link 1; plate starts 0.6 mm off chain 1; bracket 0.6 mm off the horn. | Fits widened in CAD. A 3.5 mm embed in 5 mm PETG bears about 150 MPa by my hand estimate against 19, so the posts need metal reinforcement at the root (not drawn). |

Collision results [CAD, final reruns after the pin fix]: stance foot radius 199.8 mm (design point 231), dome base 219.3 mm, tip angle 32.8 deg (rest-of-robot CG +45 mm [assumed]), shoulder travel 124.1 deg, elbow 38.7 deg, width 699.7 mm. Closed ball raw overlaps per leg: dome 672, own claw 45, neighbour claws 5 (each window), other legs 0 mm3. Relief per leg: dome slot 1126, own groove 59, neighbour windows 5.0 each, skin notch 183 mm3, total 1196. Chain with pads bulged 1224, worn 1269, no pads 1136 mm3 per leg. Held-out residual after relief 0.000 mm3. Internal unwanted overlaps: none at 21 poses nominal; with every part grown 0.25 mm (a 0.5 mm separation test) only the designed 0.3 mm layer gaps flag (link 2 x spool 27.6, link 2 x wrist sprocket 27.6, bush x sprocket 6.6, chain 1 x chain 2 52, bulges, lock-pin pairs at most 1.8 mm3).
Other checks [CAD]: wrist pin x claw 0, key bar one piece (466 of 468 mm3), keyway ligament 4.8 mm in t (3.4 normal), flange gap 1.17 mm, chain-2 ring x claw 0 with a 0.68 mm wall margin in t, pin insertion sweep collision free. Chain drive mass 102.5 g per leg (round 2b: 94.4 g) [CAD volumes x assumed densities, aluminium sleeve; steel sleeve +5.3 g; omissions add 3-8 g].
Variants tried [CAD]: Z=9 (38/26) foot 197.2, closed raw 590 / 35 / 4; Z=10 with 38/28 links foot 193.7, with 38/26 foot 192.6 (also even, so also invariant, but a shorter reach); Z=10 with 40/28 links chosen because it keeps the longest foot radius (199.8 mm) of the even options.

## What the independent check found

**A. Pin end protruded 0.99 mm3 outside the lune (fixed).** The pin now starts at -a_c + 3.0 mm.
**B. The stated assembly order is impossible.** Chain 2 cannot go on the wrist sprocket and spool first and then drop the sprocket into the keyway. A feasible order [CAD, skeptic]: (1) drop link 2 with boss and bush from above with a +8.5 mm offset in t, then slide about 9 mm in -t into the pocket; (2) drop the sprocket alone into the keyway (it tolerates about 0.1 mm in t); (3) wrap chain 2 over sprocket and spool and close the master link; (4) push the pin in from the outer face. Step 3 needs the pads retracted or no pads: chain length tolerance (about 0.1 %, 0.18 mm [assumed from memory of handbook values]) is larger than the 0.15 mm slack I built in.
**C. Journal mechanics were 20 N low.** I had used net pull T + T0; to match the elbow calculation it is T + 2 T0 (128.4 N on four legs, 155.2 N on three, with 20 N pre-tension [assumed]). A contact patch also shrinks the effective lever, so the bearing stress is higher than the average-bearing figure. Corrected numbers are in the table.
**D. Not drawn: pin retention, bush retention.** The pin is a sliding fit and can walk out; the bush is flush with no flange or stop. A pressed bush in PETG relaxes and creeps.
**E. Link 2 to the servo horn is not designed.** A 12 mm stadium sits on a Ø20 horn with a bore 0.05 mm clear. The sleeve overlaps the horn by 12.3 mm3 where I designed a 0.3 mm press.
**F. Elbow angles and resultants corrected.** Angle between chains at mid and closed is 94.0 and 76.3 deg (round 2 note said 97 / 82). Resultant on the spool 138 / 175 / 202 N (4 legs, stance / mid / closed) and 167 / 212 / 244 N (3 legs).
**G. Tooth steps.** 10 teeth give 36 deg claw-angle steps; the key bar has two orientations (180 deg apart is 5 pitches, so one only matches the chain phase) and the vernier is still missing.
**H. Loaded or worn chain bulge** was not tested against the 0.67 mm wall margin.

Confirmed by the check [CAD, independent booleans]: pocket / boss clearance, round 2 raw collisions, relief and stance, even-Z hull-length invariance, masses (102.7 g per leg with aluminium sleeve in their rerun).

## Corrections to the round-2 note

It still says 9 teeth, 38 / 26 links, a_c 29, a Ø4 elbow stud, 94.4 g, 40 deg indexing, net pull T + T0, and a 3 mm bore journal that "needs 7.5-10.7 mm". Round 3 supersedes all of those. The "set once" claim for the pads in round 2 and in this round's draft was wrong; see the table.

## Untested hardware and unproven

- **STS3215 output under a 1.9-3.1 N m cantilever moment** (a calc, no rating found). Could be the deciding unknown for the whole elbow.
- **Wrist bush**: realistic bearing 8-23 MPa (27 on three legs); needs a high-rated polymer bush such as iglidur G, which I have only seen as a catalogue static rating, not for FDM-printed PETG backing, creep or temperature.
- **Chain tension**: no pad scheme works; a slotted take-up is my own conclusion from the hull-length result, not drawn and not tested. Chain stiffness, chain length tolerance (about 0.1 %) and PETG creep are assumed.
- **Cage posts**: steel reinforcement at the root in link 1, **master link**, **pin and bush retention**, **link-2 to horn attachment**, **sleeve clamp and screw-head recess**, **claw-angle vernier**, servo ears, wires and dome interior are not drawn.
- **Lock mechanism** (cam servo, mount, torque) assumed; standing time needs both locks (7.1 h) against 44 or 139 min with none [calc, 63.9 Wh repo pack].
- **Tolerances**: 0.1 mm keyway clearance, 0.165 mm flange gap and 0.3 mm layer gaps are below typical FDM tolerance. PETG stiffness (E about 2 GPa), steel 450 MPa, aluminium 6061 are assumed.
- Round-1 statics (4 kg, mu 0.4, CG +45 mm [assumed]) are taken as given. Nothing was tested.

## What I would do next

1. **Bound the cost of the chain leg.** Round 3 fixed the two round-2 majors on paper and again found a next failure each (bush rating, pads, servo output rating). The pattern is that each fix exposes another overhung joint.
2. If staying with the chain: replace pads with one slotted take-up, specify an iglidur G bush with a flange and a retained pin, add metal sleeves to the posts, and find or measure the STS3215 output moment capacity (the one unknown that could kill the elbow).
3. Otherwise switch to the two-bar parallelogram backup (never detailed), or build one leg on a bench and measure before more CAD.
