# Cephalo-3 chain parts: chain length, tensioners, wrist joint, shoulder servo (study note)

Follows `cephalo0-claws-leg-cad.md`, which left four parts open. CAD (manifold3d solids) and hand calculation only; nothing printed, built, bench-tested or simulated. Tags: [CAD], [calc], [repo], [web], [assumed]. An independent skeptic re-derived the arithmetic and rebuilt the CAD volumes; its corrections are applied here, and where a figure still shows a superseded number the errata below say so.

## Outcome

**The four parts are designed on paper, but "it all fits" is not shown.** The chain length and the stance numbers reproduce. The tensioners, wrist joint and lock were drawn with the chain modelled 3.2 mm wide. Real ANSI-25 chain is 4.7 to 7.9 mm wide [web], and with that width the two stage chains overlap each other by 303 to 848 mm³ and the raw own-claw overlap at standing rises from 90 to 207 to 434 mm³ [CAD, rebuilt by the skeptic]. Next step needed: redo the stack with the real chain width before anything is called fitted.

## What holds

- **Chain length.** Zero-slack centre distance C = p (N - 9) / 2 with p = 6.35 mm and 9-tooth sprockets: 38 links gives 92.075 mm and 26 links gives 53.975 mm. The old 90 / 50 mm left 4.15 mm and 7.95 mm of excess chain; 24 links for stage 2 is 2.375 mm short [calc, reproduced]. Decision: links 92.0 mm and 53.9 mm (chain-taut), printed about 0.5 mm short and brought to length by +/-0.5 mm slotted take-up joints.
- **Stance with the new lengths:** foot radius 206.2 mm, dome base 215.4 mm, shoulder travel 129.2 deg, elbow travel 22.5 deg [CAD/calc, reproduced]. Tip angle 34.0 deg as drawn, but see the CG sign error below: about 33.5 deg.
- **Raw collision volumes** (no relief): closed ball dome 402, own claw 153, neighbour claws 46, other legs 0, nothing outside R150; named poses unchanged at 0 for neighbours and other legs. Tensioner shoes add 13 to 21 mm³ [CAD, reproduced].
- **Loads:** chain tension 110.7 N tight plus 20 N slack, 131 N compression on both links. Link 1 buckling safety 2.6, link 2 only 1.40 (was 1.63 before the longer link; 3.33 with a 4 mm thick link), E 2000 MPa [assumed]. Link 1 is about 1.1 with a stress concentration of 2 at the screw holes. Elbow stud 4 mm: 185 MPa [calc].
- **Servo shaft load from the chain:** 131 N on the shoulder shaft (0.39 N m bending) and 141 to 181 N on the elbow shaft (2.1 to 2.7 N m bending, 91 percent of the servo's stall torque). The repo has no radial load spec for the STS series, so this is reported, not passed.

## What the check corrected

| Item | First claim | Corrected |
|---|---|---|
| Chain width | drawn as 3.2 mm layers, "fits" | real 4.7 to 7.9 mm; stage chains overlap 303 to 848 mm³; own-claw raw 90 to 207 to 434 mm³ at standing |
| Tensioner pad stroke | 3.22 / 4.64 mm (stage 1), 2.47 / 3.25 mm (stage 2), new / worn | 4.56 / 6.57 and 3.49 / 4.60 mm: under load one strand is tight, so the other pad takes all the slack (1.41 times larger) |
| Spring stress | stage-2 spring at its 900 MPa limit | that is the both-retracted state; loaded state 540 / 651 MPa new [calc] |
| Stage-1 shoe force | runs out at about 0.3 percent stretch | 1.4 mm, 0.58 percent of the chain (stage 2: 2.5 mm, 1.5 percent) |
| Orientation slop | 5.6 deg new, 10.6 deg worn, "13.4 mm at the foot" | angles reproduce [assumed play and stretch]; 13.4 mm is the NEW state, worn is 25.6 mm at the foot. The tensioners do not remove this slop |
| Wrist joint | 3 x M2 equal share, bearing safety 1.9 to 2.8 | one of the three screws breaks out of the top of the claw attach block (hole column 78 percent solid, wall ring 60 percent). Raise the block (5 mm to at least 8 mm above the pin) or move the bolt circle. At a 2 mm effective bearing length the PETG safety is 1.4 (0.94 if two screws carry everything) |
| Slotted take-up joints | clamp friction safety 2.7 | not drawn in CAD; 300 N preload under an M2 head is 40 MPa on PETG; limited to 19 MPa the safety is about 1.3 |
| Tip angle | 34.0 deg (earlier 34.1) | claw centre of gravity had a 23 mm sign error inherited from the earlier leg CAD: 33.5 deg new, 33.55 deg old |
| Lock | recommended: +82 g, standing 40 min to 7.1 h | the lock servo, cam, bolt and housing were a sketch, not CAD solids; the tab alone raises the raw dome overlap mid pop-out (318 to 507 mm³). The 7.1 h needs an elbow lock that was never designed. Shoulder lock only: 118 or 371 min depending on the servo power law (unmeasured, 3 times apart). Release under load is unsolved; holds one angle only |
| Servo ratings | stall/3 "not a datasheet value" | vendor pages list STS3215 10 kg-cm (0.98 N m) and STS3250 16 kg-cm (1.57 N m), so STS3215 at 4 kg and friction 0.4 is 1.29 times its rating, and an STS3250 is 0.81 (four legs) or 1.07 (three legs), not 0.77 and 1.03. The STS3250 size 45.22 x 24.72 x 35 mm is on several retailer pages, but the repo has none |

## Decisions made on paper (with the status above)

1. **Chain length:** keep 9-tooth sprockets, 38 and 26 links, L1 92.0 and L2 53.9 mm. A shorter stage-2 option (24 links, 47.55 mm) collides more (own claw 332 mm³ against 153). Offset links (37 / 25) collide less but their strength derate is unchecked.
2. **Tensioners:** slotted take-up joints for coarse slack plus a double-acting spring slipper inside each loop (PETG pads, one coil spring each: 0.42 N/mm, 19 coils, 20 mm free length for stage 1; 0.47 N/mm, 17 coils, 17 mm for stage 2 [assumed catalogue sizes]). Rejected: eccentric elbow stud (cannot set both stages), eccentric sprockets (about 0.45 mm centre swing over the sweep), leaf-spring slipper (about 1100 MPa), idler. The stroke must be redone at 4.56 / 6.57 and 3.49 / 4.60 mm.
3. **Wrist joint:** sprocket bolted to the claw wall with 3 x M2 x 8 on a 5.2 mm bolt circle, so the 4 mm pin carries force only (131 N). Screw shear 26 / 39 MPa against 261 MPa (safety 6.7); the attach block geometry and the PETG bearing length need redoing (above).
4. **Shoulder servo:** keep the STS3215 only if a lock is added; otherwise an STS3250 is a drop-in at +78 g. Holding by servo torque stays the battery problem (40 or 112 min at 4 kg, 80 percent of 79.92 Wh, depending on the unmeasured servo power law). Limiting robot mass or duty is not viable (STS3215 limit 3.1 kg on four legs, 2.3 kg on three, against 4 kg planned).

Mass: the chain parts add 4.4 g per leg; chain-drive total about 315 g for four legs; lock +82 g (assumed masses, not modelled); about 4.09 kg with the lock.

## Errata for the figures in the project files

`fig1_standing_and_closed_ball.png`: tip angle 34.0 deg should read about 33.5 deg; one dimension label overprints. `fig2_tensioners_both_stages.png`: pad strokes and the spring-stress line are superseded (see table). `fig3_wrist_joint_section.png`: the 120 deg screw geometry is wrong at the block top; safety 1.9 to 2.8 is an upper estimate. `fig4_before_after_table.png`: tip angle row 0.55 deg too high; chain drawn 3.2 mm wide. `fig5_shoulder_servo_options.png`: the 7.1 h column needs an elbow lock that does not exist; the lock is a sketch.

## Next step

Redo the leg stack with the real chain width (4.7 to 7.9 mm), with the corrected stroke, wrist block and lock as solids. If the two chains plus claw slot still collide, switch claw orientation to the two-bar-set parallelogram (lighter, 123 g, but four bar layers).

## Untested hardware / unproven

- Everything: static CAD and hand calculation. Nothing printed or bench-tested.
- Real chain width and the stack with the claw slot, lug and stud lengths; chordal action of 9 teeth (0.56 mm rise).
- Slotted take-up joints (not drawn), spring slippers (catalogue sizes assumed, no part chosen), orientation slop (play, residual after take-up, stretch all assumed).
- Wrist joint load sharing between screws, PETG bearing creep, 0.1 mm hole clearances (below FDM tolerance), sprocket sourcing (custom or printed).
- Lock bolt, cam, SCS0009-class lock servo (size assumed), release under load, stiffness of the tab.
- Servo shaft radial load (141 to 181 N elbow) with no repo limit; servo heating at 1.29 times its continuous rating; real servo power draw while holding.
- Closed-ball skin notch (71 mm³, open through the 2 mm skin, 239 mm³ with the lock tab) and its cover.

## Files

`leg_cad2/v0_lib.py` (parts, chain, tensioner and lock models), `v1_chain_length.py`, `v2_tensioner.py`, `v3_wrist.py`, `v4_servo.py`, `v5_rerun.py`, `v6_loads_mass.py`, `v7_figs.py`; `leg_cad2/results/*.json` (numbers behind every table); `leg_cad2/figures/fig1..fig5*.png`; `check3/` is the skeptic's independent re-computation. Run from `leg_cad2` with `PYTHONDONTWRITEBYTECODE=1`.
