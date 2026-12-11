# Cephalo-3 leg CAD mock (claw tetrapod, no flight): study note

Cephalo-3 is Forest's name (2026-12-10) for the claw tetrapod: a 300 mm sphere whose lower half is four eighths that pop out on legs. Cephalo-0 stays the sphere with arms. This note covers one leg: shoulder and elbow joints, servos, the claw, the dome piece, and how the claw is kept pole-down. Follows `cephalo0-claws.md`, whose weakest point was exactly this mechanism.

CAD (manifold3d solids) and hand calculation only. Nothing was built, printed, simulated in MuJoCo or measured. Tags: [CAD], [calc], [repo], [web], [assumed]. An independent skeptic re-derived the kinematics and rebuilt the CAD volumes; its corrections are applied below.

## Outcome

**The leg works on paper with a chain drive, with several parts undesigned.** A two-stage 1:1 ANSI-25 roller chain (9-tooth sprockets) shoulder to elbow to wrist keeps the claw pole-down for any joint angle: zero kinematic error over the whole pop-out, 180 deg wrap, no toggle [calc, reproduced]. Real roller slack would add about 3.7 deg [assumed 0.3 mm per stage]. The chain carries 0.15 of its rated working load at 4 kg [calc, rating from a web listing].

"The chain fits" was overstated. What fits are the hull bands of the sprockets and chain. Not designed: the tensioners, the chain length (38 links leaves 4.15 mm too much on stage 1, 26 links 7.95 mm on stage 2, 24 links are 2.4 mm short), and the joint that carries the wrist sprocket torque to the claw (421 N tangential on a 4 mm pin, needs a keyed or flatted fit). Chain tension (131 N at 4 kg with 20 N slack preload) is also a compression load on both links (link 2 buckling safety 1.63, E 2000 MPa assumed) and a radial load on both servo shafts (no limit in the repo).

## The three ways to keep the claw pole-down

| | (a) wrist servo | (b) 1:1 GT2 belt | (b) 1:1 ANSI-25 chain, chosen | (c) parallelogram, two bar sets |
|---|---|---|---|---|
| extra servos / total | +4 / 12 | 0 / 8 | 0 / 8 | 0 / 8 |
| critical member, 4 kg, friction 0.4 | servo 0.81 N m, 0.83 of continuous | belt 128 N, 4.7 times its 27 N rating, FAILS | chain 91 N, 0.15 of 623 N | bar 51 N, buckling safety 2.6 |
| extra mass, four legs | 227 g | 108 g | 297 g | 123 g |
| holding power added | +10 to +44 W | 0 | 0 | 0 |
| problem | 35 mm body does not fit the rim corner (wrist pin must be 36 mm out) | overloaded | heaviest; tensioner and torque joint undesigned | needs 4 bar layers, 15 pieces per leg; packaging not solved |

A single dome-fixed parallelogram offset does not work: bar force 133 N against 130 N buckling load, 2.6 times the ideal, and it would need a 42 mm offset. It stays about 15 to 24 deg from its toggle rather than passing through it; the earlier wording was loose. Two sets 90 deg apart work (lever at least 11.3 mm, constant) but crowd four layers. It is the lighter backup if the chain's 297 g matters.

## What the real parts forced (the stance moved)

The shoulder servo body (STS3215, 45.2 x 24.7 x 35 mm [repo]) would poke through the 147.5 mm skin at the rim, so the shoulder pin moves 22 mm inboard (128 mm from the axis). The 9-tooth sprocket needs the wrist pin 20 mm outboard of the claw spine (21 mm for zero overlap; at 20 mm a 2.9 mm³ overlap remains, not 0.7). Result for the chosen geometry [CAD/calc]:

| | study design point | CAD leg |
|---|---|---|
| foot radius | 230.6 mm | 203.6 mm |
| dome base above floor | 222.5 mm | 211.0 mm |
| tip angle at 4 kg (dome CG +45 mm above base, assumed) | 36.2 deg | 34.1 deg |
| shoulder / elbow travel | 153.7 / 32.9 deg | 131.8 / 17.4 deg |
| width | 761 mm | 707 mm |

(An earlier figure title quoted 135.2 / 10.5 deg from a default geometry; fixed.)

## Closed ball and pop-out

- Nothing leaves the R=150 sphere (0 mm³). The leg folds in the claw cavity of the open-top 2 mm PETG shell (185 g, 197 g with fittings [assumed 1.27 g/cm³]).
- Collisions in the closed ball: 163 mm³ into the own claw's meridian wall and 60 mm³ into the neighbour's, from the corner of the elbow servo; dome 342 mm³; other legs 0 [CAD, reproduced]. These are cut as local reliefs (windows 5.8 x 12.6 mm).
- Reliefs: dome slot 607 mm³ plus the shoulder servo pocket in the 2 mm base plate (3,493 mm³ per leg), about 4,100 mm³ per leg, 30 percent below the earlier 5,815 mm³ (not ten times smaller); own-claw groove 192 mm³ against the earlier 34,457 mm³. The relief has zero clearance; with 0.5 mm clearance the groove is 455 mm³, the skin notch about 80 and the neighbour windows 97 mm³.
- The dome skin is notched by about 54 mm³ at the leg slot, so the closed surface is slightly open there unless a cover is printed.
- Seven named poses along the pop-out collide 0 after the relief, but that is true by construction (the relief is the union of those samples). Thirteen held-out poses leave at most 0.023 mm³.

## Loads (4 kg, friction 0.4 [assumed], static)

- Shoulder STS3215: 1.22 N m, which is 1.25 times its continuous figure (stall/3 = 0.98 N m, a repo convention, not a datasheet value). STS3250 (4.9 N m stall [repo]): 0.75. Stand-up peak for this geometry 1.29 N m at friction 0.5 (the 1.45 N m before was for the study design point). Elbow 0.28 N m, fine.
- Wrist pin: shear 5.7 MPa, bearing on the PETG lug 1.4 MPa, safety 13.6. Elbow stud 4 mm: 258 MPa bending against an A2-70 yield of 450 MPa [assumed], safety 1.75 (1.51 at 5 kg; a 5 mm stud 3.4). Link 1 (5 x 14 PETG): 8.9 MPa, safety 2.1 to 4.95 on the 19 to 44 MPa allowables [repo review], about 1.0 with a stress concentration of 2 at the screw holes. Link 2: safety 3.9.
- Weak spots: the elbow stud, the link-1 screw holes, the link buckling under chain tension, and the shoulder servo's continuous rating at 4 kg.

## Unverified assumptions the skeptic flagged

The repo gives only the STS3215 box size, not which side is the shaft axis or where the horn sits. The CAD assumes the 35 mm side along the shaft and the horn 11 mm from one end [assumed]; `body2` assumes 10 mm. If the shaft axis is the 24.7 mm side, the pocket fit and stack order change. No mounting ears, cable exit or bearing boss are modelled. The web ratings (27 N, 516 N, 623 N) were not re-fetched.

## Mass

Chain drive +74 g per leg, 297 g for four. It is the heaviest option. The planned 3.91 kg Cephalo-3 mass carried 12 servos, so the net change is +77 g only if that figure already held four wrist servos. An STS3250 shoulder (+78 g for four legs) is not included.

## Questions for Forest

1. Chain drive (heaviest, simplest to reason about) or two-bar-set parallelogram (lighter, four layers, packaging open)? I would carry on with the chain and design the tensioner and torque joint next.
2. Accept the lower, narrower stance (foot radius 204 mm, tip angle 34 deg) or move the shoulder servo so the stance goes back toward 231 mm?
3. Still open from before: must the closed ball roll and right itself; may joints lock mechanically (battery time); true eighths of the 300 mm ball or the sketch's scale.

## Untested hardware / unproven

- Nothing built or run; every result is CAD volumes or hand calculation.
- Chain: roller slack, stretch, tensioner, sprocket wear, noise, 9-tooth sprocket sourcing or printing, sprocket-to-claw torque joint, chain length.
- STS3215 mounting, shaft and horn geometry, radial shaft load limit, heating and torque at 1.25 times its continuous figure.
- PETG creep and layer strength at the lugs and screw holes (allowables from a repo review, not tested); impact and drop loads; fatigue.
- Claw shell stiffness; the dome skin notch and its cover; closed-ball seals and windows.
- Pop-out dynamics: only the polar path, seven named plus thirteen held-out poses.

## Files

`leg_cad/s1_lib.py` (parts and kinematics), `s2_mechanisms.py` (three mechanisms), `s3_fit_closed.py`, `s4_poses.py`, `s5_loads.py`, `s6_figs.py`; `leg_cad/results/*.json` (numbers behind the tables), `leg_cad/stl/` (leg parts, claw and dome piece, closed and standing), `leg_cad/figures/leg1..leg4_*.png`; `check2/` is the skeptic's independent re-computation. Run from `leg_cad` with `PYTHONDONTWRITEBYTECODE=1`.
