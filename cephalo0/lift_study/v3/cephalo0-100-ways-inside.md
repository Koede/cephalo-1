# Cephalo-0 best fit: how it actually sits inside (2026-12-18)

Replaces the numbers in `cephalo0-100-ways.md` (that file still describes the old C001, which fails the stricter inside check below). Study only, nothing built. All part sizes are guessed or recalled, not measured.

Figure: `render/best_inside.png` (three to-scale sections: along one arm, a slice at latitude -30 deg, and an unrolled map of every arm pocket).

## What changed
Forest's point: folded arms are not just paint on the surface. A "fold in half" arm is two layers thick, the second layer sits under the first, and neighbouring arms must not collide down there. The stow check now uses the buried layer's real radius (R minus 1.5 segment thicknesses, so narrower in angle and stricter). The old best fit C001 failed it. After a re-search, 900 designs pass; 2 also survive mass +15%, drag +30% and battery -20% as separate cases, and none survive all three at once.

## New best fit (C002)
- 360 mm ball, 3 rotor sections x 2 arms. Each arm has 5 segments, 80 long x 90 wide x 36 thick, folded: 3 segments outside, 2 folded back underneath (arm folds into 240 mm, 76 deg of arc).
- Arm roots at -70, -40, -15 deg latitude, rotor azimuths 0, 60, 120 deg. All six arms stow upward.
- Blade radius 0.45 / 0.526 / 0.562 m, 8.19 kg, 100 Wh, hover 4.1 min (3.7 pessimistic), thrust margin 1.66, about $1,780 (guessed), 39 motors (servos included).
- Legs: 4 segments each, STS3250 hip and MG90S knee servos, about 8.5 mm/s, stability 80 mm. Roll: band wheel, one scored line only.
- Stress: passes mass +15%, drag +30%, battery -20% one at a time. Fails all three together (per-motor hover power 482 W vs 480 W limit).

## What the sections show
- Slice at latitude -30: the arm pockets in the same layer do not overlap (0 overlaps checked on the buried and outer layers). Pocket depth is 72 mm of the 180 mm radius, leaving a free interior of radius 104 mm where buried layers are present.
- The six arms' pockets take about 7.8 L of material space against a 24.4 L ball, so roughly a third of the ball.
- **Space for the three rotor motors**: a column of radius 52 to 104 mm exists only between z = -92 and +92 mm (about 184 mm tall). Three D69x30 motors with belt planes and bearings can just stack there, with the mast through the middle. Nothing larger than a small bearing fits in the bottom 40 mm or the top 40 mm: free radius there is 0 to 52 mm because the buried layers and root hinges take it.

## What still does not work (unsolved, not hidden)
1. **Cap rotor drive.** The cap rotor carries the lowest arms (root at -70 deg), but its motor must sit up inside the middle column. A belt or gear has to pass from the column down through the zone where the cap arms' buried layers and root hinges are. I have not drawn a layout that does this.
2. **Fold knuckle and servo horn.** The 180 deg fold needs a back-stop so segments stay flat when extended and curled flush when folded. A servo plus horn plus hinge pin per joint at 36 mm thickness is tight; I drew the servo bodies to scale but not the horns, pins or wires.
3. **Slot indexing.** When the shells lock for ball mode, each arm must lie over a pocket on the section it is stowed against, and counter-rotating sections must stop at exact angles. Locks (Hirth) are in the model; the angle indexing is not.
4. **Open pockets in flight.** Empty pockets are open holes in the sphere surface during flight and walking. Drag from this is not modelled.
5. **Flat versus curved segment faces.** Flat 90 mm segments on a 180 mm radius ball leave a gap up to 8 mm; curved faces are assumed.
6. **Batteries.** Rotor batteries live in the rotating sections (no slip ring), so each section also needs its own pack space; the drawing shows one 100x50 mm pack block as a placeholder.
7. **Yaw torque balance** of three counter-rotating sections is not modelled, and blade drag is still a guess; both need a thrust stand.

## Questions for Forest
- Is a 360 mm ball with three rotor sections OK? Nothing passes at 300 mm.
- Is about 8 kg and 100 Wh OK, and a budget near $1.8k (guessed)?
- Keep the "wider than long" rule exactly? It makes designs heavier.
- OK to build a blade-pair thrust stand next?
