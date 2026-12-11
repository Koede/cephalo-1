# Revolver tool hand: tool-change sim (2026-12-11)

An animated simulation of the revolver tool hand's cycle (select, feed, spin, retract) on the real CAD from
`toolhand_revolver_cad.py` (option O1, see `toolhand-revolver-cad.md`). Every part moves at the speed its servo can reach,
and loads and collisions are checked along the whole timeline.

- Interactive 3D viewer: https://claude.ai/artifact/M5rmje8QkFt6QnivjuH71M (play, scrub, 1× to 0.1× speed, jump to each phase,
  hide part groups, section on the tool axis; the tool on the feed glows red; servo torque and 12 V current on the right).
- Video: `toolhand_revolver_sim.mp4` (22.5 s, half speed). Left: the whole hand on the coupler. Right: a section on the tool axis.
- Load plot: `toolhand_revolver_sim_loads.png`. All numbers: `toolhand_revolver_sim.json`.

| File | What it does |
|---|---|
| `toolhand_revolver_sim.py` | Timeline, servo loads, sequencing rules, collision checks, viewer data (`--fast` = viewer only, about 3 s; full run about 1 min) |
| `toolhand_revolver_sim_template.html` | The viewer page; the script writes `toolhand_revolver_sim_site/` (index.html + sim_data.js) |
| `toolhand_revolver_sim_video.py` | Video frames with `../render.py`: `still <t>`, `chunk <i> <n>`, `join` |

## The cycle shown (11.3 s at real speed)
1. Parked: five tools in the cylinder, barrel empty.
2. Select + feed the chuck: the selector STS3032 turns the cylinder −144° so chamber 3 sits on the tool axis, then the feed STS3032
   drives the GT2 belt carriage. Its finger in the cartridge neck pushes the cartridge 90 mm out of the chamber, through the
   bulkhead and into the barrel.
3. Drill: the ST3215-HS spins the barrel for 2.5 turns at about 90 rpm against 0.15 N·m, while the finger holds the 8 N push.
   It stops at a multiple of 180°, so the barrel ribs line up with the cartridge grooves again.
4. Swap to the bit holder: retract (the finger pulls the cartridge back into its own chamber), turn the cylinder to 0°, feed.
5. Drive a screw: 2 turns at 60 rpm and 0.3 N·m, then seat it with half a turn at 1.0 N·m (the arm's sustained limit).
6. Swap to the magnet poker (cylinder +144°) and hold a 15 N pull. The barrel lip takes the pull, not the feed.
7. Retract and park.

## Results
| | Value |
|---|---|
| Tool change, parked → tool | 0.84 s |
| Tool change, tool → tool (144° apart, the worst case) | 1.37 s (the CAD note's 1.23 s assumed no-load speed and instant acceleration) |
| Top speeds used (85 % of no-load) | cylinder 566°/s, feed 189 mm/s, barrel 541°/s (90 rpm when drilling) |
| Selector STS3032 peak | 0.35 N·m while accelerating the cylinder (stall 0.44); 10 s rms 0.18 × rated |
| Feed STS3032 peak | 0.35 N·m while accelerating; holding the 8 N push takes 0.16 N·m (1.04 × rated); 10 s rms 0.76 × rated |
| Spin ST3215-HS peak | 1.55 N·m while starting the seating move (stall 1.96); 10 s rms 0.53 × rated |
| 12 V pin current, peak | 2.28 A (limit 5.2 A) |
| Coupler twist in the demo | 1.02 N·m (design twist 1.9). A jammed or seated screw that stalls the spin servo gives 1.96 N·m, 3 % over: still open, as in the CAD note |
| Belt force / finger force, peak | 8.3 N / 8.3 N (both set by the 8 N work push) |
| Sequencing rules (checked every 1 ms) | 0 violations: the cylinder never turns or sits off its station while a cartridge is out, the barrel is aligned whenever a cartridge crosses between chamber and barrel, no spin until the cartridge is fully in, work loads only with the tool fully out, cylinder inside ±144° |
| Collisions | none (see below) |

How the loads are worked out: each move accelerates on 80 % of the servo's torque-speed line (stall torque × (1 − speed / no-load
speed)), minus its static load, and brakes with up to 60 % of stall. So "needed / available while motoring" is 0.8 by construction;
a move whose static load is above that line raises an error instead of passing. Current is linear in torque from idle to stall.
The two STS3032 run from a 6 V buck (90 % efficiency, est.). The reflected rotor inertia of each servo (est.: 3.5e-4 kg·m² STS3032,
1.0e-3 kg·m² ST3215-HS) is about 13 × the cylinder and 370 × the barrel. So the servos' own rotors, not the tools, set how fast
the hand can change tools. It counts in the servo torque and current, but not in the belt force or the coupler twist.

## Collision checks
Done by coordinate ranges, as the project asks, with exact solids as a cross-check:
- **Slabs:** every part is cut into 0.5 mm z slabs (exact CAD sections). The feed is a pure z move, so each slab of the cartridge and
  carriage is compared with every fixed slab at every 0.5 mm of the 90 mm stroke. This is done for all five chambers, with the barrel
  stopped at 0° and at 180°. For the turns (the cylinder over ±144°, the barrel with each tool over 360°, the spin gear), the radial
  interval of each slab about the turning axis is compared first. The angle is sampled every 0.5° or 1° only where the intervals overlap.
  No hits. Tightest in-plane running gaps: cartridge to barrel ribs 0.19 mm, cartridge in its chamber 0.29 mm, stored necks to the
  C-rail 0.53 mm, finger to the neck 0.5 mm. The cylinder hub has 0.08 mm to the selector servo's spline. That is the spline fit
  itself, and the faceted CAD shows the gap as smaller than it is.
- **Axial gaps:** the slabs only measure gaps in-plane, so exact 3D gaps (manifold min_gap) are measured at both ends of the stroke
  for every chamber: carriage to belt 0.2, carriage to spindle rear face / bulkhead / housing 0.5, cartridge flange to bulkhead
  0.59 mm.
- **Exact solids at frames:** boolean overlaps of every pair with a moving part, at 68 frames along the timeline. No hits. The barrel
  bearings' inner rings turn with the spindle, so that fit is allowed, as are the gear meshes.

## Found on the way
- **Finger tip is flat in the CAD.** The r 5.5 "concave tip" cut in `carriage()` removes nothing, because the finger arm starts at
  r 5.5. The finger touches the neck along one line, 0.5 mm away, and does not wrap it. It still pushes and pulls the flange (2 mm of
  radial overlap over its 5 mm width), but if a cupped tip was meant, the arm should start further in (for example x 3.5) and be
  re-checked against the cylinder turn.
- **Tool change is slower than the CAD note says** (1.37 s vs 1.23 s worst case), because of the servos' torque-speed lines and the
  rotor inertia.

## Assumptions (est.)
Rotor inertias, friction (μ 0.2 printed on printed, 0.005 N·m on the cylinder bearings, 0.01 N·m on the barrel), idle currents,
buck efficiency, work torques (drill 0.15 N·m, screw 0.3 N·m, seat 1.0 N·m), and a 40 ms settle between commands. The worst attitude
is taken for the feed (tool pointing up, lifting its own weight). Tool shapes in the renders are cosmetic; their lengths and radii
are the CAD's.
