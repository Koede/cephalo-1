# Revolver tool hand: shrink study (before any CAD)

Question: how do we make the revolver (rev 1: 347 g, body 202 mm, tool tip 205 mm, 54 mm reach) smaller with printed custom parts and small stock motors?
Script: `toolhand_revolver_shrink_study.py` (numbers, sketches, overlap math). Outputs: `toolhand_revolver_shrink_study.png` (3D sketches + table), `toolhand_revolver_shrink_plots.png` (mass, spin torque-speed, change time), `toolhand_revolver_shrink_page.html` (rotatable 3D page).

## Where rev 1's size goes
Stack: selector servo 28.5 mm, cylinder 82 mm (the 55 mm tool sets the chamber), barrel 30 mm, feed servo and pulley on top (to 202). Reach: ST3215-HS box 53.6 mm. Mass: servos 108 g, printed 106 g, tools 80 g, hardware 46 g.

## Moves common to all shrink options
- **Short tools.** The cartridge holds the bit directly (magnetic hex socket): tool reach out of the cartridge 34/30/34/30/22 mm (est.). Chamber 82 to 61 mm, stroke 90 to 69 mm, tool tip -42 mm.
- **Printed worm selector.** N20 30:1 + 1-start printed worm on a z15 m1 wheel (15:1). Lead angle 7.1 deg, printed efficiency about 0.37 (self-locks), 0.22 N m stall output against about 0.02 N m needed. Saves 22 mm of stack and 5.5 g. Worm tooth stress 25.8 MPa at motor stall (allowable 30).
- **Feed: N20 100:1 + stock 16T GT2 pulley on the shaft.** 25 N stall, 176 mm/s no-load. The 8 N work push is 32 % of stall, so a printed latch has to take it.

## Options
| | R0 as built | R1 tuck | R2 all N20 | R3 hybrid (recommended) |
|---|---|---|---|---|
| Mass (est.) | 347 g | 317 g | 260 g | 289 g |
| Tool tip / body | 205 / 202 mm | 163 / 149 mm | 141 / 116 mm | 141 / 127 mm |
| Reach | 54 mm | 51 mm | 41 mm | 51 mm |
| Change parked / tool to tool | 0.84 / 1.37 s | 0.73 / 1.15 s | 1.08 / 1.67 s | 1.08 / 1.67 s |
| 12 V stall current | 3.7 A | 3.7 A | 4.5 A | 3.9 A |
| Spin | ST3215-HS | ST3215-HS z18 tuck | 4x N20 100:1 + z42 ring | ST3215-HS z18 tuck |

Rejected sub-options: printed lead-screw feed (2.2 s per stroke), Geneva selector (one direction, up to 4 steps), z16 spin gear tuck (48 MPa at stall, over 30), N20 210:1 and up (stall above the 0.196 N m gearbox limit), 2 N20 spin (0.76 to 1.5 N m stall, 15-57 rpm at the work points).

## Checks
Sketch overlaps by coordinate ranges (z-axis cylinder against box exactly): 0 in all four options. Every number marked est. in the script is an estimate; the N20 data is the Pololu 12 V HPCB datasheet.
