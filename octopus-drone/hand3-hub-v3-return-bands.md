# hand3 hub v3: cleanup and return bands (2026-11-20)

Repo Koede/cephalo-1, `cephalo2/`. Full log: `coupler-revB.md`. Code: `hand3e/hand3_hub_v3.py`, `hand3e/hand3_bands.py`. Parts list: `hand3_v3_bom.py/.json`. Study: `hand3_return_spring_study.py/.png/.json`.

## Removed from hub v3
- From hub E: inner pull ring, TPU series links, lag tubes and lag springs, stop posts, old hub plates.
- From the root grip: the lag bore, the k=1/k=2 cord lanes and the spring-cord paths.
- The spring boxes and their root post, the knuckle saddles, the extensor cords, and phalanx 1's unused tip-cord lane.
- The latch-pin tab ends: the tab now stops at r 21.5.

## Single flexor
- One Dyneema cord per finger runs over K1, K2 and K3. It goes from the 2:1 tackle's running strand into a dia 1.1 channel up to K1's sector top, then through K1's anchor hole into the middle lane.
- The anchor strand comes out through the grip top into a counterbore for its stop knot.

## Return springs: decision D
One stock O-ring band per knuckle, on two press-fit dowels (dia 1 x 5, ISO 8734) in printed clevises under the back. The band rides a back sector on the distal member.

| Knuckle | Ring | Dowels x (mm) | Torque open / full fold (N m) | Limit (N m) | Max strain |
|---|---|---|---|---|---|
| K1 | NBR 9 x 1.5 | 30.6 / 47.1 | 0.020 / 0.045 | 0.077 | 0.60 |
| K2 | silicone 8 x 1 | 54.25 / 69.75 | 0.004 / 0.008 | 0.051 | 0.71 |
| K3 | silicone 8 x 1.5 | 79.5 / 99.5 | 0.018 / 0.025 | 0.038 | 0.97 |

- The limit is 40 % of what the flexor can give at that knuckle.
- K1's band is kept small (cs 1.5, sector r 2.3) so it clears the station blade.

## Checks (on Saturn)
- **Empty-hand curl:** clear to 75 % in every pose.
- **Station:** clearances unchanged (blade 0.66 mm, sensor 0.9 mm, engaged 0.40 mm). Lift 2.23 mm.
- **Motion sim:** only the known 0.25 mm³ frame/idler overlap. Sim artifact: https://claude.ai/artifact/JBiU8f1JmfYgnZNXm2FQbG

## Still open
- SG92R mount and slide guides.
- Carriage and crank return springs, N20 bracket, crank-pin retention.
- Redo the `hand3_hub_v3.png` overview.
- STL export of the new parts.
