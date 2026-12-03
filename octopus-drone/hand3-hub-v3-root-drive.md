# hand3 hub v3: roots that drive themselves (decision C, 2026-11-20)

The ask: every finger root moves on its own, all at the same time, instead of one by one through the station.

Repo Koede/cephalo-1, `cephalo2/`:
- Study: `hand3_root_drive_study.py/.png/.json`
- CAD: `hand3e/hand3_root_drive.py`
- Checks: `hand3_root_drive_check.py/.json`
- Sim: `hand3_v3c_sim.py`
- Log: `coupler-revB.md`

## Design
- **Motor:** each root carries a self-locking worm N20 (E-S Motor 1220WG-N20VA, 6 V, 94 rpm). It stands in a cradle on the root's outer end.
- **Drive:** a brass m0.5 z22 pinion on the motor walks a 74-tooth crown ring printed on the top disc. Roots move at ~168°/s. The worm holds 43 N at the pinion; spin-up needs ~6 N.
- **Root block:** AlSi10Mg metal print, 14.9 g each. A printed root fails under the tower's spin load.
- **Power, only while parked:**
  - The station carriage brings the roller onto the cage. At the same time it brings two Adafruit 5358 pogo halves onto 8 copper pads on the cage.
  - The pads feed 8 copper-tape tracks under the top disc. Each root picks up power through 2 pogo brushes.
  - 2 Adafruit DRV8833 boards on the static side drive the motors.
- **Removed:** latch pins, cranks, crank pins, the station blade, and the pin slots in the discs.

## Checks
- **Moves:** all sim transitions keep the roots at least 60° apart. Cross to 3+1 to 2+2 to one-side to cross, each in one move.
- **Curl:** empty-hand curl is clear to 70 % in every pose (75 % before). At 75 % each motor touches its own phalanx 2.
- **Station:** parts stay ≥ 6.2 mm from the swept roots.
- **Motion sim:** only the known 0.25 mm³ frame/idler overlap. Artifact: https://claude.ai/artifact/JBiU8f1JmfYgnZNXm2FQbG

## Loads (est.)
| Item | Value |
|---|---|
| Spin pull per root | 2,095 N: finger 826 + motor set 625 + root 644 |
| Rib bearing on PA-CF discs | 27 MPa (needs FEA; maybe metal discs) |
| Cradle bending at the neck | 87 MPa, SF 2.65 vs 230 MPa |
| N20 acceleration in flight | ~4,500 g (bench spin test needed) |

## Mass
- Parts list: 352.6 g, was 244.0 g, so **+108.6 g**.
  - Metal roots +49 g, motors +52 g, pinions +4 g, tracks/dock/drivers +6 g.
  - Pins, cranks and blade removed: −4 g.
- Pocketing the roots after an FEA could save ~30 % of their mass.

## Next
- FEA of the Al root and the disc ribs.
- Pocket the roots.
- Wire routing from the cage pads to the tracks.
- Bench spin test of one N20.
