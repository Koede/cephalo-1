# hand3 hub v3 — finger rotation F3 (built 2026-11-20)

Requirement (user): each finger rotates round the hub on its own, all at the same time, with the actuators under the hub and the palm free. Clarified on 2026-11-20 that this, not the curl, was the ask. Built on decision D (per-finger self-locking winch curl, 8 static curl drivers, lift ring), which stays.

## Design
- Per root: a Pololu 2359 (700:1 sub-micro planetary, 6×21 mm, 1.3 g) stands shaft-up in two collars on the winch leg. Its axis is at (25.87, 6.6), body z 66.8–87.8.
- A brass m0.3 z12 pinion (z 88.5–90.5) meshes a z166 m0.3 gear skirt moulded under the base disc rim (pitch r 24.9, same printed part as the disc).
- Leg deepened to x 30.8, with a V-funnel round the key way (self-centres ±2.2°). A foot plate carries 2 phosphor-bronze wipers.
- Power: a static track ring (r 34.6–40.6, 5 copper tracks: common + one per root) rides the lift ring on springs and stops at 1.5 mm of lift.
- Electronics: TB6612 drives the 4 own tracks at 0/12 V; the common track is held at 6 V, giving ±6 V per motor. Current limit is 0.12 A, because the stall torque is 3.5× the gearbox limit.
- Two-stage lift (one SG92R):
  - Stage 0: flight; nothing static touches the rotor.
  - Stage 1 (1.5 mm): the wipers touch the tracks and the roots can rotate.
  - Stage 2 (5.5 mm): the curl keys enter the screws.
- Removed: latch pins, cranks, the station, and the pin slots in the base disc.

## Numbers
- Drive force 11.8 N at the pinion vs ~3 N needed (est.). Roots turn at 29.3°/s; a 60° change takes about 2 s.
- Leg spin load 132 + 71 N → 120 MPa, SF 1.92 (AlSi10Mg). Root 8.09 g.
- BOM 230.0 g (D 232.0, v3 station design 244.0).

## Checks
- Static sweep gaps (flight / rotation stage):
  - Drivers 2.5 / 1.0 mm
  - Track ring 1.03 / 0.93 mm
  - Posts 2.6 / 1.1 mm
- Wiper preload 0.47 mm. Mesh tip clearance 0.075 mm. Leg to base disc rim: 0.3 mm sliding clearance.
- Neighbours at 58° and 60°, straight or both curled to 70 %: no contact.
- Solo curl is clear to 85 %. Stage 2: no hits.
- Motion sim: 152 parts, 39.5 s, 0 overlaps. It includes a regrip where all four roots walk round with the fingers held at 30 % curl.
- Sim: https://claude.ai/artifact/JBiU8f1JmfYgnZNXm2FQbG

## Files (Koede/cephalo-1, cephalo2/)
- Module: hand3e/hand3_rotation_f3.py
- Checks: hand3_rotation_f3_check.py/.json
- Sim: hand3_v3f_sim.py, hand3_v3f_site/
- Studies: hand3_root_rotation_study.*, hand3_rotation_f_variants.*
- BOM: hand3_v3_bom.*
- Log: coupler-revB.md

## Open
FEA of the Al root/leg; wiper wear; ripple-count firmware for root position; 6 V mid-rail supply.
