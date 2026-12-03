# hand3 hub v3 — multi-digit control (decision D, built 2026-11-20)

Requirement (user): every finger curls on its own, all at the same time; actuators under the hub; palm free for grasping.
Supersedes the root-drive C doc (worm tower per root) and the single pull-ring flexor drive.

## Design
- Winch per root: AlSi10Mg root (7.02 g) with a leg under the grip. Self-locking M2 lead screw (lead 0.4, 4.2° lead angle) at (28.2, −1.2), z 67.5–92, slot at the bottom. M2 nut slider with an eye at x 26.3 drives the 2:1 flexor tackle. Stroke 11.1 mm = 22.2 mm cord.
- 8 static drivers under the hub at az 0/60/90/120/180/240/270/300 (cover cross, 3+1, 2+2, one-side poses): Pololu 30:1 Micro Metal Gearmotor HPCB 6V, blade key on a coupler. One lift ring (SG92R) raises all keys 3.5 mm into the screw slots.
- Travel station moved to az 150; blade notched ±3.8 for the legs.
- Removed: pull ring + rail, beads, yokes, rods, tie ring, idlers, both STS3215, spools.

## Numbers
- Nut load 110 N; screw torque 0.0265 N·m vs N20 stall 0.059 N·m (margin 2.2). Holds with power off (self-locking).
- Curl ~2.2 s per finger; all four at once.
- Leg pull 111 N, leg root 112 MPa, SF 2.06 vs 230 MPa AlSi10Mg.
- BOM 232.0 g (printed 108.9 + bought 123.1); v3 station design 244.0 g, C 352.6 g.

## Checks
- Range/sweep gaps: drivers 1.0, frame 8.54, blade 0.56, tyre 0.7, station motor 1.74, sensor 0.9 mm. Engaged blade, raised drivers, station: no hits.
- Solo curl clear to 85 % (heel touch at 90 %).
- Motion sim: 166 parts, 1006 frames, 0 overlaps. Artifact: https://claude.ai/artifact/JBiU8f1JmfYgnZNXm2FQbG

## Files (repo Koede/cephalo-1, cephalo2/)
hand3e/hand3_multidigit.py, hand3_multidigit_check.py/.json, hand3_multidigit_study.*, hand3_v3d_sim.py, hand3_v3d_site/, hand3_v3_bom.py/.json. Log: coupler-revB.md.

## Open
FEA of Al root/leg and disc ribs; lift-ring guides in the frame (est.); wiring for 8 drivers; key alignment ±1° when parking; frame redesign (servo bays now empty).
