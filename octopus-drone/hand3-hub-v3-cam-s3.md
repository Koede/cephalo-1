# hand3 hub v3 — finger rotation S3: cam sleeve (built 2026-11-20)

Replaces F3, which the user found too convoluted. The fingers are the rotor blades, so every per-finger function has to ride the spinning hub or dock from below. S3 drops the per-root rotation motors and their power path entirely.

## Design
- **Cam sleeve:** PA-CF resin, r 21.6–23.0, 17.7 mm long, 4.1 g. It slides up and down on the cage, with one through-slot per finger root.
- **Slot shape:** each slot is a series of axial dwells, one per grip layout, joined by 80° ramps. At a layout the slot runs straight up, so the roots are locked by the slot walls.
- **Layout order along the stroke:** 2+2 → cross (flight) → 3+1 → one side. Root 0 never moves. All four roots move at once, each on its own path. Steps take 0.53 / 0.94 / 0.94 s.
- **Cam pins:** each root's winch leg has a dia 1.5 steel pin in a boss at z 72, pointing into its slot.
- **Sleeve drive:** an M2 lead screw (lead 0.4, self-locking) in an AlSi10Mg bracket under the base disc at az 30, where no root ever goes.
  - A 9th Pololu 30:1 driver with an encoder turns it from below through a slotted brass coupler.
  - A brass counterweight in the base disc at az 210 balances the bracket.
- **Curl:** unchanged from D. Each finger has its own self-locking winch, wound by the 8 static drivers.
- **One SG92R lift, two stages:**
  - Stage 1 (2 mm): only the sleeve key engages, so the roots turn.
  - Stage 2 (6 mm): the curl keys engage.

## Numbers
- Sleeve load: 97 N (3 roots × 32 N).
- Screw torque: 0.021 N·m vs 0.059 N·m stall (2.9×).
- Pin bearing pressure: 15 MPa.
- Root: 7.65 g.
- BOM: 229.1 g (F3 230.0, D 232.0).

## Checks
- **Flight:** nothing static is within 1.0 mm of the spinning parts.
- **Whole stroke:** checked in 0.1 mm steps, with the fingers straight and 30 % curled. No contact between roots, pins, sleeve, bracket or neighbouring roots.
- **Solo curl:** clear to 85 %.
- **Stage 2:** at all 4 layouts there are no hits, and every root sits on a driver.
- **Motion sim:** 0 overlaps. https://claude.ai/artifact/JBiU8f1JmfYgnZNXm2FQbG

## Trade-off
The fingers can only take 4 grip layouts, not any angle. Adding a layout means a new sleeve, which is one print.

## Files (Koede/cephalo-1, cephalo2/)
- `hand3e/hand3_cam_s3.py`
- `hand3_cam_s3_check.*`
- `hand3_v3s_sim.py`
- `hand3_simplify_study.*`
- `hand3_v3_bom.*`
- `coupler-revB.md`
