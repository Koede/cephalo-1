# Cephalo-2 part-swap loop (2026-12-03)

A loop that flies Cephalo-2 in the full-robot sim, swaps one part at a time, flies it again and keeps the swap only if
it is better. Log of record: the Notion page "Cephalo-2 part-swap loop (2026-12-03)" (database "Swap iterations").

## Files
- `c2fly.py`: flies **Cephalo-2** on `body4h.py`: hand3 (rev D, hub C) on all eight arms, the scabbard belly rotor in the
  EDF slot (54.8 N ceiling at >= 22.2 V, (V/22.2)^1.5 below, 3.45 W/N^1.5), mass set to the 14.81 kg budget of
  `cephalo2-baseline.md`, then each build's own deltas. Eight hand rotors alternate handedness.
- `loop.py eval <build.json> <tag>`: flies liftoff (full charge), liftoff (50 %) and the 0.8 m short hop (full
  charge) in parallel (~1 min on 4 cores) and writes `runs/<tag>/summary.json`. Static metrics: mass, full-throttle
  T/W at full / half charge with pack sag (same model as `cephalo2_pack_sag.py` in the project files), hover time to
  80 % from the sim's hover current. `loop.py cmp <a> <b>` compares two runs; `show.py <tags>` lists each flight.
- `builds/*.json`: one file per candidate; `builds/current.json` is the build with every kept swap.
- `mk.py <name> '<json patch>'`: makes a candidate from `current.json`.

## Assumptions (all estimates unless noted)
- Rotor reaction torque is not modelled, and the rotor spools while the robot stands (the real blade-leg take-off is
  not ported). Take-off and landing are the EDF-era leg-pair skills of `body4h.py`.
- **The 0.8 m short hop flips the robot on landing in every build**, and the liftoff at 50 % charge saturates hands 2
  and 6 in the leg-pair waves and tips or flips. Both are the landing skill, not a part limit, and they are chaotic
  (small changes move the tilt between 20 and 180 deg), so they are watched but not used to accept or reject swaps.
  The gate is: liftoff at full charge clean (tilt < 25 deg) with no new monitor overloads, plus better static
  metrics.

## Result (2026-12-03, every row in the Notion log)
| Build | kg | T/W full / half (sag) | hover min | half-charge liftoff |
|---|---|---|---|---|
| baseline (main) | 14.810 | 1.385 / 1.162 | 2.27 | tips 68 deg |
| `current_with_clutches.json`: harness, Ti arm screws, 100 A rotor ESC, PA6-CF links | 14.716 | 1.442 / 1.214 | 2.31 | flips (chaotic) |
| `current.json`: + clutchless arms, MN705-S rotor motor, Ti hand screws | 13.278 | 1.673 / 1.402 | 2.71 | clean, 1.2 deg |
| stack check: `current.json` + PR #9 packs (16.1 Ah) | 14.178 | 1.758 / 1.490 | 4.05 | clean, 1.0 deg |

Reverted: STS3095 at j0 (+0.42 kg, thermal moved and rose), Micro-Fit servo leads (no net gain), MN705-S on the
clutched build (half-charge landing flipped).

Open: the clutchless arm removes all hit protection (no current program has a hit; walking loads are unchanged);
the MN705-S needs a wider motor well and adds ~27 % rotor torque that the sim does not model; a Cephalo-2 landing
skill is needed before the short hop and day mission can be used as gates.
