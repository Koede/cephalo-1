# Flight battery: bays, capacity and thrust-to-weight (2026-12-03)

Ask (Forest): "We need more excess thrust to weight." Of the options (battery, bigger belly-rotor motor, mass cuts, 10 in
hand rotor), Forest picked the battery and asked to check that 3 to 4 packs (16 to 20 Ah) fit and where they move the
CG. Code: `battery_bay.py` (bays, fit check, capacity, CG, sag T/W). Output: `battery_bay.json` (core and sectors
only), `battery_bay_roof40.json` (with the 40 mm roof bay), bay envelopes in `battery_bay_stl/`. Everything is an
estimate: no pack has been measured, and Cephalo-2 is not in the flight sim yet.

## Why the battery
Full-throttle draw is about 490 A (8 hands at about 54 A, rotor 1.4 kW). With power4's 19 mOhm per 6S 5000 pack, two
packs sag to about 20.5 V when full and 18.5 V at half charge. The hand and rotor ceilings scale with (V / 22.2)^1.5,
so the 1.56 thrust-to-weight of an ideal supply drops to **1.39 full / 1.18 half charge**. More cells in parallel
lower the resistance, but they also add weight. With the same cells, T/W peaks at 16 to 20 Ah in total.

## Where packs fit (body frame, mm; checked against the cage, plate, shell, motor, latch pins, cameras, both drives, the elevator ring over its stroke and the fold rods)
| Bay | Space | Box | Capacity | Mass |
|---|---|---|---|---|
| Core | square column in the elevator ring's 44 mm bore, above the rotor motor and below the zenith bridge | 59 x 59, z 40.5-191.5 | 6.6 Ah | 1.01 kg |
| Sectors 45, 135 | guest sectors above the sockets, below the side-camera bezels | 46 x 28, z 83.5-159.5 (each) | 1.36 Ah each | 0.21 kg each |
| Sectors 225, 315 | above the elevator and fold servos | 28 and 48 cm3 | 0.34 / 0.59 Ah | not worth a pack |
| Roof (option) | turret roof raised 40 mm, flat pack above the zenith bridge | 116 x 116, z 219.5-260.9 | 6.8 Ah | 1.03 kg |

All bays clear (`python3 battery_bay.py`, `BAY_ROOF_H=40` for the roof). Pack capacity is the bay volume x 0.85 at the
energy density of a 6S 5000 100C brick (155 x 50 x 45 mm, 111 Wh, 0.76 kg).

**The mantle core holds only about 10 Ah.** Today's two 6S 5000 bricks don't fit in it either (scabbard-dock open
item 1). To reach 16 Ah, the turret roof has to be about 40 mm taller.

## Result
| Pack set | Ah | Robot | T/W full / half charge | Hover | Robot COM | Tip-over on blade legs |
|---|---|---|---|---|---|---|
| Today: 2 x 6S 5000 (not packaged) | 10.0 | 14.81 kg | 1.39 / 1.18 | 2.3 min | - | 25.6° |
| Core + sectors 45, 135 | 9.3 | 14.61 kg | 1.37 / 1.17 | 2.2 min | +8 mm | 25.1° |
| **Core + sectors 45, 135 + roof (+40 mm)** | **16.1** | **15.71 kg** | **1.47 / 1.27** | **3.7 min** | **+12 mm** | **24.9°** |
| Same + sectors 225, 315 | 17.1 | 15.85 kg | 1.48 / 1.27 | 4.0 min | +12 mm | 24.9° |
| Roof +50 mm | 17.8 | 15.97 kg | 1.48 / 1.27 | 4.1 min | +14 mm | 24.8° |

Recommended: **core + two sectors + 40 mm roof**, four custom 6S packs (6.6 + 1.36 + 1.36 + 6.8 Ah) in parallel on
one bus, 5.9 mOhm in total. Thrust-to-weight goes up 0.08 to 0.09 at every charge level and hover time goes up 60 %.
The pack COM moves from z 50 to z 169, which lifts the robot COM by 12 mm and cuts the tip-over margin on the blade
legs by 0.7°. Taller rooves add capacity but no T/W: the curve is flat past 16 Ah.

Model: `power4.py` takes `CEPH_PACK_AH` (total Ah of a custom set from the same cells; resistance scales as 1 / Ah).
For the recommended set, run the sims with `CEPH_PACKS=2 CEPH_PACK_AH=16.1 CEPH_XMASS=0.90` (+0.90 kg on the 14.81 kg
basis). Defaults are unchanged.

## Bench test: measure the pack resistance first
The 19 mOhm per pack is an estimate (2.5 mOhm per cell + 4 mOhm harness). If the real packs measure about 13 mOhm,
two of today's bricks already give 1.53 / 1.32 and the roof is not needed. The makers don't publish resistance.

1. Charge to storage (3.85 V/cell), rest 1 h at 20-25 °C. Log pack voltage at the ESC bus end (so the harness and XT90s
   count) and current from a 200 A+ shunt or the ESC telemetry, at 10 Hz or faster.
2. Tethered spin-up (or an electronic load): idle about 5 A for 5 s, then a step to about 100 A for 3 s, then back to idle.
   Repeat 3 times.
3. DC resistance = (V_idle - V_load) / (I_load - I_idle), read 0.5 s into the step, which leaves out the first transient.
   Repeat at full charge and at 50 %.
4. Record the per-cell readings too (balance lead), to catch a weak cell.
5. Pass: below 14 mOhm per 5 Ah pack means two bricks are enough (T/W at half charge about 1.30 or more, as good as the bay set). Between 14 and
   20 mOhm, build the bays above. Above 20 mOhm, look for different cells.

## Open
- **Arms over a taller turret:** the high-over-the-dome poses already pass the turret with 15-20 mm, and j0 -59° with
  j2 -100° already cuts 20 mm in (scabbard-dock.md). With the roof 40 mm higher, re-run that FK check before building.
- The zenith camera and its window move up 40 mm (new roof bridge). The camera's checks need re-running.
- Avionics, ESCs and wiring have no drawn place yet. The core column takes the space they might have used.
- The custom-shaped packs need a supplier (6S1P pouch stacks, about 1.4 to 7 Ah).
- The thrust numbers are the hand3 low estimate and a BEMT/momentum rotor. The packs can't replace a spin test.
