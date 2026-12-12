# Cephalo-0: swap to real purchasable parts (2026-12-12)

Instruction (Forest): use only parts that can be bought or 3D printed; take the closest real part, put its specs into the design, rerun what is affected.
Tags: [web] vendor or distributor search-result text (no datasheet could be opened: feetechrc.com, files.seeedstudio.com, waveshare.com, openelab.io, cubemars.com, analog.com, ti.com, directindustry.com are blocked here), [calc], [sim], [assumed], [unverified].

## What was swapped and what was rerun

| Item | Was | Now (closest real part) | Source | Rerun |
|---|---|---|---|---|
| Pack | 8S 2.7 Ah 531 g, no product | GNB 3300 mAh 8S 100C XT90, 29.6 V, 549 g | [web] rotorama listing (https://www.rotorama.com/product/gnb-3300mah-8s-100c) | body3 mass loop, calcs, checks, spec |
| Pack internal resistance | 40 mohm [assumed] | still 40 mohm [assumed]; the product page gave none | none | not rerun: S1 stall-sag sim needs 40 vs 60 mohm and the real pack R |
| RO80 motor constants | 14 pole pairs, R 42.5 mohm/phase, L 60 uH [all assumed] | 21 pole pairs, R 60 mohm/phase (120 mohm line to line), L 51.5 uH/phase (103 uH line to line); Ke from KV105 kept, vendor Kt 0.087 listed beside it | [web] one third-party listing, CubeMars page not opened | body3 mass loop, calcs, checks, spec; firmware esc unit test (see below) |
| Hot-swap on the rotor board | a 23 V class part | TI TPS1663 eFuse: 4.5-60 V, 0.6-6 A adjustable limit, 31 mohm, dV/dt pin | [web] ti.com search text | NOT rerun (needs ngspice/KiCad, not installed) |
| 12 V buck | LT8648S class, 42 V in, bus peaks 43.3 V | ADI LT8645S: 65 V in, 8 A (the 8638S is also 42 V) | [web] analog.com search text | NOT rerun. Budget conflict, below |
| Slip rings | catalog parts rated 250-800 rpm | open: see below | | |
| 250 BOM lines with no part number | none | not done: needs a datasheet-by-datasheet pass | | |

## Result of the rerun (body3 chain, `body_mass_loop.py`, `body_calcs.py`, `body_checks.py`, `body_spec.py`)

| Quantity | Before | After | Note |
|---|---|---|---|
| Closed-loop mass | 5.421 kg | 5.440 kg | +18 g pack |
| Hover torque each | 2.827 N m | 2.837 N m | |
| Copper loss each motor | 82 W | 117 W | R 0.0425 -> 0.060 ohm per phase |
| Electrical power, hover | 1363 W | 1439 W | |
| Hover time (pack model, 40 mohm) | 2.73 min | 3.09 min | bigger pack (3.3 Ah) outweighs the copper loss |
| Winding time to +95 K | 226 s | 148 s | [calc, assumed Rth 2.5 K/W and 160 J/K]. Hover is 185 s, so the winding hits +95 K 37 s before the pack is empty. That is a new thermal limit, not a pass |
| Body checks | 61 PASS, 1 FAIL | 61 PASS, 1 FAIL | same line fails as before; mass, CG and bearing lines moved slightly (bearing L10 and static factors within 1 %) |

## What broke or is still open

1. **Firmware.** Setting `cx_esc.c` to 21 pole pairs, 60 mohm and 51.5 uH makes the host `esc` test fail 4 of 71 lines (park creep and the speed loop reaches 49 rad/s of 100 demanded). The speed loop and the park logic are tuned for 14 pole pairs. I reverted that edit: the firmware, physics and cosim files still carry the old constants, so `body_spec.json` (21 pp) and the firmware (14 pp) now disagree until someone retunes. The other 14 host tests pass either way.
2. **Not rerun** (tools missing or too long): ngspice/KiCad board sims (S1 ring feed, stall, hold-up, UV), MuJoCo physics T0-T4, the cosim and the closed-loop flight. They all use the old motor and pack constants.
3. **12 V buck.** LT8645S gives 8 A. The rotor-board budget is 8.5 A and two arms at their torque limits sum to 8.29 A, so the new buck is below the design budget. Options: lower the budget and torque limits to 8 A, keep LT8648S and instead cap regen at the BMS charge limit (then the bus stays at 33.8 V), or use two bucks.
4. **Slip rings: no catalog part fits.** The design wants 8 rings, 2 A each, about 30 V, about 2080 rpm, in a bore of about 24 mm (452 mm2 of wiring bore). Closest catalog parts: Ceno ECN038-15P-02S (38 mm bore, 15 circuits, 10 A; the speed in the listing is 3000 rpm in one place and a 1000 rpm minimum in another) and Moog AC6231 (1.5 in bore, 2500 rpm, current not stated). Both need a bore of 38 mm, not 24 mm, which changes the mast and drum. The other route is the repo's own printed or PCB ring (ring PCB 72 mm OD, 52 mm ID, 4 mm) with bought brushes, which is not a catalog part and whose brush life at 4.5-5.2 m/s is untested. This is a decision for Forest.
5. **Pack resistance.** 3300 mAh 8S at 100C may be 20-35 mohm [unverified]. The earlier review showed 60 mohm fails the 8S stall-sag sim (bus 25.95 V). Not rerun.
6. **Servos.** STS3215 (12 V 30 kg.cm), STS3250-C002 and SCS0009 are real and orderable (see `../buy-sheet/cephalo0-arms-buy-sheet.md`). Their datasheets are still blocked, so torque and current are repo values plus seller text.

## Datasheets still needed (hosts to allow or PDFs to upload)

Feetech STS3215, STS3250, SCS0009; CubeMars RO80 (R, L, Kt, pole pairs, thermal); GNB 3300 8S (internal resistance, size); TI TPS1663 (ILIM and dV/dt equations); ADI LT8645S; Ceno ECN038-15P-02S and Moog AC6231 (speed, current, outer size).
