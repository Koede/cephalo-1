# Cephalo-0: swap to real purchasable parts and rerun (2026-12-12, rev 2)

Forest: use only parts that can be bought or 3D printed, take the closest real part, put its specs in, rerun everything.
Tags: [web] vendor or distributor search-result text, [recall] my memory, [sim], [calc], [assumed], [unverified].
No datasheet was opened: feetechrc.com, files.seeedstudio.com, waveshare.com, openelab.io, cubemars.com, analog.com, ti.com, directindustry.com, rotorama.com all refuse connections from this session.

## Swaps made

| Item | Was | Now | Source |
|---|---|---|---|
| Pack | 8S 2.7 Ah 531 g, no product | GNB 3300 mAh 8S 100C, XT90, 549 g | [web] rotorama listing; internal resistance NOT given, 40 mohm kept [assumed] |
| RO80 motor | 14 pole pairs, 42.5 mohm, 60 uH [assumed] | 21 pole pairs, 60 mohm per phase, 51.5 uH per phase (120 mohm and 103 uH line to line); Ke kept from KV105 | [web] one third-party listing, CubeMars page not opened |
| Power-board 12 V buck | LT8640S, 42 V in, bus peaks 42-43.3 V | LT8645S, 65 V in, 8 A (netlist current limit stays 6.5 A) | [web] analog.com text |
| Rotor-board hot-swap | already a 60 V class part (TPS2663 family, 4.5-60 V, 0.6-6 A) in the v3 netlist; my first note calling it a 23 V part was stale | unchanged: TPS2663 (TPS1663 is the same class) | [web] ti.com text |
| Rotor-board 12 V buck | LT8648S, 42 V, 15 A, sits on the 29.6-33.6 V ring | unchanged, within its rating | [web] |
| Slip rings | commercial ring rated 250-800 rpm | printed ring with bought brushes (below) | |
| BOM part numbers | 281 rows, no MPN | draft real_parts/bom_real_parts_draft.csv | [recall], see below |

## What I reran and what came out

| Run | Before | After | Verdict |
|---|---|---|---|
| ESC firmware host tests, 21 pole pairs | 15 of 15 (at 14 pp) | 15 of 15 | pass. The earlier "esc test fails" was two lines in `test_esc.c` that hard-coded 14 pole pairs; no loop retune was needed. The tests now read the pole count from the config |
| Body3 mass loop | 5.421 kg, copper 82 W, hover 2.73 min, winding +95 K at 226 s | 5.440 kg, copper 117 W, hover 3.09 min, +95 K at 148 s | hover is 185 s: the winding is the limit, [assumed] Rth 2.5 K/W, 160 J/K |
| Body3 checks | 61 PASS, 1 FAIL | 61 PASS, 1 FAIL | same line |
| Body3 MuJoCo T0-T4 | 27 PASS, 0 FAIL | 27 PASS, 0 FAIL | pass |
| Boards rebuilt (ESC, rotor, power, BMS) | ERC 0 | ERC 0, layout problems 0 | pass |
| Board SPICE sims (s1, s1b, s5-s8, ocbrk, ringfeed, logic_sag, pack, loss audit, budget, holdup, thermal3, uv, lockin) | criteria table: 29 FAIL | 29 FAIL, same lines | only numbers moved: power-up peak 2.0 to 3.0 A, decel bus peak 43.3 to 42.0 V |
| Flight co-sims s2-s4, S9, stand-up current and supply | | ran to the end; stand-up peak 7.0 A board A, 3.2 A board B (8.5 A budget); 12 V rail min 11.99 V | no new failure |
| Rev 6.1 plant S3 deploy | 26 of 29 | 26 of 29 (D4, D7 x2 fail as before) | unchanged |
| Closed-loop hover, controller set cmdnom (stage 6 plant) | 9 of 11 | 8 of 11 | new fail: tap recovery 8.16 s against 8 s. Take-off tilt 1.9 to 5.8 deg, blade tip clearance 96 to 80 mm, drift 1.08 to 1.13 m; CG 3 mm still fails |
| Firmware-in-the-loop cosim | | NOT rerun: the C3 full-cycle needs patch P2, and `build.py --tag p2` fails to apply it (hunk in `cx_flight.c` rejected). C1 and C2 run: C1-8 and C2-7 fail as in the stage 7 note. 2 of 17 cosim pytest cases fail (`test_motor_torque_constant_and_backemf`: iq 0.993 against 1.030 steady state; `test_firmware_boots`: assertion on telemetry word) | open |

## Slip rings

No catalog through-bore ring fits. The design wants 8 circuits, 2 A each (2.44 A with all servos stalled), about 30 V, 2080 rpm, in a bore of about 24 mm. Ceno ECN038-15P-02S (38 mm bore, 15 x 10 A, speed 3000 rpm in one listing and 1000 rpm in another) and Moog AC6231 (1.5 in bore, 2500 rpm) both need a 38 mm bore, which would grow the mast.
Chosen route: the repo's own ring drum (ring PCB 72 mm OD, 52 mm ID, 4 mm; 8 rings at 24 mm radius, surface speed 4.5-5.2 m/s), rings from a gold-finished PCB or turned brass, and precious-metal wire brushes (Deringer-Ney Paliney-type wire bundle brushes are made for slip rings; these are OEM parts with no retail price I could find).
Untested: brush wear and bounce at 5 m/s, contact noise (the sim uses 30 mohm per brush and 10 mohm noise [assumed]), and the 2.44 A stall current against 2 A per ring.

## BOM

`bom_real_parts_draft.csv` covers all 281 rows: 103 resistors (Yageo RC0603FR-07 + value code), 47 JST XH connectors, test points, TVS and NTC (specific MPN [recall]), 10 generic headers, 70 capacitor, inductor, fuse and crystal rows where only the family and the value to pick are named, and 51 rows (ICs, FETs, drivers) that already carry an MPN in the board `circuit.py`. Every MPN is [recall] and unverified on a distributor page. The 70 family-only rows still need a value and voltage choice, and the BOM generator in the repo still writes empty MPN columns.

## Still blocked or unverified

1. Datasheets: Feetech STS3215, STS3250, SCS0009; CubeMars RO80 (R, L, Kt, pole pairs, thermal); GNB 3300 8S (internal resistance, size); TI TPS2663; ADI LT8645S, LT8648S; Ceno ECN038-15P-02S; Moog AC6231. All need host access or uploaded PDFs.
2. Pack resistance: 40 mohm is assumed. 60 mohm failed the stall-sag sim before.
3. Winding temperature: thermal constants assumed. The 148 s limit comes from them.
4. Cosim P2 patch and the two cosim pytest cases.
5. The SMCJ36A clamp against a 42 V bus peak: the 36 V criterion still fails.
