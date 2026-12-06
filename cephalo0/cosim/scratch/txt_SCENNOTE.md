| scenario | command script (operator events only, everything else is the firmware's own sequencing) | firmware build |
|---|---|---|
| C1 | power on, CMD_ARM at 3.5 s, CMD_DISARM at 8.0 s, end 9.0 s | frozen snapshot |
| C2 | CMD_ARM 1.5 s, CMD_LEGS 2.0 s (stand-up by the sequencer through the servo buses), CMD_STOW 8 s after LEGS (sit-down), 5.26 kg, floor friction 0.6 | frozen snapshot |
| C3 | CMD_ARM 1.5 s, CMD_PROP 2.0 s, CMD_TAKEOFF 1 s after PROP_READY, tap (+0.15 m/s, body rates -0.4, 0.6, 0 rad/s) 10 s after the 0.9 m belly height, draught 0.3 m/s after 20 s, CMD_LAND after 28 s, CMD_STOW 2 s after the park; launch cup, SoC 0.90, seed 1 | snapshot + patch P2 |
| C4 in flight | one fault injected into a hovering machine at the checkpoint (nominal take-off to 0.9 m belly height), 12 s observation; cases listed in section 4.4 | snapshot + patch P2 |
| C4 deploy | one fault injected at CMD_PROP or 3 s later, during the propeller deploy, from an armed machine at rest (six cases run, see section 4.4) | snapshot + patch P2 |
| C5 | seven ESC variants of the deploy spool-up 0 to 200 rpm; ring one-way delays of 1, 50, 100, 150, 200 us during the leg deploy, and 250, 300, 400 us added afterwards (labelled extra) | frozen snapshot |
| C6 | seed 1 twice in one process, seed 1 in a second process, seed 2; 8 s of stand-up each | frozen snapshot |
| X1 | the duty words and rotor angles of 12.0 to 12.2 s at 200 rpm are replayed into the ngspice power train of `electronics/design/sims/plant.py` | frozen snapshot |

Defects of this harness found while running the scenarios, all fixed before the numbers below, listed so that nobody trusts an older trace:

- the sensor board's flow sensor and ToF did not exist when its firmware probed them at boot, so no range or flow ever reached the flight board (found through C3; C1-11 now checks it);
- the pack voltage formula (8 times too much sag), the winding NTC never updated, and a trace hash that did not depend on the seed;
- the lock-sense bits (section 2) and the leg end angles (D2) were first set from the tables of the documents and then from the measured plant stops.

Figures (PNG, `figs/`, made by `python3 scen/plots.py c2 c4` and `plots.c3("C3_cycle_p2")`): `figs/C2_standup.png` (lift, tilt, feet loads, servo torque and FSM bands of the stand-up and sit-down), `figs/C3_cycle_p2.png` (belly height, tilt, rotor speed, bus voltage and current, FSM bands of the full cycle), `figs/C4_faults.png` (table of the fault cases: faults seen, FSM history, impact).
