Speed [sim], 4 shared cores with two to four other jobs running all the time (the numbers are therefore worst case, not best):

| what | speed | source |
|---|---|---|
| whole co-simulation, aero off (stand-up, deploy, ball mode) | 3.4 s wall per sim-s (0.29 sim-s per wall-s) with one job; 0.13 to 0.22 sim-s per wall-s in C6 with two to three jobs | C2 `wall_s_per_sim_s`, C6 |
| whole co-simulation, aero on (spool, flight) | 5.8 s wall per sim-s (0.17 sim-s per wall-s) | C3 `wall_s_per_sim_s` (160 s of simulated time in 923 s) |
| Python / numba electrical model (motor, inverter, pack), inside the numbers above | no separate cost worth measuring: the whole world with it runs at the speeds above | X1-3 |
| ngspice back end (`electronics/design/sims/plant.py` PowerTrain, lite netlist, 2 ESC, BMS board, pack, 20 us step cap), replay only | 0.0199 to 0.0215 sim-s per wall-s (2000 windows of 20 us in 9 to 10 s wall, 0.2 s of circuit time per replay, two replays measured), i.e. about 47 s wall per sim-s | X1 |

Choice: **the scenarios use the Python / numba model** (averaged inverter, dq motor, reduced pack).  The circuit back end alone is slower than the whole co-simulation with the Python model by a factor of about 14 (0.0199 against 0.29 sim-s per wall-s of the whole world without aero, [calc]), so a 160 s flight would take about 2.2 (160 s / 0.0199 = 8040 s [calc]) hours with it, and it stopped with a convergence failure at 0.47 s into the first replay (spool-up from 0 rpm).  The circuit is used as a reference in X1: bus voltage of the pack model against the circuit (criterion X1-2) and the motor torque (X1-1, see the result and its limits in 4.7 and D16).  What the Python model leaves out and the circuit has: bus LC resonance, precharge, switching loss, eFuse and buck behaviour, BMS transients.  The scenario results above therefore say nothing about those.

Wall time per scenario on this machine: C1 30 s, C2 106 s, C3 923 s (background), each C4 case about 1.5 min after a 3.5 min checkpoint, C6 about 3 min (three runs), X1 about 1 min (the replay is 10 s wall for 0.2 s of circuit time).
