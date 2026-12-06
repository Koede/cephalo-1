# Cephalo-0 flight study: how it flies in propeller mode

Main note: `cephalo0-flight.md`. Interface file for other work: `flight_params.json`. Firmware reference and port spec: `controller.py`, `controller_spec.md`, `test_vectors.json`.

All scripts run from this folder with plain `python3` (numpy, scipy, numba, matplotlib). No repo file outside `flight/` is changed. The tests read `../../cephalo3/rotor/coax_bands_out.txt` and import `../../cephalo3/rotor/coax_bands.py` for the like-for-like check. Run at most two heavy jobs at once (4 cores). Every script ends in under 5 minutes.

## Run order

| step | command | what it makes | time |
|---|---|---|---|
| 1 | `python3 test_aero.py` | tests `aero.py` against the repo coax output; `test_aero_out.txt`, `test_aero_agreement.json` | about 10 s |
| 2 | `python3 mass_loop.py` | closes the mass loop (motors sized from torque); `mass_loop_out.txt`, `mass_loop.json` | about 2 min |
| 3 | `python3 stability.py` | open-loop eigenvalues, CG height and spin-momentum sweeps; `stability_out.txt`, `stability.json` | under 1 min |
| 4 | `python3 steering.py` | steering options 1 to 7; `steering_out.txt`, `steering.json` | under 1 min |
| 5 | `python3 takeoff_calc.py` | blade against floor, ground effect, spool-up energy; `takeoff_calc_out.txt` | under 1 min |
| 6 | `python3 blade_loads.py` | joint loads at the design mass; `blade_loads_out.txt` | under 1 min |
| 7 | `python3 design_gains.py` | hover Jacobian, mixer, damping; `design_gains.json` | under 1 min |
| 8 | `python3 tune_lin.py` | linear one-axis closed-loop eigenvalues of the controller gains | seconds |
| 9a | `python3 sim.py hover impulse draught climb yaw > sim_runA.log` | closed-loop scenarios; `sim_<name>.npz`, `sim_results_*.json` | about 3 min |
| 9b | `python3 sim.py takeoff landing > sim_runB.log` | take-off (three floors) and landing (two floors) | about 3 min |
| 9c | `python3 sim.py sweeps > sim_runC.log` | CG offset, sensor noise and delay, slow slide | about 3.5 min |
| 10 | `python3 make_test_vectors.py` | writes `test_vectors.json` and checks the reference passes all cases | seconds |
| 11 | `python3 make_params.py` | writes `flight_params.json` (needs steps 2, 3, 7 and 9) | about 20 s |
| 12 | `python3 plots.py` | writes the `plot_*.png` files | about 20 s |

Steps 9a, 9b and 9c are three separate jobs so that each stays under 5 minutes. Run two at a time, not three.

## Files

* `aero.py`: reusable blade-element model for a physics engine (vectorised, numba kernels). `Rotor`, `segment_forces`, `Pair`, `coax_wake`, `ground_factor`. Assumptions are in its docstring and in section 2 of the note.
* `test_aero.py`: tests, including agreement with the repo's own coax output (rpm within 0.05 %, torque within 0.5 % at converged discretisation).
* `params.py`: mass list with positions, motor family, inertia and CG.
* `rigid.py`: rigid-body plant (`Vehicle`): fixed body, rotors A and B on bearings with their own spin inertia, aerodynamic forces from `aero.py`.
* `controller.py`: firmware reference, plain floats. `controller_spec.md`: equations and limits for a line-by-line C++ port. `test_vectors.json`: 23 cases.
* `sim.py`: closed-loop simulation (plant, ESC speed loops, slide actuator, sensors with noise and delay, floor contact, launch cup).
* `plot_*.png`: figures used in the note.

## Reading the numbers

Every number in the note carries a tag: [CAD] from the CAD mockup, [calc] from this study's models, [repo] from an existing repo file, [datasheet] only if read this session (none), [recall] from memory, [assumed] chosen here, [sim] from the closed-loop sim.
