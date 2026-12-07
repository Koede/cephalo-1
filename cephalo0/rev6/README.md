# Cephalo-0 rev 6.1: arm and joint geometry

Folder `/home/user/cephalo-1/cephalo0/rev6`.  Read `cephalo0-rev6.md` first (the note; section 6.1 on top is the second pass), then `CHANGELOG.md` (what changed from the stage 6 version), `changes_for_others.md` (what physics, firmware, body3 and electronics must change) and `mjcf/INTERFACE.md` (how to point the physics model at rev 6).

Rev 6.1 is rev 6 plus the changes in `CHANGELOG.md`.  Nothing outside this folder was edited.  Every script runs on 2 cores in under 5 minutes.  Needs `manifold3d`, `numpy`, `trimesh`, `matplotlib`, `mujoco`, `scipy`.

## What rev 6.1 is

| Item | What | Where |
|---|---|---|
| 1 Blade incidence | canted exit hinge (A +16.860 deg, B -14.335 deg) gives 16.0 deg at the propeller stop | `rev6_joints.py`, `rev6_config.json`, `rev6_design.py`, `rev6_incidence.py` |
| 2 Zero-play coupler | cause of the S2 problem found and fixed in the model; one-arm static test against the analytic linkage; S2 sweep over lost motion and chain stiffness; cone seat plus Belleville stack kept | `coupler/`, `phys6/arm_gen.py`, `phys6/s2_play.py`, `rev6_coupler.py` |
| 3 Stow detent | ball plungers in conical dimples, sizing, S1 sets | `rev6_detent.py`, `phys6/plant.py` |
| 4 Locks and skin | bolt tails inside the inner skin, B body-hinge load path, notch restated; 6.1: B L0 move, A upstream bore, A coupler plate on -y, swing pocket rebuilt | `rev6_features.py`, `rev6_lockpath.py` |
| 5 Exact ring | the swept ring of a rotor from the solid, and an independent brute-force rotation test | `rev6_ring.py`, `rev6_ring_bruteforce.py` |
| 6 Pose table | every arm, every pose: CAD stop, loaded angle in MuJoCo, lock-sense window, servo goal in counts | `rev6_pose_table.py`, `pose_table.json` |
| 7 Outputs | note, README, CHANGELOG, joints, features, checks, STL, MJCF, actuators, figures | this folder |

## Run commands

Run from `/home/user/cephalo-1/cephalo0/rev6`.  Times are wall times on 4 shared cores [measured].  Physics scripts: first `cd phys6; export REV6_DETENT="A:2:0.30:0.3:3,B:0:0.60:0.3:3,B:1:0.30:0.3:3,A:3:0.05:0.3:3,B:2:0.05:0.3:3"; export REV6_TAG=_p`.

| Command | What it does | Time |
|---|---|---|
| `python3 rev6_design.py [incidence_deg]` | derive cants and leg swing, write `rev6_config.json` | about 1 min |
| `python3 rev6_incidence.py` | measure the incidence of every posed blade segment, write `rev6_incidence.json` | about 20 s |
| `python3 rev6_checks.py [--out DIR]` | all rev 5 checks plus the new ones (160 lines), write `rev6_checks.json` and `rev6_checks_out.txt` (the output directory must exist) | 4 to 5 min |
| `mkdir -p /tmp/x; REV6_CANT=0,0 python3 rev6_checks.py --out /tmp/x` | regression: cants zero reproduces rev 5 (159 of 160: only the OPEN notch fails) | 4 to 5 min |
| `python3 rev6_ring.py` | exact swept ring of both rotors: volume, overlap, smallest gap | 40 s |
| `python3 rev6_ring_bruteforce.py` | independent test: blade turned through 360 deg in 1.5 deg steps against the other rotor and the fixed body (`rev6_ring_bruteforce_out.txt`) | 40 s |
| `python3 rev6_joints.py` | write the segment, pin and bush STL into `cephalo0_stl/` and `cephalo0_joints.json` | about 1 min |
| `python3 rev6_coupler.py > rev6_coupler_out.txt` | clearance budget, cone seat, Belleville stack, cost, leg fall-back (reads `phys6/out/S2_play_p.json` when present) | 1 s |
| `python3 rev6_detent.py` | detent sets against the S1 results and plunger sizes (`rev6_detent_out.txt`); reads `phys6/out/S1_stow_*.json` | 1 s |
| `python3 rev6_lockpath.py > rev6_lockpath_out.txt` | bolt tail margins and the B body-hinge load path | 1 s |
| `python3 rev6_inertia.py` | rotor inertia and mass, rev 5 against rev 6 (`rev6_inertia.json`) | 30 s |
| `python3 rev6_figs.py` | figures into `figures/` | about 2 min |
| `python3 arms_cad.py`, `python3 arms_tendon_check.py`, `python3 arms_loads.py` | cord channels and cord path numbers (`cad_out.txt`), tendon check (`tendon_check.json`), loads (`loads.json`, `loads_out.txt`) | 3 s, 4 s, 20 s |
| `python3 arms_deliver.py && python3 rev6_patch_actuators.py` | `actuators.json`, `arms_actuators.json`, `parts_list.csv`, `parts_spec.json` (the second script puts the rev 6 text fields back) | 5 s |
| `python3 coupler/static_test.py` | one-arm static test of the A crank-rocker against the analytic linkage, with the stage 6 and the 6.1 equality (`REV61_CONNECT_OLD=1` for stage 6) | 1 min |
| `python3 phys6/build_phys.py` (also `noslot`, `slot <mm>`, `slotstiff <mm>`; `REV61_STRETCH_K=<N/m> ... slot 0.02` for an elastic chain) | assemble the whole-robot MJCF into `phys6/mjcf/`; the default is the 0.02 mm design model | 5 s each |
| `python3 s1_stow.py` | S1 unlock, stow, drops (15 checks) | 4 min |
| `python3 s2_play.py 0.0,0.02,0.05,0.1,0.3,0.86,0.02k1e6,0.02k1e7` | S2 sweep over the coupler lost motion and chain stiffness (the elastic XML are built first, see `mjcf/INTERFACE.md`) | 20 to 30 s per value |
| `python3 s3_deploy.py all`, then `python3 s3_deploy.py return` | S3 deploy and hover, S6 return | 5 min each |
| `REV61_B_CRANK_OFF=1 python3 s3_deploy.py all` | S3 with the B crank servos switched off before the spin | 5 min |
| `python3 coupler/coupler_analysis.py` | plot and tolerated lost motion from the S2 sweep (`coupler/coupler_lost_motion.png`, `coupler_analysis_out.txt`) | 2 s |
| `python3 rev6_pose_table.py` | `pose_table.json` from the CAD and the S1, S2, S3, S6 runs of `REV6_TAG=_p` | 3 s |
| `python3 phys6/inc_sweep.py` | hover trim against incidence | about 2 min |

`REV6_CANT="a,b"` overrides the cants for any script (`0,0` reproduces the rev 5 shape).  `REV6_TAG=_x` adds `_x` to the output names of the physics scripts.  `REV6_DETENT` is the detent list.  `REV6_L1OFF=1` switches the B L1 bolt contact off (a diagnosis experiment; never use it for a result).  `REV61_CONNECT_OLD=1` gives the stage 6 coupler equality values (a diagnosis experiment too).

## Files

| File | What |
|---|---|
| `cephalo0-rev6.md` | the note: 6.1 on top, then result, incidence, coupler, detent, locks, checks, fidelity, how to run, unproven list |
| `CHANGELOG.md` | what changed from the stage 6 version |
| `changes_for_others.md` | physics, firmware, body3 and electronics changes |
| `pose_table.json` | poses, stops, loaded angles, lock-sense windows, servo goals |
| `mjcf/INTERFACE.md` | how `physics/arm_gen.py` and `build_phys.py` are pointed at rev 6 |
| `mjcf/*.xml`, `mjcf/arm_meshes/` | whole-robot MJCF for rev 6.1 (copies of `phys6/mjcf/`) |
| `rev6_joints.py` | joints: hinge pins, canted clusters (`cant_T`), poses, seam relief, parts export |
| `rev6_features.py` | features: cord channels, coupler slot, locks and bolts, spring seats, grooves, body cutter, swing pocket |
| `rev6_checks.py`, `rev6_checks.json`, `rev6_checks_out.txt` | the 160 CAD checks and their last output |
| `rev6_ring.py`, `rev6_ring_bruteforce.py`, `rev6_ring_bruteforce_out.txt` | exact ring and brute-force test |
| `rev6_design.py`, `rev6_config.json` | design values of record |
| `rev6_incidence.py`, `.json` | incidence from the CAD frames |
| `rev6_coupler.py`, `rev6_detent.py`, `rev6_lockpath.py`, `rev6_inertia.py` | sizing scripts with `_out.txt` or `.json` results |
| `coupler/` | `static_test.py` and its outputs (stage 6 and 6.1), `coupler_analysis.py`, `coupler_analysis_out.txt`, `coupler_lost_motion.png` |
| `phys6/` | the physics scripts adapted to rev 6.1 (copies of `physics/`; `out/` holds every result of the note, `out/stage61_first_pass/` the first S2 and S3 pass with the 0.3 mm model) |
| `figures/` | `rev6_fig_exit_hinge_sections.png`, `rev6_fig_incidence.png`, `rev6_fig_leg_cycle.png`, `rev6_fig_propeller_cycle.png` |
| `cephalo0_stl/`, `stl/` | segment, pin and bush STL, stowed frame, one per part (`_xN` = quantity); cord channel STL |
| `arms_*.py`, `mjcf_gen.py`, `blade_radii.py`, `export_body_cutters.py`, `rev6_sim_checks.py` | rev 5 arm tools carried over; `mjcf_gen.py` builds straight axes and is used only for the tendon check |
| `arms_actuators.json`, `actuators.json`, `parts_spec.json`, `parts_list.csv`, `loads.json` | regenerated on the canted geometry in 6.1 (`arms_deliver.py`, `rev6_patch_actuators.py`, `arms_loads.py`) |

## Tags

[CAD] measured on the manifold3d solids.  [calc] hand or script calculation.  [repo] taken from the repository.  [datasheet] datasheet value.  [web] web source (none used).  [recall] from memory, not checked.  [assumed] chosen by me.  [sim] MuJoCo result.
