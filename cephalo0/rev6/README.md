# Cephalo-0 rev 6: arm and joint geometry

Folder `/home/user/cephalo-1/cephalo0/rev6`.  Read `cephalo0-rev6.md` first (the note), then `changes_for_others.md` (what physics, firmware, body2 and electronics must change) and `mjcf/INTERFACE.md` (how to point the physics model at rev 6).

Rev 6 is a copy of rev 5 plus the changes below.  Nothing outside this folder was edited.  Every script runs on 2 cores in under 5 minutes.  Needs `manifold3d`, `numpy`, `trimesh`, `matplotlib`, `mujoco`, `scipy`.

## What rev 6 is

| Item | What | Where |
|---|---|---|
| 1 Blade incidence | canted exit hinge (A +16.860 deg, B -14.335 deg) gives 16.0 deg at the propeller stop | `rev6_joints.py`, `rev6_config.json`, `rev6_design.py`, `rev6_incidence.py` |
| 2 Zero-play coupler | cone seat plus Belleville stack, clearance budget, S2 sweep | `rev6_coupler.py`, `phys6/s2_play.py` |
| 3 Stow detent | ball plungers in conical dimples, sizing, S1 sets | `rev6_detent.py`, `phys6/plant.py` |
| 4 Locks and skin | bolt tails inside the inner skin, B body-hinge load path, notch restated | `rev6_features.py`, `rev6_lockpath.py` |
| 5 Outputs | note, README, joints, features, checks, STL, MJCF, actuators, figures | this folder |

## Run commands

Run from `/home/user/cephalo-1/cephalo0/rev6`.  Times are wall times on 4 shared cores [measured].

| Command | What it does | Time |
|---|---|---|
| `python3 rev6_design.py [incidence_deg]` | derive cants and leg swing, write `rev6_config.json` | about 1 min |
| `python3 rev6_incidence.py` | measure the incidence of every posed blade segment, write `rev6_incidence.json` | about 20 s |
| `python3 rev6_checks.py [--out DIR]` | all rev 5 checks plus the new ones (154 lines), write `rev6_checks.json` and print PASS / FAIL / OPEN | 3 min 13 s |
| `REV6_CANT=0,0 python3 rev6_checks.py --out /tmp/x` | regression: cants zero reproduces rev 5 (153 of 154, the OPEN notch fails) | 3 min |
| `python3 rev6_joints.py` | write the segment, pin and bush STL into `cephalo0_stl/` and `cephalo0_joints.json` | about 1 min |
| `python3 rev6_coupler.py` | clearance budget, cone seat, Belleville stack, cost, leg fall-back (`rev6_coupler_out.txt`, `rev6_coupler.json`) | 1 s |
| `python3 rev6_detent.py` | detent sets against the S1 results and plunger sizes (`rev6_detent_out.txt`, `rev6_detent.json`); reads `phys6/out/S1_stow_*.json` | 1 s |
| `python3 rev6_lockpath.py` | bolt tail margins and the B body-hinge load path (`rev6_lockpath_out.txt`) | 1 s |
| `python3 rev6_inertia.py` | rotor inertia and mass, rev 5 against rev 6 (`rev6_inertia.json`) | 30 s |
| `python3 rev6_figs.py` | figures into `figures/` | about 2 min |
| `python3 arms_cad.py`, `python3 arms_tendon_check.py` | cord channels and cord path numbers (`cad_out.txt`), tendon check against the hand numbers (`tendon_check.json`) | 3 s and 4 s |
| `python3 phys6/build_phys.py` | assemble the whole-robot MJCF into `phys6/mjcf/` (also `noslot`, `slot <mm>`, `slotstiff <mm>`) | 5 s |
| `cd phys6; REV6_DETENT="A:2:0.30:0.3:3,B:0:0.60:0.3:3,B:1:0.30:0.3:3,A:3:0.05:0.3:3,B:2:0.05:0.3:3" REV6_TAG=_x python3 s1_stow.py` | S1 unlock, stow, drops (15 checks) | about 4 min |
| same with `s2_standup.py` | S2 stand-up, four variants | about 8 min |
| same with `s2_play.py 0.3,0.1,0.05,0.02,0.0,0.02s` | S2 sweep over the coupler lost motion | 2 to 3 min per value |
| same with `s3_deploy.py all`, then `s3_deploy.py return` | S3 deploy and hover, S6 return | about 5 min each |
| `python3 phys6/inc_sweep.py` | hover trim against incidence | about 2 min |

`REV6_CANT="a,b"` overrides the cants for any script (`0,0` reproduces the rev 5 shape).  `REV6_TAG=_x` adds `_x` to the output names of the physics scripts.  `REV6_DETENT` is the detent list (group, joint, hold torque N m, seat half width deg, release angle deg).  `REV6_L1OFF=1` switches the B L1 bolt contact off (the diagnosis experiment of section 6 of the note; never use it for a result).

## Files

| File | What |
|---|---|
| `cephalo0-rev6.md` | the note: result, incidence, coupler, detent, locks, checks, fidelity, unproven list |
| `changes_for_others.md` | physics, firmware, body2 and electronics changes |
| `mjcf/INTERFACE.md` | how `physics/arm_gen.py` and `build_phys.py` are pointed at rev 6 |
| `mjcf/*.xml`, `mjcf/arm_meshes/` | whole-robot MJCF for rev 6 (coupler play variants) |
| `rev6_joints.py` | joints: hinge pins, canted clusters (`cant_T`), poses, seam relief, parts export |
| `rev6_features.py` | features: cord channels, coupler slot, locks and bolts, spring seats, grooves, body cutter, swing pocket |
| `rev6_checks.py`, `rev6_checks.json`, `rev6_checks_out.txt` | the 154 CAD checks and their last output |
| `rev6_design.py`, `rev6_config.json` | design values of record |
| `rev6_incidence.py`, `.json` | incidence from the CAD frames |
| `rev6_coupler.py`, `rev6_detent.py`, `rev6_lockpath.py`, `rev6_inertia.py` | sizing scripts with `_out.txt` or `.json` results |
| `phys6/` | the physics scripts adapted to rev 6 (copies of `physics/`; `out/` holds every result of the note) |
| `figures/` | `rev6_fig_exit_hinge_sections.png`, `rev6_fig_incidence.png`, `rev6_fig_leg_cycle.png`, `rev6_fig_propeller_cycle.png` |
| `cephalo0_stl/` | segment, pin and bush STL, stowed frame, one per part (`_xN` = quantity) |
| `arms_*.py`, `mjcf_gen.py`, `blade_radii.py`, `export_body_cutters.py`, `rev6_sim_checks.py` | rev 5 arm tools carried over; `mjcf_gen.py` reads the rev 6 features and stops but builds straight axes |
| `arms_actuators.json`, `actuators.json` | actuator table of rev 5 with the rev 6 fields patched (each patched row has `rev6_changes`); written by a script snippet, not by `arms_deliver.py` |
| `parts_spec.json`, `loads.json`, `sim_results.json` (absent), `arms_deliver.py` | carried over from rev 5, NOT regenerated: `arms_deliver.py` needs `sim_results.json` from `arms_sim.py`, which runs the single-arm model with straight axes (see `mjcf/INTERFACE.md`) |

## Tags

[CAD] measured on the manifold3d solids.  [calc] hand or script calculation.  [repo] taken from the repository.  [datasheet] datasheet value.  [web] web source (none used).  [recall] from memory, not checked.  [assumed] chosen by me.  [sim] MuJoCo result.
