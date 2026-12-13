# Centauri-1 leap: legs against the body shell, neck and octopus

PR #4's bound ran against a plain box body. This folder checks the rev C legs against the real body-side geometry
through the whole bound (every 1 ms), in all nine sensitivity cases.

## Answer

**The bound itself is clear of the neck and the octopus. The rev C legs do not fit the current body, though, and that
problem is there before the robot moves at all.**

| | Baseline | All 9 sensitivity cases |
|---|---|---|
| Moving legs to the Cephalo-2 arms and hand3s | 24.3 mm (fore upper to arm 6 / arm 1, in the gather) | 24.3 mm |
| Moving legs to the neck receiver | 45.4 mm | 45.4 mm |
| Moving legs to the Cephalo-2 body | 50.2 mm | 50.2 mm |
| Moving legs to the girdle frame | 53.5 mm | 53.5 mm |
| Hind legs to the shell | 14.4 mm (upper, in the gather) | 14.4 mm |
| Fore legs into the v4 shell | **5.5 mm deep** (middle and lower segment, at x 219, z 335) | 5.5 mm |
| Body-side fore leg hardware (rocker, cradle, yoke) in the neck receiver | **22.5 mm deep** | same (does not move) |
| ... in Cephalo-2 arm 1 (and arm 6, mirrored) | **10.7 mm deep** at the arm root | same |
| ... in the Cephalo-2 body | **2.9 mm deep** | same |
| ... touching arm 2 / arm 5, 0.5 mm off arm 0 | touching | same |

The minima are the same in every case because they happen at the stand, the gather and the joint-range ends, which
every case reaches. The bound changes nothing here.

1. **Fore legs into the shell (5.5 mm).** This is the v4 shell's front hip pod, which bulges down over the old
   (legs_v2) front hip actuator at (219, 368). Rev C has no actuator there; its fore pivot is 100 mm higher, at
   (236, 468). The fore middle and lower segments pass through the pod in the stand and again after landing (about
   0.94 s of the 3.2 s run). This is not a leap problem. Rev C needs the shell / pod rework that `hippos1-legs-v3.md`
   already lists as not done.
2. **Fore leg hardware into the neck and the octopus (static).** The fore rocker, cradle and yoke span x -18 to 334,
   y 66 to 268 and z 414 to 579 mm. That is where the receiver's sheath block and the roots of arms 1 / 6 are. This
   needs a packaging change: move the fore pivot hardware, or the receiver and arm roots. A shell rework alone will
   not fix it.
3. The hind hardware crosses only the shell wall (where its pods will go). It is clear of the frame by 11.5 mm and
   of the neck and the octopus.

![views](clearance_baseline.png)

## What was missing and how it was rebuilt

`chassis_v3`, `chassis_v4` and `equo_v2` were already in the repo, under `project-docs/claude/code/centaur_*.py`.
Two modules were missing:
- `sk3d.py`: the old sketch library. It is rebuilt here, geometry only. Each primitive (cyl, tube, sphere, box, dome,
  disc, ring, poly) is recorded as polygons with the signatures the project code uses. Drawing calls are no-ops.
- `centaur_study.py`: only the two constants that `sketch_body.py` reads (`OCTO_M` 12.81 kg, `COM_H` 60 mm). They feed
  its mass table, not the geometry.

`setup_workspace.sh` rebuilds the old `/home/claude/octodrone` layout as symlinks into the repo, because the code
hard-codes those paths. The ceph2 `cephalo4` is `hippos/tailarm/cephalo4_arm.py`, as `hippos1.md` says.

Check after the rebuild: chassis at 0.75 scale gives front hip (219, 368) and rear hip (-150, 378), body 624 x 296 mm.
That matches `hippos1.md`. The front arms sit 19.8 / 25.1 mm off the shell; the doc says at least 15.8 mm.

## Body side (`body_scene.py` -> `body_scene.npz`, 1.15 M triangles, not committed)

Built as `centaur_render_scene2.py` builds the render, at EQUO_S 0.75, without the legs_v2 legs:
- v4 shell and trim
- girdle frame
- neck receiver (crown, throat, sheath block, horns, posts)
- Cephalo-2 body CAD docked (turret, plate, cage, rotor in "bars" mode, camera bays)
- eight arms with connector and hand3: front pair in the re-solved "hands meet" pose, six raised as fans

Differences from the render:
- The repo's `hand3_mesh.py` has no parked-rotor `spin`, so the six fans are drawn at 0 deg instead of 10 to 35 deg.
  The front pair is at 0 in both.
- The tail is left out. Its pose needs `tailarm_checks.json`, which is not in the repo. Check it once that file is
  back: the fixed hind hardware reaches x -386 mm, about 60 mm behind the rump, at y 52 to 262 mm.

## Method

- `leap_clearance.py [case]`: reruns the PR #4 leap (`best_params.json`) in MuJoCo and records every 1 ms. It poses
  each leg body from `leg_meshes.json` as the replay viewer does, in the torso frame. Then it takes the FCL
  triangle-to-triangle distance from every leg body (4 legs x 4 moving parts, plus the fixed hardware) to every
  body part. Output: `clearance_<case>.json`.
- `shell_depth.py [case]`: depth into the shell from the `C4.shell_points()` sections, every 2 ms. Output:
  `shell_depth_<case>.json`.
- `static_overlap.py`: depth of the fixed fore and hind hardware inside the watertight Cephalo-2 solids and the
  receiver (`chassis_v3.recv_sdf`). Output: `static_overlap.json`.
- `plot_clearance.py [case]`: the figure. `summary.json` is the table above for all nine cases.

To run: `pip install mujoco trimesh python-fcl manifold3d scipy matplotlib shapely`, then `./setup_workspace.sh`,
then `python3 body_scene.py` (about 1 min), then the scripts above (about 5 min per case for `leap_clearance.py`).
