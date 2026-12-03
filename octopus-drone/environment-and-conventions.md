# Octopus Drone: environment and coding conventions (read at the start of every session)

## Setup (run first, every session)
The workspace starts empty each session. Recreate it from the project docs:
1. `mkdir -p /home/claude/octodrone && cd /home/claude/octodrone`
2. Restore code from the project: every `claude/code/*.py` and `claude/code/setup_env.sh` doc → same file name locally.
   - For rev 4 work only `setup_env.sh`, `geom.py`, `render.py`, `cephalo4.py`, `poses4.py`, `sim4.py`, `states4.py`, `viz4.py` are needed, plus `body4.py`, `body_metrics.py` and `body_video.py` to drive the robot as one body. **Always restore `monitor4.py` too** (the overload monitor, see below).
   - Claw-prop work needs `geom.py`, `render.py`, `clawblade.py`, `snapdigit.py`, `snapviz.py`, `checks.py`, `grasp_sim.py` (+ `concepts.py`, `grasp_viz.py`, `snapvideo.py`).
3. `bash setup_env.sh` installs numpy, scipy, numba, trimesh, manifold3d, shapely, pillow, mujoco, cma and matplotlib (pip `--break-system-packages`), checks for ffmpeg, prints versions and confirms the overload monitor is present. `checks.py` also needs `rtree` (pip).
4. Rev 4 pipeline:
   - `python3 poses4.py` writes `poses4.json` (stand/flight poses + static loads).
   - `python3 sim4.py mid` runs the fixed-timeline mission (~1 min) and writes `sim4_mid.npz/.json`.
     - `pess` or `CEPH_FMAX=<N>` for thrust sensitivity.
     - `CEPH_TAKEOFF=v6` / `v5` for the earlier take-offs, saved as `sim4_mid_v6.npz` / `sim4_mid_v5.npz`.
     - `CEPH_LANDING=v6` for the earlier landing, saved as `sim4_mid_land6.npz`.
     - Defaults are take-off v7 and landing v7.
   - `python3 states4.py sim4_mid.npz` runs the clearance checks.
   - `python3 viz4.py still <t>` renders check frames; then `python3 viz4.py chunk <i> <n>` per core, then `python3 viz4.py join <n>`.
5. **Driving the robot (body4, the current way to run behaviours):**
   - `python3 body4.py mid day` runs one continuous session from lying to lying (~75 s wall for 56 s) and writes `body4_mid_day.npz/.json`.
     - `pess` or `CEPH_FMAX=<N>` for thrust.
     - Programmes `day`, `ground`, `short`, `step` (unexpected 12 cm step) are in `PROGRAMS`; a programme is a list of intents.
   - `python3 body_metrics.py body4_mid_day.npz` prints fluidity, loads, path error and clearances.
   - `python3 body_video.py still <t> <npz>`, then `chunk <i> <n> <npz>` per core, then `join <n> <npz>` → `cephalo1_body_<case>_<prog>.mp4`.
6. Claw-prop pipeline:
   - `python3 concepts.py` prints the concept table.
   - `python3 snapdigit.py` builds the parts and volumes; `export_stls()` writes `snapdigit_stl/`.
   - `python3 checks.py` checks fits, masses and flight loads → `checks.json` (~5 s).
   - `python3 grasp_sim.py --campaign` runs the MuJoCo grasp bench (~2 min) → `grasp_campaign.json`. Use `python3 grasp_sim.py snap ball45_100g` for one case; `CLAW_FENCES=0` makes the tendon fences non-colliding.
   - `python3 snapvideo.py prep`, then `chunk <i> <n>`, then `join <n>`.
7. Older studies: `python3 choreo.py` regenerates the rev 3 motion state files (`states_*.npz`) that the older video scripts read.
8. Read `claude/cephalo1-design-state.md` (current = rev 4), `claude/cephalo1-rev4-integrated.md` and `claude/body-controller.md` before designing; the joint, clutch and dynamics docs are background. Claw-prop: `claude/snap-digit-clawprop.md`. Landing: `claude/organic-landing.md`. Power and overloads: `claude/electrical-and-stress-monitor.md`.

## Overload monitor (always on, merged 2026-11-12)
- `monitor4.py` watches every full-robot MuJoCo sim. `cephalo4.py` switches it on when it is imported, so sim4, body4, fall4, chores4, quad4, flip4, dock4 and the rest are covered with no change to those scripts. It only reads the sim; results do not change.
- Scripts that bring their own `cephalo4` copy (`hop_core/`) run as `python3 monitor4.py run <script.py> [args]`.
- At exit it prints an overload table (OVER / LIM / near / ok per channel, with where and when) and writes `monitor_out/<script>_<args>_<CEPH env>.json`, an `.npz` of every channel as a fraction of its rating, and a dashboard `.png`.
- **Channels:**
  - **Electrical:** pack current, pack connector, cell voltage; belly unit current, lead and thrust vs its voltage ceiling; claw-prop ESC current and thrust vs ceiling; servo lead, 2-servo tap and arm trunk (peak and 1 s average); the four 12 V bucks (peak and 1 s average); bus overvoltage from regeneration; the 7.4 V rail; hand switch and spring pins.
  - **Mechanical:** servo torque/stall, heating (10 s rms vs rated), gear-train load, clutch slip vs travel, joint radial force vs bearing C0, link bending stress, and spigot-pod coupler bending.
- **Configuration:** `CEPH_PACKS`, `CEPH_SOC`, `CEPH_PROP` (auto-detected from pod mass), `CEPH_BELLY=edf|trivet|scabbard`, `CEPH_HANDS=1,3`. Extra actuators (eyestalks, hand winches, dock servos) are counted by name and force limit. `CEPH_MONITOR=0` switches the monitor off for one run.
- **Replot:** `python3 monitor4.py monitor_out/<run>.npz` redraws a dashboard.

## Code layout (claude/code/)
| File | Role |
|---|---|
| `cephalo4.py` | **Rev 4 single source of truth**: geometry (8 servo-in-link joints at 56 mm pitch), servos/clutches/winch modes, itemised masses, thrust cases and T/W, FK/IK, static joint torques, foot-force split, mantle clearance; switches on the overload monitor |
| `monitor4.py` | **Always-on overload monitor** (electrical + mechanical channels against their ratings; power architecture and ratings in `electrical-and-stress-monitor.md`) |
| `stress4.py`, `stress_plot.py`, `chores_elec.py` | First overload study: the sim4 mission with pack-voltage thrust ceilings, a motors-cut drop test (`CEPH_DROP=1.5`, `CEPH_TOE_TC=0.010` for TPU toe caps); its dashboard; flight-side load of the chore cycles |
| `poses4.py` | Optimises the stand and flight poses for load and clearance, j0 mantle limits, static load tables → `poses4.json` |
| `sim4.py` | Full-robot MuJoCo model (free body, 8 × 8 stall-limited position servos, clutch DOFs with tension-scaled slip, toes, fan/EDF forces, COM-referenced thrust allocation) and the fixed-timeline mission: stand → walk → take-off → hover → 2 hits → landing → stand. Writes 30 fps states (300 fps around hits) + per-phase load summary. Landing knobs: `CEPH_LANDING`, `CEPH_LSW04`, `CEPH_LLEAD`, `CEPH_LGAP`, `CEPH_LSW`, `CEPH_LSINK`, `CEPH_LFOOT` (see `organic-landing.md`). `build()` and `EXTRA_XML` are also used by `body4.py` |
| `body4.py` | **The robot as one body** (`body-controller.md`): an intent queue of skills (get up, idle, walk, wave, take off, fly to, land, lie down) run by one continuous controller on the sim4 model. Senses: foot force, ToF range, loads, slip. Reflexes: sensed lift-off/touchdown, terrain absorption, load governor. A spinal 2nd-order tracker on every joint, one thrust law ground ↔ flight, fast analytic-Jacobian IK (`fk`, `ik`, 0.3 ms/arm), `Quintic` references that start from the current state |
| `body_metrics.py`, `body_video.py` | Session metrics (joints moving at once, velocity continuity at skill switches, raw vs smoothed command steps, loads, path error, clearances) and the 1920×1080 session video with the intent list and per-arm senses |
| `cmp_takeoff.py`, `takeoff_video.py` | Take-off smoothness metrics for v5 / v6 / v7 (needs `sim4_mid_v5.npz`, `sim4_mid_v6.npz`, `sim4_mid.npz`) and the side-by-side 1280×720 comparison video (`CEPH_LEFT`, `CEPH_RIGHT`) |
| `cmp_landing.py`, `landing_video.py` | Landing metrics for v6 vs v7 (needs `sim4_mid_land6.npz` from `CEPH_LANDING=v6 python3 sim4.py mid`, and `sim4_mid.npz`) → `landing_compare.json`; side-by-side 1280×720 video `cephalo1_landing_v6_vs_v7.mp4` |
| `flight4.py`, `flight_video.py` | Hover test bench (gust, swirl, side hit, 0.6 m move) for the fan-only vs organic "tentacle vectoring" flight controller (`python3 flight4.py baseline|organic [mid|pess]`), and the side-by-side 1280×720 video |
| `steer4.py`, `flymission4.py`, `flymission_video.py` | Tentacle steering vs body-tilt path test (`python3 steer4.py steer|tilt [mid|pess]`); full organic flight mission with climb/descend and an in-flight grab (`python3 flymission4.py [mid|pess]`, `CEPH_FMAX=<N>`); 1920×1080 mission video with minimap |
| `chores4.py`, `rest4.py`, `chores_video.py` | In-flight two-hand chores with tools as extra free bodies (`python3 chores4.py shovel|dishes [mid]`, add `plan` for the IK/clearance check only); lying down to rest from the stand (`python3 rest4.py`); 1280×720 snippet renderer (`python3 chores_video.py <shovel|dishes|rest> render <t0> <t1> <name>`) |
| `snapdigit.py` | **Claw-prop single source of truth (Snap-Digit)**: blade planform/sections, tape-spring knuckle kinematics (exact arc), precone seats, printed parts (proximal + tongue, distal, hub, palm cap, skirt, ring) as manifold3d solids, assembly by spin / root / knuckle / slider, `export_stls()` |
| `clawblade.py`, `concepts.py` | Blade mass/thrust/centrifugal model and tape-spring moments; the 16 knuckle concepts with hard rejects and scores (`concepts.md`) |
| `checks.py` | Snap-Digit flight-spin and fold-sweep collision checks (manifold min_gap), seat contacts, CAD mass properties, proof-speed loads and seat lock ratios |
| `grasp_sim.py`, `grasp_viz.py` | MuJoCo grasp bench (claw pointing down, tendon cables, tape moment curve, servo position loop with a torque limit; variants `rigid` (old root-fold claw), `pin`, `snap`, `snap2` (2 servos)); `--campaign` = 9 objects × 5 approach errors × 2 servos; renders sim states with the CAD |
| `snapviz.py`, `snapvideo.py` | Snap-Digit scene (parts, tape strips, tendons, servo) and the 1280×720 video (spin → fold → snap; grasp side-by-side) |
| `render_gpu.py` | Optional CUDA (numba.cuda) rasterizer kernels; `CEPH_GPU=1` makes `render.py` use them. Same output; not faster at current scene sizes |
| `states4.py` | qpos → robot state; neighbour / body / floor clearance check over a run (works on `sim4_*.npz` and `body4_*.npz`) |
| `viz4.py` | Rev 4 meshes (servo cradles, clutch cams + rockers, pods with fold/spin), HUD (mode, mass, T/W, EDF, fans, winch, worst servo, clutch slip, tilt, per-arm bars), chunked 1920×1080 video |
| `render.py` | Headless numba z-buffer rasterizer: key/fill/rim light, planar ground shadow, outlines, fog, 2× supersampling, checker floor |
| `geom.py` | Mesh primitives (frustum, sphere with checker, torus, box, tube path), `frame_z`, `rot`, `Scene` |
| `robot.py` | Rev 3 Cephalo-1 (9-joint chain) used by the older studies |
| `wrists.py`, `wrists2.py` | Tip-wrist studies (BallDrive, OmniWrist; hobby-part wrists) |
| `choreo.py`, `make_video.py`, `make_grid.py` | Rev 3 motion scripts and 2-/6-variant video renderers |
| `tentacles.py`, `writhe_grid.py` | Tentacle joint-type comparison (9 variants), see `arm-joint-architecture.md` |
| `servo_arms.py` | Servo-at-every-joint variants and auto-sizing (`servo-joint-study.md`); its #5 double hinge does not package STS3215s (see rev 4 doc) |
| `loads.py`, `basebox.py`, `verify_box.py` | Tendon base-box load cases, packer and checks (not buildable per Forest) |
| `sim_wrist.py`, `sweep_wrist.py`, `make_hitsim_video.py` | One-arm MuJoCo wrist hit tests (rev 3) |
| `sim_seats.py`, `sweep_seats.py`, `sweep_clutch.py`, `tune_clutch.py`, `make_clutch_video.py` | One-arm clutch/seat sims and sweeps (rev 3 arm) |
| `clutch_parts.py`, `render_clutch.py`, `render_parts_sheet.py` | Printable clutch cam/rocker/winch STLs (clutch set v1, used unchanged in rev 4) and renders |

## Conventions
- **Real parts only:** every mechanism must be 3D-printable (PETG/TPU on a normal FDM printer) plus hardware-store or hobby parts. That includes M2/M3/M4 bolts, MR/62x/68x bearings, magnets, Dyneema line, shock cord, worm gearmotors, the Feetech STS servos, and Adafruit breakouts (Forest: anything Adafruit sells is fair game). Name the parts in docs and video labels. No custom micro gears or precision linkages that need tight shared axes. Size bearings against their static rating (C0). **Check packaging with the real servo bodies** (an STS3215 is 45.2 mm long, shaft ~11.4 mm from the output end): simplified meshes must not overlap.
- **Nothing powered on a spinning rotor:** anything on a claw-prop blade sees ~10⁵ g at speed. Fingers are moved from the stationary side (slider + tendons), and every blade joint must be seated by centrifugal force in flight (see `snap-digit-clawprop.md`).
- **Servo at every joint:** tendon/base-box drives are not buildable for Forest (`servo-joint-study.md`).
- **Units and frames:** SI metres in code; mm in docs. Body origin is the centre of the plate underside, +z up. Arm i root azimuth is 22.5° + 45°·i. Arm local frame: x along the arm, z is the arm's up. A positive pitch moves the tip down.
- **One source of truth:** rev 4 dimensions, masses and thrust live in `cephalo4.py` and must match `cephalo1-design-state.md`. When the design changes, update the doc, the code and the videos together.
- **Full-robot check:** a design change is not done until it completes in the full-robot sim in the mid case, the pessimistic case is reported (fan saturation, tilt), and `states4.py` shows positive clearances. For behaviour/control changes, use `body4.py` (the `day` session at mid and pess); `sim4.py` stays as the fixed-timeline reference.
- **Overload check (always, Forest 2026-11-12):** every full-robot sim is monitored (`monitor4.py`).
  - Every result that comes out of a sim reports the monitor's table. At least give the channels that are OVER or at their limit, with where and when.
  - A design or behaviour change is not done while a channel is OVER without a stated reason and a fix or an open item.
  - New hardware that draws power or carries load (servos, motors, cameras, connectors, bearings) gets its rating added to `monitor4.RATING` and its load to the model, so the monitor always covers the whole robot.
- **New behaviours go into body4 as skills:** start from the measured state (`anchor_ground`, `Quintic` from the current reference), end on a sensed condition, write joint goals and let the spinal layer smooth them. Never write servo commands directly.
- **Opposite arms move together** when the robot is short of claw-props: their mass shifts cancel. One-sided motions need differential thrust that the 6-claw-prop moments do not have at low thrust.
- **Moving altitude references need feed-forward:** the altitude loop (4 /s², 3.5 /s) lags a moving reference by about 0.9 s. Any planned climb or descent that must arrive on time feeds the reference velocity and acceleration forward.
- **Variant comparisons:** use identical commands for every variant. Each variant clamps to its own limits, and the HUD reports the error. Give each arm its own wrist instance, because wrists keep state.
- **Load check:** before showing a pose in a video, check the static servo torques against stall/rated. For impacts, check the gear-train load (servo torque + reflected rotor inertia × acceleration), not just the servo torque.
- **Video:**
  - Layouts: 1280×720 for 2 variants, 1920×720 for 3 variants, and 1920×1080 for 4 or 6 variants and for single-robot mission videos. All use 30 fps, libx264, crf 18, preset veryfast, yuv420p.
  - Render checking stills first.
  - Split the frames into contiguous chunks, one process per core; each chunk writes `*.part.mp4` and is renamed when ffmpeg exits 0. Join with the concat demuxer and `-c copy`.
  - Slow motion is done by recording sim states densely (300 fps) and playing them at 30 fps, with a "SLOW MOTION" label.
- **Rendering on Saturn (Forest's PC, when the session is linked to it):**
  - Machine: Windows, Ryzen 5 5600X (12 threads), RTX 3060, Python 3.11 with numpy/numba/numba-cuda/mujoco/scipy/Pillow/imageio-ffmpeg already installed.
  - Work folder `C:\Users\admin\workspace\octodrone`, driven through Desktop Commander (`start_process`).
  - Copy code as an xz tarball, base64-split into ~10 kB md5-checked chunks with `write_file`, and re-run the sims there; Saturn reproduces cloud sims exactly. Include `monitor4.py`; the monitor runs there too (needs matplotlib for the dashboard, or `CEPH_MON_PLOT=0`).
  - Run 10 render processes in parallel at 1280×720, at most 4 at 1920×1080 (16 GB RAM: 11 processes at 1080p stalled; check free memory first and kill leftovers).
  - CPU path; ffmpeg from `imageio_ffmpeg.get_ffmpeg_exe()`. Arial is the HUD font fallback on Windows.
- **Parallel work:** independent chunks or variants may run in parallel processes or agents, but always from the same code files.
- **Honesty labels:** joint limits, forces and masses that are estimates are marked as such in docs and HUDs. Kinematic videos say so; scripted impact responses say so; MuJoCo results list their assumptions. Sensed quantities that come from the sim (contact force) are labelled with what the real robot would use instead.
