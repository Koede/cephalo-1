# Scabbard rotor + Scabbard dock: blades that stow in the mantle and lock two drones together (draft CAD v1, 2026-11-12)

Ask (Forest): the belly rotor's blades stow up in the dome in four slits, slide straight down (parallel to the hub, tips down) and swing out under control, so they are still a leg stand. Four empty slits sit 45° between them. Two drones link up big propeller to big propeller: turned 45°, each pushes its blades into the other's empty slits in sync, and a mutual lock holds them, without attention, until both unlock. Four blades. Docked flight is the goal.

Status: **proposed, draft CAD v1. Fit-checked on the true solids; docking and docked flight run in a two-body MuJoCo bench. Not built, and not yet in `body4.py`.** It replaces the Trivet rotor (`trivet-rotor.md`) if accepted; `cephalo1-design-state.md` is not changed yet.
Code: `claude/code/scabbard.py` (**single source of truth**), `scabbard_checks.py`, `dock_pose.py`, `dock4.py`, `dock_video.py`, `dock_cad_still.py`, `mesh3d.py`. STLs: `scabbard_stl/` (8 parts, all single watertight bodies). Video: `cephalo1_scabbard_dock.mp4` (1920×1080, 50 s). Still of the docked joint: `scabbard_dock_cad.png`.

## Two things changed from what we said out loud
1. **The latch pin sits in the socket, not in the blade tip.** A sprung pin in a blade tip runs at 126 m/s and wants to fly out; the project rule is nothing loose or powered on a rotor. Each guest socket has the spring pin, and each blade has a brass eyelet 62 mm from its tip. The click, the mutual hold and the no-power lock are the same.
2. **The rev 4 dome is 150 mm tall, not 280 mm.** A 222 mm blade does not fit under it. The proposal adds a **turret** over the cage (r 90 mm, top at 224 mm, +106 g), which leaves the dome's base untouched. Without the turret the blades would be about 129 mm long: a 14.7 in rotor.

## How it works
Frames: body origin at the centre of the plate underside, +z up, mm.

| Part | What it does |
|---|---|
| **Hub** | Bolted to the bell of the rotor motor (T-Motor MN605-S, recessed in a well above the plate, bell down). No shaft, no mast. Four lobes, underside 34 mm below the plate with a TPU pad: 4 cones + 4 dimples. |
| **Trunnion** (×4) | A barrel on a tangential hinge (r 70, z −16; two M6 shoulder bolts in bushings) with a 38 × 14 mm passage. The blade slides through it. A spring holds it in the flight position. |
| **Blade** (×4) | 222 mm, PA-CF with a carbon strip. Head 45 × 13 mm (shoulders seat in the barrel; centrifugal force seats it harder), shank 37 × 13, airfoil 36 → 26 mm chord. Tip radius 278 mm (21.9 in). |
| **Scabbard cage** | One PETG print in the mantle: 4 own scabbards (full height), 4 guest sockets (82 mm deep) at 45°, motor well. |
| **Elevator** | A ring with 4 fingers, moved 194 mm by two GT2 belt loops from one STS3215. Each finger's toe sits in a pocket in the blade head: it pushes the blade down and, under a lip, pulls it up. The lip leaves the toe when the blade swings out past 76°. |
| **Push rods** (×4) | Come down through the plate onto a straight cam edge on each trunnion and set the droop: 1° flight, 60° legs, 90° hanging. They hang from a ring on three T8×2 lead screws (self-locking) turned by one STS3215. Retracted in flight: nothing stationary touches the rotor. |
| **Backing wall** | The hub wraps behind each barrel, so a blade cannot slide inward unless it hangs at 90° (free travel 0.5 mm at 1-85°, 29 mm at 90°). Leg loads along the blade go into the hub. |
| **Latch** (×4) | Ø6 dowel pin in each guest socket collar, nose ground to a 45° ramp. The entering blade tip pushes it back; it snaps into the eyelet. One STS3032 turns a release ring that pulls all four. |

**Deploy:** rotor parked on its index (encoder) → rods down (trunnions vertical) → elevator lowers the blades 194 mm, heads seat → rods rise to 76°, lips leave the toes → fingers lift 14 mm → rods rise, springs lift the blades to the flight stop → rods retract → spin. Stow is the reverse.
**Legs:** rods at 60°. Feet at r 176 mm, plate 197 mm above the floor, tips at 25.6° (est. CoM height).
**Dock:** both drones park, rods down, pads together (cones centre them and set the 45°), elevators lower the blades 108 mm in sync. Each tip crosses the 68 mm gap, passes between the partner's hub lobes, and goes 70 mm into a guest socket. Four pins click on each side: 8 blades tie the two plates. Each elevator then pulls back about 1 mm to take up the play (cinch, 60 N est.).

## Specification (`scabbard.py`)
| Item | Value |
|---|---|
| Rotor | 4 blades, r 278 mm, 22 × 6.6 pitch capped at 9° inboard, disc 16 mm under the plate |
| Thrust (est.) | 54.8 N at 1.4 kW, 4320 rpm, tip 126 m/s (Trivet: 58.6 N). Scaled from the Trivet basis with 4 narrower blades and a figure of merit of 0.50 for the closer plate |
| Mass | **1.70 kg** (Trivet 0.90 kg): motor 350, cage 350, blades 215, fold drive 210, elevator + drive 130, hub 110, turret shell 106, trunnions 75, latch set 55, hardware 92 g |
| Robot | **12.81 kg** with XL claw-props and 2 packs |
| Single robot | T/W 2.12 with the rotor, 1.69 on the claw-props alone (15.7 N each, 59 % of ceiling). Hover 2.25 kW with the rotor, 2.54 kW without (est.) |
| Docked | plates 68 mm apart, stroke 108 mm, insertion 70 mm, eyelet at 147 mm from the hinge |

## Checks on the true solids (`scabbard_checks.py`, 12 s)
No overlaps in any sweep. Smallest gaps:
| Sweep | Result |
|---|---|
| Slide, stowed → seated (40 steps) | blade in scabbard 0.50 mm, in the trunnion 0.0 (sliding fit), to hub 0.70 |
| Hook | finger can lift 1.0 / 0.75 / 0.25 mm at 90 / 85 / 80° (hooked), free at 76° |
| Fold 90° → 8° (42 steps) | blade to backing wall 0.53, trunnion journals 0.50, rods to blade 0.80, follower on the cam: contact |
| Spin (every 3°) | rotor to plate 2.0 mm, to retracted rods 4.9, to fingers 7.1 |
| Legs at 60° | rotor to plate 2.0 mm |
| Dock, both extending (28 steps) | blades to partner hub and trunnions 5.1 mm, to partner sockets 0.56, blade to blade ≥ 12, rods to partner 3.2, pin in eyelet: fit |
| Capture | cones catch 7.6 mm off centre; socket mouths 2.5 mm (3.5 on the diagonal), 5.75° yaw |
| Packing | scabbard to socket 6.3 mm, motor bell to well 3.0, fold ring to cage 1.3 |
| Arms (FK) | tulip, candle, high-over-the-dome and j0 −59°: 15-20 mm to the turret mantle, as for the rev 4 dome. **j0 −59° with j2 −100° (curled over the top) cuts 20 mm into the turret.** Tulip arms pass 22 mm above the disc |

## Loads (est. unless noted)
| Case | Foot | Hinge moment | Push rod | Blade at the airfoil root |
|---|---|---|---|---|
| Static, 4 legs | 31 N | 3.3 N·m | 241 N | 22 MPa |
| Landing 2.5 g | 79 N | 8.3 N·m | 603 N | 55 MPa |
| All weight on one leg | 126 N | 13.3 N·m | 965 N | **88 MPa (over the 80 MPa taken for PA-CF)** |

- Rotor at proof speed: 1.77 kN per blade; head shoulders 19 MPa, hinge bolts 31 MPa, journals 21 MPa.
- Dock: a bending moment M between the drones gives 3.6 N per N·m in the worst blade. The eyelet holds about 980 N in bearing. One drone hanging from the other (126 N) is 16 N per blade.

## Docked flight
**Pose (`dock_pose.py`).** B is inverted under A and turned 45°, which puts both sets of arm roots on the same azimuths. Each drone yaws its arms 11.25° the opposite way: 16 arms, 22.5° apart. A's hubs sit on a ring at r 0.36 m, 0.22 m above its plate; B's on a ring at r 0.28 m near the joint, thrust axes turned up.
- Clearances: arm to arm 75 mm, arm to body 19 mm, disc to arm 46 mm.
- The rings overlap 43 mm in plan (25 % of each B disc lies under A discs), 248 mm apart in height.
- Static servo load in hover: A 0.99 × rated (0.33 × stall, j0), B 0.61 × rated. Three of B's joints sit on their 100° stops.
- **Why the rings cannot be spread further:** every prop carries 15.7 N instead of the 8 N it carries beside a big rotor. At r 0.46 m (no overlap) A's j2 runs at 1.9 × rated.

**Numbers:** pair 25.6 kg, T/W 1.69, 15.7 N per prop (59 %), 5.1 kW for the pair before wake losses (est. +8 % for the overlap). A alone cannot carry B (8 × 26.5 N against 251 N).

**Sim (`dock4.py`, 34 s):** station 200 mm apart with 60 mm and 6° of error → close → pads touch → blades extend 108 mm in 2.8 s → lock at 9.9 s → one controller, 16 props: climb 0.5 m, fly 1.2 m, yaw 90°, 20 N gust for 0.6 s → unlock at 27 s, retract, part.
| Case | Off centre at touch | Result | Peak thrust | Tilt after the gust | Worst blade tie |
|---|---|---|---|---|---|
| base (still air) | 0.2 mm | locks | 76 % | 12.5° | 5.4 N |
| pess (claw-props at 80 %) | 0.2 mm | locks | 95 % in the gust, 98 % aligning yaw | 12.5° | 5.3 N |
| rough (0.5 N rms turbulence, 1 mm sensing noise) | 1.2 mm | locks | 76 % | 12.6° | 5.3 N |
| rough3 (1.5 N rms turbulence) | **14 mm** | **misses the cones (7.6 mm); aborts and backs off** | 85 % | - | - |

The joint carries little in flight (15 N, 1.3 N·m in the gust), because each drone lifts its own weight.

## Findings
1. **Docking in free air needs calm air or a wider catch.** Station keeping holds about 1 mm in light turbulence and 14 mm in 1.5 N rms. Ways out: larger cones, direct sideways force from the tentacles, the arms taking hold of the partner first, or docking with B standing inverted on its arms. **Update: the arms taking hold first is done and fixes it, see `hand-clasp-dock.md`.**
2. **Docked flight loads the arm servos at their rating.** Fine for a demonstration; duration needs a thermal check.
3. **With the blades stowed the belly is clean.** Walking, falls and in-flight chores under the body no longer share space with a rotor. With the rotor spinning, the arms must stay above the plate inside r 0.3 m.
4. The rotor costs 0.8 kg more than the Trivet, and saves 11 % of single-robot hover power (2.25 against 2.54 kW).

## What is and is not modelled
- CAD: envelopes, fits and clearances are real; the lead screws, belts, servos, springs, ball detents and the release ring are in the mass table and the BOM but not drawn.
- Sim: rigid bodies in the docked pose, 60 ms thrust lag, pad contact by MuJoCo. Cones are a 5 N/mm spring inside their catch; blade-in-socket contact is not simulated (misalignment is compared with the CAD capture); the lock is a stiff joint (2e5 N/m, 2e3 N·m/rad). No wake interaction, no battery model, yaw from prop reaction torque only. Partner position comes from the sim.
- Not simulated: B's mid-air flip into position, the arm motion from tulip to the docked pose, the leg stand under load, the rotor's own spin-up.

## Open items (ranked)
1. **Battery packaging.** The cage fills the mantle core to r 81 mm; the two 6S 5000 mAh bricks (about 155 × 50 × 45 mm) do not fit beside it. Candidate: four slimmer packs in the guest sectors above the 82 mm sockets. Not solved.
2. **Arm root mounts and winches** against the fold ring (r 84-97, z 30-71): not checked, their inner geometry is not in the code.
3. **Blade as a leg:** 88 MPa in the one-leg case. Thicker root section or count the carbon strip after a bend test.
4. **Cam edge:** 40 N/mm static, 160 N/mm one-leg, on a 6 mm wide steel-capped PA-CF edge. Needs a test.
5. **Print tests:** blade through trunnion and scabbard (0.5 mm fits over 194 mm), head hook, latch ramp and eyelet.
6. Motor bearings carry the robot's weight on the leg stand (126 N, 2.5 g in a landing): not published for the MN605-S.
7. Rotor controller: VESC-class with an encoder to park on the index (as for the Trivet).
8. The robots need a radio link and relative sensing (tip cameras, eyestalks) for the approach; one controller must command 16 props when locked.
9. Port into `body4.py`; re-run falls with the turret; update `cephalo1-design-state.md` and the code table in `environment-and-conventions.md` if accepted.

## Hardware
T-Motor MN605-S KV320 · 8 × M6 shoulder bolts + bushings · 4 torsion springs (0.3 N·m) · 4 × M5 ball plungers · 4 × carbon strip 10 × 1.5 × 170 · 4 brass eyelets Ø7.2/6.2 · 4 × Ø6 × 30 dowel pins + springs · STS3032 (release) · 2 × STS3215 (elevator, fold) · 2 GT2 loops + 4 × 20T pulleys + Ø5 shaft + 2 × MR105ZZ · 3 × T8×2 lead screws 70 mm + nuts + GT2 belt · 4 × Ø5 steel rods + 4 × Ø8 × 12 dowels (followers) · 4 × Ø4 finger rods.
Print: blades flat in PA-CF (222 mm); trunnions and hub in PA-CF; cage upright in PETG (200 × 200 × 209); plate, rings in PETG; hub pad in TPU.

## Run it
`bash setup_env.sh` → `python3 scabbard.py` (numbers + STLs, 2 s) → `python3 scabbard_checks.py` (12 s) → `python3 dock_pose.py` (3.5 min) → `python3 dock4.py base|pess|rough|rough3` (35 s each) → `python3 dock_video.py still <scene> <t> rough`, `chunk <i> <n> rough` per core, `join <n>`.
Needs `cephalo4.py`. `mesh3d.py` is a small stand-in renderer written for this session (the project's `render.py` / `geom.py` were not restored); the video therefore draws the arms as simple links.
