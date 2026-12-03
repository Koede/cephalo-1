# Snap-Digit claw-prop: a propeller whose blades are two-jointed fingers (2026-11-10)

Ask (Forest): optimise and perfect the propeller / claw / "digitized propeller" with a micro servo halfway through to grip things; generate many designs and find a unique one that solves the problem.
Code: `claude/code/clawblade.py` (blade loads model), `concepts.py` (16 concepts, scoring), `snapdigit.py` (**single source of truth** for the claw-prop: CAD, kinematics, STL export), `checks.py` (fits, masses, flight loads), `grasp_sim.py` (MuJoCo grasp bench), `snapviz.py` / `grasp_viz.py` / `snapvideo.py` (renders, video). Video: `cephalo1_snap_digit_clawprop.mp4` (1280×720). STLs: `snapdigit_stl/` (6 printed parts, all watertight).

## The problem a mid-span knuckle has to solve
At 12.6 N the printed 6 in 3-blade prop turns ~24,200 rpm (C_T 0.12, est.); the proof case is 1.15× that (27,800 rpm).
- The outer half of each blade pulls outward with **~265-340 N** (CAD masses / blade model). A 2 g servo at mid-span would be pulled with ~810 N, needs a slip ring rated at ~28k rpm, and is 8 mm thick in a 2.1 mm blade. **No motor or servo can ride on the blade.**
- The blade is only **2.1 mm thick** at mid-span. A pin knuckle needs ≥ 4.3 mm (Ø1.5 pin + walls).
- Thrust lifts the outer half with 77-86 N·mm about the knuckle, in the same direction the finger folds. A free hinge cones ~1° and flaps once per rev in edgewise flight (tentacle-vectoring leans to 40°).
- After every grasp the blade has to come back to exactly the same shape, or the rotor is out of balance.

## 16 concepts (`concepts.py`), scored on the same blade
| # | Concept | Knuckle load SF | Thickness need / have (mm) | Flight lock | Grasp | Verdict / score |
|---|---|---|---|---|---|---|
| C0 | Root-fold only (current) | - | 2.1 / 2.1 | 0 | pinch | 1.6 |
| C1 | Micro servo inside each blade (literal ask) | 0.1 | 8.0 / 2.1 | - | wrap | rejected: powered on the rotor, 810 N on the servo |
| C2 | Nitinol wire in each blade | 3 | 2.1 / 2.1 | 0 | wrap | rejected: powered on the rotor |
| C3 | Steel pin knuckle in printed lugs | 2.6 | 4.3 / 2.1 | 0 | adaptive wrap | 2.9 |
| C4 | Brass-strap pin knuckle + precone | 3.5 | 4.5 / 2.1 | 2.05 | adaptive wrap | 6.3 |
| C5 | Centrifugal-latch knuckle | 1.4 | 5.3 / 2.1 | locked | adaptive wrap | rejected |
| C6 | Lead-lag ("iris") knuckle | 1.6 | 4.0 / 2.1 | 0 | planar scoop | -1.7 |
| C7 | Feathering knuckle (paddle tips) | 1.8 | 5.0 / 2.1 | 0.2 | pinch | rejected |
| C8 | TPU fin-ray outer half | 0.05 | 2.1 / 2.1 | 0 | soft wrap | rejected |
| C9 | Flat feeler-gauge flexure | 4.2 | 2.1 / 2.1 | 0 | adaptive wrap | 4.3 |
| C10 | Tape-spring knuckle, centrifugal only | 3.4 | 2.1 / 2.1 | 0.19 | adaptive wrap | 5.5 |
| **C11** | **Snap-Digit: precone-locked tape knuckle** | **3.4 (4.35 with CAD masses)** | 2.3 / 2.1 | **2.05** | adaptive wrap | **8.9 (adopted)** |
| C11b | Snap-Digit + independent knuckle servo | 3.4 | 2.3 / 2.1 | 2.05 | wrap + pinch | 8.8 (simulated: no better than C11) |
| C12 | Rolling-contact (CORE) knuckle | 2.4 | 6.0 / 2.1 | 0.3 | adaptive wrap | rejected |
| C13 | Magnetic-detent pin knuckle | 1.4 | 4.8 / 2.1 | 0.1 | adaptive wrap | rejected |
| C14 | Pusher flip ("fold against lift") | 3.4 | 2.3 / 2.1 | locked | adaptive wrap | 8.3 (robot-level change) |
| C15 | Knuckle-in-hub push rod | 1.2 | 4.5 / 2.1 | locked | coupled curl | rejected |
Hard rejects: anything powered on the rotor, knuckle SF < 1.5, or > 2.2× the local thickness. Score weights grasp, flight lock, aero loss, parts, slop and rotating mass (see the script).

## The adopted design: Snap-Digit (C11)
**The idea:** the knuckle is a strip of **steel tape-measure blade**. A tape spring is stiff while straight, folds into a localised elastic "knuckle" with a near-constant moment, and snaps straight again by itself. Its steel carries the centrifugal load, so no printed part sees it. Two details make it a prop in flight and a finger when stopped:
1. **Precone seats (2°).** Both joints are built 2° forward of straight, onto a hard seat. Spinning, centrifugal force pulls each outer part back onto its seat harder than thrust lifts it. Both scale with rpm², so the margin is the same at every speed: **knuckle ×2.3, root ×3.0** (CAD masses, est. thrust distribution). The joints never flap; the rotor stays balanced.
2. **A printed "tongue" seat.** The proximal phalanx continues under the tape as a 2 mm tongue. Its key sits in a pocket in the distal's back face: it seats the knuckle in flap and twist (no pitch flutter of bare tape) and leaves forward freely (the pocket opens to the back). It looks like a knuckle bone on the back of the finger.

**Geometry (`snapdigit.py`):**
| Item | Value |
|---|---|
| Blade | 6 in (r 76.2), ~4 in pitch, cambered, printed CF-nylon (PA-CF) recommended |
| Root | flap pin at r 13 (M2 hardened dowel / shoulder screw in a 3×2 mm brass tube bushing), lug 8 mm on the pin, 2° precone seat = underside of the palm-cap post tower |
| Proximal phalanx | r 13-44 (31 mm), tape bonded r 32-44 |
| Knuckle | free tape r 44-61 (17 mm), fold radius ≈ 12 mm (tape's transverse radius, measure it), curl 0-80° |
| Distal phalanx | r 61-76.2, tape bonded r 61-69 |
| Tape | 1/2 in tape-measure blade, 0.12 mm (est.), trimmed to 8 mm in the bond zones, **6 mm waist** in the fold zone; JB-Weld bond (8 × 12 mm per end) |
| Tendon | 0.5 mm Dyneema, one per finger: skirt slider → hub hole → brass turn pin → post pulley (r 7.9, 8.5 mm above the hub) → fence on the proximal (r 40, 3 mm above the tape) → anchor fence on the distal (r 64.5, 2.8 mm) |
| Fences | tendon guides at the trailing-edge side of the front face, so the grip face stays clear (tendon bridges across the centre of the face were tried first: they made pressure points that wedged objects out, and the 45 mm ball dropped) |
| Slider | printed skirt sliding over the 2207 bell (keyed to the hub by 3 pins), 6707ZZ-class 35×44×5 thin bearing (est.), stationary ring, 2 × Ø2 steel push-pull rods past the motor |
| Servo ("halfway" = in the tip bay behind the motor, not on the blade) | **Feetech STS3032** (same serial bus as the arm, load feedback, 0.441 N·m stall), 8 mm horn, 20 mm slider travel (18.3 mm full curl + overtravel). MG90D (Adafruit) works for small objects only (below) |
| Hub | aluminium Ø37 (printed CF-nylon only for bench spins at reduced rpm) |

**How it moves:** the motor stops. The servo pulls the skirt toward the motor. The roots fold first, against only a light return spring (~3 N·mm). When a phalanx meets the object (or the root reaches its stop), tendon tension rises past the tape's snap moment (16.6 N·mm peak, 11.1 steady, est.). The knuckles then curl around and under the object. Releasing the slider lets the tape spring straight and the roots reseat. Spin-up seats both joints. The servo's load reading tells you when the grasp has closed.

## Checks (`checks.py`)
- **Flight spin** (one third of a turn in 3° steps, joints seated): blade to static ring ≥ 2.4 mm, to the rods ≥ 6 mm.
- **Seats:** root lug to post tower 0.00 mm at the seat, overlaps 1° past it; tongue key to distal pocket 0.15 mm (print clearance), overlaps 1° past. Lug to hub slot 0.25 mm; skirt to bell 0.53 mm, to hub 2.8 mm.
- **Fold/curl sweep** (root 2-85° × knuckle 2-80°): no collisions. The closest gaps are finger to finger 0.16 mm at 85/80 and proximal to bell 0.4 mm. The post towers are the fist stop at 85-88°.
- **Masses (CAD, CF-PETG density):** proximal 1.91 g, distal 0.29 g, tape 0.23 g → **blade 2.58 g**; hub 5.9 g printed (≈ 12 g in aluminium), palm cap 1.4, skirt 2.3, ring 2.6 g. Pod total ≈ 105 g (2207 34 g, blades 7.7 g, aluminium hub 12, printed parts 6.3, bearing 11, servo 20, rods/pins/bushings/tendons/nut 5, mount/cradle 8, all est.), inside the 115 g already budgeted in `cephalo4.py`.
- **Flight loads at 27,800 rpm (proof):**
| Item | Value |
|---|---|
| Tape (6 mm waist) | 265 N → 368 MPa → **SF 4.4** on 1600 MPa (est.) |
| Root pin | 827 N: M2 dowel double shear 132 MPa; lug bearing 34 MPa with a brass bushing (52 MPa on a bare pin, so use the bushing and PA-CF) |
| Knuckle seat | thrust moment 77 N·mm vs seat moment 179 N·mm (×2.3) |
| Root seat | thrust moment 236 N·mm vs seat moment 715 N·mm (×3.0) |
| Tongue | key force 5.6 N, 19 MPa |
| Tape fold bending stress | ~1.0 GPa in a full curl: fatigue-limited (estimated 10⁴-10⁵ grasps). Replace the tape like a wear part |

## Grasp bench (`grasp_sim.py --campaign`, MuJoCo)
Claw pointing down; same pod, same tendon routing, same servo for both claws. Each object is approached 5 times with errors of 0/±3 mm sideways and +4 mm height. Approach: the roots pre-fold so the knuckles ring the object, then the claw descends until the knuckles are level with its middle or the palm touches it, then closes at the servo's torque limit and holds at 60 %. The object is let go, lifted 10 cm, then shaken ±1 cm at 2 Hz (1.6 m/s²). Success = lifted with < 10 mm slip in the shake.
| Object | Root-fold only (current) | **Snap-Digit, STS3032** | Snap-Digit, MG90D |
|---|---|---|---|
| Ball Ø70, 300 g (the flight-grab ball) | 0/5 | 0/5 | 0/5 |
| Ball Ø45, 100 g | 0/5 | **5/5** | 0/5 |
| Ball Ø35, 60 g | 0/5 | **5/5** | 5/5 |
| Ball Ø30, 40 g | 0/5 | **5/5** | 3/5 |
| Ball Ø20, 15 g | 0/5 | **5/5** | 3/5 |
| Box 25 mm, 40 g | 0/5 | **5/5** | 4/5 |
| Box 35 mm, 80 g | 0/5 | 1/5 | 0/5 |
| Bar Ø15 × 120 mm, 60 g (handle) | 0/5 | 3/5 | 0/5 |
| Bar Ø25 × 120 mm, 150 g | 0/5 | 0/5 | 0/5 |
| **Total** | **0/45** | **34/45** | 15/45 |
- The current straight-finger claw holds nothing: three straight blades pointing down make a cone that opens downward, so a squeeze pushes the object out.
- The Snap-Digit **cages** the object: the distals curl under it. It stays in through lift and shake, but it is held loosely. A further 0.2-0.3 N pull moves it 10 mm inside the cage, so this is a cage, not a clamp.
- A second, independent knuckle servo (C11b, two sliders) was simulated and did no better than the single tendon. The single micro servo stays.
- Holding at 40 % instead of 60 % loses the 45 mm ball, because squeeze from the upper contacts wedges it down. Hold at ≥ 60 % (STS3032 torque limit) and drop to 40 % only for objects ≤ 35 mm.
- **Size limit:** the palm sits on the object and the knuckle is 31 mm from the root pin, so the knuckles cannot reach below the middle of anything wider than ~45 mm. **The Ø70 mm, 300 g ball in `organic-flight-steering-grab.md` cannot be grasped by either claw** (that sim used a spring tie, not finger contact). In-flight grabs should target objects ≤ 45 mm or a handle ≤ 15 mm, or use two arms.
- Model limits (honest labels): fingers are pitched boxes, not the twisted CAD; the tape fold is a single pivot fitted to the exact tape-arc kinematics (0.25 mm rms, 0.8 mm max error); the tape moment curve uses estimated peak factors; friction 0.6 (est.); tendon EA 250 N/mm; servo = position loop with a force limit.

## Bill of materials per pod (new parts)
- Printed: 3 × `snapdigit_proximal`, 3 × `snapdigit_distal` (PA-CF, front face up), `palm_cap`, `skirt`, `ring` (PETG/PA-CF). `hub`: aluminium for flight (the STL is the bench version).
- Steel: 1 × 1/2 in tape-measure blade (~120 mm per pod, cut 3 × 38 mm strips, trim to 8 mm with a 6 mm waist over 17 mm; round the corners), 3 × M2 × 10 hardened dowels or M2 shoulder screws, 3 × brass tube 3 × 2 × 8 mm (K&S), 6 × Ø1.6 brass tube pulley pins, 3 × Ø1.6 skirt key pins, 2 × Ø2 × 50 mm steel rods.
- 1 × 6707ZZ-class thin bearing (35 × 44 × 5), 0.5 mm Dyneema, JB-Weld, 1 × Feetech STS3032 + 7.4 V buck (e.g. Pololu D24V22F7) from 6S, M5 nyloc prop nut.

## Open items
1. **Bench the tape:** fold moment vs angle (peak and steady) of the actual tape strip, transverse radius, and fold-cycle life. Everything in the snap threshold and grip depends on it.
2. **Thrust of the Snap-Digit prop itself** (fences, tape gap and bridges cost an est. 3-4 %): this is now the claw-prop for the blocking ≥ 11-12 N bench test.
3. Spin test behind a shield, ramping rpm. Check seat contact (no chatter) and balance repeatability after 20 grasp cycles.
4. Update the in-flight grab mission (`flymission4.py`) to a ≤ 45 mm object and replace the spring-tie grasp with this finger model.
5. Grip pads (thin TPU on the distal tips, kept out of the airflow) and a root return spring spec (0.3 mm music-wire torsion spring, est. 3 N·mm).


## Shovel handles: can it grip "any shovel"? (2026-11-11, `shovel_bench.py`, `mjviz.py`, `shovel_viz.py`)
Ask (Forest): it should work for any shovel. Handle set (est. dimensions): round shafts Ø28 / 32 / 38 mm, oval 38 × 28 mm (both ways up), D-grip crossbar Ø28 × 110 mm; 0.4 kg handle section; friction 0.4 on the handle, 1.0 with TPU finger pads. Load cases per hand, taken from the shovel chore (`chores4.py`): pull 12 N down, pitch 1.0 N·m, slide 6 N along the shaft, roll 0.3 N·m. Pass = < 10 mm and < 10° at full load.

| Variant | Pass |
|---|---|
| Claw straight down at yaws 0-90° (as for balls) | 0/96: whichever finger lies within 30° of the shaft lands on top of it and jams |
| One finger across the shaft ("thumb", 90° ± 15°), current fingers | 0/72 |
| + TPU pads (μ 1.0) + full holding torque | 6/72 |
| + fingers pre-closed 2-5 mm narrower than the shaft, so the proximals press its sides (best) | 8/72 |
| Skewed root pins on blades 1 and 2 (20-30°: they fold to ±150°, opposite the thumb) | 0/72: the shaft drops through between the converged fingers |

What holds, with the best variant: the radial pull on Ø28-32 round shafts at the right alignment (3-6 mm after a ~15 mm settle). What fails: Ø38 and the vertical oval at most alignments; the 6 N slide moves 10-15 mm; **pitch 1 N·m and roll 0.3 N·m fail in every case**.

Why:
- **Torque is out of reach at this size.** Resisting 1 N·m across a grip ~30 mm long needs ~30 N of contact couple. The tendon gives ~3-6 N per finger.
- **Single-tendon null motion.** When a load presses on the distal, the knuckle opens while the root closes further, at constant tendon length. Only a proximal pressed against the object (or the root stop) blocks this. On a shaft, the proximals often don't touch.
- The 1 N·m in `chores4.py` came from two soft ties fighting the planned tilt. A real two-hand shovel grip carries the shovel's moment as a force couple between the hands (0.43 m apart: ~2.3 N each), with the lower hand acting as a pivot, as people do.

Conclusion: the 6 in Snap-Digit is not a shovel clamp. Paths to "any shovel" (not yet done): (1) use shovels two-handed as pivots and redefine the per-hand requirement (radial cage ≤ 12 N, the D-grip or shaft end for axial load and roll); (2) larger "working hands" on arms 2 and 6 (longer fingers wrap Ø38+ shafts; a 7 in prop also needs a lower-Kv motor); (3) a root friction brake or a second tendon, to block the null motion.
