# Cephalo-1 mission: fly, then run (2026-11-13; flowing hand-over added the same day, refined 2026-11-14)

Asks (Forest): (1) update the mission; the robot should be able to fly, then go to running. (2) Make the flight-to-run change organic, one flowing into the other.
Code: `claude/code/sim4.py` (mission `flyrun` is the default; the run gait, the running landing and their knobs are there), `states4.py`, `viz4.py`, `monitor4.py` (always on). Video: `cephalo1_rev4_mission.mp4` (1920×1080, re-run and re-rendered 2026-11-14 with the refined flowing hand-over and the two-gait run). **The headline mission flies the XL claw-prop pods on all eight arms. hand3 (the standard hand since 2026-11-14) on arms 2 and 6 is a switch, `CEPH_HAND3=1`: it flies and runs the mission but overloads the hand arms (section below).**
**This doc and the `sim4.py` docstring are the reference for the mission; `cephalo1-design-state.md` points here. `cephalo1-rev4-integrated.md` still describes the old mission order (walk first).**

## The mission now
stand → take-off (v7) → hover → side hit + radial hit → **glide → running landing → six feet down → sprint (trot)** → stop → stand. 28.5 s (23.3 s with the trot-only run, `CEPH_RUNGAIT=trot`).
- **Two gaits since 2026-11-14 (evening):** after the landing the robot first goes on six feet, then sprints in the trot. With that, **nothing in the mission is over its rating** (servo heating 1.00 × rated, was 1.10).
- The ripple walk before the take-off is gone from the mission. The old order is kept as `CEPH_MISSION=walkfly` (saved as `sim4_<case>_walkfly.npz`).
- The stop-and-go hand-over of the morning (land on all eight feet, pause 0.6 s, then run) is kept as `CEPH_FLOW=0` (saved as `sim4_<case>_xl2p_stopgo.npz`).

## Flight → run: a running landing (default, `FLOW`)
The robot never stands still between flying and running. Times are for the current build.
| t (s) | What happens |
|---|---|
| 10.8 | **Glide:** still hovering, the body starts to move forward along its heading; the speed rises to 0.07 m/s over 1.2 s (the position reference moves, with velocity and acceleration feed-forward). |
| 11.3 | Descent starts (one minimum-jerk curve, 0.80 → 0.32 m plate height). **Legs 0 + 4 start to reach down** on the reversed take-off unfurl (2.2 s); six claw-props fly. |
| 11.95 | **Legs 2 + 6 follow** (1.55 s): the reach is a wave, and all four feet arrive together. From here the four odd claw-props and the EDF carry the robot (about 21-25 N per prop). |
| 12.5 → 13.5 | Over the last 55 % of its reach each even leg blends onto a spot that is fixed on the floor, so the foot arrives **already sweeping backward at ground speed**. |
| 13.55 | **Touch-down** on four feet, moving; the descent ends as the feet arrive. The odd claw-props hand the weight to the feet over 0.45 s; the EDF goes from 80 % to its ceiling as they spin down (never both peaks on the bus). |
| 13.65 | The four odd arms fold down (1.55 s) while the even feet carry the body forward: this is the first, long stride. |
| 15.2 | Odd feet land; all eight feet are down for 0.12 s. |
| 15.3 | Legs 2 + 6 lift: **the robot is walking on six feet** (pairs 2+6 → 0+4 → 1+5 → 3+7 step in turn, 0.32 s swings), holding 0.07 m/s for 6.6 s. |
| 21.9 | **Sprint:** the two sets of four take over (trot); the speed rises to 0.18 m/s in 0.8 s, holds 1.5 s, comes down and the feet step home. Stopped at 26.1 s. |

Measured (ground speed along the heading, 0.1 s averages): glide 0.07-0.09 m/s, 0.05-0.06 for 0.2 s at the touch-down, first stride and six-feet-down leg 0.06-0.08 (steady), then 0.09 → 0.18 m/s in the sprint with no dip at either gait change. Sideways speed stays under 0.03 m/s.

| | Stop-and-go (2026-11-13 morning) | Flowing, first version (2026-11-13) | **Flowing, refined (2026-11-14, adopted)** |
|---|---|---|---|
| Lowest ground speed between the descent and the trot | 0.00 m/s (stands 0.6 s) | 0.033 m/s | **0.046 m/s** |
| Dip where the trot starts | stands | 0.05 m/s for 0.2 s | **none** |
| Hover → first trot step | 5.70 s | 4.00 s | **4.02 s** |
| Landing: worst servo | 1.00 × stall | 0.75 × stall | **0.75 × stall** |
| Landing: clutch slip / tilt | 5.0° / 4.2° | 0.3° / 1.6° | **0.2° / 1.6°** |
| Landing: claw-props at their ceiling | yes (1 prop) | no (24.9 of 28 N) | **no** (25.0 N) |
| Landing: joint speed beyond the torque-speed line | 69°/s, 3.8 % | none | **none** |
| Landing: rms servo load | 1.10 × rated | 1.51 × rated | **1.41 × rated** |
| Servo heating, 10 s rms (monitor) | 1.06 × rated for 3.4 s | 1.15 × rated for 8.5 s | **1.10 × rated for 5.9 s** (arm 7 j0) |

**The cost is heat.** During the reach four claw-props carry what eight carried, so the root servos of the four flying arms (j0, STS3250) hold twice the moment for about 2 s, and the run follows straight after. The trot alone heats the servos to 1.02-1.06 × rated, so the landing cannot bring this channel under 1.0 by itself. **Resolved by the gait, not the landing:** with a six-feet-down leg between the landing and the trot the 10 s heating figure is 1.00 (table rows above are the trot-only run).

Refinements of 2026-11-14:
- **The reach is a wave** (`CEPH_FLOWSTAG` 0.35 s): legs 0 + 4 lead by 0.3 s, legs 2 + 6 follow 0.65 s after them, all four arrive together. Six claw-props fly 0.65 s longer and the four-prop phase is 0.35 s shorter.
- **No floating at the touch** (`CEPH_FLOWTD` 0.05 s, `CEPH_FLOWXFER` 0.45 s): the descent used to end 0.15 s after the feet arrived and the weight moved over 0.6 s. For about 0.45 s the robot hung on its props with its feet lightly on the floor; the feet (planted ahead of the body) pitched it 0.8° nose-up and the tilted thrust braked it to 0.02 m/s. A second step took out most of the rest: **the attitude gains go from their flight to their ground values over the 0.3 s before the feet arrive** (`CEPH_FLOWSTIFF`), so the feet cannot pitch the body. Lowest ground speed in the hand-over 0.024 → 0.046 m/s.
- **Eight feet down for 0.12 s before the even set lifts** (`CEPH_FLOWSETTLE`): removes the dip where the trot starts.
- **Heading hold in the run** (`CEPH_RUNHEAD` 0.6): every stance leg turns its root yaw joint (j1) a little as it sweeps (up to 3.6°, for 1.5° of body turn per stride) and lets go in its swing, so each stride turns the body back toward the heading the run started with. Turn over the run 3.4° → 1.3°, no change in the loads. It holds the heading the robot landed with; it does not undo the turn the hit gave it in the air.

Also changed for this:
- **Flight position hold retuned** (`CEPH_KXY`, tilt per m and per m/s: 0.30 / 0.45 → 0.15 / 0.22). With the old gains the hits started a 4-5 cm whirl at 0.2 m/s (period 1.4 s) that never died out before the landing: the velocity loop was as fast as the attitude loop. It made the first running landing brake to 0.007 m/s at the touch. The whirl is gone; body tilt in the hits is now 1.8° / 2.6° (was 3.1° / 5.2°). This applies to every mission that uses `sim4.py`.
- EDF back to full only after touch-down (was 1 s before the reach): the EDF was 2 % over its voltage ceiling for 1.6 s with four props at 21-25 N on the same packs. Now 0.99.
- Tried: reach 2.2 s (heating 1.19), reach 1.6 s (heating 1.12 but 1.00 × stall and 47°/s beyond the torque-speed line at the touch), hand-over speed 0.09 m/s (run then starts at 1.00 × stall, 83°/s beyond the line). Adopted: reach 1.9 s, fold starts 0.1 s after touch-down, 0.07 m/s.
- Yaw is still free in flight: the side hit leaves the body turning about 35°/s, so the glide comes down on a curve and the run starts on whatever heading it has at the touch (190° from the start).

### Tried 2026-11-14, not adopted
- **Run stance radius (`CEPH_RUNTUCK`):** feet 5 cm closer in: worse (the knees bend more: j4 at stall, rms 1.77 × rated, 160°/s beyond the torque-speed line). Feet 4 cm further out: 0.86 × stall but rms 1.11 and the same heating. The stand radius stays.
- **Yaw hold by differential prop torque (`CEPH_YAW=1`):** adds the claw-props' drag torque (0.0173 N·m per N, spin pattern + − − + + − − + as in `tripod4.py`: the even four and the odd four are each balanced, so the four-prop reach makes no net yaw torque) and a heading hold that shifts up to 2 N between the + and the − props inside the null space of the lift / roll / pitch mixing. It works (heading +7° at the touch instead of 190°), but: the take-off swings 56° while only six props run, the radial hit slips the clutch 15° (11° without), and servo heating rises to 1.17 × rated for 10 s. Differential torque is too weak a yaw actuator for this robot; the mission should get its yaw from tentacle vectoring (`flight4.py`, j7 lean as in `tripod4.py`).
- **Six feet down as the whole run (`CEPH_RUNGAIT=cruise`):** works (0.07 m/s, rms 0.9 × rated) but is not a run; it became the first gait of the two-gait run below. Its first version stalled two legs at the first step because legs 2 + 6 were scheduled last after standing since the touch-down; they now lift first.

## The run: six feet down, then the trot as a sprint (default, `CEPH_RUNGAIT=both`)
- **Why two gaits:** on four feet each foot carries 20.5 N and the trot runs at 1.02-1.06 × the servos' rated torque (10 s rms); straight after the landing that is over the rating. On six feet each foot carries 13.7 N. So six feet is the pace the robot can keep, and the trot is a sprint.
- **Six feet down (cruise):** the four opposite leg pairs swing one after another (2+6 → 0+4 → 1+5 → 3+7), cycle 1.32 s, stance share 0.76, swing 0.32 s, lift 35 mm. Planned 0.06 m/s, measured 0.07. Worst servo 0.73 × stall, rms 0.92 × rated, nothing beyond the torque-speed line, clutch slip 0.1°. 5 cycles (6.6 s, `CEPH_RUNNC`).
- **Sprint (trot):** as before; 1.5 s at speed (`CEPH_RUNCRUISE`), 0.18 m/s, 0.92 × stall, rms 1.03.
- **The run is now a swing schedule** (`SW[i]`: lift and touch time of every swing of every leg), so gaits can follow each other; each swing lands the foot where it will be under its stand spot half way to its next lift.
- **Heating margin is thin:** 1.00 × rated (arm 0 j4, end of the sprint) with 5 cruise cycles and a 1.5 s sprint; 1.02 with 4 cycles, 1.05 with 3; 0.99 with the cruise at 0.05 m/s. The six-feet-down gait itself sits at about 0.9, so a long walk is within the rating but only just.
- Distance 0.92 m in the sprint leg's accounting (0.77 planned), +2.4 cm sideways, +1.3° turn.

## The trot (the sprint gait; the whole run with `CEPH_RUNGAIT=trot`)
- **Gait:** alternating tetrapod. Legs 0, 2, 4, 6 and legs 1, 3, 5, 7 swing in turn; four feet (a square) are always down, all eight for 3 % of the cycle at each change. Cycle 0.70 s, stance share 0.53, swing 0.33 s, foot lift 35 mm. Each swing lands the foot where it will be under its stand spot in mid-stance; speed ramps up and down on minimum-jerk curves (0.8 s each) with 3.0 s of cruise.
- **Why the EDF stays on:** on four feet without help each foot would carry 30 N and the root servos would sit at about 1.2 × stall. With the EDF at 37 N the four feet carry 82 N between them (the robot weighs 119 N in the current build).
- **It is a fast walk dynamically, not a ballistic run.** There is no flight phase: loaded joints may turn at 120°/s and swinging ones at 180°/s, far too slow to throw 12 kg off the floor and catch it. "Run" here means the fastest gait the servos can hold.
- **Speed:** planned 0.15 m/s, measured **0.18 m/s** at cruise, 0.73 m covered for 0.60 m planned. The robot goes about 20 % further than planned in every variant: the three-toe feet roll as the leg sweeps. The ripple walk does 0.031 m/s, so the run is **5.8 × the walk**.
- **Straightness:** +2.3 cm sideways and +1.3° of turn over the run with the heading hold (3.4° without).

## Build used
`CEPH_BUILD=current python3 sim4.py mid` → `sim4_mid_xl2p.npz/.json`: XL claw-props (28 N ceiling, +75 g per pod, 95.3 mm blades), 2 packs, STS3250 at j1, eyestalks and tip cameras: **12.11 kg**. `sim4.py` configures this the way `stress4.py` does (values from `power4.py` when it is in the workspace). Without `CEPH_BUILD` the model is the 6 in / 1 pack robot with an ideal supply, as before; the monitor shows that robot cannot fly this mission electrically (296 A from one pack, 18.7 V), which is the known thrust-under-sag blocker.
- **EDF ceiling:** in the current build `sim4.py` caps the EDF at 0.88 × 42.2 N = 37.1 N (`CEPH_EDFCAP`), which is what it gives at the loaded pack voltage; the claw-props make up the difference.

## Results (current build, mid, MuJoCo full robot, flowing hand-over)
| Phase | Worst servo (× stall) | rms (× rated) | Gear (/ limit) | Clutch slip | Tilt | Joint speed beyond the torque-speed line |
|---|---|---|---|---|---|---|
| Take-off | 1.00 (arm 0 j0) | 1.21 | 0.34 | 2.7° | 0.0° | 26°/s, 6.4 % of the time |
| Hover | 0.15 | 0.45 | 0.05 | 0.1° | 0.0° | none |
| Side hit | 1.00 (arm 2 j3) | 0.95 | 0.62 | 9.4° | 1.8° | 119°/s (the hit drives the joints) |
| Radial hit | 1.00 (arm 6 j0) | 1.36 | 0.60 | 11.0° | 2.6° | 81°/s (the hit) |
| **Glide + running landing** | **0.75 (arm 7 j0)** | **1.42** | 0.26 | 0.2° | 1.6° | none |
| **Six feet down** | **0.73 (arm 4 j4)** | **0.92** | 0.47 | 0.1° | 0.4° | none |
| **Sprint (trot)** | **0.92 (arm 0 j4)** | **1.03** | 0.43 | 0.1° | 0.3° | 19°/s, 0.5 % |
| Stop | 0.34 | 0.76 | 0.16 | 0.0° | 0.0° | none |

The torque-speed column: joint speed against the datasheet line at 12 V (speed available = no-load speed × (1 − load / stall); 270°/s STS3215, 451°/s STS3250). The sim's servos have a torque limit but no speed limit, so anything in that column is motion the real servo could not quite deliver.

**Clearances (`states4.py`, whole run):** arms 82 mm apart, 22 mm to the body, 105 mm above the floor; arms / pods / claw-props to the eyestalks 98 mm at rest, 115 mm tucked, 16 mm at the worst allowed gaze (all three minima are arm 4 at 13.0 s, in the reach).

**Overload monitor (`monitor4.py`, 2 packs; min pack 22.9 V), worst over the mission:**
| Channel | Worst / rating | Where |
|---|---|---|
| **Servo heating, 10 s rms / rated** | **1.00 (not over)** | arm 0 j4, end of the sprint (trot-only run: 1.10 for 5.9 s) |
| Servo torque / stall | 1.00 | take-off (arm 0 j0), hits |
| Claw-prop thrust / ceiling | 1.00 | take-off, 3.3 s |
| EDF thrust / its ceiling | 0.98 | take-off |
| Cell voltage under load | 0.86 | reach, 13.0 s |
| EDF controller / 130 A | 0.83 | 108 A |
| 12 V buck peak / 15 A | 0.84 | radial hit |
| Servo lead / rating | 0.80 | side hit |
| Claw-prop ESC / 45 A | 0.72 | take-off |
| Pack current per pack / 175 A | 0.59 | 104 A, in the reach |

- **Nothing is over its rating.** At the limit: servo heating (1.00), servo stall in the take-off and the hits, one claw-prop at its ceiling in the take-off.
- The per-phase monitor table of the stop-and-go run is in this doc's earlier version (run: 60 A per pack, EDF 108 A, bucks at a third of their rating; the run itself is unchanged).

## hand3 on arms 2 and 6 (`CEPH_HAND3=1`, saves `_h3`; 2026-11-14)
Model as in `hand3-flight-check.md`: 618 g per hand (drum v2; COM 45 mm out), 10 in disc 92 mm out, ceiling 21.3 N (the low estimate), heel at the XL fingertip's foot drop, mirror-image rotors. Robot **12.96 kg** with this build's 190 g pods on the other six arms.
- **What had to change for the hand arms:** they unfurl and fold 2.2 × slower (3.4 s; at 1.5 × their clutches still slipped 42° in the take-off and 24° in the landing), the pair 2 + 6 starts first in the take-off and leads the landing reach, and their winch stays tight (150 N) whenever they swing (each arm has its own winch; firm in hover so hits are still absorbed).
- **It then flies, lands running and trots:** hover 11.6 N per prop (hands at 54 % of their ceiling), hand-over lowest speed 0.036 m/s, trot 0.19 m/s, +1.6° turn, landing slip 0.3°. In the reach the four odd claw-props carry 25-28 N (one at its ceiling).
- **Over their rating:** servo heating **1.30 × rated for 20 s** (arm 6 j2: an STS3215 holding the hand up in the flight pose is over its rating the whole flight; run rms 1.38), a servo lead at 1.32 for 0.1 s in the take-off (arm 3 j4), the spigot coupler at 5.8 N·m (limit 5) in the radial hit on the hand. At the limit: servo stall in the landing (arm 2 j2), take-off gear load 0.97, joint speeds up to 216°/s beyond the torque-speed line in the take-off.
- **What it says about the design:** the hand arm needs stronger servos at j2 (and j4), or a more upright flight pose for the hand arms (the flight check keeps them upright), and a stiffer tip coupler. Until then the headline mission stays on the XL pods.
- Not modelled here: the local `monitor4.py` rates the hands as XL claw-props (the project's newer one has per-arm hand ratings), `states4.py` checks clearances with the XL disc (the hand's is 127 mm), and the video draws claw pods.

## Run variants tried (current build, stop-and-go hand-over)
| Planned → measured speed | Cycle / stance share | Worst servo | rms (× rated) | Beyond the torque-speed line | Verdict |
|---|---|---|---|---|---|
| 0.12 → 0.15 m/s | 0.70 s / 0.53 | 0.83 | 1.02 | never | clean, but barely cooler |
| **0.15 → 0.18 m/s** | 0.70 s / 0.53 | 0.92 | 1.04 | 18°/s, 0.7 % | **adopted** |
| 0.15 → 0.18 m/s | 0.80 s / 0.60 | 1.00 | 1.09 | 42°/s, 1.2 % | worse: shorter swings |
| 0.20 → 0.24 m/s | 0.70 s / 0.53 | 1.00 | 1.08 | 50°/s, 1.8 % | sprint: at stall in swings |
| 0.20 → 0.24 m/s | 0.80 s / 0.55 | 1.00 | 1.07 | 44°/s, 4.5 % | no |
| 0.25 → 0.31 m/s | 0.70 s / 0.53 | 1.00 | 1.27 | 95°/s, 21.8 % | not achievable: servos too slow |

- **Speed is limited by servo speed, heat by standing on four legs.** Going slower does not cool the servos (1.02 at 0.15 m/s): most of the load is holding 82 N on four feet. Going faster runs the swing joints into the torque-speed line.
- With the 6 in / 1 pack robot (10.54 kg) the same gait at 0.25 m/s planned reached 0.29-0.30 m/s at 0.90 × stall: a lighter robot runs faster.

## Open
1. **Servo heating has no margin** (1.00 × rated; six feet down alone about 0.9). Real margin needs less weight on the feet: one pack, or the Trivet rotor (58.6 N) instead of the EDF; or stronger / geared-down servos at j0 and j4.
2. Touch-down: 0.05-0.06 m/s for 0.2 s against 0.07-0.09 either side. Small; foot-load feed-forward would take it out.
3. No yaw control in flight: the glide curves and the run starts 190° from the take-off heading (then holds it within 1.3°). Port tentacle vectoring from `flight4.py` into the mission (differential prop torque was tried and is too weak, above).
4. The run and the running landing are a `sim4.py` timeline, not `body4.py` skills. **Not started. Plan for the port:**
   - `Run(v, heading, gait)` as a ground skill next to `Walk`: reuse the swing schedule idea (per-leg lift / touch events generated on the fly from the gait's cycle, stance share and lift order), each swing targeting the spot under the leg's home half way to its next lift, measured from where the foot actually stands (body4's touchdown latch). Gaits: `six` (2+6 → 0+4 → 1+5 → 3+7, 1.32 s, 0.76) and `trot` (evens / odds, 0.70 s, 0.53). The load governor picks the gait: trot only while the 10 s rms servo load is under about 0.9 × rated.
   - EDF assist inside body4's one thrust law: a ground collective for the EDF alone (37 N at the loaded pack voltage), claw-props off, winch tight.
   - Heading hold as in `sim4.py` (stance legs turn j1), with body4's heading reference.
   - `LandRunning(v)` as a variant of `Land`: glide reference from the flight skill, the even legs' reach blended onto floor-fixed spots, touch-down sensed by the feet's ToF and load (not timed), attitude gains stiffened on the ToF height, the odd arms folding into the first stride, then hand over to `Run` without a stand.
   - Checks to carry over: the overload monitor on every run, `states4.py` clearances, the hand-over speed trace (never below about 0.04 m/s).
5. The touch-down is timed and the floor height is known in the sim; a real one needs the tip cameras / foot load to tell the legs when the floor arrives.
6. Feet roll about 20 % further than planned; calibrate the planned stride or close the loop on body speed (tip cameras / IMU).
7. EDF close to the floor while running: ground effect, dust and intake clearance are not modelled.
8. Take-off still reaches 1.00 × stall with the XL pods (slip 2.7°).
9. **hand3 in the mission overloads the hand arms** (section above): stronger j2 / j4 servos or an upright hand-arm flight pose, a stiffer tip coupler; then re-run with the project's per-arm `monitor4.py` and a hand3 renderer.
11. `hop_core` copies and the other benches still run the old mission order, the old position-hold gains and no EDF cap.

## Commands
- `CEPH_BUILD=current python3 sim4.py mid` (~2 min) → `sim4_mid_xl2p.npz/.json` + `monitor_out/`. `CEPH_FLOW=0` for the stop-and-go hand-over.
- `CEPH_BUILD=current python3 states4.py sim4_mid_xl2p.npz`.
- `CEPH_BUILD=current CEPH_NPZ=sim4_mid_xl2p.npz python3 viz4.py still <t> | chunk <i> <n> | join <n>`.
- Hand-over knobs: `CEPH_FLOWV` (0.07 m/s), `CEPH_FLOWGAP` (0.1 s), `CEPH_LSW04` (reach, 1.9 s), `CEPH_FLOWSTAG` (0.35 s), `CEPH_FLOWTD` (0.05 s), `CEPH_FLOWXFER` (0.45 s), `CEPH_FLOWSETTLE` (0.12 s), `CEPH_KXY` (0.15,0.22). `CEPH_FLOWSTIFF` (0.3 s), `CEPH_RUNHEAD` (0.6). Options: `CEPH_HAND3=1` (`CEPH_HANDM`, `CEPH_HANDF`, `CEPH_HANDSLOW`, `CEPH_HANDWINCH`; saves `_h3`), `CEPH_YAW=1` (`CEPH_YAWK` kp,kd,max N), `CEPH_RUNGAIT=cruise` (saves `_cruise`), `CEPH_RUNTUCK` (m).
- Gaits: `CEPH_RUNGAIT=both|trot|cruise` (`_trot` / `_cruise` in the file names), `CEPH_RUNNC` (cruise cycles, 5), `CEPH_RUNVC` (0.06 m/s).
- Run knobs: `CEPH_RUNV`, `CEPH_RUNTC`, `CEPH_RUNDUTY`, `CEPH_RUNLIFT`, `CEPH_RUNACC`, `CEPH_RUNCRUISE`, `CEPH_RUNEDF`, `CEPH_EDFCAP`; `CEPH_TAG=<name>` tags the outputs.
- `monitor4.py` must be in the workspace (the project's `cephalo4.py` switches it on); the dashboard needs matplotlib.
