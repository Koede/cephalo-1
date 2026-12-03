# Flex flight: rotors at unequal heights, and what is left after a failure (2026-11-11)

Ask (Forest): render flight modes where the propellers are not at equal height ("hanging, two of the propellers really low"), a range of dynamic modes with varying rotor levels, and the redundancy: if something fails, how many modes are left to recover with.

Code: `claude/code/flex4.py` (poses, checks, hover LP, mode library, recovery, redundancy), `flexsim4.py` (full-robot MuJoCo flights), `flex_checks.py` (clearances over every frame), `flex_video.py` (video + mode gallery), `flex_plots.py` (charts).
Outputs: `cephalo1_flex_flight.mp4` (1920×1080, 105 s: mode tour, rotor failures, EDF failure), `cephalo1_flex_modes.png`, `cephalo1_flex_redundancy.png`, `cephalo1_flex_envelope.png`.
Robot: rev 4 + XL claw-props (7.5 in, 28xx) + 2 packs, 11.56 kg, as in `quad-mode-and-power.md`. Values marked (est.) are estimates; the XL claw-prop is still unbuilt.

## How to run
1. Restore `setup_env.sh`, `geom.py`, `render.py`, `cephalo4.py`, `power4.py`, `sim4.py`, `body4.py`, `states4.py`, `viz4.py` plus the five flex files; `poses4.json` from `poses4.py`. `pip install matplotlib` for the charts.
2. `python3 flex4.py envelope` (1 min), `python3 flex4.py modes` (writes `flex_track.npz`, `flex_modes.json`), `python3 flex4.py redundancy 1.0` (3 min on 2 cores, `flex_redundancy_100.json`).
3. `python3 flexsim4.py tour | fail | edf` (2.5 min / 1.2 min / 0.7 min) → `flexsim_<tag>.npz/.json`.
4. `python3 flex_checks.py flexsim_tour.npz flexsim_fail.npz flexsim_edf.npz`.
5. `python3 flex_video.py still <scene> <t>`, then `chunk <scene> <i> <n>` per core (1.2-1.5 s per frame per core at 1080p), then `join 8 4 2`; `python3 flex_video.py gallery`; `python3 flex_plots.py`.

Note: this session ran with flight-only local subsets of `sim4.py`, `body4.py` and `viz4.py` and with `poses4.json` typed in from the rev 4 doc (stand/flight poses rounded to 0.1°). The flex files only use the model builder, the Body flight methods and the meshes, so they run unchanged with the full project files.

## 1. How far apart in height can the rotors be?
`flex4.envelope()` scans the hub position of one arm with the thrust axis vertical, checking reach, arm-body and disc-arm/disc-body clearance, and the thrust the arm can carry statically (every servo ≤ 0.75 × stall).
- **Hub height range: −20 mm to +480 mm** relative to the plate underside, i.e. **500 mm** between the lowest and highest rotor.
- The low limit is geometric: the arm must go down and out, then curl 128 mm back up to point the claw-prop upward. Letting the axis lean 20° outward (6 % of that rotor's lift lost) reaches **−100 mm** (the "deep" pose), which gives 520-580 mm of spread.
- A stretched or low arm cannot carry full thrust: 28 N in the high poses, 18-22 N in the low ones. Each rotor therefore gets its own thrust ceiling from its arm's pose, and the mixer weights it accordingly.
- The modes use one **height track** (hub r, z): (390, −20) → (400, 100) → (380, 220) → (360, 353 = tulip) → (260, 460) mm, 49 poses on one IK branch (≤ 5° joint change per 10 mm).

## 2. Mode library (static, EDF at its 37.9 N ceiling)
| Mode | Rotor heights | Height span | Width | Hover thrust per rotor | Roll/pitch authority left | Tightest clearance |
|---|---|---|---|---|---|---|
| TULIP | all at 353 mm (rev 4 flight pose) | 0 | 0.91 m | 9.4 N | 22.0 N m | body 23 mm |
| CANDLE | all at 450 mm, r 300 | 0 | 0.79 m | 9.4 N | 20.5 | body 21, disc-disc 39 |
| CROWN | alternating 430 / 20 mm | 410 mm | 0.98 m | 7.3-11.6 N | 18.1 | body 15 |
| HANG + 2 LOW | six at 420 mm, arms 2 + 6 "deep" at −100 mm leaning out 20° | 520 mm | 0.91 m | 6.8-10.5 N | 19.5 | body 15, disc-arm 30 |
| DOUBLE HELIX | 430 / 290 / 150 / 10 mm twice around | 420 mm | 0.98 m | 7.5-11.8 N | 18.4 | body 15 |
| STAIRCASE | 0 → 420 mm in 60 mm steps | 420 mm | 0.98 m | 8.0-12.8 N | 17.7 | body 15 |
| WEDGE | rotor plane slanted 30°, body level | 420 mm | 0.98 m | 5.6-11.9 N | 16.9 | body 15 |
| LOPSIDED | three arms at 20 mm on one side | 400 mm | 0.98 m | 4.9-12.4 N | 16.2 | body 15, disc-disc 37 |
| NARROW | two overlapping tiers at 470 / 290 mm, r 210 | 180 mm | **0.61 m** | 9.3-9.5 N | 14.1 | body 20, disc-arm 44 |

- Required clearances: arms 10 mm, body 10 mm, spinning disc 15 mm to anything. All nine pass.
- NARROW lets discs overlap in plan view (7 % of each lower disc sits in an upper rotor's wake; modelled as a 30 % thrust loss on the overlapped area, est.). It is the only mode with a function beyond looks so far: the robot is 0.30 m slimmer.
- Two **dynamic modes** run on the height track: PRECESSING WEDGE (the slanted rotor plane swings once around the body) and TRAVELLING WAVE (a two-lobed height wave runs around the arms twice).

## 3. Flown in the full-robot sim (`flexsim4.py tour`, 62.6 s, hover at 1.0 m)
One continuous flight: TULIP → CANDLE → CROWN → HANG + 2 LOW → DOUBLE HELIX → STAIRCASE → WEDGE → TULIP → PRECESSING WEDGE → TRAVELLING WAVE → LOPSIDED → NARROW → through a 0.75 m gap between two posts → TULIP. Morphs take 1.8 s and run around the body as a wave (arms start 60 ms apart). Gains: the quad-mode trained set with a 30° lean limit.

| Segment | Position error mean / max | Altitude error | Tilt | Rotor thrust range | Worst servo |
|---|---|---|---|---|---|
| CANDLE | 0.7 / 1.4 cm | 1.4 cm | 0.8° | 8.3-11.5 N | 0.30 |
| CROWN | 0.7 / 1.5 | 1.6 | 0.8° | 4.8-17.0 | 0.36 |
| HANG + 2 LOW | 0.6 / 1.2 | 1.3 | 0.3° | 5.3-16.1 | 0.50 |
| DOUBLE HELIX | 0.6 / 1.0 | 1.3 | 0.3° | 5.2-16.1 | 0.34 |
| STAIRCASE | 0.4 / 0.8 | 1.3 | 0.6° | 5.2-15.9 | 0.47 |
| WEDGE | 0.8 / 1.4 | 1.3 | 0.8° | 7.3-15.8 | 0.38 |
| PRECESSING WEDGE | 1.0 / 1.7 | 1.7 | 1.4° | 6.3-15.1 | 0.43 |
| TRAVELLING WAVE | 0.8 / 1.4 | 1.2 | 0.2° | 6.5-14.0 | 0.48 |
| LOPSIDED | 0.5 / 0.8 | 1.3 | 0.6° | 6.7-13.9 | 0.38 |
| NARROW + gap pass (2.6 m in 8 s) | 0.9 / 2.1 | 3.0 | 0.8° | 6.7-13.4 | 0.44 |

- No rotor saturates, clutch slip ≤ 0.1°, yaw error ≤ 0.4°.
- **Clearances over every frame** (`flex_checks.py`): arms ≥ 78 mm apart, arm-body ≥ 15 mm, disc-arm ≥ 23 mm, disc-body ≥ 120 mm, disc-disc ≥ 19 mm (during the CANDLE → CROWN morph), gap posts ≥ 63 mm. The posts are drawn and checked, not a contact model.
- Battery: the 62.6 s tour used 28 % of 2 × 5000 mAh at 160-170 A. Endurance stays the limit, as in quad mode.

## 4. What the uneven modes needed (design findings)
1. **Altitude feed-forward for arm motion.** The altitude loop holds the plate height, and the arms are 69 % of the mass: swinging them from high to low moves the COM 13 cm relative to the plate. Without feed-forward the plate bounced 9-14 cm in fast morphs; with `M × (COM acceleration relative to the plate)` fed forward from the commanded joint angles it stays within 3 cm.
2. **Per-rotor thrust ceiling from the arm pose** at 0.75 × stall. At 0.85 the flight clutches (0.9 × stall on the firm line) slipped under failure loads and an arm folded.
3. **Lean limit in tight modes.** Tentacle steering leans thrust axes up to 30°; in NARROW that put a disc 13 mm into a neighbouring arm. CANDLE and NARROW lean at most 8° (disc-arm then ≥ 19 mm) and fly their gap pass slowly.
4. **CANDLE moved out** from r 280 to r 300 mm: at r 280 the discs touched once the arms breathed and leaned.
5. **Tilted base axes** ("deep" arms) are steered like the others: lean is added around each arm's own base axis.

## 5. Redundancy: which modes survive which failures
Static analysis (`flex4.py redundancy`), 2 packs at full charge. For a set of dead rotors a mode counts as **flyable** if it hovers with the busiest rotor at ≤ 85 % of its ceiling and ≥ 3 N m of roll/pitch moment left in every direction. Two cases per failure: arms stay where they are, or **re-pose** (dead arms tuck beside the dome with the claw folded; live arms swing sideways into the gap, up to 28° on the root yaw joint).

| Failure | Cases | Modes flyable as-is (min / mean of 9) | After re-posing (min / mean) |
|---|---|---|---|
| 1 rotor out | 8 | 9 / 9.0 | 9 / 9.0 |
| 2 out, not adjacent | 20 | 8 / 8.8 | 9 / 9.0 |
| 2 adjacent out | 8 | 2 / 3.2 | 9 / 9.0 |
| 3 out, none adjacent | 16 | 4 / 7.2 | 9 / 9.0 |
| 3 out, 2 adjacent | 32 | 0 / 1.6 | 7 / 8.0 |
| 3 adjacent out | 8 | **0 / 0** | 1 / 1.9 |
| 4 out, alternating (a quad + EDF) | 2 | 4 / 5.0 | 5 / 5.5 |
| 4 out, 2 adjacent | 36 | 0 / 0.3 | 0 / 2.1 (6 cases: nothing flyable) |
| 4 out, 3 or 4 adjacent | 32 | 0 | 0 |
| EDF out, 8 rotors | 1 | 9 | 9 |
| EDF out + 1 rotor | 8 | 5 / 6.0 | 9 / 9.0 |
| EDF out + 2 rotors, not adjacent | 20 | 0 / 2.0 | 2 / 4.0 |
| EDF out + 2 adjacent | 8 | 0 | 0 / 0.8 (4 cases: nothing flyable) |
| EDF out + 3 rotors | 56 | 0 | almost none (2 of 56 cases keep one mode) |

- **Any single failure (a rotor or the EDF) leaves all 9 modes. Any two rotor failures leave all 9 after re-posing. Any three leave at least one.**
- Of the 219 rotor-loss combinations tested with the EDF running (up to 5 rotors out), 75 keep a flyable mode as-is and **125 after re-posing**. Without the EDF: 21 and 35 of 163.
- The body's ability to move its arms is worth the most where it is needed most: 2 adjacent out goes from 3 to 9 modes, 3 adjacent out from none to about 2.
- Four alternating rotors out without the EDF cannot hover at all (4 × 28 N < 113 N weight).
- TULIP and CANDLE are the most failure-tolerant as-is; the low-armed modes lose margin first because their low arms carry less thrust.

## 6. Failures flown in the sim
The rotor's thrust is cut at once; the controller learns of it 0.15 s later (ESC rpm telemetry, est.), stops allocating to it, raises the EDF to 100 %, pulls the winch lines tight, and looks up the recovery pose. It keeps the current mode if that can still hover after re-posing, otherwise it takes the mode with the most authority left.

**`flexsim4.py fail` (hover at 2.5 m): rotors 3, 4, 5 fail one after another**
| Event | Response | Max tilt | Height lost | Notes |
|---|---|---|---|---|
| Rotor 3 out (TULIP) | re-posed, then CROWN flown on 7 rotors | 7.1° | 9 cm | worst servo 0.68 |
| Rotor 4 out (2 adjacent) | re-posed, then STAIRCASE flown on 6 rotors | 7.5° | 9 cm | worst servo 0.87; yaw error up to 6° |
| Rotor 5 out (3 adjacent) | re-posed TULIP (marginal: 85 % utilisation, 2.6 N m) | 10.9° | **1.15 m in 2.0 s**, then climbs back | a servo reaches stall momentarily |

**`flexsim4.py edf` (hover at 1.5 m)**: EDF fails in HANG + 2 LOW (18 cm lost, tilt 0.5°, rotors up to 25 N), WEDGE is flown on 8 rotors alone, then rotor 6 fails (re-posed; tilt 10.7°, 20 cm lost, one rotor at its 28 N ceiling, a servo at stall momentarily).

Clearances in both flights: arms ≥ 78 mm, body ≥ 15 mm, disc-arm ≥ 25 mm, disc-disc ≥ 24 mm.

Findings:
1. **The body4 mixer switches every rotor off when rotors are lost on one side.** Its "pure collective" direction gets negative entries, and the attitude-first logic then clamps the collective to zero. The first two-rotor-failure runs crashed that way (together with the clutch slip of finding 2 in section 4). `flexsim4.Flex.allocate_n` keeps the body4 mixer and falls back to bounded least squares (roll/pitch weighted 25×, yaw 4× against lift) whenever the answer misses the demand. This belongs in body4.
2. **Yaw after a rotor loss.** The spin pattern no longer pairs up, so the yaw row is dropped from the mixer, yaw goes entirely to tentacle lean, and a yaw integral (4 N m per rad s) trims the leftover reaction torque. Without this the heading drifted 15-21°.
3. **A third adjacent failure is survivable only with height to spare.** Nothing can hover in the first second, and the re-pose takes 1.3 s. From a 1.0 m hover the body sank below 0.3 m (counted as a crash); from 2.5 m it recovered. Rule: once two adjacent rotors are out, stay ≥ 1.5 m above the ground or land.
4. The table's "as-is" column assumes the mode's original pose. After a re-pose for one failure the neighbours have moved into the gap, so a further failure next to it is harder than the table says.

## Assumptions
- XL claw-prop thrust (26.5 N at 21.3 V, capped 28 N), pod mass, pack resistance, wake loss (30 % of the overlapped area), failure detection time and the 0.75 × stall arm limit are estimates.
- Hover LP is static: no rotor dynamics, no gusts. "Flyable" thresholds (85 %, 3 N m) are a judgement, checked only by the three flights above.
- A dead rotor is modelled as zero thrust with the claw folded; a jammed or windmilling prop, or a dead arm servo that cannot tuck, is not covered.
- Rotor-rotor interference other than plan-view overlap, and downwash on low arms, are not modelled.

## Next
- Move the least-squares fallback, the COM feed-forward and the yaw integral into `body4.py`, and add flex modes as body4 skills (they currently start in the air).
- "One more failure" pose: after two adjacent losses, pre-position in the pose with the most authority against a third (HANG + 2 LOW, CROWN and DOUBLE HELIX stay flyable with 3 adjacent out more often than TULIP).
- Dead arm servo cases (an arm that cannot tuck or cannot hold its axis up).
- A use for the low arms: carry or grab with the two "deep" arms while six rotors fly (between 8-rotor flight and quad mode).
- Low-charge redundancy map (`flex4.py redundancy 0.6`).
- Add the flex files and run steps to `environment-and-conventions.md` (not edited in this session because other sessions were writing project docs at the same time).
