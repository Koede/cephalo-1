# Cephalo-0 propeller-mode controller v3 (stage 6, rev 6 arms): spec for the C port

Reference code: `controller.py` in this folder (plain floats, one call per tick, no allocation). Test vectors: `test_vectors.json` (made by `make_test_vectors.py`, 40 cases and 7 stage-angle cases, 12 of them new in v3; each case stores its own tolerance, set from a float32 storage emulation, see section 5). The port must reproduce every case to the tolerance stored in the file. Port line by line. Do not reorder the steps. This replaces `cephalo0/flight/controller_spec.md` (v1).

Tick: 2 ms (500 Hz). Float32 is enough: base tolerances in the vectors are speeds 0.02 rad/s, CG shift 2e-6 m, servo angle 2e-4 rad, states 1e-4 (absolute); a case gets 10 times its measured float32 deviation when that is larger (one case, the fall-back calibration, needs 2.9e-5 m for the CG shift because float32 fires the 1 s timer one tick late). Provenance: constants from the assembled MuJoCo robot [sim, `identified.json`]; gains [sim] tuned on that plant (see section 6). The flight-study v1 gains were NOT kept: on the MuJoCo plant they gave a slow oscillation.

## 0a. What changed in v3 (stage 6, rev 6 arms, `controller.py` VERSION 3)

| item | v2 | v3 | why |
|---|---|---|---|
| hover speeds A / B | 170.18 / 196.63 rad/s | **182.648 / 214.191 rad/s** (1744.2 / 2045.4 rpm) | rev 6 blade incidence is 16.0 deg (CAD frames), not the 18 deg of the flight study. 7 to 9 % more speed [sim, `identified.json`] |
| OM_MAX | 215 rad/s | **245 rad/s** | 215 is below the hover speed of rotor B plus the headroom the height loop needs |
| mixer | (1.6490, -10.3745), (1.9053, 17.4483) | **(1.7693, -11.0334), (2.0749, 18.7356)** | new Jacobian at the rev 6 hover speeds |
| gyroscopic cross-feed | none | **KGYRO = 1.0**: `n_cmd[0] += KGYRO*hz*(q - b1)`, `n_cmd[1] -= KGYRO*hz*(p - b0)` with `hz = I_A_MAST*om_prev[0] - I_B_MAST*om_prev[1]` (the speeds commanded in the previous tick, KGYRO_CMD = 1, default; KGYRO_CMD = 0 uses `hz = HZ0*sc_prev` with HZ0 = -0.1163 N m s) | the two rotors do not cancel in spin momentum: Hz = I_A w_A - I_B w_B = -0.116 N m s at hover (v2 plant -0.03). It couples pitch and roll at Hz/I = 2.3 rad/s. Without the cross-feed the cup take-off tumbled (tilt 177 deg); with KGYRO = -1 it also crashes, with +1 it flies [sim] |
| cross-feed source | HZ0 x sc_prev | **KGYRO_CMD = 1 (default)**, state `om_prev[2]` | HZ0 x sc assumes the nominal speed ratio, but the yaw loop changes the ratio and Hz is a small difference of two large momenta (I_A w_A = 5.07, I_B w_B = 5.19 N m s): a yaw torque of 0.2 N m changes Hz by about -0.15, more than the nominal value. Measured in the closed loop [sim, A4, A5]: cup take-off tilt at lift-off 7.1 deg with `HZ0 x sc`, 1.9 deg with the commanded speeds; take-off hold rms 0.32 / 0.30 m against 0.08 / 0.11 m; with cd0 +20 % or lift slope -20 % the `HZ0 x sc` variant tumbles (tilt 89 and 180 deg), the commanded-speed variant flies |
| attitude integrator gain kith | 0.25 | **0.5** | campaign set `prop` against `ref` (both `KGYRO_CMD = 0`): 2 mm CG step excursion 1.35 m against 2.24 m, take-off hold rms 0.32 / 0.30 m against 0.79 / 0.52 m, draught 1 m/s excursion 0.30 m against 0.72 m [sim]. With `KGYRO_CMD = 1` the order changes: 0.35 / 0.14 has the best tally (10 of 11 against 9 of 11); see the paragraph below |
| velocity integrator gain kiv | 0.1 | **0.2** | same |
| attitude integrator limit int_th_max | 0.06 N m | **0.23 N m** (= CG_MAX x M_TOTAL x G) | 0.06 N m is the torque of 1.2 mm of CG. The anti-windup on the CG limit already protects the integrator, so the extra clamp only hides authority.  Effect alone (set `clamp`): none on take-off, hold, tap, yaw, draught; CG 2 mm and 3 mm slightly worse. Kept as the physically consistent value, NOT because it helped [sim] |
| CG-trim estimator | none | **TRIM_RATE (default 0 = off), TRIM_MAX 3 mm**, state `trim[2]` added to the CG command; same code as `firmware/src/cx_ctrl.c` | learns the static CG error in flight and keeps it for the next flight. With the learned trim preloaded (second flight) the CG step excursion (xy max) falls from 0.74 to 0.35 m at 1 mm and from 1.35 to 0.45 m at 2 mm (trim = what the estimator learned in 16 s of the first flight), and the 3 mm case, which crashes without it, flies with the exact trim (1.08 m, tilt 7.3 deg; upper bound) [sim, one seed] |
| state | | new fields `trim[2]`, `sc_prev` (the collective of the previous tick) | |

The gains are not an optimum and NOT settled. Candidate sets were run through the campaign (take-off, hold, tap, yaw, draught 1 m/s, CG 1/2/3 mm, landing). With `KGYRO_CMD = 0`: `ref` (kith 0.25, kiv 0.1, v2 gains with the new constants), `prop` (0.5, 0.2) and `hi` (1.0, 0.4: unstable, tilt 180 deg in the hold); `mid` (0.35, 0.14) was stopped after the tap test failed it. With the delivered cross-feed (`KGYRO_CMD = 1`), one seed each: 0.25 / 0.1 (set `refcmd`): 9 of 11 written checks (fails: cup take-off drift, take-off hold 0.18 m); 0.35 / 0.14 (set `midcmd`): **10 of 11** (fails: cup take-off drift; CG 3 mm passes as written by 1.8 deg of margin); 0.5 / 0.2 (set `cmdnom`): 9 of 11 (fails: CG 3 mm tumble, cup take-off drift). The delivered controller keeps 0.5 / 0.2 because the other results of the note (seeds, S7, policies, sensor sweeps, aero cases) were run with it; by the written tally 0.35 / 0.14 is slightly better, so `kith` and `kiv` are tuning parameters in `flight_params.json` and not a proven choice. See `cephalo0-physics.md` section A5.1.

## 0. What changed against v1 (v2 text, kept) (`cephalo0/flight/controller.py`)

| item | v1 | v2 | why |
|---|---|---|---|
| mass | 4.75 kg | 5.26 kg (body2 margin) | body2 mass budget |
| transverse inertia | 0.0573 kg m2 | 0.0507 kg m2 [identified] | assembled robot |
| hover speeds A / B | 165.63 / 188.91 rad/s | 170.18 / 196.63 rad/s | real mass |
| mixer yaw column | -10.59, +17.80 | -10.37, +17.45 | new Jacobian |
| steering output | slider position (m), one 0.44 kg slider per axis | **centre of gravity shift (m)** in body axes, plus `stage_angles()` | the real stage is two 45 / 135 deg slides, slide = 40 mm sin(angle), 0.1322 / 0.1151 mm of CG per mm of slide |
| calibration | in SPOOL, rotors already turning | **`calibrate()` once at power-on in ball mode**, in-line average only as a fall-back | at 200 rpm the body yaws at up to 0.9 rad/s while the speed loops settle: the in-line bias was 0.089 rad/s and the heading drifted 4.7 deg/s |
| spool start | from rest | from SC_START = 0.12 (200 rpm, where the deployment leaves the rotors) | |
| attitude gains kth / kq / kith | 0.931 / 0.153 / 0.198 | 0.8 / 0.12 / 0.25 | with kq 0.25 the plant sat in a 1.6 Hz limit cycle that used 70 % of the stage stroke (rate feedback times the servo lag); with kq 0.06 a 10 deg, 4 s period tilt oscillation; 0.8 / 0.12 is quiet (tilt 0.36 deg rms, stage 30 %). Found by a gain sweep on the plant, not a design |
| velocity and position gains | 0.763 / 0.219 / 0.822 | 0.4 / 0.1 / 0.4 | same |
| heading error | not wrapped | **wrapped to [-pi, pi)** | S7 F3: after a torque loss the body spun two turns and the unwrapped error took 7 s to unwind at the 1 rad/s limit |
| yaw gains kpsi / kr / kir | 2.0 / 0.12 / 0.25 | 1.0 / 0.05 / 0.10 | the speed-loop reaction torque raises the yaw loop gain about 10 times at high frequency: v1 yaw gains gave a 13.6 Hz limit cycle of +-1 N m on the rotor torques |
| ESC speed loop (not part of this file) | kp 5.0, ki 150 | **kp 1.0 N m/(rad/s), ki 25 N m/rad** | v1 loop is unstable on the free body (the body yaw inertia couples the two rotors) |

## 1. Interface

Inputs each tick:

| name | unit | rate | note |
|---|---|---|---|
| gyro (p, q, r) | rad/s | 500 Hz | body axes, bias not removed. Noise 0.004 rad/s per sample, bias up to 0.01 rad/s [assumed, flight/sim.py] |
| flow (vx, vy) | m/s | 50 Hz, latched | yaw-aligned body frame, 40 ms delay |
| flow_valid | bool | 50 Hz | false below 0.10 m belly [assumed] |
| rng | m | 30 Hz, latched | belly height, tilt-corrected, 30 ms delay |
| rng_valid | bool | 30 Hz | |
| accel (ax, ay, az) | m/s^2 | 500 Hz | specific force. Used for the power-on calibration and the vertical acceleration |
| cmd.pos (x, y) | m | host | from the point where the flow integration started (the near-floor band is left) |
| cmd.z | m | host | belly height |
| cmd.psi | rad | host | heading (from the gyro, no compass: it drifts by the residual gyro bias: 1.8e-4 rad/s (noise of the 1 s mean, 0.004 rad/s per sample / sqrt(500)) plus the random walk, 1 to 2 deg per minute in total [calc, plant noise values assumed]) |
| cmd.land | bool | host | |

Outputs each tick: `omA_cmd`, `omB_cmd` (rad/s speed set-points for the ESC speed loops), `cg_x_cmd`, `cg_y_cmd` (m, CG shift in body axes) and a diagnostic tuple. `stage_angles(cg_x, cg_y)` turns the CG shift into the two stage servo angles (rad); the servo goal is that angle in degrees at 270 deg/s.

Power-on call (new): `calibrate(s, gyro_mean, accel_mean)` with the mean of about 1 s of IMU samples at rest in ball mode before the deployment (rotors stopped, ball on its floor, nobody touching it). It sets the three gyro biases and the start tilt and sets `cal_done`. The in-line average in SPOOL runs only if `cal_done` is 0.

State struct: every field of `State` in `controller.py` (`cal_done` is new). Initial values as in the class.

## 2. Constants

```
G = 9.81            M_TOTAL = 5.26 kg      CG_MAX = 0.0045 m
OM_A0 = 182.648 rad/s  OM_B0 = 214.191 rad/s  OM_MAX = 245 rad/s   OM_MIN = 0      (v3; v2: 170.18, 196.63, 215)
HZ0 = -0.1163 N m s (only for KGYRO_CMD = 0)   KGYRO = 1.0   KGYRO_CMD = 1   I_A_MAST = 0.027752   I_B_MAST = 0.024210 kg m2
TRIM_RATE = 0 1/s (off)   TRIM_MAX = 0.003 m      (new in v3)
SLIDE_ARM = 0.040 m    KCG_X = 0.13217   KCG_Y = 0.11515   SERVO_MAX = 0.86552 rad
MIX yaw column = (-11.0334, +18.7356) rad/s per N m  (rows of MIX in the code: (1.7693, -11.0334), (2.0749, 18.7356))  (v2: (1.6490, -10.3745), (1.9053, 17.4483))
OBS_L = (11.3399, 18.2824, -22.5466)   KD = 0.109 1/s   OBS_Z_L = (6.0, 9.0)
CAL_T = 1.0 s   T_SPOOL = 7.0 s   SC_SPOOL = 0.88   SC_START = 0.12   LIFT_RATE = 0.02 1/s   LIFT_DETECT = 0.03 m
Z_RAMP = 0.25 m/s   LAND_RATE = 0.30 m/s   LAND_TARGET = -0.15 m   Z_MIN_CMD = 0.20 m
NEAR_ENTER = 0.12 m   NEAR_EXIT = 0.15 m   LAND_CUT_RANGE = 0.08 m   LAND_CUT_TIME = 0.15 s
```

Gains (`GAINS` in the code):

```
kp_pos 0.4 1/s       v_pos_max 0.4 m/s
kv 0.4 1/s           kiv 0.2 1/s^2      tilt_max 6 deg    iv_max 3 deg
kth 0.8 N m/rad     kith 0.5 N m/(rad s)    tilt_int_fast 1.06 N m/(rad s)    kq 0.12 N m s/rad    int_th_max 0.23 N m
kz 1.8 1/s   kvz 2.6 1/s   kiz 1.2 1/s^2   az_max 3.0 m/s^2   iz_max 0.3 G   vz_max 1.0 m/s
kpsi 1.0 1/s   r_max 1.0 rad/s   kr 0.05 N m s/rad   kir 0.10 N m/rad   nz_max 0.50 N m   int_r_max 0.14 N m
```

## 3. Order of work in one tick

Use `s` for the state, `clamp(x, lo, hi)` as in the code, `dt = 0.002`.

### Step 0: fall-back calibration (only if `cal_done == 0`, mode SPOOL, first CAL_T seconds)

As v1: average gyro and accel for 1 s; on the last tick `b[0] = cal_g[1]/n`, `b[1] = -cal_g[0]/n`, `gyro_bias_r = cal_g[2]/n`, `th[0] = -cal_a[0]/n/G`, `th[1] = -cal_a[1]/n/G`. Do not rely on it (see section 0).

### Step 0b: near-floor flag

```
if rng_valid:  if rng < NEAR_ENTER: near = 1  elif rng > NEAR_EXIT: near = 0
flying = (mode == FLY or mode == LAND) and near == 0
```

### Step 1: observer, one per horizontal axis i = 0 (pitch, x) and i = 1 (roll, y) (unchanged from v1)

Axis 0 uses `(theta, q, x)`. Axis 1 uses `(-phi, -p, y)`. `rates = (q, -p)`.

```
if not flying: v_init = 1
for i in 0,1:
    e = 0
    if flow_valid and flying:
        if v_init: v[i] = flow[i]
        else:      e = flow[i] - v[i]
    th_dot = rates[i] - b[i] + OBS_L[0]*e          # all three derivatives use the values from before this tick
    v_dot  = G*th[i] - KD*v[i] + OBS_L[1]*e
    b_dot  = OBS_L[2]*e
    th[i] += th_dot*dt;  v[i] += v_dot*dt;  b[i] += b_dot*dt
    th[i] = clamp(th[i], -0.5, 0.5)
    if not flying: v[i] = 0; pos[i] = 0
    else:          pos[i] += v[i]*dt
if flying and flow_valid: v_init = 0
```

### Step 2: horizontal loops

```
if flying:
    v_cmd = clamp(kp_pos*(cmd.pos[i] - pos[i]), -v_pos_max, v_pos_max)
    ev    = v_cmd - v[i]
    iv[i] = clamp(iv[i] + kiv*ev*dt/G, -iv_max, iv_max)
    th_cmd = clamp(kv*ev/G + iv[i], -tilt_max, tilt_max)
else:
    th_cmd = 0; iv[i] = 0
eth   = th_cmd - th[i]
n_cmd = kth*eth + ith[i] - kq*rates[i]            # N m about the CG
if KGYRO != 0:                                      # v3: cancel the rotor spin momentum cross-coupling; hz = HZ0*sc_prev, sc_prev = the collective of the previous tick
    hz = (I_A_MAST*om_prev[0] - I_B_MAST*om_prev[1]) if KGYRO_CMD else HZ0*sc_prev       # om_prev = speed commands of the previous tick (default branch)
    n_cmd += KGYRO*( hz*(rates[1]-b[1]) if i == 0 else -hz*(rates[0]-b[0]) )
d     = n_cmd/(M_TOTAL*G) + trim[i]               # CG shift (m) that gives that gravity moment (the thrust line is fixed to the body); v3: + learned static trim
d_sat = clamp(d, -CG_MAX, CG_MAX)
if d == d_sat or (d - d_sat)*eth < 0:             # anti-windup
    ki = tilt_int_fast if not flying else kith
    ith[i] = clamp(ith[i] + ki*eth*dt, -int_th_max, int_th_max)
else: sat_flag = 1
if mode == LANDED: d_sat = 0; ith[i] = 0
elif TRIM_RATE > 0 and mode == FLY and flying and d == d_sat:    # v3 CG-trim estimator: move the content of ith into trim (the command d does not change in this step)
    mv = TRIM_RATE*dt*ith[i]/(M_TOTAL*G); nt = clamp(trim[i] + mv, -TRIM_MAX, TRIM_MAX)
    ith[i] -= (nt - trim[i])*(M_TOTAL*G); trim[i] = nt
d_out[i] = d_sat
```

The CG limit 4.5 mm is 90 % of what the stage reaches in a pure x or y move. The authority is small: 4.5 mm of CG at 51.6 N is 0.23 N m. That is what limits the take-off from a bare floor (section 6).

### Step 3: height and mode logic (unchanged from v1 except SPOOL starts at SC_START)

Height observer: as v1. Modes:

* SPOOL (0): `sc = SC_START + (SC_SPOOL - SC_START) * clamp((t_mode - CAL_T)/T_SPOOL, 0, 1)`. At `t_mode >= CAL_T + T_SPOOL` go to LIFT with `sc = SC_SPOOL`, `t_mode = 0`. `a_cmd = 0`.
* LIFT (1), FLY (2), LAND (3), LANDED (4): as v1 (`sc += LIFT_RATE*dt`; lift detect at `rng > LIFT_DETECT`; `iz = clamp(G*(sc^2 - 1))`; height loop `kz, kvz, kiz`; `sc = sqrt(max(0.25, 1 + a_cmd/G))`; landing cut; `sc = 0` when LANDED).

### Step 4: yaw (gains changed)

```
psi += (r - gyro_bias_r)*dt
e_psi = cmd.psi - psi
e_psi -= 2*pi*floor((e_psi + pi)/(2*pi))           # wrap to [-pi, pi)
r_cmd = clamp(kpsi*e_psi, -r_max, r_max)
er    = r_cmd - (r - gyro_bias_r)
ir    = clamp(ir + kir*er*dt, -int_r_max, int_r_max)
n_z   = clamp(kr*er + ir, -nz_max, nz_max)
if mode == LANDED: n_z = 0; ir = 0
```

### Step 5: mixer (unchanged; at the end of the tick, before the mixer, `sc_prev = sc`; after the two speed clamps `om_prev = [omA, omB]`)

```
dA = MIX[0][1]*n_z ;  dB = MIX[1][1]*n_z
omA = clamp(OM_A0*sc + dA, OM_MIN, OM_MAX)
omB = clamp(OM_B0*sc + dB, OM_MIN, OM_MAX)
return omA, omB, d_out[0], d_out[1], diag
```

### Step 6: stage angles (new function, not part of the tick)

```
r2 = 1.41421356
sx = ( cg_x + cg_y)/(r2*KCG_X);   sy = (-cg_x + cg_y)/(r2*KCG_Y)          # slide of stage X and Y, m
ax = asin(clamp(sx/SLIDE_ARM, -0.7, 0.7));  ay = asin(clamp(sy/SLIDE_ARM, -0.7, 0.7))
return clamp(ax, -SERVO_MAX, SERVO_MAX), clamp(ay, -SERVO_MAX, SERVO_MAX)
```

The stage slides are at 45 and 135 deg in the body frame. The two stages are driven by STS3215 servos (2.94 N m stall); at 40 mm lever arm they move the slide at up to 270 deg/s x 40 mm (0.19 m/s). The CG authority is the same in every direction only on the diagonals.

## 4. Safety and host rules the port must add (not in the reference)

1. Do not leave SPOOL until the host reports every exit hinge at its up-stop, every lock bolt in its jaw (lock-sense switches) and the park pins pulled. Test F2 in S7: an unlatched A bolt is invisible in the flight loads at speed; only the sense switch shows it.
2. Watchdog: no gyro sample for 4 ms, or no ESC telemetry for 20 ms: `sc = 0`, stage to zero. The ESC itself zeroes the torque after 20 ms without a CMD frame.
3. Tilt trip: `|th| > 0.5 rad` for 0.2 s: `sc = 0`.
4. Rotor speed monitor: rotor speed more than 10 % below its command for 0.2 s means an ESC fault (S7 F3). In the plant (rev 6, controller left running, 10 runs, ESC A or B, 5 seeds each) the torque loss is seen 0.09 to 0.10 s after it starts (speed below 0.9 of the command, without the 0.2 s dwell), the vehicle reaches the floor within 1 s, the tilt peaks at 22 to 152 deg and the body wanders 4.7 to 43 m: S7 F3 is FAIL in all 10 runs. A fault policy has to act within about 0.3 s. The policy that survives is rule 8.
5. Do not command `land` below 0.2 m belly. Do not command below Z_MIN_CMD.
6. Take-off only from a launch cup. On a bare floor the controller cannot hold the ball (S5: it rolls 5 to 15 m before lift-off). Land on a flat floor: that passed (0.16 m/s, slide 0.02 m). A landing bowl made it worse when the hover point was 0.19 m off its centre (the ball rolls, a blade strikes at 111 N) and only works within about 0.05 m of the centre.
7. ESC torque limit: command 3.6 N m (3.9 N m is the ESC peak). At the rev 6 hover speeds rotor A needs 2.74 N m (76 % of the limit) and has 14.6 % of speed margin (1998 rpm at the limit, 31 % thrust margin). A heavier pack of +0.25 kg takes it to 80 %. There is no margin for a gust plus an aero model error: the worst-case combination of the sensitivity study (cd0 +20 %, incidence -3 deg, lift slope -20 %) needs 103 % of the limit (section A7 of `cephalo0-physics.md`).
8. ESC loss at hover (v3, section A6.3 of `cephalo0-physics.md`): when the speed monitor of rule 4 trips, command mode 0 (coast) to BOTH ESCs at once and stop the controller commanding speeds (policy a, cut both). In the plant this survived in 10 of 10 runs (ESC A or B dead, 5 seeds each): body spin 5 to 8 rad/s, impact 0.5 to 2.8 m/s, pin load 0.5 to 0.8 kN. Braking the healthy rotor (b) survived 6 of 10, a fixed torque on it (c1, c2) 1 of 2 runs, and leaving the controller running (d) 1 of 10; those policies spin the body to 110 to 210 rad/s. Rule 4's 0.2 s dwell delays the policy: with the policy 0.2 s after the detection policy a still survived in 10 of 10 runs, with the body spin at 24 rad/s instead of 5 to 8 rad/s (A6.3). The ESC command set has no torque mode, so the spin cancelling policy e is not available.
9. Time: the port should count the calibration and mode timers in an integer tick counter. In float32 the sum of 0.002 s steps fires the 1 s calibration one tick late.

## 5. How to use the test vectors

`test_vectors.json` has `constants`, `modes`, `cases` and `stage_angles_cases`. Each case has an optional `pre_call` (the power-on calibration), `init_state`, `inputs_held_each_tick`, `ticks`, `expected` and `expected_state`. The reference passes all cases to 1e-9 (`python3 make_test_vectors.py` runs the check). The port passes a case if outputs and state agree to the stored `tolerance`.

## 6. Where the numbers came from, and what is not proven

* Plant: the MuJoCo robot at 5.26 kg with blade-element aero (`aero_mj.py`) and the plan polar. Hover speeds 1625 / 1878 rpm there; body2 mass loop 1658 / 1900 rpm (2 % apart).
* Gains: hand-tuned on that plant in closed loop (`s4_hover.py takeoff`), not from a linear design. They are a working set, not an optimum. The v1 values scaled by the inertia ratio oscillated slowly (period 12 s, 0.3 m). Attitude gain sweep, 14 s hold from one hover state (tilt rms deg / stage max): kth 1.4 kq 0.25 1.85 / 77 %; 1.0 / 0.25 1.32 / 64 %; 1.4 / 0.12 1.14 / 60 %; 0.8 / 0.12 0.42 / 30 %; 0.8 / 0.06 0.34 / 25 % (but 10 deg oscillation in a full take-off); 0.6 / 0.08 0.45 / 23 %; 2.0 / 0.4 2.36 / 87 %. Full take-off candidates: 0.8 / 0.12 quiet (0.36 deg rms), 1.0 / 0.15 quiet (0.97 deg), 0.8 / 0.06 oscillates. The set is not at an optimum and its margin to the plant parameters (rotor damping, stage lag) was not measured.
* CG error: a step of 1 mm (x 0.8, y -0.6) throws the position out by 1.1 m, 2 mm by 2.2 m, 3 mm by 3.7 m, and 4 mm runs away (15.6 m at 16 s, tilt 12 deg). The flight study had 0.07 / 0.15 m rms at 2 mm. Raising kith to 0.5 and kiv to 0.2 about halves the 2 mm result (rms 0.59 / 0.36 m, max 0.94 m) with the clean hold unchanged (0.033 / 0.024 m), but that set was not run through the take-off, tap, draught and landing cases, so it is not the reference. See `../out/S4_cg_gain_sweep.json`.
* Not proven: the flow sensor behaviour at 1 m over a real floor, the 3 % flow scale error [assumed] and its effect on position (the integrated position drifts), real rotor damping (a half of the plant value would remove the attitude damping margin: do a bench step test first), the real stage friction and backlash.
* Heading is open loop on the gyro. After a 1 s calibration the residual bias is 1.8e-4 rad/s (the noise of the 1 s mean: 0.004 rad/s per sample over 500 samples [calc]) and the bias random walk of the plant is 7e-4 rad/s after 60 s [assumed, 2e-6 rad/s per 2 kHz sample]: below 1 to 2 deg per minute [calc]. Measured in S4 hold: 0.013 deg in 12 s [sim, one run]. The real gyro bias stability and temperature drift are not proven (needs a bench log).
