# Cephalo-0 propeller-mode controller: spec for the C++ port

Reference code: `controller.py` (plain floats, one call per tick, no allocation). Test vectors: `test_vectors.json` (made by `make_test_vectors.py`). The port must reproduce every case to the tolerance stored in the file. Port line by line. Do not reorder the steps.

Tick: 2 ms (500 Hz). All maths in `float` is enough; the vectors carry tolerances for a float32 port (speeds 0.02 rad/s, slider 2e-5 m, states 1e-4). Provenance of every constant: [sim] tuned in `tune_lin.py` and `sim.py` unless stated; plant numbers [calc] from `rigid.py`.

## 1. Interface

Inputs each tick:

| name | unit | rate | note |
|---|---|---|---|
| gyro (p, q, r) | rad/s | 500 Hz | body axes, bias not removed |
| flow (vx, vy) | m/s | 50 Hz, latched | yaw-aligned body frame, rotation-compensated by the sensor board |
| flow_valid | bool | 50 Hz | false when the flow board reports low quality or the belly is below 0.10 m [assumed] |
| rng | m | 30 Hz, latched | belly height from the time-of-flight sensor, corrected for tilt on the sensor board |
| rng_valid | bool | 30 Hz | |
| accel (ax, ay, az) | m/s^2 | 500 Hz | specific force, body axes. Used only for the floor calibration and the vertical acceleration term |
| cmd.pos (x, y) | m | host | position set-point from the take-off point (integrated flow) |
| cmd.z | m | host | belly height set-point |
| cmd.psi | rad | host | heading set-point |
| cmd.land | bool | host | request a landing |

Outputs each tick: `omA_cmd`, `omB_cmd` (rad/s, speed set-points for the two ESC speed loops), `dx_cmd`, `dy_cmd` (m, moving-mass slide set-points), and a diagnostic tuple. The ESC runs the speed loops (PI, kp 5.0 N m/(rad/s), ki 150 N m/rad, torque limits +3.6 and -3.0 N m [assumed], current loop 3 ms [assumed]). Braking is dissipative (phase short), not regenerative [assumed].

State struct: every field of `State` in `controller.py`. Initial values as in the class. Fields: `th[2] v[2] b[2] pos[2] iv[2] ith[2] d_cmd[2] z vz iz psi ir gyro_bias_r flow[2] rng flow_new rng_new mode t spool z_cmd t_mode sat_flag sc cut near v_init cal_n cal_g[3] cal_a[2]`.

## 2. Constants

```
G = 9.81            M_SLIDE = 0.44 kg      D_MAX = 0.030 m
OM_A0 = 165.63 rad/s   OM_B0 = 188.91 rad/s   OM_MAX = 215 rad/s   OM_MIN = 0
MIX = [[1.7785, -10.590], [2.0286, 17.8004]]     (only the second column, the yaw column, is used)
OBS_L = (11.3399, 18.2824, -22.5466)             KD = 0.109 1/s     OBS_Z_L = (6.0, 9.0)
CAL_T = 1.0 s   T_SPOOL = 7.0 s   SC_SPOOL = 0.88   LIFT_RATE = 0.02 1/s   LIFT_DETECT = 0.03 m
Z_RAMP = 0.25 m/s   LAND_RATE = 0.30 m/s   LAND_TARGET = -0.15 m   Z_MIN_CMD = 0.20 m
NEAR_ENTER = 0.12 m   NEAR_EXIT = 0.15 m   LAND_CUT_RANGE = 0.08 m   LAND_CUT_TIME = 0.15 s
```

Gains (`GAINS` in the code):

```
kp_pos 0.822 1/s     v_pos_max 0.4 m/s
kv 0.763 1/s         kiv 0.219 1/s^2     tilt_max 6 deg     iv_max 3 deg
kth 0.931 N m/rad    kith 0.198 N m/(rad s)    tilt_int_fast 1.2 N m/(rad s)    kq 0.153 N m s/rad    int_th_max 0.06 N m
kz 1.8 1/s   kvz 2.6 1/s   kiz 1.2 1/s^2   az_max 3.0 m/s^2   iz_max 0.3 G   vz_max 1.0 m/s
kpsi 2.0 1/s   r_max 1.0 rad/s   kr 0.12 N m s/rad   kir 0.25 N m/rad   nz_max 0.35 N m   int_r_max 0.1 N m
```

The MIX yaw column (-10.590 rad/s per N m for rotor A, +17.8004 for rotor B) is the inverse of the hover Jacobian of [thrust, body yaw torque] with respect to [OmA, OmB], from `design_gains.py` [calc]. Rotor B has the larger share because the body yaw reaction is tau_B - tau_A.

## 3. Order of work in one tick

Use `s` for the state. `clamp(x, lo, hi)` as in the code. `dt = 0.002`.

### Step 0: floor calibration (mode SPOOL, first CAL_T seconds)

Each tick add `p, q, r` to `cal_g`, `ax, ay` to `cal_a`, and 1 to `cal_n`. On the tick when `t_mode + dt >= CAL_T`:
`b[0] = cal_g[1]/n`, `b[1] = -cal_g[0]/n`, `gyro_bias_r = cal_g[2]/n`, `th[0] = -cal_a[0]/n/G`, `th[1] = -cal_a[1]/n/G`.
The motors are off during this second. The host must keep the vehicle still.

### Step 0b: near-floor flag

```
if rng_valid:  if rng < NEAR_ENTER: near = 1  elif rng > NEAR_EXIT: near = 0
flying = (mode == FLY or mode == LAND) and near == 0
```

### Step 1: observer, one per horizontal axis i = 0 (pitch, x) and i = 1 (roll, y)

Axis 0 uses `(theta, q, x)`. Axis 1 uses `(-phi, -p, y)`. Both obey `d(tilt)/dt = rate - bias` and `d(vel)/dt = G tilt - KD vel`. `rates = (q, -p)`.

```
if not flying: v_init = 1
for i in 0,1:
    e = 0
    if flow_valid and flying:
        if v_init: v[i] = flow[i]            # first valid sample after leaving the floor: start at the measurement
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

Note that when `v_init` is set the velocity is overwritten with the measurement before `v_dot` is formed, exactly as in the code.

Why this observer: tilt is not observable from the accelerometer in hover (the thrust follows the body). Tilt is observable from flow velocity plus gyro, because `d(vel)/dt = G tilt`. Poles -4.9, -6.1, -7.35 1/s [sim].

### Step 2: horizontal loops (outer to inner), per axis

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
d     = n_cmd/(M_SLIDE*G)                          # slide position that gives that gravity moment
d_sat = clamp(d, -D_MAX, D_MAX)
if d == d_sat or (d - d_sat)*eth < 0:             # anti-windup
    ki = tilt_int_fast if not flying else kith
    ith[i] = clamp(ith[i] + ki*eth*dt, -int_th_max, int_th_max)
else: sat_flag = 1
d_out[i] = d_sat
```

Sign: a positive slide displacement `dx` of the pack towards +x puts the gravity moment of the pack at `-m g dx` about y, which tilts the thrust back. The code and the plant in `sim.py` agree on the signs: the vectors fix them.

### Step 3: height and mode logic

Height observer (always runs):
```
e   = rng_valid ? (rng - z) : 0
az  = accel_z - G
z  += (vz + OBS_Z_L[0]*e)*dt
vz += (az + OBS_Z_L[1]*e)*dt
t_mode += dt
```
Modes:

* SPOOL (0): `sc = SC_SPOOL * clamp((t_mode - CAL_T)/T_SPOOL, 0, 1)`. At `t_mode >= CAL_T + T_SPOOL` go to LIFT with `sc = SC_SPOOL`, `t_mode = 0`. `a_cmd = 0`.
* LIFT (1): `sc += LIFT_RATE*dt`. If `rng_valid and rng > LIFT_DETECT`: go to FLY, `iz = clamp(G*(sc^2 - 1), +-iz_max)`, `z_cmd = rng`, `z = rng`, `vz = 0`.
* FLY (2) and LAND (3):
  ```
  if cmd.land and mode == FLY: mode = LAND; t_mode = 0
  tgt  = max(cmd.z, Z_MIN_CMD) if mode == FLY else LAND_TARGET
  rate = Z_RAMP if mode == FLY else LAND_RATE
  z_cmd += clamp(tgt - z_cmd, -rate*dt, rate*dt)
  ez = z_cmd - z
  vz_cmd = clamp(kz*ez, -vz_max, vz_max)
  iz = clamp(iz + kiz*(vz_cmd - vz)*dt, -iz_max, iz_max)
  a_cmd = clamp(kvz*(vz_cmd - vz) + iz, -az_max, az_max)
  sc = sqrt(max(0.25, 1 + a_cmd/G))
  if mode == LAND and rng_valid and rng < LAND_CUT_RANGE:
      cut = min(1, cut + dt/LAND_CUT_TIME);  sc *= (1 - cut)
      if cut >= 1: mode = LANDED; t_mode = 0
  ```
* LANDED (4): `sc = 0`.

### Step 4: yaw

```
psi += (r - gyro_bias_r)*dt
r_cmd = clamp(kpsi*(cmd.psi - psi), -r_max, r_max)
er    = r_cmd - (r - gyro_bias_r)
ir    = clamp(ir + kir*er*dt, -int_r_max, int_r_max)
n_z   = clamp(kr*er + ir, -nz_max, nz_max)
if mode == LANDED: n_z = 0; ir = 0
```

### Step 5: mixer

```
dA = MIX[0][1]*n_z ;  dB = MIX[1][1]*n_z
omA = clamp(OM_A0*sc + dA, OM_MIN, OM_MAX)
omB = clamp(OM_B0*sc + dB, OM_MIN, OM_MAX)
return omA, omB, d_out[0], d_out[1], diag
```
`sc` is the collective scale (1.0 is hover). Thrust goes as `sc^2`. The yaw differential is thrust-neutral to first order. The speed ratio OM_B0/OM_A0 = 1.1406 keeps the two rotor torques equal, so the body feels no yaw torque in hover.

## 4. Safety and host rules the port must add (not in the reference)

1. Do not leave SPOOL until the host reports that every exit hinge is at its up-stop and every lock is engaged [see the note, section on take-off]. A blade that is only partly deployed when the rotor spins slams into its stop with about 2 kN of pull.
2. Watchdog: if no gyro sample for 4 ms, or no ESC telemetry for 20 ms, command `sc = 0` and slide to zero.
3. Tilt trip: if `|th| > 0.5 rad` for 0.2 s, command `sc = 0` (the reference clamps `th` at 0.5 rad).
4. Slide limits are enforced in hardware as well (end stops), and the slide set-point rate limit is 0.25 m/s [assumed from the servo, see `flight_params.json`].
5. Do not command `land` below 0.2 m belly. Do not command heights below Z_MIN_CMD.
6. Mode LANDED lasts until the host re-arms. Rotors take about 1 s to stop with the dissipative brake.

## 5. How to use the test vectors

`test_vectors.json` has `constants`, `modes`, and `cases`. Each case has `init_state` (every field), `inputs_held_each_tick` (the same inputs for all ticks), `ticks`, `expected` (output at the last tick) and `expected_state`. The reference passes all cases to 1e-9. The port passes a case if outputs and state agree to the stored `tolerance`. The cases cover: nominal hover, tilt estimate, flow velocity, gyro rate, yaw kick, heading step, height errors, large-tilt recovery, slider saturation with anti-windup, spool ramp, floor calibration, lift detection, landing descent, landing cut, landed state, near-floor flow rejection, near-floor hysteresis, minimum height, and the velocity-estimate start.

## 6. Fidelity of the numbers

The gains come from a one-axis linear model (`tune_lin.py`, continuous time, flow delay as two lags) plus a Nelder-Mead search, then checked in the 500 Hz nonlinear sim (`sim.py`). The plant behind them is a blade-element model with a planning polar (profile drag raised so the shaft power matches the study's 630 W at 3.82 kg). If the real rotor damping (Mq about -5.1 1/s) is half of that, the attitude loop loses its damping margin: re-tune `kq` and `kth` from a bench step test before the first free flight.
