"""Cephalo-0 propeller-mode flight controller, VERSION 3 (stage 6: rev 6 blade incidence, integral gains from the campaign, optional CG-trim estimator).  Version 2 text follows.
Cephalo-0 propeller-mode flight controller, VERSION 2 (retuned for body2 / the MuJoCo plant).  Reference implementation for the C++ port.  Plain floats and lists only (no numpy),
fixed-size state, no allocation, no recursion, one call per control tick.  Written to be ported line by line: see controller_spec.md.
Changes against flight/controller.py (v1), all from flight2/identified.json (the assembled MuJoCo robot at 5.26 kg, deployed pose, aero plan polar):
  * constants: mass 5.26 kg (v1 4.75), transverse inertia 0.0507 kg m2 (v1 0.0573), hover speeds 170.18 / 196.63 rad/s (v1 165.63 / 188.91), mixer = inverse of the new Jacobian.
  * the steering output is now a CENTRE OF GRAVITY SHIFT command (m, body axes) and stage_angles() turns it into the two stage servo angles with the real stage geometry
    (slides at 45 and 135 deg, slide = 40 mm sin(servo angle), CG shift 0.1322 and 0.1151 mm per mm of slide).  v1 assumed one 0.44 kg slider per body axis.
  * attitude gains scaled by the inertia ratio (same bandwidth), yaw gains scaled by the body yaw inertia ratio.
  * the spool ramp starts from the 200 rpm that the deployment leaves (SC_START), not from rest.

Loops and rates (tick = 2 ms, 500 Hz; sensors arrive at their own rates and are latched):
  gyro 500 Hz, flow 50 Hz, range 30 Hz, rotor speed telemetry 500 Hz.
  1. observer per horizontal axis (tilt, velocity, gyro bias), 500 Hz
  2. position -> velocity -> tilt command -> moving-mass command (outer to inner), 500 Hz
  3. height observer + height loop -> collective speed, 500 Hz
  4. yaw rate / heading loop -> differential speed, 500 Hz
  5. mixer -> speed set-points of rotor A and rotor B (the ESCs run the speed loops)
Sign conventions (body axes, z up the mast): theta = pitch (+ tilts the thrust toward +x), phi = roll (+ tilts the thrust toward -y).
Axis frame: axis 0 uses (theta, q, x), axis 1 uses (-phi, -p, y), so that both obey  d(tilt)/dt = rate - bias,  d(vel)/dt = g * tilt - kd * vel.
"""
import math

# ---------------- constants from the vehicle model (flight_params.json) -------------------------------------------------
G = 9.81
M_TOTAL = 5.26                     # kg, vehicle mass with the body2 margin [identified.json]
CG_MAX = 0.0045                    # m, centre of gravity shift limit each way along a body axis (90 % of the 4.96 mm that the stage reaches in a pure x or y move)
OM_A0 = 182.648                    # rad/s hover speed of rotor A at 5.26 kg, free air, rev 6 CAD blade frames (16.0 deg) = 1744.2 rpm [identified.json, plan polar].  v2: 170.18 (18 deg assumed)
OM_B0 = 214.191                    # rad/s hover speed of rotor B = 2045.4 rpm.  v2: 196.63
OM_MAX = 245.0                     # rad/s speed clamp = 2340 rpm, above the speed at which rotor A and B reach the 3.6 N m ESC torque limit (about 2000 and 2340 rpm).  v2: 215 (now below the hover speed of rotor B plus margin)
SLIDE_ARM = 0.040                  # m, stage crank arm: slide = SLIDE_ARM sin(servo angle) [repo body2]
KCG_X, KCG_Y = 0.13217, 0.11515    # CG shift per metre of slide of stage X and stage Y (stage mass / vehicle mass) [identified.json]
SERVO_MAX = 0.86552                # rad, servo travel each way [repo body2]
OM_MIN = 0.0
# mixer: inverse of d[thrust, yaw moment on body]/d[OmA, OmB] at hover (design_gains.py)
MIX = ((1.7693, -11.0334), (2.0749, 18.7356))    # rows: dOmA, dOmB  per [N thrust, N m yaw moment] = inverse of J = [[0.33431, 0.19688], [-0.037023, 0.031571]] [identified.json, rev 6 frames]; used with thrust = 0.  v2: yaw column -10.3745, 17.4483
# observer gains (poles -4.9, -6.1, -7.35 1/s, tune_lin.py), per axis: L for [tilt, velocity, bias]
OBS_L = (11.3399, 18.2824, -22.5466)
KD = 0.109                         # 1/s, linear drag rate of the vehicle
# loop gains
GAINS = dict(
    kp_pos=0.4, v_pos_max=0.4,                   # position error (m) -> velocity command (m/s), limit  [sim: retuned on the MuJoCo plant, gain set B]
    kv=0.4, kiv=0.2, tilt_max=math.radians(6.0), iv_max=math.radians(3.0),     # velocity error -> tilt command [sim]
    kth=0.8, kith=0.5, tilt_int_fast=1.06, kq=0.12, int_th_max=0.23,       # attitude: N m/rad, N m/(rad s), N m s/rad  [sim] v3: kiv 0.2 (v2 0.1), kith 0.5 (v2 0.25), int_th_max 0.23 = CG_MAX x M_TOTAL x G (v2 0.06): campaign sets ref / prop of cephalo0-physics.md section A5.  (kq 0.25 gave a 1.6 Hz limit cycle that used 70 % of the stage stroke, kq 0.06 a 4 s period tilt oscillation of 10 deg: S4 gain sweep, see cephalo0-physics.md)
    kz=1.8, kvz=2.6, kiz=1.2, az_max=3.0, iz_max=0.30 * G, vz_max=1.0,
    kpsi=1.0, r_max=1.0, kr=0.05, kir=0.10, nz_max=0.50, int_r_max=0.14,         # yaw: the rotor reaction torque of the speed loops adds about 10x to the loop gain at high frequency, so kr is low [sim]
)
HZ0 = -0.1163                      # N m s, net spin angular momentum of the two rotors about the mast at hover speed: I_A OmA - I_B OmB = 0.027752 x 182.648 - 0.024210 x 214.191 [identified.json, CAD inertias].  v2 plant: about -0.03
KGYRO_CMD = 1                      # v3 default 1 (0 = the first v3 variant, HZ0 x sc_prev).  1 = the cross-feed uses the spin momentum of the rotor speeds COMMANDED in the previous tick, Hz = I_A_MAST om_A - I_B_MAST om_B, which includes the yaw differential (aero-model independent); 0 = HZ0 x sc_prev (nominal speeds only).  Stage 6: with 0 the take-off lifts at 7.1 deg and lift slope -20 % and cd0 +20 % tumble; with 1 they fly (other aero cases are lost with either variant: cephalo0-physics.md A4, A5)
I_A_MAST, I_B_MAST = 0.027752, 0.024210   # kg m2, rotor inertia about the mast, four arms each [identified.json, CAD]
KGYRO = 1.0                        # v3 default 1.0 (v2: absent).  gyroscopic cross-feed gain (1.0 = cancel the rotor momentum cross-coupling between pitch and roll, 0 = off).  See cephalo0-physics.md section 5
TRIM_RATE = 0.0                    # 1/s, CG-trim estimator (0 = off): moves the content of the attitude integrator into the static trim in FLY mode.  Same code as firmware cx_ctrl.c (trim_rate)
TRIM_MAX = 0.003                   # m, limit of the learned trim each way
CAL_T = 1.0
T_SPOOL, SC_SPOOL, LIFT_RATE, Z_RAMP, LAND_RATE, LIFT_DETECT = 7.0, 0.88, 0.02, 0.25, 0.30, 0.03
SC_START = 0.12                        # collective scale at the start of the spool ramp: 200 rpm (the deployment leaves the rotors there)
MODE_SPOOL, MODE_LIFT, MODE_FLY, MODE_LAND, MODE_LANDED = 0, 1, 2, 3, 4
NEAR_ENTER, NEAR_EXIT = 0.12, 0.15     # m belly height: below this the optical-flow sensor is unusable [assumed], so velocity loops are off
LAND_TARGET = -0.15                    # m, land mode aims below the floor so the descent never stalls in the ground cushion
LAND_CUT_RANGE, LAND_CUT_TIME = 0.08, 0.15   # m, s: land mode drops the thrust once the belly is this close, so the ball touches down at low thrust
Z_MIN_CMD = 0.20                       # m, lowest commanded flight height (above the near-floor band)
OBS_Z_L = (6.0, 9.0)              # height observer gains (range -> z, v)
DT = 0.002

class State:
    """All controller memory.  Port as a struct."""
    def __init__(self):
        self.th = [0.0, 0.0]; self.v = [0.0, 0.0]; self.b = [0.0, 0.0]        # observer
        self.pos = [0.0, 0.0]                                                  # integrated flow position
        self.iv = [0.0, 0.0]; self.ith = [0.0, 0.0]                            # integrators
        self.om_prev = [0.0, 0.0]                                               # rotor speed commands of the previous tick (rad/s), for KGYRO_CMD
        self.sc_prev = 0.0                                                     # collective scale of the previous tick (spin momentum for the gyroscopic cross-feed)
        self.trim = [0.0, 0.0]                                                 # learned static CG compensation (m, body axes), added to the command; 0 unless TRIM_RATE > 0 or loaded by the host (flash)
        self.d_cmd = [0.0, 0.0]
        self.z = 0.0; self.vz = 0.0; self.iz = 0.0
        self.psi = 0.0; self.ir = 0.0; self.gyro_bias_r = 0.0
        self.flow = [0.0, 0.0]; self.rng = 0.0; self.flow_new = False; self.rng_new = False
        self.mode = 0; self.t = 0.0; self.spool = 0.0; self.z_cmd = 0.0; self.t_mode = 0.0
        self.sat_flag = 0; self.sc = 0.0; self.cut = 0.0; self.near = 0; self.v_init = 1
        self.cal_n = 0; self.cal_g = [0.0, 0.0, 0.0]; self.cal_a = [0.0, 0.0]; self.cal_done = 0

def clamp(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)

CAL_BIAS_MAX = 0.05     # rad/s: a consumer MEMS zero-rate offset is below 3 deg/s [assumed].  The in-line average in the spool is taken while the rotors speed up and the body yaws (S4: 0.9 rad/s, stage 7 hover run: mean 0.49 rad/s):
                        # above the limit it is motion, not bias, and the bias stays 0.  With the wrong bias the yaw loop holds r - bias = 0 = a steady spin at the bias error.  firmware/src/cx_ctrl.c has the same rule.
def bias_ok(b):
    return 0.0 if (b > CAL_BIAS_MAX or b < -CAL_BIAS_MAX) else b

def calibrate(s, gyro_mean, accel_mean):
    """Power-on calibration, called ONCE with the mean of about 1 s of IMU samples taken at rest in ball mode before the deployment (rotors stopped, ball on the floor).
    gyro_mean = (p, q, r) rad/s, accel_mean = (ax, ay, az) m/s2.  Sets the three gyro biases and the initial tilt.  The in-line average in update() is only a fall-back:
    at 200 rpm the body yaws at up to 0.9 rad/s while the speed loops settle (S4 finding), so the bias taken there is wrong and the heading drifts at that wrong bias."""
    s.b[0] = gyro_mean[1]; s.b[1] = -gyro_mean[0]; s.gyro_bias_r = gyro_mean[2]
    s.th[0] = -accel_mean[0] / G; s.th[1] = -accel_mean[1] / G
    s.cal_done = 1


def update(s, gyro, flow, flow_valid, rng, rng_valid, accel, cmd, dt=DT):
    """One tick.  gyro = (p, q, r) rad/s bias not removed; flow = (vx, vy) m/s in the yaw-aligned body frame (rotation compensated);
    rng = height of the range sensor above the floor, m; accel = (ax, ay, az) specific force in body axes, m/s^2.
    cmd = dict-like with pos=(x, y), z, psi (m, rad) and mode flags.  Returns (omega_A_cmd, omega_B_cmd, cg_x_cmd, cg_y_cmd, diag tuple): CG shift commands in metres, body axes (use stage_angles())."""
    g = GAINS
    p, q, r = gyro
    accel_z = accel[2]
    # --- 0. calibration on the floor before the motors start: average gyro (bias) and accelerometer (tilt) for CAL_T seconds
    if s.mode == MODE_SPOOL and s.t_mode < CAL_T and not s.cal_done:
        s.cal_n += 1
        s.cal_g[0] += p; s.cal_g[1] += q; s.cal_g[2] += r
        s.cal_a[0] += accel[0]; s.cal_a[1] += accel[1]
        if s.t_mode + dt >= CAL_T:
            n = float(s.cal_n)
            s.b[0] = bias_ok(s.cal_g[1] / n); s.b[1] = bias_ok(-s.cal_g[0] / n); s.gyro_bias_r = bias_ok(s.cal_g[2] / n)      # stage 7: an in-line average above CAL_BIAS_MAX is motion, not bias
            s.th[0] = -s.cal_a[0] / n / G; s.th[1] = -(s.cal_a[1] / n) / G      # axis 1 uses -phi, a_y = g phi
    # --- 0b. near-floor flag with hysteresis (range sensor): below NEAR_ENTER the flow sensor is unusable and the vehicle may be touching the floor
    if rng_valid:
        if rng < NEAR_ENTER: s.near = 1
        elif rng > NEAR_EXIT: s.near = 0
    flying = (s.mode == MODE_FLY or s.mode == MODE_LAND) and s.near == 0
    # --- 1. observer per axis
    rates = (q, -p)
    if not flying:
        s.v_init = 1                                # the next valid flow sample after take-off or after the near-floor band initialises the velocity estimate
    for i in range(2):
        e = 0.0
        if flow_valid and flying:                  # no velocity innovation on the floor or in the near-floor band (v is held at zero there)
            if s.v_init:
                s.v[i] = flow[i]                   # start the estimate at the measurement, no innovation on the first sample
            else:
                e = flow[i] - s.v[i]
        th_dot = rates[i] - s.b[i] + OBS_L[0] * e
        v_dot = G * s.th[i] - KD * s.v[i] + OBS_L[1] * e
        b_dot = OBS_L[2] * e
        s.th[i] += th_dot * dt; s.v[i] += v_dot * dt; s.b[i] += b_dot * dt
        s.th[i] = clamp(s.th[i], -0.5, 0.5)
        if not flying:                              # on the floor, lifting, or inside the near-floor band: velocity and position are zero by assumption
            s.v[i] = 0.0; s.pos[i] = 0.0
        else:
            s.pos[i] += s.v[i] * dt
    if flying and flow_valid:
        s.v_init = 0
    # --- 2. horizontal loops
    d_out = [0.0, 0.0]
    for i in range(2):
        if flying:
            v_cmd = clamp(g["kp_pos"] * (cmd["pos"][i] - s.pos[i]), -g["v_pos_max"], g["v_pos_max"])
            ev = v_cmd - s.v[i]
            s.iv[i] = clamp(s.iv[i] + g["kiv"] * ev * dt / G, -g["iv_max"], g["iv_max"])
            th_cmd = clamp(g["kv"] * ev / G + s.iv[i], -g["tilt_max"], g["tilt_max"])
        else:                                   # on the floor or lifting: hold level, no velocity loop (flow is invalid)
            th_cmd = 0.0; s.iv[i] = 0.0
        eth = th_cmd - s.th[i]
        n_cmd = g["kth"] * eth + s.ith[i] - g["kq"] * rates[i]
        if KGYRO != 0.0:                                  # rotor spin momentum Hz = HZ0 x sc: torque -(w x h) on the body is (-q Hz, +p Hz); cancel it:  pitch += Hz*(-p), roll(-x) -= Hz*q   (v3)
            hz = (I_A_MAST * s.om_prev[0] - I_B_MAST * s.om_prev[1]) if KGYRO_CMD else HZ0 * s.sc_prev
            n_cmd += KGYRO * (hz * (rates[1] - s.b[1]) if i == 0 else -hz * (rates[0] - s.b[0]))
        d = n_cmd / (M_TOTAL * G) + s.trim[i]             # CG shift (m) that gives the torque: the thrust line is fixed to the body, torque = weight x shift.  + learned static trim (v3)
        d_sat = clamp(d, -CG_MAX, CG_MAX)
        if d == d_sat or (d - d_sat) * eth < 0:           # anti-windup: integrate only when not pushing further into the limit
            ki = g["tilt_int_fast"] if not flying else g["kith"]   # faster trim on the floor and in the near-floor band, where the tilt must be level at lift-off and touch-down
            s.ith[i] = clamp(s.ith[i] + ki * eth * dt, -g["int_th_max"], g["int_th_max"])
        else:
            s.sat_flag = 1
        if s.mode == MODE_LANDED:                   # on the floor with the rotors stopping: centre the pack, nothing to hold
            d_sat = 0.0; s.ith[i] = 0.0
        elif TRIM_RATE > 0.0 and s.mode == MODE_FLY and flying and d == d_sat:
            # CG-trim estimator (v3, as firmware cx_ctrl.c): move the content of the attitude integrator into the static trim at TRIM_RATE.  The command d does not change in this step (trim gains what ith loses).
            mv = TRIM_RATE * dt * s.ith[i] / (M_TOTAL * G)
            nt = clamp(s.trim[i] + mv, -TRIM_MAX, TRIM_MAX)
            s.ith[i] -= (nt - s.trim[i]) * (M_TOTAL * G); s.trim[i] = nt
        d_out[i] = d_sat
    # --- 3. height
    if rng_valid:
        e = rng - s.z
    else:
        e = 0.0
    az = accel_z * 1.0 - G                                  # vertical acceleration estimate (small tilt)
    s.z += (s.vz + OBS_Z_L[0] * e) * dt
    s.vz += (az + OBS_Z_L[1] * e) * dt
    # mode logic: 0 spool on the floor, 1 raise collective until the belly lifts, 2 fly, 3 land
    s.t_mode += dt
    land = cmd.get("land", False)
    if s.mode == MODE_SPOOL:
        sc = SC_START + (SC_SPOOL - SC_START) * clamp((s.t_mode - CAL_T) / T_SPOOL, 0.0, 1.0)
        if s.t_mode >= CAL_T + T_SPOOL: s.mode = MODE_LIFT; s.t_mode = 0.0; s.sc = SC_SPOOL
        a_cmd = 0.0
    elif s.mode == MODE_LIFT:
        s.sc += LIFT_RATE * dt
        sc = s.sc
        a_cmd = 0.0
        if rng_valid and rng > LIFT_DETECT:
            s.mode = MODE_FLY; s.t_mode = 0.0
            s.iz = clamp(G * (sc * sc - 1.0), -g["iz_max"], g["iz_max"]); s.z_cmd = rng; s.z = rng; s.vz = 0.0
    else:
        if land and s.mode == MODE_FLY: s.mode = MODE_LAND; s.t_mode = 0.0
        tgt = max(cmd["z"], Z_MIN_CMD) if s.mode == MODE_FLY else LAND_TARGET
        rate = Z_RAMP if s.mode == MODE_FLY else LAND_RATE
        s.z_cmd += clamp(tgt - s.z_cmd, -rate * dt, rate * dt)
        ez = s.z_cmd - s.z
        vz_cmd = clamp(g["kz"] * ez, -g["vz_max"], g["vz_max"])
        s.iz = clamp(s.iz + g["kiz"] * (vz_cmd - s.vz) * dt, -g["iz_max"], g["iz_max"])
        a_cmd = clamp(g["kvz"] * (vz_cmd - s.vz) + s.iz, -g["az_max"], g["az_max"])
        sc = math.sqrt(max(0.25, 1.0 + a_cmd / G))
        if s.mode == MODE_LAND and rng_valid and rng < LAND_CUT_RANGE:
            s.cut = min(1.0, s.cut + dt / LAND_CUT_TIME)
            sc *= (1.0 - s.cut)
            if s.cut >= 1.0: s.mode = MODE_LANDED; s.t_mode = 0.0
    if s.mode == MODE_LANDED:                       # rotors spin down; attitude hold stays on (ground logic)
        sc = 0.0
    # --- 4. yaw
    s.psi += (r - s.gyro_bias_r) * dt
    e_psi = cmd["psi"] - s.psi
    e_psi -= 6.283185307179586 * math.floor((e_psi + 3.141592653589793) / 6.283185307179586)      # wrap to [-pi, pi): found in S7 F3, the body spun two turns and the unwrapped error took 7 s to unwind at the 1 rad/s limit
    r_cmd = clamp(g["kpsi"] * e_psi, -g["r_max"], g["r_max"])
    er = r_cmd - (r - s.gyro_bias_r)
    s.ir = clamp(s.ir + g["kir"] * er * dt, -g["int_r_max"], g["int_r_max"])
    n_z = clamp(g["kr"] * er + s.ir, -g["nz_max"], g["nz_max"])
    if s.mode == MODE_LANDED:
        n_z = 0.0; s.ir = 0.0                           # no yaw differential while the rotors spin down
    # --- 5. mixer: collective scale on both speeds, yaw by the differential from the inverse Jacobian (thrust-neutral)
    dA = MIX[0][1] * n_z; dB = MIX[1][1] * n_z
    s.sc_prev = sc
    omA = clamp(OM_A0 * sc + dA, OM_MIN, OM_MAX)
    omB = clamp(OM_B0 * sc + dB, OM_MIN, OM_MAX)
    s.om_prev = [omA, omB]
    return omA, omB, d_out[0], d_out[1], (s.th[0], s.th[1], s.v[0], s.v[1], s.z, s.vz, a_cmd, n_z)



def stage_angles(cg_x, cg_y):
    """CG shift command (m, body axes) -> servo angles (rad) of stage X and stage Y.  Slide axes are (1, 1)/sqrt 2 and (-1, 1)/sqrt 2 in the body frame, slide = SLIDE_ARM sin(angle)."""
    r2 = 1.41421356
    sx = (cg_x + cg_y) / (r2 * KCG_X)
    sy = (-cg_x + cg_y) / (r2 * KCG_Y)
    ax = math.asin(clamp(sx / SLIDE_ARM, -0.7, 0.7)); ay = math.asin(clamp(sy / SLIDE_ARM, -0.7, 0.7))
    return clamp(ax, -SERVO_MAX, SERVO_MAX), clamp(ay, -SERVO_MAX, SERVO_MAX)
