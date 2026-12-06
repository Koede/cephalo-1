"""Test vectors v3 (stage 6) for the C port of flight2/controller.py (v3: rev 6 hover speeds, gyroscopic cross-feed, chosen integral gains and clamp, optional CG-trim estimator).
Test vectors v2 for the C++ port of flight2/controller.py.   python3 make_test_vectors.py   writes test_vectors.json and checks that the reference passes every case.
Each case: optional pre-call (the power-on calibration), the initial state (every field of the state struct), the inputs held for `ticks` ticks of 2 ms, the expected outputs at the last tick,
and the expected state.  The reference (double) matches to 1e-9.  Tolerances for a float32 port: speeds 0.02 rad/s, CG shift 2e-6 m, servo angle 2e-4 rad, states 1e-4 (absolute)."""
import json, os, sys, math
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import controller as C
G = 9.81
def new_state(**kw):
    s = C.State()
    for k, v in kw.items(): setattr(s, k, v)
    return s
def dump(s): return {k: (list(v) if isinstance(v, list) else v) for k, v in s.__dict__.items()}
def load(d):
    s = C.State()
    for k, v in d.items(): setattr(s, k, list(v) if isinstance(v, list) else v)
    return s
def inputs(**kw):
    d = dict(gyro=[0.0, 0.0, 0.0], flow=[0.0, 0.0], flow_valid=True, rng=0.8, rng_valid=True, accel=[0.0, 0.0, G], cmd=dict(pos=[0.0, 0.0], z=0.8, psi=0.0, land=False))
    d.update(kw)
    if "cmd" in kw: d["cmd"] = dict(dict(pos=[0.0, 0.0], z=0.8, psi=0.0, land=False), **kw["cmd"])
    return d
class Override:
    """set module constants (TRIM_RATE, KGYRO, ...) or GAINS entries for one case, restore afterwards"""
    def __init__(self, ov): self.ov = ov or {}; self.old = {}
    def __enter__(self):
        for k, v in self.ov.items():
            if k.startswith("GAINS."): self.old[k] = C.GAINS[k[6:]]; C.GAINS[k[6:]] = v
            else: self.old[k] = getattr(C, k); setattr(C, k, v)
    def __exit__(self, *a):
        for k, v in self.old.items():
            if k.startswith("GAINS."): C.GAINS[k[6:]] = v
            else: setattr(C, k, v)


def run(s, inp, ticks, pre=None, ov=None):
    if pre: C.calibrate(s, pre["gyro_mean"], pre["accel_mean"])
    out = None
    with Override(ov):
        for _ in range(ticks):
            cmd = dict(inp["cmd"]); cmd["pos"] = tuple(inp["cmd"]["pos"])
            out = C.update(s, tuple(inp["gyro"]), tuple(inp["flow"]), inp["flow_valid"], inp["rng"], inp["rng_valid"], tuple(inp["accel"]), cmd)
    return out
import numpy as np
f32 = lambda v: float(np.float32(v))
class F32Constants:
    """round every float constant of the module and of GAINS to float32 for one run (the C port stores them as float32)"""
    def __enter__(self):
        self.old = {}
        for k, v in list(C.__dict__.items()):
            if k.isupper() and isinstance(v, float): self.old[k] = v; setattr(C, k, f32(v))
            elif k.isupper() and isinstance(v, tuple) and v and all(isinstance(x, float) for x in v): self.old[k] = v; setattr(C, k, tuple(f32(x) for x in v))
            elif k.isupper() and isinstance(v, tuple) and v and all(isinstance(x, tuple) for x in v): self.old[k] = v; setattr(C, k, tuple(tuple(f32(y) for y in x) for x in v))
        self.g = dict(C.GAINS)
        for k, v in C.GAINS.items(): C.GAINS[k] = f32(v) if isinstance(v, float) else v
    def __exit__(self, *a):
        for k, v in self.old.items(): setattr(C, k, v)
        C.GAINS.clear(); C.GAINS.update(self.g)
def round_state(s):
    for k, v in s.__dict__.items():
        if isinstance(v, float): setattr(s, k, f32(v))
        elif isinstance(v, list): setattr(s, k, [f32(x) if isinstance(x, float) else x for x in v])
def run_f32(c):
    """float32 storage emulation: constants, inputs and the state after every tick rounded to float32; the arithmetic inside one tick stays double (approximation: a real float32 port also rounds intermediates)"""
    s = load(c["init_state"]); round_state(s); inp = c["inputs_held_each_tick"]; out = None
    with F32Constants(), Override(c.get("override")):
        if c["pre_call"]: C.calibrate(s, [f32(x) for x in c["pre_call"]["gyro_mean"]], [f32(x) for x in c["pre_call"]["accel_mean"]]); round_state(s)
        for _ in range(c["ticks"]):
            cmd = dict(inp["cmd"]); cmd["pos"] = tuple(f32(x) for x in inp["cmd"]["pos"]); cmd["z"] = f32(cmd["z"]); cmd["psi"] = f32(cmd["psi"])
            out = C.update(s, tuple(f32(x) for x in inp["gyro"]), tuple(f32(x) for x in inp["flow"]), inp["flow_valid"], f32(inp["rng"]), inp["rng_valid"], tuple(f32(x) for x in inp["accel"]), cmd)
            round_state(s)
    return out, s

fly = dict(mode=C.MODE_FLY, z=0.8, z_cmd=0.8, sc=1.0, v_init=0, cal_done=1)
cases = [
    ("hover_nominal", dict(fly), inputs(), 10, None),
    ("pitch_tilt_estimate_0p03", dict(fly, th=[0.03, 0.0]), inputs(), 1, None),
    ("roll_tilt_estimate_0p03", dict(fly, th=[0.0, 0.03]), inputs(), 1, None),
    ("forward_velocity_0p2_from_flow", dict(fly), inputs(flow=[0.2, 0.0]), 100, None),
    ("lateral_velocity_neg0p15_from_flow", dict(fly), inputs(flow=[0.0, -0.15]), 100, None),
    ("gyro_pitch_rate_0p5", dict(fly), inputs(gyro=[0.0, 0.5, 0.0]), 20, None),
    ("yaw_rate_kick_0p6", dict(fly), inputs(gyro=[0.0, 0.0, 0.6]), 30, None),
    ("heading_error_90deg", dict(fly), inputs(cmd=dict(psi=math.pi / 2)), 5, None),
    ("heading_error_90deg_300_ticks", dict(fly), inputs(cmd=dict(psi=math.pi / 2)), 300, None),
    ("heading_error_wraps_at_pi_state_psi_6p0", dict(fly, psi=6.0), inputs(), 5, None),
    ("heading_error_wraps_negative_state_psi_minus_4", dict(fly, psi=-4.0), inputs(cmd=dict(psi=0.5)), 5, None),
    ("height_low_by_0p15", dict(fly), inputs(rng=0.65), 50, None),
    ("height_high_by_0p3_descending", dict(fly), inputs(rng=1.1, accel=[0, 0, G - 0.5]), 50, None),
    ("velocity_estimate_initialised_from_first_flow", dict(fly, v_init=1), inputs(flow=[0.5, -0.3]), 1, None),
    ("large_tilt_estimate_recovery", dict(fly, th=[0.4, -0.4]), inputs(), 300, None),
    ("cg_saturation_antiwindup", dict(fly), inputs(gyro=[0.0, 3.0, 0.0]), 5, None),
    ("position_error_1m_x_limited_velocity_command", dict(fly), inputs(cmd=dict(pos=[1.0, -1.0])), 200, None),
    ("spool_ramp_3s", dict(mode=C.MODE_SPOOL, t_mode=3.0, cal_done=1), inputs(rng=0.0, flow_valid=False, accel=[0, 0, G]), 1, None),
    ("power_on_calibration_then_spool_tick", dict(mode=C.MODE_SPOOL, t_mode=1.5), inputs(rng=0.0, flow_valid=False, gyro=[0.01, -0.02, 0.005], accel=[-0.05 * G, 0.02 * G, G]), 1, dict(gyro_mean=[0.01, -0.02, 0.005], accel_mean=[-0.05 * G, 0.02 * G, G])),
    ("fallback_calibration_in_spool_1s_no_precal_520_ticks_past_the_edge", dict(mode=C.MODE_SPOOL, t_mode=0.0), inputs(rng=0.0, flow_valid=False, gyro=[0.01, -0.02, 0.005], accel=[-0.05 * G, 0.02 * G, G]), 520, None),
    ("lift_detect_range_0p04", dict(mode=C.MODE_LIFT, sc=0.97, t_mode=2.0, cal_done=1), inputs(rng=0.04, flow_valid=False), 1, None),
    ("landing_descent_ramp_ahead_of_height", dict(mode=C.MODE_LAND, z=0.4, z_cmd=0.1, sc=1.0, vz=0.0, cal_done=1), inputs(rng=0.4, flow_valid=True, cmd=dict(land=True)), 50, None),
    ("landing_cut_half_way_rng_0p05", dict(mode=C.MODE_LAND, z=0.05, z_cmd=-0.1, sc=1.0, near=1, cal_done=1), inputs(rng=0.05, flow_valid=False, cmd=dict(land=True)), 38, None),
    ("landing_cut_complete_goes_to_landed", dict(mode=C.MODE_LAND, z=0.05, z_cmd=-0.1, sc=1.0, near=1, cal_done=1), inputs(rng=0.05, flow_valid=False, cmd=dict(land=True)), 100, None),
    ("landed_rotors_commanded_to_zero", dict(mode=C.MODE_LANDED, z=0.0, cut=1.0, near=1, cal_done=1), inputs(rng=0.0, flow_valid=False, cmd=dict(land=True)), 10, None),
    ("near_floor_in_flight_ignores_flow", dict(fly, near=1), inputs(rng=0.10, flow=[0.2, -0.2], flow_valid=True), 50, None),
    ("near_floor_hysteresis_exit_at_0p16", dict(fly, near=1), inputs(rng=0.16, flow=[0.0, 0.0], flow_valid=True), 5, None),
    ("command_height_below_minimum_is_raised", dict(fly), inputs(cmd=dict(z=0.05)), 5, None),
    # ---- v3 (stage 6)
    ("v3_gyro_crossfeed_roll_rate_p_0p3_steady", dict(fly, sc_prev=1.0, om_prev=[182.648, 214.191]), inputs(gyro=[0.3, 0.0, 0.0]), 3, None),
    ("v3_gyro_crossfeed_pitch_rate_q_0p3_steady", dict(fly, sc_prev=1.0, om_prev=[182.648, 214.191]), inputs(gyro=[0.0, 0.3, 0.0]), 3, None),
    ("v3_gyro_crossfeed_scales_with_speed_0p5", dict(fly, sc_prev=0.5, om_prev=[91.324, 107.0955]), inputs(gyro=[0.3, -0.2, 0.0]), 1, None),
    ("v3_gyro_crossfeed_hz0_mode_scales_with_sc_prev_0p5", dict(fly, sc_prev=0.5), inputs(gyro=[0.3, -0.2, 0.0]), 3, None, {"KGYRO_CMD": 0}),
    ("v3_gyro_crossfeed_off_matches_v2_form", dict(fly, sc_prev=1.0, om_prev=[182.648, 214.191]), inputs(gyro=[0.3, -0.2, 0.0]), 3, None, {"KGYRO": 0.0}),
    ("v3_cg_error_integrator_needs_clamp_0p23_nm", dict(fly, ith=[0.2, -0.15]), inputs(), 5, None),
    ("v3_trim_estimator_moves_integrator_into_trim", dict(fly, ith=[0.05, -0.04], trim=[0.0005, 0.0]), inputs(), 500, None, {"TRIM_RATE": 0.2}),
    ("v3_trim_estimator_off_by_default_state_unchanged", dict(fly, ith=[0.05, -0.04], trim=[0.0005, 0.0]), inputs(), 50, None),
    ("v3_trim_estimator_not_in_land_mode", dict(mode=C.MODE_LAND, z=0.5, z_cmd=0.5, sc=1.0, ith=[0.05, -0.04], trim=[0.0005, 0.0], cal_done=1), inputs(rng=0.5, cmd=dict(land=True)), 100, None, {"TRIM_RATE": 0.2}),
    ("v3_trim_limit_3mm_clamps", dict(fly, ith=[0.06, 0.0], trim=[0.0029995, 0.0]), inputs(), 2000, None, {"TRIM_RATE": 5.0}),
    ("v3_hover_speed_reference_sc_1", dict(fly, sc=1.0), inputs(rng=1.0), 1, None),
    ("v3_gyro_crossfeed_cmd_mode_nominal_speeds", dict(fly, sc_prev=1.0, om_prev=[182.648, 214.191]), inputs(gyro=[0.3, -0.2, 0.0]), 1, None, {"KGYRO_CMD": 1}),
    ("v3_gyro_crossfeed_cmd_mode_yaw_differential_changes_hz", dict(fly, sc_prev=1.0, om_prev=[182.648, 217.0]), inputs(gyro=[0.3, -0.2, 0.0]), 1, None, {"KGYRO_CMD": 1}),
]
out = []
for case in cases:
    name, st, inp, n, pre = case[:5]; ov = case[5] if len(case) > 5 else None
    s = new_state(**st)
    init = dump(s)
    res = run(s, inp, n, pre, ov)
    ax, ay = C.stage_angles(res[2], res[3])
    out.append(dict(name=name, pre_call=pre, override=ov, init_state=init, inputs_held_each_tick=inp, ticks=n, dt=C.DT,
                    expected=dict(omega_A_cmd=res[0], omega_B_cmd=res[1], cg_x=res[2], cg_y=res[3], stage_x_rad=ax, stage_y_rad=ay, diag=dict(zip(["th_x", "th_y", "vx_hat", "vy_hat", "z_hat", "vz_hat", "a_cmd", "n_z"], res[4]))),
                    expected_state=dump(s), tolerance=dict(omega=0.02, cg=2e-6, stage_rad=2e-4, state=1e-4)))
stage_cases = [dict(cg_x=a, cg_y=b, expected=list(C.stage_angles(a, b))) for a, b in ((0, 0), (0.001, 0), (0, -0.002), (0.0045, 0.0045), (-0.0045, 0.0045), (0.003, -0.001), (0.03, 0.03))]
json.dump(dict(version=3, controller="flight2/controller.py", constants=dict(TRIM_RATE=C.TRIM_RATE, TRIM_MAX=C.TRIM_MAX, KGYRO=C.KGYRO, HZ0=C.HZ0, G=C.G, M_TOTAL=C.M_TOTAL, CG_MAX=C.CG_MAX, OM_A0=C.OM_A0, OM_B0=C.OM_B0, OM_MAX=C.OM_MAX, MIX=C.MIX, OBS_L=C.OBS_L, KD=C.KD, GAINS=C.GAINS,
                       OBS_Z_L=C.OBS_Z_L, T_SPOOL=C.T_SPOOL, SC_SPOOL=C.SC_SPOOL, SC_START=C.SC_START, LIFT_RATE=C.LIFT_RATE, Z_RAMP=C.Z_RAMP, LAND_RATE=C.LAND_RATE, LIFT_DETECT=C.LIFT_DETECT, CAL_T=C.CAL_T, DT=C.DT, NEAR_ENTER=C.NEAR_ENTER, NEAR_EXIT=C.NEAR_EXIT,
                       LAND_TARGET=C.LAND_TARGET, LAND_CUT_RANGE=C.LAND_CUT_RANGE, LAND_CUT_TIME=C.LAND_CUT_TIME, Z_MIN_CMD=C.Z_MIN_CMD, SLIDE_ARM=C.SLIDE_ARM, KCG_X=C.KCG_X, KCG_Y=C.KCG_Y, SERVO_MAX=C.SERVO_MAX),
               modes=dict(SPOOL=0, LIFT=1, FLY=2, LAND=3, LANDED=4), cases=out, stage_angles_cases=stage_cases,
               tolerance_note="float32 port: omega 0.02 rad/s, cg 2e-6 m, stage angle 2e-4 rad, every state field 1e-4 absolute"), open(os.path.join(HERE, "test_vectors.json"), "w"), indent=1)
# float32 check (stage 6): how far does a float32-storage run drift from the double reference, per case.  The tolerances of the cases are then set from this, not guessed.
SKIP32 = ("cal_g", "cal_a", "cal_n")      # the calibration sums: in float32 the 1 s timer t_mode fires the calibration one tick late (501 samples, not 500); the means, th and b are what matter, and they agree.  A port should count ticks in an integer.
V = json.load(open(os.path.join(HERE, "test_vectors.json"))); f32rows = []
for c in V["cases"]:
    (oa, ob, cx, cy, _), s32 = run_f32(c); e = c["expected"]; es = c["expected_state"]
    dev = dict(omega=max(abs(oa - e["omega_A_cmd"]), abs(ob - e["omega_B_cmd"])), cg=max(abs(cx - e["cg_x"]), abs(cy - e["cg_y"])),
               state=max([abs(v - es[k]) for k, v in s32.__dict__.items() if k not in SKIP32 and isinstance(v, float) and isinstance(es[k], float)] + [abs(a - b) for k, v in s32.__dict__.items() if k not in SKIP32 and isinstance(v, list) for a, b in zip(v, es[k]) if isinstance(a, float)] + [0.0]))
    c["float32_emulation_max_deviation"] = dev
    tol = c["tolerance"]
    c["tolerance"] = dict(omega=max(tol["omega"], 10 * dev["omega"]), cg=max(tol["cg"], 10 * dev["cg"]), stage_rad=tol["stage_rad"], state=max(tol["state"], 10 * dev["state"]))
    f32rows.append((c["name"], dev, c["tolerance"]))
V["float32_check"] = dict(method="constants, inputs and the state after every tick rounded to float32, arithmetic inside a tick in double (an approximation of a real float32 port); per-case tolerance = max(base tolerance, 10 x this deviation)",
                          worst=dict(omega=max(r[1]["omega"] for r in f32rows), cg=max(r[1]["cg"] for r in f32rows), state=max(r[1]["state"] for r in f32rows)))
json.dump(V, open(os.path.join(HERE, "test_vectors.json"), "w"), indent=1)
print("float32 storage emulation, worst deviation over %d cases: omega %.2e rad/s, cg %.2e m, state %.2e" % (len(f32rows), V["float32_check"]["worst"]["omega"], V["float32_check"]["worst"]["cg"], V["float32_check"]["worst"]["state"]))
for r in f32rows:
    if r[1]["omega"] > 0.2 * r[2]["omega"] or r[1]["cg"] > 0.2 * r[2]["cg"] or r[1]["state"] > 0.2 * r[2]["state"]: print("  note: %s deviation omega %.1e cg %.1e state %.1e against tolerance %.1e %.1e %.1e" % (r[0], r[1]["omega"], r[1]["cg"], r[1]["state"], r[2]["omega"], r[2]["cg"], r[2]["state"]))
bad = 0
for c in json.load(open(os.path.join(HERE, "test_vectors.json")))["cases"]:
    s = load(c["init_state"]); res = run(s, c["inputs_held_each_tick"], c["ticks"], c["pre_call"], c.get("override")); e = c["expected"]
    ok = abs(res[0] - e["omega_A_cmd"]) < 1e-9 and abs(res[1] - e["omega_B_cmd"]) < 1e-9 and abs(res[2] - e["cg_x"]) < 1e-12 and abs(res[3] - e["cg_y"]) < 1e-12
    print(("PASS " if ok else "FAIL ") + c["name"] + f"  omega A {res[0]:.4f} B {res[1]:.4f} cg {res[2]*1e3:+.3f} {res[3]*1e3:+.3f} mm")
    bad += (not ok)
print(f"{len(out)} cases, {bad} failed")
sys.exit(1 if bad else 0)
