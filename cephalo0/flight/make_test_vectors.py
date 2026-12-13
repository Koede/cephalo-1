"""Test vectors for the C++ port of controller.py.  python3 make_test_vectors.py  writes test_vectors.json and checks that the reference passes them.
Each case: the initial state (every field of the state struct), the inputs held for `ticks` ticks of 2 ms, and the expected outputs at the last tick.
Tolerances: speeds 0.02 rad/s, slider 2e-5 m, states 1e-4 (abs) so a float32 port passes; the double reference matches to 1e-9."""
import json, os, sys, copy, math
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
def run(s, inp, ticks):
    out = None
    for _ in range(ticks):
        cmd = dict(inp["cmd"]); cmd["pos"] = tuple(cmd["pos"])
        out = C.update(s, tuple(inp["gyro"]), tuple(inp["flow"]), inp["flow_valid"], inp["rng"], inp["rng_valid"], tuple(inp["accel"]), cmd)
    return out
fly = dict(mode=C.MODE_FLY, z=0.8, z_cmd=0.8, sc=1.0, v_init=0)
cases = [
    ("hover_nominal", dict(fly), inputs(), 10),
    ("pitch_tilt_estimate_0p03", dict(fly, th=[0.03, 0.0]), inputs(), 1),
    ("roll_tilt_estimate_0p03", dict(fly, th=[0.0, 0.03]), inputs(), 1),
    ("forward_velocity_0p2_from_flow", dict(fly), inputs(flow=[0.2, 0.0]), 100),
    ("lateral_velocity_neg0p15_from_flow", dict(fly), inputs(flow=[0.0, -0.15]), 100),
    ("gyro_pitch_rate_0p5", dict(fly), inputs(gyro=[0.0, 0.5, 0.0]), 20),
    ("yaw_rate_kick_0p6", dict(fly, gyro_bias_r=0.0), inputs(gyro=[0.0, 0.0, 0.6]), 30),
    ("heading_error_90deg", dict(fly), inputs(cmd=dict(psi=math.pi / 2)), 5),
    ("height_low_by_0p15", dict(fly), inputs(rng=0.65), 50),
    ("height_high_by_0p3_descending", dict(fly), inputs(rng=1.1, accel=[0, 0, G - 0.5]), 50),
    ("velocity_estimate_initialised_from_first_flow", dict(fly, v_init=1), inputs(flow=[0.5, -0.3]), 1),
    ("large_tilt_estimate_recovery", dict(fly, th=[0.4, -0.4]), inputs(), 300),
    ("slider_saturation_antiwindup", dict(fly), inputs(gyro=[0.0, 3.0, 0.0]), 5),
    ("spool_ramp_3s", dict(mode=C.MODE_SPOOL, t_mode=3.0, cal_n=500), inputs(rng=0.0, flow_valid=False, accel=[0, 0, G]), 1),
    ("calibration_1s", dict(mode=C.MODE_SPOOL, t_mode=0.0), inputs(rng=0.0, flow_valid=False, gyro=[0.01, -0.02, 0.005], accel=[-0.05 * G, 0.02 * G, G]), 500),
    ("lift_detect_range_0p04", dict(mode=C.MODE_LIFT, sc=0.97, t_mode=2.0), inputs(rng=0.04, flow_valid=False), 1),
    ("landing_descent_ramp_ahead_of_height", dict(mode=C.MODE_LAND, z=0.4, z_cmd=0.1, sc=1.0, vz=0.0), inputs(rng=0.4, flow_valid=True, cmd=dict(land=True)), 50),
    ("landing_cut_half_way_rng_0p05", dict(mode=C.MODE_LAND, z=0.05, z_cmd=-0.1, sc=1.0, near=1), inputs(rng=0.05, flow_valid=False, cmd=dict(land=True)), 38),
    ("landing_cut_complete_goes_to_landed", dict(mode=C.MODE_LAND, z=0.05, z_cmd=-0.1, sc=1.0, near=1), inputs(rng=0.05, flow_valid=False, cmd=dict(land=True)), 100),
    ("landed_rotors_commanded_to_zero", dict(mode=C.MODE_LANDED, z=0.0, cut=1.0, near=1), inputs(rng=0.0, flow_valid=False, cmd=dict(land=True)), 10),
    ("near_floor_in_flight_ignores_flow", dict(fly, near=1), inputs(rng=0.10, flow=[0.2, -0.2], flow_valid=True), 50),
    ("near_floor_hysteresis_exit_at_0p16", dict(fly, near=1), inputs(rng=0.16, flow=[0.0, 0.0], flow_valid=True), 5),
    ("command_height_below_minimum_is_raised", dict(fly), inputs(cmd=dict(z=0.05)), 5),
]
out = []
for name, st, inp, n in cases:
    s = new_state(**st)
    init = dump(s)
    res = run(s, inp, n)
    out.append(dict(name=name, init_state=init, inputs_held_each_tick=inp, ticks=n, dt=C.DT,
                    expected=dict(omega_A_cmd=res[0], omega_B_cmd=res[1], slider_x=res[2], slider_y=res[3], diag=dict(zip(["th_x", "th_y", "vx_hat", "vy_hat", "z_hat", "vz_hat", "a_cmd", "n_z"], res[4]))),
                    expected_state=dump(s), tolerance=dict(omega=0.02, slider=2e-5, state=1e-4)))
json.dump(dict(controller="controller.py", constants=dict(G=C.G, M_SLIDE=C.M_SLIDE, D_MAX=C.D_MAX, OM_A0=C.OM_A0, OM_B0=C.OM_B0, OM_MAX=C.OM_MAX, MIX=C.MIX, OBS_L=C.OBS_L, KD=C.KD, GAINS=C.GAINS,
                       OBS_Z_L=C.OBS_Z_L, T_SPOOL=C.T_SPOOL, SC_SPOOL=C.SC_SPOOL, LIFT_RATE=C.LIFT_RATE, Z_RAMP=C.Z_RAMP, LAND_RATE=C.LAND_RATE, LIFT_DETECT=C.LIFT_DETECT, CAL_T=C.CAL_T, DT=C.DT, NEAR_ENTER=C.NEAR_ENTER, NEAR_EXIT=C.NEAR_EXIT, LAND_TARGET=C.LAND_TARGET, LAND_CUT_RANGE=C.LAND_CUT_RANGE, LAND_CUT_TIME=C.LAND_CUT_TIME, Z_MIN_CMD=C.Z_MIN_CMD),
               modes=dict(SPOOL=0, LIFT=1, FLY=2, LAND=3, LANDED=4), cases=out), open(os.path.join(HERE, "test_vectors.json"), "w"), indent=1)
# self-check: reload each case and compare
bad = 0
for c in json.load(open(os.path.join(HERE, "test_vectors.json")))["cases"]:
    s = load(c["init_state"]); res = run(s, c["inputs_held_each_tick"], c["ticks"]); e = c["expected"]
    ok = abs(res[0] - e["omega_A_cmd"]) < 1e-9 and abs(res[1] - e["omega_B_cmd"]) < 1e-9 and abs(res[2] - e["slider_x"]) < 1e-12 and abs(res[3] - e["slider_y"]) < 1e-12
    print(("PASS " if ok else "FAIL ") + c["name"] + f"  omega A {res[0]:.4f} B {res[1]:.4f} slider {res[2]*1e3:+.3f} {res[3]*1e3:+.3f} mm")
    bad += (not ok)
sys.exit(1 if bad else 0)
