"""S4 hover with aero loads, moving-mass steering and the retuned flight2 controller; S5 take-off from the belly and landing.   python3 s4_hover.py [takeoff,hold,impulse,draught,yaw,cg,incid0,landing,slick]

Every case starts from the SIMULATED deployed state (traces/snap_deployed_200rpm.pkl, made by s3_deploy.py: rotors at 200 rpm, arms out, bolts in, ball on the floor) or from the hover
state that the take-off case leaves (traces/snap_hover.pkl).  The controller (flight2/controller.py, plain floats, 500 Hz) sees only the plant sensors (IMU 2 kHz with noise and bias,
optical flow 50 Hz with 40 ms delay, range 30 Hz with 30 ms delay) and commands the two ESC speed set-points and the two stage servos.  Aero: flight/aero.py blade-element loads on every
blade segment (plan polar, ground effect, coaxial wake), incidence 18 deg as in the flight study unless the case says otherwise.

PASS CRITERIA, written before the first run (2026-12-06):
 H0  take-off from the belly on a floor with mu 0.6: leaves the floor and reaches 0.9 m (belly height) within 25 s of the first command; tilt below 12 deg during the lift; no blade segment
     touches the floor after lift-off; horizontal drift during the first 3 s of flight below 0.5 m.
 H1  hold, 10 s at 1.0 m: horizontal rms below 0.15 m (flight study 0.15), tilt max below 6 deg, stage servos below 80 % of travel, rotor torque below 3.6 N m, bus current below 80 A.
 H2  tap (q +0.6 rad/s, p -0.4 rad/s, u +0.15 m/s as flight/sim.py): peak tilt below 15 deg, back within 0.1 m of the set-point within 8 s.
 H3  draught 0.3 and 1.0 m/s from 4 s: stays up (tilt below 20 deg, horizontal excursion below 1.5 m), stage servo below 90 % of travel for 0.3 m/s.  (Flight study: holds 1.0, fails above 1.5.)
 H4  yaw step 90 deg: reaches within 5 deg in 6 s, tilt below 6 deg.
 H5  CG error 1 mm and 2 mm (in the flight study 1.5 mm is the practical limit, 2 mm marginal): holds with tilt below 10 deg, stage servo below 95 % of travel.
 H6  incidence 0 deg (the rev 5 CAD) instead of 18 deg: can the robot lift off with the ESC limit 3.6 N m?  (a check of the open design finding, no pass level)
 L1  landing from hover with the controller's land mode on a mu 0.6 floor: touch-down speed below 0.5 m/s, tilt below 10 deg at touch-down, no blade strike above 20 N, slide below 0.3 m.
 L2  the same on a slick floor (mu 0.05): no pass level; reports the slide.
"""
import sys, os, math, json, time, pickle
import numpy as np
import mujoco
from scen_common import *
sys.path.insert(0, os.path.join(PHYS, "flight2"))
import autopilot as AP
import controller as C
import campaign_cfg as CCFG
CCFG.apply_ctrl(C)          # study overrides of controller gains / constants (CX_CFG)
from s3_deploy import extras

SNAP_DEP = os.path.join(TRACE_ROOT, "snap_deployed_200rpm.pkl"); SNAP_HOV = os.path.join(TRACE, os.environ.get("SNAP_HOV", "snap_hover.pkl"))
if os.environ.get("CTRL_GAINS"): C.GAINS.update(json.loads(os.environ["CTRL_GAINS"]))          # experiments only: override controller gains from the environment
TAG = os.environ.get("TAG", "")


def mkplant(mu=0.6, incidence=None, polar=None, xml=None, aero=True):
    kw = dict(mu=mu, xml=xml, aero=aero)
    if incidence is not None: kw["incidence_deg"] = incidence
    if polar is not None: kw["polar"] = polar
    return CCFG.plant(PL, **kw)

PAD = os.environ.get("PAD", "")              # "cup" or "bowl": use mjcf/cephalo0_phys_<PAD>.xml (pads.py)
PAD_XML = os.path.join(PHYS, "mjcf", f"cephalo0_phys_{PAD}.xml") if PAD else None
STAGE_MAX_DEG = math.degrees(0.86552)
R_BALL = 0.15


def make(case, seed=1, mu=0.6, incidence=None, from_snap=SNAP_DEP, cg=(0.0, 0.0), cmd=None, polar=None, xml=None):
    xml = xml or PAD_XML
    p = mkplant(mu=mu, incidence=incidence, polar=polar, xml=xml)
    snap = pickle.load(open(from_snap, "rb"))
    p.restore(snap, seed=seed)
    p.reset_noise(seed) if hasattr(p, "reset_noise") else None
    if cg != (0.0, 0.0): p.set_cg_error(*cg)
    R = Run(p, case, rec_every=0.01); extras(R)
    ap = AP.Autopilot(cmd=cmd or dict(pos=(0.0, 0.0), z=1.0, psi=0.0, land=False), torque_limit=float(CCFG.CFG.get("esc_limit", 3.6)))
    ap.cal = ap.preflight(mkplant(mu=mu, xml=xml, aero=False))          # power-on calibration at rest in ball mode, before the deployment
    ex = R.extra
    ex["mode"] = lambda pp, s: ap.s.mode; ex["cgx"] = lambda pp, s: ap.out[2]; ex["cgy"] = lambda pp, s: ap.out[3]
    ex["omA_cmd"] = lambda pp, s: ap.out[0]; ex["omB_cmd"] = lambda pp, s: ap.out[1]
    ex["est_z"] = lambda pp, s: ap.s.z; ex["est_th0"] = lambda pp, s: ap.s.th[0]; ex["est_th1"] = lambda pp, s: ap.s.th[1]
    ex["steerx"] = lambda pp, s: s["servo"]["steer.x"]["pos_deg"]; ex["steery"] = lambda pp, s: s["servo"]["steer.y"]["pos_deg"]
    bt = [pp_id for pp_id in range(p.m.nbody) if (mujoco.mj_id2name(p.m, mujoco.mjtObj.mjOBJ_BODY, pp_id) or "").endswith(("_seg9", "_seg6"))]
    ex["blade_zmin"] = lambda pp, s: float(min(pp.d.xpos[b][2] for b in bt))
    ex["flow_vx"] = lambda pp, s: s["flow"]["v_body"][0]; ex["flow_vy"] = lambda pp, s: s["flow"]["v_body"][1]
    ex["est_x"] = lambda pp, s: ap.s.pos[0]; ex["est_y"] = lambda pp, s: ap.s.pos[1]
    return p, R, ap


def fly(R, ap, T, cmd_fn=None, until=None, events=(), wind_fn=None):
    """advance T seconds with the controller in the loop.  events: list of (t, fn(R, ap)) fired once.  cmd_fn(t) -> controller command dict."""
    t0 = R.p.t; ev = sorted(events, key=lambda e: e[0]); fired = set()
    def tick(r):
        t = r.p.t - t0
        if cmd_fn: ap.cmd = cmd_fn(t)
        for i, (te, fn) in enumerate(ev):
            if i not in fired and t >= te: fn(r, ap); fired.add(i)
        c = ap.tick(r)
        if wind_fn: c["wind"] = wind_fn(t)
        return c
    return R.advance(T, until=until, tick=tick)


def stats(R, t0, t1=None, z_cmd=1.0):
    t = R.arr("t"); t1 = t1 or t[-1]; m = (t >= t0) & (t <= t1)
    a = lambda k: R.arr(k)[m]
    if "est_x" in R.rec:                         # positions relative to the controller's own origin (where it started integrating the flow): origin = truth minus estimate at the start of the window
        i0 = int(np.argmax(m)); ox = float(R.arr("x")[i0] - R.arr("est_x")[i0]); oy = float(R.arr("y")[i0] - R.arr("est_y")[i0])
        a = lambda k, a0=a: (a0(k) - ox if k == "x" else (a0(k) - oy if k == "y" else a0(k)))
    out = dict(x_rms=float(np.sqrt(np.mean(a("x") ** 2))), y_rms=float(np.sqrt(np.mean(a("y") ** 2))), x_std=float(np.std(a("x"))), y_std=float(np.std(a("y"))), x_mean=float(np.mean(a("x"))), y_mean=float(np.mean(a("y"))), xy_max=float(np.max(np.hypot(a("x"), a("y")))), xy_end=float(math.hypot(a("x")[-1], a("y")[-1])),
               tilt_max_deg=float(np.max(a("tilt_deg"))), tilt_rms_deg=float(np.sqrt(np.mean(a("tilt_deg") ** 2))), z_mean=float(np.mean(a("z")) - R_BALL), z_err_rms=float(np.sqrt(np.mean((a("z") - R_BALL - z_cmd) ** 2))),
               steer_max_deg=float(max(np.max(np.abs(a("steerx"))), np.max(np.abs(a("steery"))))), steer_frac_max=float(max(np.max(np.abs(a("steerx"))), np.max(np.abs(a("steery")))) / STAGE_MAX_DEG),
               torque_max=float(max(np.max(np.abs(a("tauA"))), np.max(np.abs(a("tauB"))))), torque_mean_A=float(np.mean(np.abs(a("tauA")))), torque_mean_B=float(np.mean(np.abs(a("tauB")))),
               ibus_max=float(max(np.max(a("ibusA")), np.max(a("ibusB")))), ibus_mean=float(np.mean(a("ibusA") + a("ibusB"))), rpm_A=float(np.mean(np.abs(a("wA"))) * 30 / math.pi), rpm_B=float(np.mean(np.abs(a("wB"))) * 30 / math.pi),
               yaw_end_deg=float(a("yaw_deg")[-1]), yaw_rate_rms=0.0,
               pin_max_N={f"a{k}_j{j}": float(np.max(a(f"a{k}_F{j}"))) for k in (0, 1) for j in R.p.arms[k]["joints"] if f"a{k}_F{j}" in R.rec and j in (1, 2, 3)})
    return out


def run_takeoff(seed=1, mu=0.6, incidence=None, tag="takeoff", T_total=30.0, z=1.0, save=True, polar=None, xml=None):
    p, R, ap = make(tag, seed=seed, mu=mu, incidence=incidence, polar=polar, xml=xml)
    R.esc_cmd = {g: dict(mode=1, omega_cmd=200.0 * math.pi / 30.0, torque_limit=3.6, arm=True) for g in "AB"}
    ap.cmd = dict(pos=(0.0, 0.0), z=z, psi=0.0, land=False)
    t_lift = {}
    def until(r):
        if ap.s.mode >= 2 and "lift" not in t_lift: t_lift["lift"] = r.p.t - t0
        return False
    t0 = p.t
    ok = fly(R, ap, T_total, until=until)
    res = dict(t_lift_s=t_lift.get("lift"), z_end=float(R.arr("z")[-1] - R_BALL), lifted=("lift" in t_lift), seed=seed, mu=mu, incidence=incidence)
    tl = t0 + (t_lift["lift"] if "lift" in t_lift else T_total)
    tt = R.arr("t"); i_l = np.searchsorted(tt, tl)
    res["tilt_max_lift_deg"] = float(np.max(R.arr("tilt_deg")[max(0, i_l - 50):]))
    res["blade_zmin_after_lift_mm"] = float(np.min(R.arr("blade_zmin")[i_l:]) * 1e3) if i_l < len(tt) else None
    res["drift_3s_m"] = float(max(np.hypot(R.arr("x")[i_l:i_l + 300], R.arr("y")[i_l:i_l + 300]))) if i_l < len(tt) else None
    j = np.searchsorted(tt, tt[-1] - 8.0)
    res["z_reach_s"] = None
    zz = R.arr("z") - R_BALL; idx = np.where(zz > 0.9)[0]
    if len(idx): res["z_reach_s"] = float(tt[idx[0]] - t0)
    res["hover_last8"] = stats(R, tt[j])
    res["rotor_A_rpm_mode"] = float(np.max(np.abs(R.arr("wA"))) * 30 / math.pi)
    res["torque_peak_Nm"] = float(max(np.max(np.abs(R.arr("tauA"))), np.max(np.abs(R.arr("tauB")))))
    if save:
        R.save(tag); pickle.dump((p.snapshot(), dict(s=ap.s.__dict__, origin=(float(R.arr("x")[i_l]), float(R.arr("y")[i_l])) if i_l < len(tt) else (0.0, 0.0))), open(SNAP_HOV, "wb"))
    return p, R, ap, res


def restore_hover(case, seed=1, **kw):
    p, R, ap = make(case, seed=seed, from_snap=SNAP_HOV if False else SNAP_DEP, **kw)
    return p, R, ap


def load_hover(case, seed=1, mu=0.6, incidence=None, cg=(0.0, 0.0), polar=None, xml=None):
    snap, st = pickle.load(open(SNAP_HOV, "rb"))
    p = mkplant(mu=mu, incidence=incidence, polar=polar, xml=xml or PAD_XML)
    p.restore(snap, seed=seed)
    qa = p.q_adr("Ffree")
    ox = float(p.d.qpos[qa]) - st["s"]["pos"][0]; oy = float(p.d.qpos[qa + 1]) - st["s"]["pos"][1]       # scenario set-up: the point where the controller started integrating the flow (its position origin) becomes the world origin of the case
    p.d.qpos[qa] -= ox; p.d.qpos[qa + 1] -= oy; mujoco.mj_forward(p.m, p.d)
    if cg != (0.0, 0.0): p.set_cg_error(*cg)
    R = Run(p, case, rec_every=0.01); extras(R)
    ap = AP.Autopilot(torque_limit=float(CCFG.CFG.get("esc_limit", 3.6))); ap.s.__dict__.update(st["s"])
    ap.cmd = dict(pos=(0.0, 0.0), z=1.0, psi=0.0, land=False)
    R.esc_cmd = {g: dict(mode=1, omega_cmd=0.0, torque_limit=3.6, arm=True) for g in "AB"}
    ex = R.extra
    ex["mode"] = lambda pp, s: ap.s.mode; ex["cgx"] = lambda pp, s: ap.out[2]; ex["cgy"] = lambda pp, s: ap.out[3]
    ex["omA_cmd"] = lambda pp, s: ap.out[0]; ex["omB_cmd"] = lambda pp, s: ap.out[1]
    ex["est_z"] = lambda pp, s: ap.s.z; ex["est_th0"] = lambda pp, s: ap.s.th[0]; ex["est_th1"] = lambda pp, s: ap.s.th[1]
    ex["steerx"] = lambda pp, s: s["servo"]["steer.x"]["pos_deg"]; ex["steery"] = lambda pp, s: s["servo"]["steer.y"]["pos_deg"]
    bt = [b for b in range(p.m.nbody) if (mujoco.mj_id2name(p.m, mujoco.mjtObj.mjOBJ_BODY, b) or "").endswith(("_seg9", "_seg6"))]
    ex["blade_zmin"] = lambda pp, s: float(min(pp.d.xpos[b][2] for b in bt))
    ex["est_x"] = lambda pp, s: ap.s.pos[0]; ex["est_y"] = lambda pp, s: ap.s.pos[1]
    return p, R, ap


def verdict_takeoff(R, res, tag="H0"):
    R.check(f"{tag} take-off: lifts and reaches 0.9 m within 25 s of the first command", res["lifted"] and res["z_reach_s"] is not None and res["z_reach_s"] < 25.0, f"lift at {res['t_lift_s']}, 0.9 m at {res['z_reach_s']} s, z end {res['z_end']:.2f} m")
    R.check(f"{tag} tilt below 12 deg during the lift, blades clear of the floor, drift below 0.5 m", res["tilt_max_lift_deg"] < 12.0 and (res["blade_zmin_after_lift_mm"] or 0) > 0.0 and (res["drift_3s_m"] or 9) < 0.5,
            f"tilt {res['tilt_max_lift_deg']:.1f} deg, blade tip height min {res['blade_zmin_after_lift_mm']} mm, drift {res['drift_3s_m']}")


def case_takeoff():
    p, R, ap, res = run_takeoff(tag="takeoff" + TAG)
    verdict_takeoff(R, res)
    h = res["hover_last8"]
    R.check("H1 hold (last 8 s of the take-off run): xy rms below 0.15 m, tilt max below 6 deg, stage below 80 %, torque below 3.6 N m, bus below 80 A",
            max(h["x_rms"], h["y_rms"]) < 0.15 and h["tilt_max_deg"] < 6.0 and h["steer_frac_max"] < 0.8 and h["torque_max"] < 3.6 and h["ibus_max"] < 80.0,
            f"rms {h['x_rms']:.3f}/{h['y_rms']:.3f} m, tilt {h['tilt_max_deg']:.1f} deg, stage {100 * h['steer_frac_max']:.0f} %, torque {h['torque_max']:.2f} N m, bus {h['ibus_max']:.1f} A")
    res["checks"] = R.checks; res["events"] = R.events
    write_json(f"S4_takeoff{TAG}.json", res)
    return res


def case_hold(T=12.0):
    p, R, ap = load_hover("hold")
    R.advance(0.0); fly(R, ap, T)
    h = stats(R, 2.0 + R.arr("t")[0])
    R.check("H1 hold 10 s at 1.0 m: xy rms below 0.15 m, tilt max below 6 deg, stage below 80 %, torque below 3.6 N m, bus below 80 A",
            max(h["x_rms"], h["y_rms"]) < 0.15 and h["tilt_max_deg"] < 6.0 and h["steer_frac_max"] < 0.8 and h["torque_max"] < 3.6 and h["ibus_max"] < 80.0,
            f"rms {h['x_rms']:.3f}/{h['y_rms']:.3f} m (about the mean: {h['x_std']:.3f}/{h['y_std']:.3f}), tilt {h['tilt_max_deg']:.1f} deg, stage {100 * h['steer_frac_max']:.0f} %, torque {h['torque_max']:.2f} N m, bus {h['ibus_max']:.1f} A, z err rms {h['z_err_rms']:.3f} m")
    R.save("S4_hold"); write_json("S4_hold.json", dict(stats=h, checks=R.checks))
    return h


def case_impulse(T=14.0):
    p, R, ap = load_hover("impulse")
    kick = lambda r, a: r.p.kick(dv=(0.15, 0, 0), dw_body=(-0.4, 0.6, 0.0))
    fly(R, ap, T, events=[(3.0, kick)])
    t0 = R.arr("t")[0] + 3.0
    h = stats(R, t0)
    tt = R.arr("t"); xy = np.hypot(R.arr("x"), R.arr("y")); back = np.where((xy < 0.1) & (tt > t0 + 0.5))[0]
    t_back = float(tt[back[0]] - t0) if len(back) else None
    R.check("H2 tap (q +0.6, p -0.4 rad/s, u +0.15 m/s): peak tilt below 15 deg, back within 0.1 m inside 8 s", h["tilt_max_deg"] < 15.0 and t_back is not None and t_back < 8.0,
            f"peak tilt {h['tilt_max_deg']:.1f} deg, peak excursion {h['xy_max']:.2f} m, back within 0.1 m at {t_back} s, stage max {100 * h['steer_frac_max']:.0f} %")
    R.save("S4_impulse"); write_json("S4_impulse.json", dict(stats=h, t_back=t_back, checks=R.checks))
    return h


def case_draught(speeds=(0.3, 1.0), T=18.0, tag=""):
    out = {}
    for u in speeds:
        p, R, ap = load_hover(f"draught{u}")
        wf = lambda t, u=u: (u if t > 3.0 else 0.0, 0.0, 0.0)
        fly(R, ap, T, wind_fn=wf)
        t0 = R.arr("t")[0] + 3.0
        h = stats(R, t0); out[u] = h
        lim_ok = h["tilt_max_deg"] < 20.0 and h["xy_max"] < 1.5 and (u > 0.5 or h["steer_frac_max"] < 0.9)
        R.check(f"H3 draught {u} m/s from 3 s: tilt below 20 deg, excursion below 1.5 m" + (", stage below 90 %" if u <= 0.5 else ""), lim_ok,
                f"tilt max {h['tilt_max_deg']:.1f} deg, excursion {h['xy_max']:.2f} m (end {h['xy_end']:.2f}), stage max {100 * h['steer_frac_max']:.0f} %, z err rms {h['z_err_rms']:.2f} m, z end {R.arr('z')[-1] - R_BALL:.2f} m")
        out[u]["checks"] = R.checks; R.save(f"S4_draught_{u}")
    write_json(f"S4_draught{tag}.json", out)
    return out


def case_yaw(T=12.0):
    p, R, ap = load_hover("yaw")
    cf = lambda t: dict(pos=(0.0, 0.0), z=1.0, psi=0.0 if t < 3.0 else math.radians(90.0), land=False)
    fly(R, ap, T, cmd_fn=cf)
    tt = R.arr("t"); yaw = R.arr("yaw_deg"); t0 = tt[0] + 3.0
    reach = np.where(np.abs(yaw - 90.0) < 5.0)[0]; t_r = float(tt[reach[0]] - t0) if len(reach) else None
    h = stats(R, t0)
    R.check("H4 yaw step 90 deg: within 5 deg in 6 s, tilt below 6 deg", t_r is not None and t_r < 6.0 and h["tilt_max_deg"] < 6.0, f"reached at {t_r} s, final yaw {yaw[-1]:.1f} deg, tilt max {h['tilt_max_deg']:.1f} deg, xy excursion {h['xy_max']:.2f} m")
    R.save("S4_yaw"); write_json("S4_yaw.json", dict(stats=h, t_reach=t_r, checks=R.checks))
    return h


def case_cg(errs=(0.001, 0.002), T=16.0, tag=""):
    out = {}
    for e in errs:
        p, R, ap = load_hover(f"cg{e}", cg=(e * 0.8, -e * 0.6))
        if CCFG.CFG.get("trim0"): ap.s.trim = [1e-3 * float(v) for v in CCFG.CFG["trim0"][str(e)]]      # second flight: the CG trim learned in the first one (mm, body axes), stored in flash by the host
        fly(R, ap, T)
        t0 = R.arr("t")[0] + 6.0
        h = stats(R, t0); out[e] = h
        h["trim_end_mm"] = [1e3 * float(v) for v in ap.s.trim]; h["ith_end"] = [float(v) for v in ap.s.ith]      # learned CG trim and integrator at the end (stage 6)
        R.check(f"H5 CG error {e * 1e3:.0f} mm (x {e * 0.8e3:.1f}, y {-e * 0.6e3:.1f} mm): tilt below 10 deg, stage below 95 %", h["tilt_max_deg"] < 10.0 and h["steer_frac_max"] < 0.95,
                f"tilt max {h['tilt_max_deg']:.1f} deg, stage max {100 * h['steer_frac_max']:.0f} %, xy rms {h['x_rms']:.2f}/{h['y_rms']:.2f} m, xy max {h['xy_max']:.2f} m")
        out[e]["checks"] = R.checks; R.save(f"S4_cg{tag}_{e}")
    write_json(f"S4_cg{tag}.json", out)
    return out


def case_incid0():
    p, R, ap, res = run_takeoff(incidence=0.0, tag="S4_incid0", T_total=24.0, save=False)
    h = res["hover_last8"]
    R.check("H6 incidence 0 deg (rev 5 CAD): lifts off with the 3.6 N m ESC limit (information)", res["lifted"], f"lifted {res['lifted']}, z end {res['z_end']:.2f} m, torque peak {res['torque_peak_Nm']:.2f} N m, rotor speed max {res['rotor_A_rpm_mode']:.0f} rpm")
    R.save("S4_incid0"); res["checks"] = R.checks; write_json("S4_incid0.json", res)
    return res


def case_landing(mu=0.6, tag="landing", T=40.0, pad="bare", centre=False, seed=1, save=True):
    """centre=True: the pad is centred under the vehicle's truth position at the start of the case (a perfectly placed bowl). Otherwise the pad stays at the world origin and the hover point is offset from it by the take-off drift (0.19 m here)."""
    p, R, ap = load_hover(tag, mu=mu, xml=PADS[pad], seed=seed)
    if centre and p.pad_geom >= 0:
        tr = p.truth(); p.m.geom_pos[p.pad_geom, 0] = float(tr["pos"][0]); p.m.geom_pos[p.pad_geom, 1] = float(tr["pos"][1]); mujoco.mj_forward(p.m, p.d)
    ct = dict(t=None, vz=None, tilt=None, slide=None)
    def land(r, a): a.cmd = dict(pos=(0.0, 0.0), z=1.0, psi=0.0, land=True)
    t_land = 2.0
    def until(r):
        if ct["t"] is None and r.p.d.ncon > 0:
            # first ball-floor contact
            for i in range(r.p.d.ncon):
                c = r.p.d.contact[i]
                if (r.p.floor_geom in (c.geom1, c.geom2) or (r.p.pad_geom >= 0 and r.p.pad_geom in (c.geom1, c.geom2))) and (c.geom1 in r.p.ball_geoms or c.geom2 in r.p.ball_geoms):
                    ct["t"] = r.p.t; ct["vz"] = float(r.p.truth()["v_world"][2]); ct["tilt"] = float(r.arr("tilt_deg")[-1]); ct["x"] = (float(r.p.truth()["pos"][0]), float(r.p.truth()["pos"][1])); break
        return ct["t"] is not None and r.p.t > ct["t"] + 4.0
    fly(R, ap, T, events=[(t_land, land)], until=until)
    xe = R.arr("x")[-1]; ye = R.arr("y")[-1]
    slide = math.hypot(xe - ct["x"][0], ye - ct["x"][1]) if ct["t"] is not None else None
    blade_strike = float(max(np.max(R.arr(f"a{k}_foot_F")) for k in range(4)))
    res = dict(touchdown=ct, slide_m=slide, blade_force_peak_N=blade_strike, tilt_end_deg=float(R.arr("tilt_deg")[-1]), z_end=float(R.arr("z")[-1] - R_BALL), mu=mu)
    if mu >= 0.5:
        R.check("L1 landing on mu 0.6: touch-down speed below 0.5 m/s, tilt below 10 deg, blade strike below 20 N, slide below 0.3 m", ct["t"] is not None and abs(ct["vz"]) < 0.5 and ct["tilt"] < 10.0 and blade_strike < 20.0 and (slide or 9) < 0.3,
                f"touch-down {ct['vz']} m/s, tilt {ct['tilt']}, blade force peak {blade_strike:.1f} N, slide {slide}, end tilt {res['tilt_end_deg']:.1f} deg")
    else:
        R.check("L2 landing on a slick floor (mu 0.05): reported", ct["t"] is not None, f"touch-down {ct['vz']} m/s, tilt {ct['tilt']}, slide {slide} m, end tilt {res['tilt_end_deg']:.1f} deg, blade force {blade_strike:.1f} N")
    res["seed"] = seed; res["checks"] = R.checks
    if save: R.save(f"S5_{tag}"); write_json(f"S5_{tag}.json", res)
    return res


PADS = dict(bare=os.path.join(PHYS, "mjcf", "cephalo0_phys.xml"), cup=os.path.join(PHYS, "mjcf", "cephalo0_phys_cup.xml"), bowl=os.path.join(PHYS, "mjcf", "cephalo0_phys_bowl.xml"))


def case_takeoff_bare(seeds=(1, 2, 3), mu=0.6):
    """belly take-off from the bare floor (no launch cup), several noise seeds: how often does the ball stay under the rotors?"""
    out = {}
    for sd in seeds:
        tag = f"S5_takeoff_bare_mu{mu}_seed{sd}"
        p, R, ap, res = run_takeoff(seed=sd, mu=mu, tag=tag, T_total=30.0, save=False, xml=PADS["bare"])
        R.check(f"T1 bare floor mu {mu} seed {sd}: lifts, tilt below 12 deg, drift below 0.5 m (information: the flight study says it topples)", res["lifted"] and res["tilt_max_lift_deg"] < 12.0 and (res["drift_3s_m"] or 9) < 0.5,
                f"lifted {res['lifted']}, tilt max {res['tilt_max_lift_deg']:.1f} deg, drift {res['drift_3s_m']}, z end {res['z_end']:.2f} m, rolled to {float(R.arr('x')[-1]):.1f}, {float(R.arr('y')[-1]):.1f} m")
        R.save(tag); res["checks"] = R.checks; out[sd] = res
    write_json(f"S5_takeoff_bare_mu{mu}.json", out)
    return out


CASES = dict(draught1=lambda: case_draught((1.0,), tag="_1"), cg3=lambda: case_cg((0.003,), tag="_3"), draught_hi=lambda: case_draught((1.5, 2.0), tag="_hi"), cg_hi=lambda: case_cg((0.003, 0.004), tag="_hi"), takeoff=case_takeoff, hold=case_hold, impulse=case_impulse, draught=case_draught, yaw=case_yaw, cg=case_cg, incid0=case_incid0, landing=lambda: case_landing(0.6, "landing_bare", pad="bare"), slick=lambda: case_landing(0.05, "landing_bare_slick", pad="bare"),
             land_cup=lambda: case_landing(0.6, "landing_cup", pad="cup"), land_bowl=lambda: case_landing(0.6, "landing_bowl", pad="bowl"), land_bowl_slick=lambda: case_landing(0.05, "landing_bowl_slick", pad="bowl"), land_bowl_c=lambda: case_landing(0.6, "landing_bowl_centred", pad="bowl", centre=True),
             bare=case_takeoff_bare, bare_slick=lambda: case_takeoff_bare((1,), 0.05))


def _spread(rows, keys):
    out = {}
    for k in keys:
        v = [r[k] for r in rows if r.get(k) is not None]
        if v: out[k] = dict(mean=float(np.mean(v)), std=float(np.std(v)), min=float(np.min(v)), max=float(np.max(v)), n=len(v))
    return out


def case_seeds(kind="takeoff", seeds=(1, 2, 3, 4, 5)):
    """stage 6: the same scenario with several noise seeds (the plant restore() re-seeds the sensor noise and the rotor imbalance phase).  kind: takeoff (launch cup) | land_bare | land_cup | land_bowl"""
    rows = []
    for sd in seeds:
        t0 = time.time()
        if kind == "takeoff":
            p, R, ap, res = run_takeoff(seed=sd, tag=f"takeoff_seed{sd}", save=False)
            h = res["hover_last8"]
            rows.append(dict(seed=sd, lifted=res["lifted"], t_lift=res["t_lift_s"], tilt_lift_deg=res["tilt_max_lift_deg"], drift3_m=res["drift_3s_m"], blade_zmin_mm=res["blade_zmin_after_lift_mm"], reach_s=res["z_reach_s"], hold8_x_rms=h["x_rms"], hold8_y_rms=h["y_rms"], hold8_tilt_deg=h["tilt_max_deg"], stage_frac=h["steer_frac_max"]))
        else:
            pad = dict(land_bare="bare", land_cup="cup", land_bowl="bowl")[kind]
            r = case_landing(0.6, f"{kind}_seed{sd}", pad=pad, seed=sd, save=False)
            td = r["touchdown"]
            rows.append(dict(seed=sd, touched=td["t"] is not None, vz=td["vz"], tilt_deg=td["tilt"], slide_m=r["slide_m"], blade_force_N=r["blade_force_peak_N"], end_tilt_deg=r["tilt_end_deg"]))
        print(f"   {kind} seed {sd}: {rows[-1]}  ({time.time() - t0:.0f} s)", flush=True)
    keys = [k for k in rows[0] if k not in ("seed", "lifted", "touched")]
    write_json(f"S4_seeds_{kind}.json", dict(kind=kind, rows=rows, spread=_spread(rows, keys)))
    return rows


CASES.update(seeds_takeoff=lambda: case_seeds("takeoff"), seeds_land_bare=lambda: case_seeds("land_bare"), seeds_land_cup=lambda: case_seeds("land_cup"), seeds_land_bowl=lambda: case_seeds("land_bowl"))

if __name__ == "__main__":
    which = sys.argv[1].split(",") if len(sys.argv) > 1 else list(CASES)
    for w in which:
        t0 = time.time(); print(f"== {w}", flush=True); CASES[w](); print(f"   {w}: {time.time() - t0:.0f} s wall", flush=True)
