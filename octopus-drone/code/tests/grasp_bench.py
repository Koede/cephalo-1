"""hand3 grasp bench, generalised (2026-11-14): the contact model and bar test of hand3_mj.py (the project's bench, copied here
unchanged) with the finger drive, springs, pull order and hold forces as PARAMETERS, so that hub C and the "C2" routing can be
compared and tuned on the same bench.

Geometry, masses, collision shapes, solver options and the test protocol are those of hand3_mj.py (hand_xml() is called from
it; bench_model() / capacity() are re-stated here only because the tendons, the actuators and the closing sequence differ):
  one hand, a bar lying on the heel between the two finger pairs; the fingers close under a force cap in T_CLOSE = 0.5 s, the
  rings are then frozen (hold) and from t = 1.0 s a wrench on the bar is ramped until the bar has moved 3 mm or turned 5 deg.

Routings (per finger; a cord = fixed tendon, length = sum of lever x joint angle; one-way, TPU link stiffness in series):
  "C"  (hub C)  BASE ring cord: lag pin (E_LAG) + K1.            CURL ring cord: K2 + K3.
  "C2"          BASE ring cord: lag pin (E_LAG) + K1 + K3 (it passes K2 on the pin axis: no torque there).  CURL ring cord: K2.
Pull order while closing (s = t / T_CLOSE):
  "base_first"  base ring 0 -> full in s 0..0.5, curl ring in s 0.45..1      (hub C bench as shipped; C2: "hook first")
  "curl_first"  curl ring 0 -> full in s 0..0.5, base ring in s 0.45..1      (C2: "wrap first")
  "together"    both rings 0 -> full in s 0..1 (the force ratio is cap_b : cap_c)
Each ring is wound towards its full-fold position; a cord stops pulling harder at cap x rated (per finger).  At hold the ring
is frozen where the mean of its four cords is, plus hold x rated / k of link stretch; it then resists up to servo stall.
Units here: m, N, N m, rad unless a name says mm / deg."""
import os, sys, json, copy
import numpy as np
import mujoco
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import hand3_mj as HM                      # the project's bench: geometry + collision model (hub C constants from hand3/hand3_hubc.json)
H = HM.H
MM = 1e-3
F_STALL, F_RATED = HM.FB_STALL, HM.FB_RATED          # per finger, both rings: 95.5 / 31.9 N (STS3215 on a 4 mm spool, eta 0.52, / 4)
STRETCH_MM = 2.0                                     # TPU link stretch allowed for in the ring travel
T_CLOSE, T_LOAD = 0.5, 1.0

# ---------------------------------------------------------------------------------------------- parameter sets
HUB_C = dict(name="hub C (as built)", routing="C", lever=[6.0, 4.0, 3.0], e_lag=2.5, ext=[0.02, 0.004, 0.02], lag_spring=0.006,
             order="base_first", cap=[0.7, 0.7], hold=[0.7, 0.7], k=[27.5, 24.9], open_k1=35.0)
DEFAULTS = dict(HUB_C, mu=0.8, dy_mm=0.0, yaw_deg=0.0, multiccd=False, impratio=10.0, noslip=0, solimp="0.9 0.95 0.001", rate_scale=1.0, ext_rate=0.01, lag_rate=0.02, lag_stop=H.SPREAD_MAX,
                fold_max=list(H.FOLD_MAX), t_close=T_CLOSE)
BARS = {"D20": 0.010, "D28": 0.014, "D38": 0.019}
TESTS = dict(pull=([1, 0, 0, 0, 0, 0], 8.0, "N"), along=([0, 0, 1, 0, 0, 0], 4.0, "N"), lever=([0, 0, 0, 0, 1, 0], 0.15, "N m"),
             twist=([0, 0, 0, 1, 0, 0], 0.15, "N m"), across=([0, 1, 0, 0, 0, 0], 8.0, "N"), roll=([0, 0, 0, 0, 0, 1], 0.05, "N m"),
             push=([-1, 0, 0, 0, 0, 0], 20.0, "N"))
TEST_NAMES = dict(pull="pull off the heel", along="along the bar", lever="lever (cantilever)", twist="twist about the rotor axis",
                  across="across", roll="roll about the bar", push="push on the heel")


def params(**kw):
    p = copy.deepcopy(DEFAULTS); p.update(copy.deepcopy(kw)); return p


def cords(p):
    """Joint coefficients (m) of the two cords: lists of (joint suffix, lever).  'l' = lag, 0 / 1 / 2 = K1 / K2 / K3."""
    L = [x * MM for x in p["lever"]]; e = p["e_lag"] * MM
    if p["routing"] == "C": return [("l", e), (0, L[0])], [(1, L[1]), (2, L[2])]
    if p["routing"] == "C2": return [("l", e), (0, L[0]), (2, L[2])], [(1, L[1])]
    raise ValueError(p["routing"])


def _stops(p):
    return {"l": np.radians(p["lag_stop"]), 0: np.radians(p["fold_max"][0]), 1: np.radians(p["fold_max"][1]), 2: np.radians(p["fold_max"][2])}


def full_travel_mm(p):
    """Ring travel with every joint of the cord at its stop + the link stretch (the worst case the stack must allow)."""
    fm = _stops(p)
    return [float(sum(c * fm[j] for j, c in cd) / MM + STRETCH_MM) for cd in cords(p)]


# ---------------------------------------------------------------------------------------------- model
def model(p, r_bar, m_bar=0.2, L=0.30):
    HM.LAG_SPRING = p["lag_spring"]; HM.EXT_K1, HM.EXT_K2, HM.EXT_K3 = p["ext"]; HM.MU = p["mu"]
    HM.CT = 'contype="4" conaffinity="0" condim="4" friction="%.2f 0.004 0.0001"' % p["mu"]
    hx = HM.hand_xml(0)
    if p["ext_rate"] != 0.01 or p["lag_rate"] != 0.02 or list(p["fold_max"]) != list(H.FOLD_MAX):
        raise NotImplementedError("spring rates and joint stops are those of hand3_mj.hand_xml")
    cb, cc = cords(p)
    jn = lambda k, j: f"h3_0_l{k}" if j == "l" else f"h3_0_f{k}_{j}"
    ten = "<tendon>" + "".join(f'<fixed name="tb{k}">' + "".join(f'<joint joint="{jn(k, j)}" coef="{c}"/>' for j, c in cb) + "</fixed>"
                               f'<fixed name="tc{k}">' + "".join(f'<joint joint="{jn(k, j)}" coef="{c}"/>' for j, c in cc) + "</fixed>" for k in range(4)) + "</tendon>"
    act = "".join(f'<position name="b{k}" tendon="tb{k}" kp="{p["k"][0] * 1e3:.1f}" forcerange="0 {F_STALL:.1f}" forcelimited="true" ctrlrange="-0.01 0.06"/>'
                  f'<position name="c{k}" tendon="tc{k}" kp="{p["k"][1] * 1e3:.1f}" forcerange="0 {F_STALL:.1f}" forcelimited="true" ctrlrange="-0.01 0.06"/>' for k in range(4))
    yaw = np.radians(p["yaw_deg"]) / 2
    xml = f"""<mujoco><option timestep="0.0004" gravity="0 0 0" integrator="implicitfast" cone="elliptic" impratio="{p["impratio"]:g}" noslip_iterations="{int(p["noslip"])}">{'<flag multiccd="enable"/>' if p["multiccd"] else ''}</option>
<default><geom solref="0.004 1" solimp="{p["solimp"]}" friction="0.8 0.01 0.001"/><joint limited="true"/></default>
<worldbody><body name="pod0"><geom type="sphere" size="0.005" contype="0" conaffinity="0"/>{hx}</body>
<body name="bar" pos="{HM.ZHEEL + r_bar + 0.0005:.5f} {p["dy_mm"] * MM:.5f} 0" quat="{np.cos(yaw):.6f} {np.sin(yaw):.6f} 0 0"><freejoint name="barj"/>
<geom name="bar" type="cylinder" fromto="0 0 {-L / 2} 0 0 {L / 2}" size="{r_bar}" mass="{m_bar}" contype="0" conaffinity="4" condim="4" friction="{p["mu"]} 0.004 0.0001"/></body>
</worldbody>{ten}<actuator>{act}</actuator></mujoco>"""
    return mujoco.MjModel.from_xml_string(xml)


class Hand:
    """Ring controller: open -> close (pull order, force caps) -> hold."""
    def __init__(self, m, d, p):
        self.m, self.d, self.p = m, d, p
        self.qa = np.array([[m.joint(f"h3_0_f{k}_{j}").qposadr[0] for j in range(3)] for k in range(4)])
        self.la = np.array([m.joint(f"h3_0_l{k}").qposadr[0] for k in range(4)])
        self.ub = np.array([m.actuator(f"b{k}").id for k in range(4)]); self.uc = np.array([m.actuator(f"c{k}").id for k in range(4)])
        self.tb = np.array([m.tendon(f"tb{k}").id for k in range(4)]); self.tc = np.array([m.tendon(f"tc{k}").id for k in range(4)])
        self.kb, self.kc = p["k"][0] * 1e3, p["k"][1] * 1e3
        cb, cc = cords(p); fm = _stops(p)
        op = {"l": np.radians(p["lag_stop"]), 0: np.radians(p["open_k1"]), 1: 0.0, 2: 0.0}
        self.b0 = sum(c * op[j] for j, c in cb); self.b1 = sum(c * fm[j] for j, c in cb) + 0.004        # base ring: open, full (+ 4 mm: the cap stops it)
        self.c0 = sum(c * op[j] for j, c in cc); self.c1 = sum(c * fm[j] for j, c in cc) + 0.004
        self.held = False

    def set_open(self):
        d, p = self.d, self.p
        d.qpos[self.la] = np.radians(p["lag_stop"]); d.qpos[self.qa] = np.radians(np.tile([p["open_k1"], 0.0, 0.0], (4, 1)))
        d.ctrl[self.ub] = self.b0 + 0.6 * F_RATED / self.kb; d.ctrl[self.uc] = self.c0          # base ring part-way down: spread, K1 half open

    def close(self, s):
        m, d, p = self.m, self.d, self.p
        m.actuator_forcerange[self.ub, 1] = p["cap"][0] * F_RATED; m.actuator_forcerange[self.uc, 1] = p["cap"][1] * F_RATED
        first, second = min(s / 0.5, 1.0), float(np.clip((s - 0.45) / 0.55, 0, 1))
        ub_, uc_ = dict(base_first=(first, second), curl_first=(second, first), together=(s, s))[p["order"]]
        d.ctrl[self.ub] = self.b0 + ub_ * (self.b1 - self.b0); d.ctrl[self.uc] = self.c0 + uc_ * (self.c1 - self.c0)

    def hold(self):
        m, d, p = self.m, self.d, self.p
        d.ctrl[self.ub] = d.ten_length[self.tb].mean() + p["hold"][0] * F_RATED / self.kb; m.actuator_forcerange[self.ub, 1] = F_STALL
        d.ctrl[self.uc] = d.ten_length[self.tc].mean() + p["hold"][1] * F_RATED / self.kc; m.actuator_forcerange[self.uc, 1] = F_STALL
        self.held = True

    def forces(self):
        return np.stack([self.d.actuator_force[self.ub], self.d.actuator_force[self.uc]], 1)             # (4, 2) N: base cord, curl cord

    def lengths_mm(self):
        return np.stack([self.d.ten_length[self.tb], self.d.ten_length[self.tc]], 1) / MM                 # (4, 2)

    def pose_deg(self):
        return np.degrees(self.d.qpos[self.qa]), np.degrees(self.d.qpos[self.la])


def touching(m, d):
    """Which hand parts touch the bar: counts of phalanx boxes by knuckle index (p1, p2, p3), knuckle barrels, heel contacts."""
    out = dict(p1=0, p2=0, p3=0, barrel=0, heel=0, hub=0)
    for i in range(d.ncon):
        c = d.contact[i]; g = c.geom1 if m.geom(c.geom2).name == "bar" else c.geom2; n = m.geom(g).name
        if n.endswith("_heel"): out["heel"] += 1
        elif n.endswith("_hub"): out["hub"] += 1
        elif "_b" in n: out["p" + str(int(n[-1]) + 1)] += 1
        else: out["barrel"] += 1
    return out


def run(p, r_bar, wrench, rate, t_max=6.0, lim_mm=3.0, lim_deg=5.0, ref=None, trace=False):
    """One bench case.  ref = a load of interest (the target): the bar motion and cord forces there are reported too."""
    m = model(p, r_bar); d = mujoco.MjData(m); F = Hand(m, d, p); bid = m.body("bar").id
    F.set_open(); mujoco.mj_forward(m, d)
    w = np.asarray(wrench, float); p0 = R0 = None; tc = p["t_close"]
    out = dict(limit=None, mode=None, rated=None, at_ref=None); fmax = np.zeros(2); lmax = np.zeros(2); rows = []
    while d.time < T_LOAD + t_max:
        t = d.time
        if t < tc: F.close(t / tc)
        elif not F.held: F.hold()
        d.xfrc_applied[bid] = 0
        if t < 0.9 * tc: d.xfrc_applied[bid, 0] = -2.0                  # the bar is pressed on the heel while the fingers close
        if t >= T_LOAD:
            f = F.forces(); ln = F.lengths_mm()
            if p0 is None:
                p0 = d.xpos[bid].copy(); R0 = d.xmat[bid].reshape(3, 3).copy(); fd, lg = F.pose_deg()
                out.update(fold=[float(x) for x in fd.mean(0)], fold_all=fd.round(1).tolist(), lag=[float(x) for x in lg], rest_force=f.round(2).tolist(),
                           rest_len_mm=ln.round(3).tolist(), touching=touching(m, d))
            mag = rate * (t - T_LOAD); d.xfrc_applied[bid] = w * mag
            dp = float(np.linalg.norm(d.xpos[bid] - p0) * 1e3)
            Re = d.xmat[bid].reshape(3, 3) @ R0.T; ang = float(np.degrees(np.arccos(np.clip((np.trace(Re) - 1) / 2, -1, 1))))
            fmax = np.maximum(fmax, f.max(0)); lmax = np.maximum(lmax, ln.max(0))
            if trace and len(rows) < 100000 and int(round((t - T_LOAD) / m.opt.timestep)) % 50 == 0: rows.append((mag, dp, ang, *f.max(0)))
            if out["rated"] is None and f.max() > F_RATED: out["rated"] = float(mag)
            if ref is not None and out["at_ref"] is None and mag >= ref: out["at_ref"] = dict(mm=dp, deg=ang, force=f.max(0).round(2).tolist())
            if dp > lim_mm or ang > lim_deg:
                out["limit"] = float(mag); out["mode"] = "3 mm" if dp > lim_mm else "5 deg"; break
        mujoco.mj_step(m, d)
    out["peak_force"] = fmax.round(2).tolist(); out["travel_mm"] = (lmax + STRETCH_MM).round(2).tolist()
    if trace: out["trace"] = rows
    return out


def case(a):
    """Worker for a process pool: (params, bar name, test name[, ref]) -> (bar, test, result)."""
    p, bar, test = a[:3]; ref = a[3] if len(a) > 3 else None
    w, rate, _ = TESTS[test]
    return bar, test, run(p, BARS[bar], w, rate * p["rate_scale"], t_max=6.0 / p["rate_scale"], ref=ref)
