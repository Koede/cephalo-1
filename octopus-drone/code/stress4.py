"""Electrical + mechanical overload monitor for Cephalo-1 rev 4 (stress4.py).

Runs the full-robot MuJoCo mission (sim4: stand -> walk -> take-off -> hover -> side hit -> radial hit -> landing) and,
every 2 ms, logs every quantity that can overload against its rating:

ELECTRICAL (est. unless a datasheet is named)
  * Servo current per servo from a DC-motor model fitted to the Feetech 12 V datasheets (STS3215: stall 2.94 N m at
    2.7 A, no-load 0.222 s/60 deg at 0.24 A; STS3250: stall 4.90 N m, stall current 3.6 A (est.), no-load 0.20 s/60 deg
    (est.)).  Copper loss R I^2 with I = I0 + |tau| / Kt, plus the mechanical power through the gears (eta 0.55, est.):
    motoring draws tau w / eta, back-driving returns tau w x eta to the bus (regeneration).
  * Per-arm daisy chain: the 8 arm servos share one 3-pin chain; the root connector carries the whole arm.  Rating 3 A
    per contact (Molex 5264-class, the Feetech servo connector).
  * 12 V servo bus: buck converter, bus capacitance 2 x 1000 uF (est.).  A buck cannot sink current, so regenerated
    energy charges the bus capacitors; bus voltage limit 12.6 V recommended / 14 V absolute (est.).
  * Claw-prop ESC current = P / V_pack, P = 10.75 W x T^1.5 (power4).  Rating: 45 A ESC.
  * EDF current = 11.2 W x T^1.5 / V_pack (power4; JP Hobby datasheet fit).  Rating: 130 A ESC (est. class).
  * Pack: power4 battery (6S 5000 mAh, 19 mOhm/pack), loaded voltage and C-rate.  Limits: 3.3 V/cell under load,
    35 C sustained (175 A, est. real-world for a '100C' pack), connector XT90 90 A continuous.
MECHANICAL
  * Servo torque / stall, gear-train load = (|tau| + rotor inertia x |joint acc|) / (3 x stall)  (as sim4).
  * Clutch slip / clutch travel (1.0 = on the hard stop).
  * Joint reaction force and bending moment at every joint (MuJoCo cfrc_int, moved to the joint axis), and the bending
    stress in the printed link cradle around the servo (rectangular PETG tube 29 x 39 mm, 2 mm wall, Z = 2770 mm^3, est.)
    against 20 MPa (printed PETG across layers, est.; ~40 % of bulk yield).
  * Joint radial force against the joint idler bearing (6800, C0 = 0.84 kN, used on the root clutch) and 623 (C0 0.22 kN,
    the smallest bearing in the clutch rocker).

Run (needs cephalo4, power4, sim4, poses4.json from the project; take-off v7 default):
  CEPH_J1=STS3250 [CEPH_PROP=xl|std] [CEPH_PACKS=1|2] [CEPH_CASE=mid|pess] python3 stress4.py
  CEPH_DROP=1.5 [CEPH_TOE_TC=0.010] ... python3 stress4.py        (motors cut at 1.5 m; TPU toe caps)
  -> stress4_<prop>_<packs>p_<case>[_drop..][_tpu].npz/.json, then python3 stress_plot.py
Other sims: Monitor(S) works on any S4.Sim-based object (chores4, quad4, fall4): call mon.log(d.time, dt) every few steps.
"""
import os, sys, json, time, numpy as np, mujoco
import cephalo4 as C
import power4 as PW

CASE = os.environ.get("CEPH_CASE", "mid")
PROP = os.environ.get("CEPH_PROP", "xl")          # xl = current build (7.5 in claw-props on 28xx), std = 6 in / 2207
PACKS = int(os.environ.get("CEPH_PACKS", 1))
DROP = os.environ.get("CEPH_DROP")                  # drop test: motors cut at this plate height (m), arms braced
# ---- configure the robot BEFORE sim4 reads it (mass, thrust ceilings)
C.M_POD += PW.PROPS[PROP]["dM_pod"]
C.M_BODY += PW.M_PACK * (PACKS - 1)
C.M_ARM = sum(v for _, v in C.arm_mass_table()); C.M_ROBOT = C.M_BODY + 8 * (C.M_ARM + C.M_WINCH); C.W_ROBOT = C.M_ROBOT * C.G
if PROP == "xl":
    os.environ["CEPH_FMAX"] = str(PW.claw_max("xl", 6 * 4.2 - 0.0))
import sim4 as S4
K_CLAW = PW.PROPS[PROP]["K"]
SOC0 = float(os.environ.get("CEPH_SOC", 1.0))
EVERY = 5                      # log every 5 sim steps (2 ms)

# ---------------------------------------------------------------- ratings / models
SERVO_EL = {  # stall torque, stall current, no-load current, no-load speed (rad/s at the output)
    "STS3215": (2.94, 2.7, 0.24, np.radians(60) / 0.222),
    "STS3250": (4.90, 3.6, 0.30, np.radians(60) / 0.200)}
V_BUS, ETA_G, I_LOGIC = 12.0, 0.55, 0.05
C_BUS = 2e-3
LIM = dict(arm_root_A=3.0, bus_V_rec=12.6, bus_V_abs=14.0, esc_A=45.0, edf_A=130.0, pack_A=175.0 * PACKS,
           cell_V=3.3, xt90_A=90.0, link_MPa=20.0, brg6800_N=840.0, brg623_N=220.0)
Z_LINK = 2.77e-6               # m^3 section modulus of the link cradle (est.)


def servo_params():
    Kt, R, I0, Ke = [], [], [], []
    for n in C.SERVO:
        ts, Is, i0, w0 = SERVO_EL[n]
        kt = ts / (Is - i0); r = V_BUS / Is
        Kt.append(kt); R.append(r); I0.append(i0)
    return np.array(Kt), np.array(R), np.array(I0)


KT, RS, I0 = servo_params()


def servo_power(tau, w):
    """Bus power (W) of each servo: logic + copper loss + mechanical through the gears (regen negative). tau, w (8, 8)."""
    I_m = np.abs(tau) / KT
    pm = tau * w
    mech = np.where(pm >= 0, pm / ETA_G, pm * ETA_G)
    return V_BUS * I_LOGIC + (I0 * V_BUS * 0 + RS * I_m ** 2) + mech, I_m


class Monitor:
    def __init__(self, S):
        self.S = S; m = S.m
        self.bat = PW.Battery(PACKS, SOC0)
        self.vbus = V_BUS
        # joint anchor bodies: torque transmitted into body b{i}_{k}'s subtree = load carried by joint k
        self.jb_body = np.array([[m.body(f"b{i}_{k}").id for k in range(C.NJ)] for i in range(8)])
        self.jb_jnt = np.array([[m.joint(f"q{i}_{k}b").id for k in range(C.NJ)] for i in range(8)])
        self.root = m.body("torso").id
        self.rows = []
        self.dq_prev = S.d.qvel.copy()
        self.t_imp = 1e9

    def joint_loads(self):
        m, d = self.S.m, self.S.d
        mujoco.mj_rnePostConstraint(m, d)
        ref = d.subtree_com[self.root]
        F = np.zeros((8, C.NJ)); M = np.zeros((8, C.NJ))
        for i in range(8):
            for k in range(C.NJ):
                b = self.jb_body[i, k]
                c = d.cfrc_int[b]                      # [torque, force] about ref, world frame
                f = c[3:]; tq = c[:3]
                pa = d.xanchor[self.jb_jnt[i, k]]; ax = d.xaxis[self.jb_jnt[i, k]]
                Ma = tq + np.cross(ref - pa, f)
                Mb = Ma - ax * (Ma @ ax)               # bending (perpendicular to the joint axis)
                F[i, k] = np.linalg.norm(f - ax * (f @ ax)); M[i, k] = np.linalg.norm(Mb)
        return F, M

    def log(self, t, dt_log):
        S = self.S; m, d = S.m, S.d
        tau = d.actuator_force.reshape(8, C.NJ) * 2          # joint-level torque (gear 2)
        w = (d.qvel[S.da] * 2).reshape(8, C.NJ)              # joint speed (A half-joint x 2)
        qacc = (d.qvel - self.dq_prev) / (S4.DT); self.dq_prev = d.qvel.copy()
        frc = np.abs(d.actuator_force.reshape(8, C.NJ))
        servo = frc / C.STALL
        gear = (frc + C.ARMATURE * np.abs(qacc[S.da]) * 2) / C.GEAR_LIMIT
        slip = np.zeros((8, C.NJ))
        for (i, k), qa in S.cq.items():
            slip[i, k] = abs(d.qpos[qa]) / C.CLUTCH_TRAVEL[k]
        Ps, Im = servo_power(frc * np.sign(tau), w)
        # bus: buck supplies the positive demand, regen charges the capacitors (buck cannot sink)
        P_net = Ps.sum() + 0.0
        E = max(0.5 * C_BUS * self.vbus ** 2 - P_net * dt_log, 0.5 * C_BUS * V_BUS ** 2)
        self.vbus = np.sqrt(2 * E / C_BUS)
        I_bus = max(P_net, 0) / V_BUS
        I_servo = np.maximum(Ps, 0) / V_BUS
        I_arm = I_servo.sum(1)
        # pack
        # replace power4's servo term with the detailed bus draw (buck 90 %)
        P_tot = PW.EDF_K * max(S.edf, 0) ** 1.5 + K_CLAW * np.sum(np.clip(S.fan, 0, None) ** 1.5) + max(P_net, 0) / PW.BUS_EFF + PW.P_AVIONICS
        Eo = self.bat.ocv(); disc = Eo * Eo - 4 * P_tot * self.bat.R
        V = (Eo + np.sqrt(max(disc, 0))) / 2; self.bat.V = V; self.bat.I = P_tot / V
        self.bat.soc -= self.bat.I * dt_log / 3600 / self.bat.cap
        I_esc = K_CLAW * np.clip(S.fan, 0, None) ** 1.5 / V
        I_edf = PW.EDF_K * max(S.edf, 0) ** 1.5 / V
        # thrust ceilings follow the loaded pack voltage (as body4): the sim can only ask for what the pack can give
        self.edf_cap = PW.EDF_T_REF * (V / PW.V_REF) ** PW.EDF_EXP
        self.fan_cap = PW.claw_max(PROP, V, std_ref=C.FAN_MAX[CASE] if PROP == "std" else 12.63)
        C.EDF_MAX = self.edf_cap; S4.F_MAX = self.fan_cap
        F, M = self.joint_loads()
        self.rows.append(dict(
            t=t, V=V, I=self.bat.I, cell=V / 6, I_edf=I_edf, I_esc=I_esc.max(), I_bus=I_bus, I_arm=I_arm.max(),
            I_arm_all=I_arm, I_servo_all=I_servo, vbus=self.vbus, P_regen=-min(P_net, 0), I_servo=I_servo.max(),
            servo=servo.max(), servo_at=int(servo.argmax()), gear=gear.max(), gear_at=int(gear.argmax()),
            slip=slip.max(), slip_at=int(slip.argmax()), F=F.max(), F_at=int(F.argmax()), M=M.max(), M_at=int(M.argmax()),
            stress=M.max() / Z_LINK / 1e6, fan=S.fan.max(), edf=S.edf, sat=S.sat, tilt=float(np.degrees(np.arccos(np.clip(d.xmat[S.torso][8], -1, 1)))),
            z=float(d.xpos[S.torso][2]), phase=(phase(t) if not DROP else ("fall" if t < self.t_imp else "impact" if t < self.t_imp + 0.3 else "settle"))))


def phase(t):
    T = S4
    if t < T.T_WALK0: return "stand"
    if t < T.T_WALK1: return "walk"
    if t < T.T_TO: return "stand"
    if t < T.T_LEG0[1] + 0.6: return "take-off"
    if T.T_HIT1 - 0.05 <= t < T.T_HIT1 + 1.0: return "hit side"
    if T.T_HIT2 - 0.05 <= t < T.T_HIT2 + 1.0: return "hit radial"
    if t < T.T_DESC: return "hover"
    return "landing"


def run():
    S = S4.Sim(); m, d = S.m, S.d
    mon = Monitor(S)
    t0 = time.time(); n = 0
    T_END = S4.T_END
    if DROP:     # fall4 'cut' case, simplified: stand-like brace, winch soft in the fall, firm ramp after impact
        d.qpos[2] = float(DROP); mujoco.mj_forward(m, d); T_END = 3.0
        floor = m.geom("floor").id
        if os.environ.get("CEPH_TOE_TC"):    # TPU fingertip caps: softer toe contact time constant (s)
            for g in range(m.ngeom):
                if (m.geom(g).name or "").startswith("toe"): m.geom_solref[g, 0] = float(os.environ["CEPH_TOE_TC"])
    while d.time < T_END:
        t = d.time
        d.qfrc_applied[:] = 0
        if DROP:
            d.ctrl[:] = np.tile(S4.Q_STAND, 8)
            if mon.t_imp > 1e8 and any(floor in (c.geom1, c.geom2) for c in d.contact[:d.ncon]): mon.t_imp = t
            Tl = 25.0 if t < mon.t_imp + 0.5 else 25.0 + 35.0 * S4.smooth((t - mon.t_imp - 0.5) / 1.2)
            S.clutch(Tl); S.fan[:] = 0; S.edf = 0; d.xfrc_applied[:] = 0
        else:
            d.ctrl[:] = S.plan.at(t).ravel()
            S.clutch(S4.winch(t)); S.thrust(t); S.impactor(t)
        mujoco.mj_step(m, d); n += 1
        if n % EVERY == 0:
            mon.log(d.time, S4.DT * EVERY)
        else:
            mon.dq_prev = d.qvel.copy()
    print(f"[{TAG}] sim {T_END:.1f} s in {time.time() - t0:.0f} s wall")
    return mon.rows


KEYS = ["sat", "tilt", "z", "V", "I", "cell", "I_edf", "I_esc", "I_bus", "I_arm", "vbus", "P_regen", "I_servo", "servo", "gear", "slip", "F", "M",
        "stress", "fan", "edf", "t"]


def lab(idx):
    i, k = divmod(int(idx), C.NJ); return f"arm{i} j{k}"


def summarize(rows):
    ph = []
    for r in rows:
        if r["phase"] not in ph: ph.append(r["phase"])
    out = {}
    for p in ph + ["ALL"]:
        rr = [r for r in rows if p == "ALL" or r["phase"] == p]
        g = lambda k, f=max: f(r[k] for r in rr)
        def at(k, kat):
            r = max(rr, key=lambda r: r[k]); return lab(r[kat])
        out[p] = dict(
            pack_A=g("I"), pack_V_min=g("V", min), cell_V_min=g("cell", min), edf_A=g("I_edf"), esc_A=g("I_esc"),
            bus_A=g("I_bus"), bus_A_rms=float(np.sqrt(np.mean([r["I_bus"] ** 2 for r in rr]))),
            arm_root_A=g("I_arm"), servo_A=g("I_servo"), bus_V_max=g("vbus"), regen_W=g("P_regen"),
            servo=g("servo"), servo_at=at("servo", "servo_at"), gear=g("gear"), gear_at=at("gear", "gear_at"),
            slip=g("slip"), slip_at=at("slip", "slip_at"), F_N=g("F"), F_at=at("F", "F_at"), M_Nm=g("M"), M_at=at("M", "M_at"),
            stress_MPa=g("stress"), sat=g("sat"), tilt=g("tilt"), z_min=g("z", min))
    return out


TAG = f"{PROP}_{PACKS}p_{CASE}" + (f"_drop{DROP}" if DROP else "") + ("_tpu" if os.environ.get("CEPH_TOE_TC") else "")
if __name__ == "__main__":
    rows = run()
    summ = summarize(rows)
    np.savez_compressed(f"stress4_{TAG}.npz", **{k: np.array([r[k] for r in rows]) for k in KEYS},
                        I_arm_all=np.array([r["I_arm_all"] for r in rows]), I_servo_all=np.array([r["I_servo_all"] for r in rows]), phase=np.array([r["phase"] for r in rows]))
    json.dump(dict(case=CASE, packs=PACKS, soc0=SOC0, limits=LIM, phases=summ), open(f"stress4_{TAG}.json", "w"), indent=1)
    for p, s in summ.items():
        print(f"{p:11s} pack {s['pack_A']:6.1f} A min {s['pack_V_min']:5.2f} V | EDF {s['edf_A']:5.1f} A | ESC {s['esc_A']:4.1f} A | "
              f"bus {s['bus_A']:5.1f} A (rms {s['bus_A_rms']:4.1f}) {s['bus_V_max']:5.2f} V regen {s['regen_W']:5.1f} W | arm root {s['arm_root_A']:5.2f} A | "
              f"servo {s['servo']:.2f} ({s['servo_at']}) gear {s['gear']:.2f} ({s['gear_at']}) slip {s['slip']:.2f} ({s['slip_at']}) | "
              f"F {s['F_N']:5.0f} N M {s['M_Nm']:5.2f} N m {s['stress_MPa']:4.1f} MPa ({s['M_at']})")
