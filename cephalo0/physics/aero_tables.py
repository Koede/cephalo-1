"""Stage 6: static aero trim of the deployed robot (nothing moves; a scratch MjData at the deployed pose, as flight2/identify.py) for the aero sensitivity study and the thrust-versus-rpm table
that a thrust stand has to reproduce.   python3 aero_tables.py   (about 2 min, writes out/aero_trim_sens.json and out/thrust_table.json)

trim(cfg): free-air hover trim at the real mass (5.26 kg): rotor speeds with T_A + T_B = weight and net body yaw moment 0, the motor torque (= aero torque in steady hover), the electrical state from the plant
ESC model constants (esc.py) with the 40 mohm pack of body2, and the hover time on the body2 usable energy (63.94 Wh).   [sim] [calc]
cfg: the "aero" dict of campaign_cfg (a_scale, cd0_scale, kappa, inc_offset_deg, inflow, enable_ground ...).  Ground effect does not change free-air hover; its effect is in the take-off and landing runs.
"""
import os, sys, json, math
import numpy as np
import mujoco
PHYS = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, PHYS); sys.path.insert(0, os.path.join(PHYS, "flight2"))
import plant as PL
import aero_mj, esc as ESCM
import flight2.identify as ID
G = 9.81
E_USABLE_WH = 63.936; R_PACK = 0.040; V_OC = 29.6          # [repo body2 body_spec.json pack]; R_PACK assumed there


def make(cfg):
    import campaign_cfg as CC
    CC.CFG.clear(); CC.CFG.update(dict(aero=cfg))
    pl = CC.plant(PL)
    return pl


def loads(pl, OmA, OmB, z_floor=-50.0, n=40):
    m = pl.m; ae = pl.aero; dd = ID.deployed_data(m)
    dd.qvel[pl.d_adr("hingeA")] = OmA; dd.qvel[pl.d_adr("hingeB")] = -OmB
    mujoco.mj_fwdVelocity(m, dd)
    ae.v_state = {"A": None, "B": None}
    for _ in range(n): o = ae.apply(dd, dd.qvel[pl.d_adr("hingeA")], dd.qvel[pl.d_adr("hingeB")], dt=0.05, z_floor=z_floor)
    return o


def electrical(tauA, tauB, wA, wB):
    """bus current and power from the ESC model constants: P = tau w + 1.5 R iq^2 + P_esc (8.2 W at iq 35.3 A, scaled with iq^2, plus 1.2 W armed), pack sag with R_PACK"""
    I = 40.0
    for _ in range(30):
        V = V_OC - R_PACK * I; tot = 0.0
        for tau, w in ((tauA, wA), (tauB, wB)):
            iq = abs(tau) / ESCM.KT
            p = abs(tau) * w + 1.5 * ESCM.R_PH * iq ** 2 + ESCM.ESC_LOSS_REF_W * (iq / ESCM.IQ_REF_A) ** 2 + 1.2
            tot += p / V
        I = tot
    V = V_OC - R_PACK * I
    return dict(I_bus_A=I, V_pack=V, P_terminal_W=V_OC * I, iq_A=abs(tauA) / ESCM.KT, iq_B=abs(tauB) / ESCM.KT)


def trim(cfg, pl=None):
    pl = pl or make(cfg); m = pl.m
    mass = float(sum(m.body_mass[1:])); W = mass * G
    def TM(x):
        o = loads(pl, x[0], x[1]); return np.array([o["A"]["T"] + o["B"]["T"], o["A"]["Mz"] + o["B"]["Mz"]]), o
    x = np.array([180.0, 210.0]); 
    for it in range(14):
        f, _ = TM(x); r = f - np.array([W, 0.0]); J = np.zeros((2, 2)); h = 0.5
        for j in range(2):
            dx = np.zeros(2); dx[j] = h; J[:, j] = (TM(x + dx)[0] - TM(x - dx)[0]) / (2 * h)
        x = x - np.linalg.solve(J, r)
        if np.linalg.norm(r) < 1e-3: break
    f, o = TM(x)
    tauA, tauB = abs(o["A"]["Mz"]), abs(o["B"]["Mz"])
    el = electrical(tauA, tauB, x[0], x[1])
    out = dict(rpm_A=float(x[0] * 30 / math.pi), rpm_B=float(x[1] * 30 / math.pi), tau_A=tauA, tau_B=tauB, T_A=o["A"]["T"], T_B=o["B"]["T"], torque_frac_of_3p6=max(tauA, tauB) / 3.6,
               rpm_A_at_3p6=None, **el, hover_min=E_USABLE_WH / el["P_terminal_W"] * 60.0, weight_N=W)
    # speed at the 3.6 N m limit along the hover speed ratio
    s_lo, s_hi = 1.0, 1.6
    for _ in range(18):
        s = 0.5 * (s_lo + s_hi); o2 = loads(pl, x[0] * s, x[1] * s)
        if max(abs(o2["A"]["Mz"]), abs(o2["B"]["Mz"])) < 3.6: s_lo = s
        else: s_hi = s
    o2 = loads(pl, x[0] * s_lo, x[1] * s_lo)
    out["speed_scale_at_limit"] = s_lo; out["rpm_A_at_limit"] = float(x[0] * s_lo * 30 / math.pi); out["rpm_B_at_limit"] = float(x[1] * s_lo * 30 / math.pi)
    out["T_total_at_limit_N"] = o2["A"]["T"] + o2["B"]["T"]; out["thrust_margin_at_limit"] = (o2["A"]["T"] + o2["B"]["T"]) / W - 1.0
    out["limited_rotor"] = "A" if abs(o2["A"]["Mz"]) > abs(o2["B"]["Mz"]) else "B"
    return out


CASES = {
    "nominal": {},
    "lift_slope_+20": dict(a_scale=1.2), "lift_slope_-20": dict(a_scale=0.8),
    "cd0_+20": dict(cd0_scale=1.2), "cd0_-20": dict(cd0_scale=0.8),
    "incidence_+3": dict(inc_offset_deg=3.0), "incidence_-3": dict(inc_offset_deg=-3.0),
    "ground_effect_off": dict(enable_ground=False),
    "wake_kappa_x1.3": dict(kappa=0.7 * 1.3 if 0.7 * 1.3 <= 1.0 else 1.0), "wake_kappa_x0.7": dict(kappa=0.49),
    "inflow_static": dict(inflow="static"), "inflow_none": dict(inflow="none"),
}


def thrust_table(pl):
    """thrust and torque against rotor speed, at the rev 6 blade frames.  Three set-ups a stand can build: A alone (B blades folded or absent: no wake), B alone, the pair at the hover speed ratio (A in B's wake).  Free air."""
    rows = []
    ratio = 2045.37 / 1744.16
    for rpmA in (600, 800, 1000, 1200, 1400, 1500, 1600, 1700, 1744, 1800, 1900, 2000, 2100, 2200):
        wA = rpmA * math.pi / 30; wB = wA * ratio
        oA = loads(pl, wA, 0.0)                   # B not turning: its blades still drag a little in the sim; the wake of B is zero
        oB = loads(pl, 0.0, wB)
        oP = loads(pl, wA, wB)
        rows.append(dict(rpm_A=rpmA, rpm_B=rpmA * ratio, A_alone=dict(T=oA["A"]["T"], Q=abs(oA["A"]["Mz"])), B_alone=dict(T=oB["B"]["T"], Q=abs(oB["B"]["Mz"])),
                         pair=dict(T_A=oP["A"]["T"], T_B=oP["B"]["T"], Q_A=abs(oP["A"]["Mz"]), Q_B=abs(oP["B"]["Mz"]), T_total=oP["A"]["T"] + oP["B"]["T"])))
    return rows


if __name__ == "__main__":
    res = {}
    for name, cfg in CASES.items():
        pl = make(cfg); r = trim(cfg, pl); res[name] = dict(cfg=cfg, **r)
        print(f"{name:22s} rpm A {r['rpm_A']:6.0f} B {r['rpm_B']:6.0f}  tau {r['tau_A']:.2f} / {r['tau_B']:.2f} N m ({100 * r['torque_frac_of_3p6']:.0f} % of 3.6)  bus {r['I_bus_A']:.1f} A  P {r['P_terminal_W']:.0f} W  hover {r['hover_min']:.2f} min  limit speed {r['rpm_A_at_limit']:.0f}/{r['rpm_B_at_limit']:.0f} rpm ({r['limited_rotor']}), margin {100 * r['speed_scale_at_limit'] - 100:.1f} %", flush=True)
    os.makedirs(os.path.join(PHYS, "out"), exist_ok=True)
    json.dump(res, open(os.path.join(PHYS, "out", "aero_trim_sens.json"), "w"), indent=1)
    pl = make({})
    tab = thrust_table(pl)
    json.dump(tab, open(os.path.join(PHYS, "out", "thrust_table.json"), "w"), indent=1)
    for r in tab: print(r["rpm_A"], f"{r['rpm_B']:.0f}", "A alone T %.2f Q %.3f" % (r["A_alone"]["T"], r["A_alone"]["Q"]), "B alone T %.2f Q %.3f" % (r["B_alone"]["T"], r["B_alone"]["Q"]), "pair T %.1f" % r["pair"]["T_total"])
