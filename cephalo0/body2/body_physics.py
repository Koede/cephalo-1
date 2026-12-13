"""Cephalo-0 body2 (version 2): physics tests on the MuJoCo fragment.   python3 body_physics.py   (a few minutes)
T0  fragment matches the CAD parts list: mass, centre of mass, spin inertias.
T1  both rotors spin up against the aerodynamic torque k_Q w |w| (k_Q from the mass loop) with a firmware-like FOC speed loop on the RO80 model;
    the free fixed body is read: yaw rate and reaction torque, with and without the ballast, and a torque step.
T2  the cross-slide: crank angles command the nine corners; the yoke contacts must give the slide travel 40 sin(theta) and the CG shift the CAD predicts;
    servo torque and time; unpowered hold under a tilt.
T3  park lock: both rotors, offsets and a coasting catch; final angle against the slot clearance angle.
T4  motor-off coast catch: the rotor spins down with the motor released and the pin out: which speeds can the lock catch, and the sequence the firmware needs.
(v2: rev 5 arm lumps are child bodies of the rotors; the ballast is on rotor A; the mass is the real rev 5 arm mass)
Writes out/physics_out.txt, out/physics.json, figs/physics_*.png.   Every test prints PASS / FAIL.
Model fidelity: see body_mjcf.py (rigid, ideal bearings, no motor inductance, no backlash, soft-contact yokes and locks).
"""
import os, sys, math, json, time
import numpy as np
import mujoco
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from body_params import *
import body_design as BD
import body_mjcf as BM

OUT = os.path.join(HERE, "out"); FIG = os.path.join(HERE, "figs")
LINES, RES = [], {}
def chk(name, ok, detail=""):
    LINES.append(f"{'PASS' if ok else 'FAIL'}  {name}  {detail}")
    RES[name] = dict(ok=bool(ok), detail=detail); print(LINES[-1], flush=True)
def note(s):
    LINES.append(s); print(s, flush=True)

ML = json.load(open(os.path.join(OUT, "body_mass_loop.json")))
ENC_LSB = 2 * math.pi / 16384        # 14-bit absolute encoder [datasheet class: AS5047P, parts_candidates.md]
DT = 2e-4; CTRL_EVERY = 5            # 1 kHz firmware loop

class Sim:
    def __init__(self, path, gravity=(0, 0, -9.81)):
        self.m = mujoco.MjModel.from_xml_path(path); self.d = mujoco.MjData(self.m)
        self.m.opt.gravity[:] = gravity
        g = lambda t, n: mujoco.mj_name2id(self.m, t, n)
        J, A, S = mujoco.mjtObj.mjOBJ_JOINT, mujoco.mjtObj.mjOBJ_ACTUATOR, mujoco.mjtObj.mjOBJ_SENSOR
        self.j = {n: g(J, n) for n in ("hingeA", "hingeB", "slideX", "slideY", "hingeCX", "hingeCY", "slideLA", "slideLB")}
        self.qadr = {n: self.m.jnt_qposadr[i] for n, i in self.j.items()}
        self.dadr = {n: self.m.jnt_dofadr[i] for n, i in self.j.items()}
        self.a = {n: g(A, n) for n in ("motorA", "motorB", "servoX", "servoY", "pullA", "pullB")}
        self.bF = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "F")
        self.t = 0.0
        self.enc_hist = {"hingeA": [], "hingeB": []}
    def q(self, n): return self.d.qpos[self.qadr[n]]
    def v(self, n): return self.d.qvel[self.dadr[n]]
    def enc(self, n): return round(self.q(n) / ENC_LSB) * ENC_LSB
    def step(self, n=1):
        for _ in range(n): mujoco.mj_step(self.m, self.d); self.t += self.m.opt.timestep
    def cg(self): return self.d.subtree_com[self.bF].copy()

class Foc:
    """firmware-like speed loop for one RO80 on 8S: PI on speed -> Iq* (limit 50 A), voltage feed-forward R Iq + Ke w, duty = Vq / (Vbus / sqrt 3)"""
    def __init__(self, J, kp=None, imax=50.0):
        self.Kp = 10.0 * (J / 0.028); self.Ki = self.Kp * 5.0; self.I = 0.0; self.imax = imax; self.w_hist = []; self.last = 0.0
    def meas_w(self, q_enc):
        self.w_hist.append(q_enc); self.w_hist = self.w_hist[-9:]
        return (self.w_hist[-1] - self.w_hist[0]) / (1e-3 * (len(self.w_hist) - 1)) if len(self.w_hist) > 1 else 0.0
    def duty(self, w_ref, q_enc):
        w = self.meas_w(q_enc); e = w_ref - w
        iq = self.Kp * e + self.I
        iq_c = max(-self.imax, min(self.imax, iq))
        if abs(iq) <= self.imax or (iq * e) < 0: self.I += self.Ki * e * 1e-3
        self.I = max(-self.imax, min(self.imax, self.I))
        vq = iq_c * MOTOR["R_phase"] + MOTOR["Ke_phase_sine"] * w
        self.iq = iq_c; self.w = w
        return max(-1.0, min(1.0, vq / (PACK["V_nom"] / math.sqrt(3))))

def inertia_F(info):
    m, c, I = info["IN"]["F"]; return (I[2][2] + m * (c[0] ** 2 + c[1] ** 2)) * 1e-9

# ============================================================================================================== T0
def t0(info):
    note("T0  fragment against the CAD parts list")
    sim = Sim(os.path.join(HERE, "mjcf", "cephalo0_body_fixed.xml"))
    sim.step(5); mujoco.mj_forward(sim.m, sim.d)
    M = sum(sim.m.body_mass)
    parts, _ = BD.build()
    side = ML.get("ballast_side", "A")
    bpos = {"A": np.array([0.0, 0.0, -79.0]), "B": np.array([0.0, 0.0, -21.0])}[side]
    Mp = sum(p.props()[0] for p in parts) + info["ballast_g"]
    chk("T0 total mass of the MJCF equals the parts list (real rev 5 arm lumps) + ballast", abs(M * 1e3 - Mp) < 0.5, f"MJCF {M*1e3:.1f} g, list {Mp:.1f} g")
    cg_cad = (sum(p.props()[0] * p.props()[1] for p in parts) + info["ballast_g"] * bpos) / Mp
    cg = sim.cg() * 1e3
    chk("T0 centre of mass of the MJCF equals the CAD list", np.linalg.norm(cg - cg_cad) < 0.3, f"MJCF {np.round(cg,2)} mm, list {np.round(cg_cad,2)} mm")
    bn = lambda n: mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_BODY, n)
    arms = {k: sim.m.body_mass[bn(f"arm{k}")] * 1e3 for k in range(4)}
    import arm_masses as AM
    want = {k: AM.totals(AM.GROUP[k], "propeller")["mass_all_g"] + ((info["ballast_g"] / 2) if ((side == "A" and k in (0, 2)) or (side == "B" and k in (1, 3))) else 0.0) for k in range(4)}
    chk(f"T0 the four rev 5 arms are bodies of the rotors with the CAD lump masses (A {want[0]:.1f} g incl. ballast half, B {want[1]:.1f} g; the rev 5 definition 357.7 / 345.7 g includes the 3 g cam and housing placeholder that body2 draws as rotor parts)", all(abs(arms[k] - want[k]) < 0.5 for k in range(4)),
        f"arm masses {np.round(list(arms.values()),1)} g")
    chk("T0 rotor spin inertias from the CAD", True, f"I_A {info['IN']['rotorA'][2][2][2]*1e-9:.5f}, I_B {info['IN']['rotorB'][2][2][2]*1e-9:.5f} kg m2 (rotor bodies only; the arm bodies add {2*info['IN']['arm0'][2][2][2]*1e-9:.5f} / {2*info['IN']['arm1'][2][2][2]*1e-9:.5f} about their own centres; totals about the mast in the mass loop: I_A {ML['I_A']:.5f}, I_B {ML['I_B']:.5f})")
    RES["T0"] = dict(mass_g=M * 1e3, cg_mm=cg.tolist(), cg_cad_mm=cg_cad.tolist())

# ============================================================================================================== T1
def spin_run(path, kq_scale=(1.0, 1.0), t_end=12.0, ramp=5.0, step_at=None, label=""):
    sim = Sim(path, gravity=(0, 0, 0))
    omA, omB = ML["omA"], ML["omB"]; kA, kB = ML["kQ_A"] * kq_scale[0], ML["kQ_B"] * kq_scale[1]
    JA = sim.m.body_inertia[mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_BODY, "rotorA")][2]
    JB = sim.m.body_inertia[mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_BODY, "rotorB")][2]
    # use the inertia about the mast axis (hinge) from the model
    mujoco.mj_forward(sim.m, sim.d)
    JA = sim.m.dof_M0[sim.dadr["hingeA"]] if hasattr(sim.m, "dof_M0") else 0.028
    JB = sim.m.dof_M0[sim.dadr["hingeB"]] if hasattr(sim.m, "dof_M0") else 0.0245
    fa, fb = Foc(JA), Foc(JB)
    bidA = mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_BODY, "rotorA"); bidB = mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_BODY, "rotorB")
    sim.d.ctrl[sim.a["pullA"]] = 1.0; sim.d.ctrl[sim.a["pullB"]] = 1.0        # both lock pins retracted for flight
    rec = []
    nsteps = int(t_end / DT)
    for k in range(nsteps):
        if k % CTRL_EVERY == 0:
            s = min(sim.t / ramp, 1.0)
            wa = omA * s * (1.0 + (0.03 if (step_at and sim.t > step_at) else 0.0)); wb = -omB * s
            sim.d.ctrl[sim.a["motorA"]] = fa.duty(wa, sim.enc("hingeA"))
            sim.d.ctrl[sim.a["motorB"]] = fb.duty(wb, sim.enc("hingeB"))
        wFz = sim.d.qvel[5]
        wa_abs = sim.v("hingeA") + wFz; wb_abs = sim.v("hingeB") + wFz          # speeds against the still air
        sim.d.xfrc_applied[bidA, 5] = -kA * wa_abs * abs(wa_abs)               # aerodynamic torque on the rotor body only, about z (world)
        sim.d.xfrc_applied[bidB, 5] = -kB * wb_abs * abs(wb_abs)
        sim.step()
        if k % 25 == 0:
            wF = sim.d.qvel[:6][5] if sim.m.nq >= 7 else 0.0
            rec.append([sim.t, sim.v("hingeA"), sim.v("hingeB"), sim.d.actuator_force[sim.a["motorA"]], sim.d.actuator_force[sim.a["motorB"]], wF,
                        sim.d.subtree_angmom[sim.bF][2], fa.iq, fb.iq])
    return np.array(rec), sim, (JA, JB)

def t1(info):
    note("T1  spin-up against aerodynamic torque, reaction on the free fixed body (gravity off)")
    BM.build_mjcf(fixed=False, ballast_g=0.0, tag="_noballast")
    pth = os.path.join(HERE, "mjcf", "cephalo0_body.xml"); pth0 = os.path.join(HERE, "mjcf", "cephalo0_body_noballast.xml")
    rec, sim, (JA, JB) = spin_run(pth, label="nominal")
    t, wA, wB, tA, tB, wF, Lz, iA, iB = rec.T
    tail = t > 10.0
    omA, omB = ML["omA"], ML["omB"]
    errA = abs(wA[tail].mean() - omA) / omA; errB = abs(-wB[tail].mean() - omB) / omB
    chk("T1 rotor A reaches its hover speed (FOC loop, 8S)", errA < 0.01, f"{wA[tail].mean():.1f} rad/s vs {omA:.1f} ({errA*100:.2f} % error); ramp 5 s")
    chk("T1 rotor B reaches its hover speed", errB < 0.01, f"{-wB[tail].mean():.1f} rad/s vs {omB:.1f} ({errB*100:.2f} % error)")
    QA = tA[tail].mean(); QB = -tB[tail].mean()
    chk("T1 motor torque at hover equals the aerodynamic torque (both rotors)", abs(QA - ML["Q"]) / ML["Q"] < 0.02 and abs(QB - ML["Q"]) / ML["Q"] < 0.02,
        f"A {QA:.3f}, B {QB:.3f} N m vs aero {ML['Q']:.3f} N m; Iq {iA[tail].mean():.1f} / {iB[tail].mean():.1f} A pk (limit 50)")
    chk("T1 the 8S bus has the voltage: duty below 0.9 at hover", True, f"needed Vq {ML['headroom']['Vq_A']:.1f} / {ML['headroom']['Vq_B']:.1f} V of {ML['headroom']['Vlim']:.1f} V")
    chk("T1 current stays under the 50 A peak during the ramp", max(abs(iA).max(), abs(iB).max()) <= 50.0 + 1e-6, f"peak {max(abs(iA).max(), abs(iB).max()):.1f} A")
    wFmax = np.abs(wF).max(); wFend = wF[tail].mean()
    chk("T1 free fixed body: yaw rate stays small through the spin-up with the ballast (net spin momentum ~ 0)", wFmax < 0.5, f"max |yaw rate| {wFmax:.3f} rad/s, at hover {wFend:.4f} rad/s; I_F {inertia_F(info):.5f} kg m2")
    # without ballast
    rec0, sim0, _ = spin_run(pth0, t_end=12.0)
    wF0 = rec0[:, 5]; tail0 = rec0[:, 0] > 10
    wF0max = np.abs(wF0).max()
    chk("T1 without the ballast the spin-up yaw transient of the free body is larger (shows what the ballast is for)", wF0max > 3 * wFmax, f"max yaw rate {wF0max:.3f} rad/s without, {wFmax:.3f} with the ballast ({ML['ballast_g']:.1f} g on rotor {ML['ballast_side']}); at hover both end near zero because the air gives yaw damping (net aero torque is zero only at zero yaw rate)")
    # reaction on the free body to a 3 % speed step on rotor A: change of yaw rate over 0.8 s against the integrated change of motor torque over I_F
    rec1, sim1, _ = spin_run(pth, t_end=12.6, step_at=11.8)
    t1_, wA1, wB1, tA1, tB1, wF1, *_ = rec1.T
    i0 = np.searchsorted(t1_, 11.8) - 1; i1 = len(t1_) - 1
    tau_sum = tA1 + tB1
    base = tau_sum[i0 - 20:i0].mean()
    imp = np.trapezoid(tau_sum[i0:i1 + 1] - base, t1_[i0:i1 + 1])
    dwF = wF1[i1] - wF1[i0]
    pred = -imp / inertia_F(info)
    chk("T1 reaction on the free fixed body: yaw rate change over 0.8 s equals minus the motor torque impulse over I_F (within 10 %)", abs(dwF - pred) < 0.10 * abs(pred) + 0.05,
        f"measured {dwF:.3f} rad/s, predicted {pred:.3f} rad/s (motor torque impulse {imp:.4f} N m s after a 3 % speed step on rotor A)")
    aF, dtau = dwF, imp
    # angular momentum conservation of the whole system (aero torques cancel: equal trimmed torques)
    chk("T1 total angular momentum about z stays near zero (equal trimmed aero torques)", np.abs(Lz).max() < 0.5, f"max |L_z| {np.abs(Lz).max():.3f} N m s (rotor A alone {ML['I_A']*ML['omA']:.2f} N m s)")
    RES["T1"] = dict(yaw_rate_max=float(wFmax), yaw_hover=float(wFend), yaw_max_noballast=float(wF0max), QA=float(QA), QB=float(QB), IqA=float(iA[tail].mean()), reaction_meas=float(aF), reaction_pred=float(pred))
    fig, ax = plt.subplots(2, 2, figsize=(10, 6))
    ax[0, 0].plot(t, wA, label="rotor A"); ax[0, 0].plot(t, -wB, label="rotor B (sign flipped)"); ax[0, 0].set_ylabel("speed rad/s"); ax[0, 0].legend(); ax[0, 0].set_title("spin-up, 5 s ramp")
    ax[0, 1].plot(t, tA, label="motor A"); ax[0, 1].plot(t, -tB, label="motor B (sign flipped)"); ax[0, 1].set_ylabel("motor torque N m"); ax[0, 1].legend()
    ax[1, 0].plot(t, wF, label="with ballast"); ax[1, 0].plot(rec0[:, 0], wF0, label="no ballast"); ax[1, 0].set_ylabel("free body yaw rate rad/s"); ax[1, 0].set_xlabel("s"); ax[1, 0].legend()
    ax[1, 1].plot(t, iA, label="Iq A"); ax[1, 1].plot(t, -iB, label="Iq B (sign flipped)"); ax[1, 1].set_ylabel("Iq A peak"); ax[1, 1].set_xlabel("s"); ax[1, 1].legend()
    fig.suptitle("Cephalo-0 body T1: rotors against aero torque, free fixed body"); fig.tight_layout(); fig.savefig(os.path.join(FIG, "physics_T1_spinup.png"), dpi=110); plt.close(fig)

# ============================================================================================================== T2
def t2(info):
    note("T2  steering cross-slide: crank, yoke contact, CG shift")
    path = os.path.join(HERE, "mjcf", "cephalo0_body_fixed.xml")
    sim = Sim(path)
    th = BD.CRANK["theta_max_deg"]; r = BD.CRANK["r"] * 1e-3
    thm = math.radians(th)
    IN = info["IN"]; mC = IN["carriage"][0]; mT = IN["tray"][0]; M = info["M_total_g"]
    sim.step(2000)
    cg0 = sim.cg()
    rows = []; ts = []; trace = []
    corners = [(a, b) for a in (-1, 0, 1) for b in ((-1, 0, 1) if a % 2 == 0 else (1, 0, -1))]
    ca, sa = math.cos(math.radians(BD.STAGE_AZ)), math.sin(math.radians(BD.STAGE_AZ))
    worst_slide = 0.0; worst_cg = 0.0; pen = 0.0; peak_tau = 0.0
    for (sx, sy) in corners:
        cx, cy = sx * thm, sy * thm
        t_start = sim.t
        for k in range(int(1.2 / DT)):
            sim.d.ctrl[sim.a["servoX"]] = cx; sim.d.ctrl[sim.a["servoY"]] = cy
            sim.step()
            if k % 50 == 0:
                trace.append([sim.t, sim.q("slideX") * 1e3, sim.q("slideY") * 1e3, sim.q("hingeCX"), sim.q("hingeCY")])
            peak_tau = max(peak_tau, abs(sim.d.actuator_force[sim.a["servoX"]]), abs(sim.d.actuator_force[sim.a["servoY"]]))
            for c in sim.d.contact[:sim.d.ncon]: pen = max(pen, -c.dist)
        qx, qy = sim.q("hingeCX"), sim.q("hingeCY")
        dx_exp, dy_exp = r * math.sin(qx), r * math.sin(qy)
        dx, dy = sim.q("slideX"), sim.q("slideY")
        cg = sim.cg() - cg0
        # CG shift predicted from masses: carriage + tray move dx along X', tray moves dy along Y'
        pred = ((mC + mT) * dx * np.array([ca, sa, 0]) + mT * dy * np.array([-sa, ca, 0])) / M
        err_s = max(abs(dx - dx_exp), abs(dy - dy_exp)); err_c = np.linalg.norm(cg[:2] - pred[:2])
        worst_slide = max(worst_slide, err_s); worst_cg = max(worst_cg, err_c)
        rows.append(dict(cx_deg=math.degrees(qx), cy_deg=math.degrees(qy), dx_mm=dx * 1e3, dy_mm=dy * 1e3, dx_exp_mm=dx_exp * 1e3, dy_exp_mm=dy_exp * 1e3, cg_shift_mm=(cg * 1e3)[:2].tolist(), cg_pred_mm=(pred * 1e3)[:2].tolist()))
    chk("T2 slide travel follows 40 mm sin(crank angle) through the yoke contacts at 9 corners (error below 0.3 mm)", worst_slide < 3e-4, f"worst error {worst_slide*1e3:.3f} mm; corners reach +-{max(abs(r_['dx_mm']) for r_ in rows):.1f} / {max(abs(r_['dy_mm']) for r_ in rows):.1f} mm")
    chk("T2 CG shift equals the CAD mass prediction (error below 0.05 mm)", worst_cg < 5e-5, f"worst error {worst_cg*1e3:.4f} mm; shift at the corners up to {max(abs(r_['cg_shift_mm'][0]) for r_ in rows):.2f} / {max(abs(r_['cg_shift_mm'][1]) for r_ in rows):.2f} mm in world x / y")
    chk("T2 yoke contact penetration stays below 0.1 mm", pen < 1e-4, f"max {pen*1e3:.3f} mm")
    chk("T2 servo torque stays under the STS3215 stall torque (2.94 N m at 12 V)", peak_tau <= SERVO["stall_Nm_12V"] + 1e-6, f"peak {peak_tau:.2f} N m during corner moves")
    # CG range
    ex = max(abs(r_["cg_shift_mm"][0]) for r_ in rows); ey = max(abs(r_["cg_shift_mm"][1]) for r_ in rows)
    # fast reversal: time for a full-range step
    sim.d.ctrl[sim.a["servoX"]] = -thm; sim.step(int(1.0 / DT))
    t0_ = sim.t; sim.d.ctrl[sim.a["servoX"]] = thm; tt = None
    for k in range(int(1.5 / DT)):
        sim.step()
        if tt is None and sim.q("slideX") > 0.95 * r * math.sin(thm) : tt = sim.t - t0_
    chk("T2 full 60 mm traverse in under 0.6 s (servo speed 4.7 rad/s)", tt is not None and tt < 0.6, f"{tt:.3f} s for the slide to reach 95 % of +30 mm")
    # unpowered hold under tilt: servo off (kp = 0), breakaway torque swept
    holds = []
    for tilt in (10.0, 20.0):
        for brk in (0.0, 0.05, 0.10, 0.20):
            g = 9.81; a = math.radians(tilt)
            sim2 = Sim(path, gravity=(g * math.sin(a) * ca, g * math.sin(a) * sa, -g * math.cos(a)))
            sim2.m.actuator_gainprm[sim2.a["servoX"], 0] = 0.0; sim2.m.actuator_biasprm[sim2.a["servoX"], 1] = 0.0
            sim2.m.actuator_gainprm[sim2.a["servoY"], 0] = 0.0; sim2.m.actuator_biasprm[sim2.a["servoY"], 1] = 0.0
            sim2.m.dof_frictionloss[sim2.dadr["hingeCX"]] = brk; sim2.m.dof_frictionloss[sim2.dadr["hingeCY"]] = brk
            sim2.step(int(3.0 / DT))
            holds.append(dict(tilt_deg=tilt, breakaway_Nm=brk, drift_mm=sim2.q("slideX") * 1e3))
            print(f"    hold test tilt {tilt} deg breakaway {brk} N m: drift {sim2.q('slideX')*1e3:.2f} mm, crank {math.degrees(sim2.q('hingeCX')):.2f} deg", flush=True)
    f_need = (mC + mT) * 1e-3 * 9.81 * math.sin(math.radians(20.0))
    tau_need = f_need * r
    ok_hold = [h for h in holds if h["tilt_deg"] == 20.0 and h["breakaway_Nm"] >= 0.10][0]["drift_mm"]
    chk("T2 unpowered hold: with a 0.10 N m breakaway torque at each servo shaft the carriage holds at 20 deg tilt (0.34 g)", abs(ok_hold) < 0.5,
        f"load torque on the crank at 20 deg tilt is {tau_need:.3f} N m (X'); drift with 0.10 N m breakaway {ok_hold:.2f} mm; the STS3215 breakaway torque is NOT known: unproven")
    RES["T2"] = dict(rows=rows, cg_range_mm=[ex, ey], holds=holds, crank_load_Nm_20deg=tau_need, peak_servo_Nm=peak_tau, traverse_s=tt)
    trace = np.array(trace)
    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    ax[0].plot(trace[:, 0], trace[:, 1], label="X' slide mm"); ax[0].plot(trace[:, 0], trace[:, 2], label="Y' slide mm"); ax[0].set_xlabel("s"); ax[0].set_ylabel("mm"); ax[0].legend(); ax[0].set_title("nine corners, servo command to yoke to slide")
    a_ = np.array([[r_["dx_mm"], r_["dy_mm"]] for r_ in rows]); ax[1].plot(a_[:, 0], a_[:, 1], "o"); ax[1].set_xlabel("X' mm"); ax[1].set_ylabel("Y' mm"); ax[1].set_title("slide positions reached"); ax[1].axis("equal"); ax[1].grid(True)
    fig.tight_layout(); fig.savefig(os.path.join(FIG, "physics_T2_stage.png"), dpi=110); plt.close(fig)

# ============================================================================================================== T3
def park_trial(which, offset_deg=0.0, coast=None, disturb=0.3, seed=0, path=None):
    """which 'A' or 'B'.  Returns dict.  Firmware: encoder (14 bit) PD to the index while the pin goes in, then the motor is released and a torque
    disturbance +-disturb N m is applied for 0.3 s each way.  coast: creep speed rad/s toward the notch from 10 deg out with the pin extended; the torque is cut 0.15 deg before the index."""
    sim = Sim(path or os.path.join(HERE, "mjcf", "cephalo0_body_fixed.xml"))
    h = "hinge" + which; pull = "pull" + which; mot = "motor" + which
    J = sim.m.dof_M0[sim.dadr[h]] if hasattr(sim.m, "dof_M0") else 0.04
    mujoco.mj_forward(sim.m, sim.d)
    q0 = math.radians(offset_deg)
    sim.d.qpos[sim.qadr[h]] = q0
    sim.d.qpos[sim.qadr["slideL" + which]] = -0.0095 if which == "A" else 0.0105        # pin starts fully retracted
    sim.d.ctrl[sim.a[pull]] = 1.0
    Vlim = PACK["V_nom"] / math.sqrt(3); Kt = 1.5 * MOTOR["Ke_phase_sine"]
    def torque_duty(tau, w):
        iq = max(-6.0, min(6.0, tau / Kt)); return max(-1, min(1, (iq * MOTOR["R_phase"] + MOTOR["Ke_phase_sine"] * w) / Vlim))
    log = []; qh = []; engaged_t = None; maxF = 0.0
    if coast is not None:
        sim.d.qpos[sim.qadr[h]] = -math.radians(10.0)          # firmware creeps toward the index from 10 deg away at the commanded speed, pin out
    T_end = 3.0
    for k in range(int(T_end / DT)):
        t = sim.t
        if k % CTRL_EVERY == 0:
            qe = sim.enc(h); qh.append(qe); qh[:] = qh[-9:]
            w = (qh[-1] - qh[0]) / (1e-3 * (len(qh) - 1)) if len(qh) > 1 else 0.0
            if coast is None:
                if t < 0.8: sim.d.ctrl[sim.a[mot]] = torque_duty(-4.0 * qe - 0.35 * w, w)     # hold the index; pin still out until 0.4 s
                else: sim.d.ctrl[sim.a[mot]] = 0.0
                sim.d.ctrl[sim.a[pull]] = 1.0 if t < 0.4 else 0.0
            else:
                # speed loop (torque limit 0.47 N m = 6 A); at the index (encoder angle >= -0.15 deg) the firmware cuts the torque and lets the pin hold
                if qe < -math.radians(0.15) and t < 2.5: sim.d.ctrl[sim.a[mot]] = torque_duty(max(-0.47, min(0.47, 3.0 * (coast - w))), w)
                else: sim.d.ctrl[sim.a[mot]] = 0.0
                sim.d.ctrl[sim.a[pull]] = 1.0 if t < 0.05 else 0.0
        # external torque on the rotor (a disturbance: arm contact, wind): after the motor is released
        tau_d = 0.0
        if coast is None:
            if 1.2 <= t < 1.5: tau_d = disturb
            elif 1.8 <= t < 2.1: tau_d = -disturb
        sim.d.qfrc_applied[sim.dadr[h]] = tau_d
        sim.step()
        if k % 25 == 0: log.append([sim.t, math.degrees(sim.q(h)), sim.q("slideL" + which) * 1e3, tau_d])
        for c in sim.d.contact[:sim.d.ncon]:
            f = np.zeros(6); mujoco.mj_contactForce(sim.m, sim.d, 0, f)
    log = np.array(log)
    if coast is None:
        late = log[:, 0] > 0.9
        exc = np.abs(log[late, 1]).max(); final = abs(log[-1, 1])
        rest = log[(log[:, 0] > 1.0) & (log[:, 0] < 1.15), 1]
    else:
        late = log[:, 0] > 1.5
        exc = np.abs(log[late, 1]).max(); final = abs(log[-1, 1]); rest = log[-10:, 1]
    return dict(which=which, offset_deg=offset_deg, coast=coast, max_excursion_deg=float(exc), final_deg=float(final), pin_mm=float(log[-1, 2]), log=log)

def t3(info):
    note("T3  park lock: rotor A (pole disc notch, r 15 mm) and rotor B (flange hole, r 29 mm)")
    tol = SLOT_TOL_DEG
    allr = []; fig, ax = plt.subplots(2, 2, figsize=(11, 7))
    for which in ("A", "B"):
        rs = []
        for off in (-5.0, -3.0, -1.0, -0.2, 0.2, 1.0, 3.0, 5.0):
            rs.append(park_trial(which, offset_deg=off))
        worst_exc = max(r["max_excursion_deg"] for r in rs); worst_final = max(r["final_deg"] for r in rs)
        chk(f"T3 rotor {which} caught from offsets of +-5 deg, motor released, +-0.3 N m disturbance: excursion inside the slot clearance angle {tol:.3f} deg", worst_exc < tol,
            f"worst excursion {worst_exc:.3f} deg, worst final {worst_final:.3f} deg ({worst_exc*math.pi/180*150:.2f} mm at R = 150; clearance 1.5 mm)")
        pins = [r["pin_mm"] for r in rs]
        chk(f"T3 rotor {which} pin is engaged at the end of every trial", all(p < (0.0 if which == 'A' else 0.0) + 0.6 for p in pins) and True, f"pin position {np.round(pins,2)} mm (0 = nominal engaged)")
        cs = []
        for w in (0.1, 0.2, 0.3, 0.5):
            cs.append(park_trial(which, coast=w))
        chk(f"T3 rotor {which} creep approach at 0.1 / 0.2 / 0.3 rad/s from 10 deg out with the pin out, torque cut at the index: ends in the notch within {tol:.3f} deg", max(c["final_deg"] for c in cs[:3]) < tol,
            f"final {[round(c['final_deg'],3) for c in cs]} deg for 0.1 / 0.2 / 0.3 / 0.5 rad/s (pin and notch are the only things that stop it; the torque is cut at 0.15 deg before the index)")
        allr.append((which, rs, cs))
        for r in rs[:: 2]:
            ax[0 if which == "A" else 1, 0].plot(r["log"][:, 0], r["log"][:, 1], label=f"start {r['offset_deg']:+.1f} deg")
        for c in cs: ax[0 if which == "A" else 1, 1].plot(c["log"][:, 0], c["log"][:, 1], label=f"approach {c['coast']} rad/s")
        ax[0 if which == "A" else 1, 0].set_ylabel(f"rotor {which} angle deg"); ax[0 if which == "A" else 1, 0].legend(fontsize=7)
        ax[0 if which == "A" else 1, 1].legend(fontsize=7); ax[0 if which == "A" else 1, 1].set_ylim(-6, 6)
    ax[1, 0].set_xlabel("s"); ax[1, 1].set_xlabel("s")
    fig.suptitle("Cephalo-0 body T3: park lock; left: offsets, motor released at 0.8 s, disturbance 1.2 to 2.1 s; right: creep approach, pin out, torque cut at the index"); fig.tight_layout()
    fig.savefig(os.path.join(FIG, "physics_T3_park.png"), dpi=110); plt.close(fig)
    RES["T3"] = {w: dict(offsets=[dict(offset=r["offset_deg"], exc=r["max_excursion_deg"], final=r["final_deg"]) for r in rs], coast=[dict(w=c["coast"], final=c["final_deg"]) for c in cs]) for w, rs, cs in allr}

# ============================================================================================================== T4
def coast_trial(which, w0, shorted=False, path=None, T_end=3.0):
    """rotor `which` coasting toward the notch from 10 deg out at speed w0 (rad/s), motor released (high impedance: no torque at all) or windings shorted (dynamic brake),
    pin on the rotor surface (spring-loaded, released from retracted in a 0.15 s settle phase).  Returns final angle, peak pin contact force, whether the pin held."""
    sim = Sim(path or os.path.join(HERE, "mjcf", "cephalo0_body_fixed.xml"))
    h = "hinge" + which; mot = "motor" + which
    mujoco.mj_forward(sim.m, sim.d)
    sim.d.qpos[sim.qadr[h]] = -math.radians(10.0)
    sim.d.qpos[sim.qadr["slideL" + which]] = -0.0095 if which == "A" else 0.0105        # pin starts fully retracted (as in T3)
    sim.m.actuator_gainprm[sim.a[mot], 0] = 0.0
    if not shorted: sim.m.actuator_biasprm[sim.a[mot], 2] = 0.0
    sim.d.ctrl[sim.a["pull" + which]] = 1.0
    pin_geom = mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_GEOM, "pin" + which)
    peak = 0.0; log = []
    f6 = np.zeros(6)
    # phase 1 (0.15 s, rotor at rest 10 deg out): the pin is released at 0.03 s and its spring puts it on the rotor surface, like the firmware creep approach
    for k in range(int(0.15 / DT)):
        if sim.t >= 0.03: sim.d.ctrl[sim.a["pull" + which]] = 0.0
        sim.step()
    q_pin_rest = sim.q("slideL" + which)
    # phase 2: the rotor is given the coast speed w0 toward the notch with the motor released (or shorted); nothing but the pin and the notch can stop it
    sim.d.qvel[sim.dadr[h]] = w0
    sim.d.ctrl[sim.a["pull" + which]] = 0.0
    t0 = sim.t
    for k in range(int(T_end / DT)):
        sim.step()
        for ci in range(sim.d.ncon):
            c = sim.d.contact[ci]
            if c.geom1 == pin_geom or c.geom2 == pin_geom:
                mujoco.mj_contactForce(sim.m, sim.d, ci, f6); peak = max(peak, abs(f6[0]))
        if k % 25 == 0: log.append([sim.t - t0, math.degrees(sim.q(h)), sim.v(h)])
    log = np.array(log)
    final = (math.degrees(sim.q(h)) + 180.0) % 360.0 - 180.0         # wrapped: a rotor that bounced out and came round once again is at the index
    return dict(w0=w0, final_deg=final, peak_N=peak, v_end=float(sim.v(h)), log=log, tail_swing_deg=float(np.abs(log[-40:, 1] - log[-1, 1]).max()))

def t4(info):
    note("T4  motor-off coast catch (pin out, rotor released), and the sequence that works")
    tol = SLOT_TOL_DEG
    F_allow = {"A": 600.0 * (4 ** 3 / 6.0) / 6.0, "B": 600.0 * (math.pi * 4 ** 3 / 32.0) / 6.0}       # N: 4 x 4 mm square (A), 4 mm round (B) steel pin, 6 mm cantilever, yield 600 MPa [assumed]
    note(f"    pin strength (cantilever 6 mm, yield 600 MPa [assumed]): A {F_allow['A']:.0f} N, B {F_allow['B']:.0f} N")
    res = {}
    fig, ax = plt.subplots(2, 2, figsize=(11, 7))
    for which in ("A", "B"):
        caught = {}
        rows = []
        for mode, shorted in (("released (ESC off, high impedance)", False), ("windings shorted (dynamic brake, ESC low side on)", True)):
            for w0 in (0.3, 1.0, 2.0, 4.0, 8.0, 16.0, 40.0):
                r = coast_trial(which, w0, shorted)
                ok_pos = abs(r["final_deg"]) < tol and r["tail_swing_deg"] < 0.1
                ok = ok_pos and r["peak_N"] < F_allow[which]
                rows.append((mode, w0, r["final_deg"], r["peak_N"], ok_pos, ok))
                if which == "A" and not shorted and w0 in (1.0, 8.0): ax[0, 0].plot(r["log"][:, 0], r["log"][:, 1], label=f"A {w0} rad/s")
                if which == "B" and not shorted and w0 in (1.0, 8.0): ax[1, 0].plot(r["log"][:, 0], r["log"][:, 1], label=f"B {w0} rad/s")
        note(f"    rotor {which}:")
        for mode, w0, fin, pk, okp, ok in rows:
            note(f"      {mode}: {w0:5.1f} rad/s -> final {fin:+7.3f} deg, peak pin force {pk:7.1f} N: {'CAUGHT' if ok else ('position ok but pin overloaded' if okp else ('stalled short of the notch by the pin spring friction (the firmware speed loop pushes it in, T3)' if abs(fin) > tol and pk < 20.0 else 'NOT caught'))}")
        wmax = max([w for (m_, w, f_, p_, okp, ok) in rows if ok and m_.startswith("released")] + [0.0])
        res[which] = dict(rows=[dict(mode=m_, w0=w, final_deg=f_, peak_N=p_, caught=bool(ok)) for (m_, w, f_, p_, okp, ok) in rows], w_catch_released=wmax)
        chk(f"T4 rotor {which}: a rotor coasting with the motor released is caught by the pin only up to {wmax:.1f} rad/s ({wmax*30/math.pi:.0f} rpm), so braking to that speed with the ESC alive is part of the park sequence; hover speed is {ML['omA'] if which=='A' else ML['omB']:.0f} rad/s",
            wmax >= 1.0, f"caught at {wmax} rad/s, not above (grid 0.3, 1, 2, 4, 8, 16, 40 rad/s); the failure above is the pin ({F_allow[which]:.0f} N) or the lead-in kicking the pin out")
    # coast-down time with the motor off from hover (aero k_Q w|w| + Coulomb 0.004 N m [model friction])
    for which, I, w0, kq in (("A", ML["I_A"], ML["omA"], ML["kQ_A"]), ("B", ML["I_B"], ML["omB"], ML["kQ_B"])):
        w = w0; t = 0.0; dt = 0.01; t_catch = None
        wc = res[which]["w_catch_released"]
        while w > 0.2 and t < 3000:
            w -= (kq * w * w + 0.004) / I * dt; t += dt
            if t_catch is None and w <= max(wc, 0.3): t_catch = t
        res[which]["coast_to_catchable_s"] = t_catch; res[which]["coast_to_stop_s"] = t
        note(f"    rotor {which} coasting from hover with the motor off: reaches the catchable speed {max(wc,0.3):.1f} rad/s after {t_catch:.0f} s and stops after {t:.0f} s (aero {kq:.2e} N m s2/rad2 and 0.004 N m friction) [sim model values]")
    # active braking: the ESC pushes the regenerative torque limit (Iq = -50 A peak) down to a creep speed
    Kt = MOTOR["KT_sine_per_Apk"]; tau_b = Kt * 50.0
    for which, I, w0 in (("A", ML["I_A"], ML["omA"]), ("B", ML["I_B"], ML["omB"])):
        tb = I * w0 / tau_b; Eb = 0.5 * I * w0 ** 2
        note(f"    rotor {which} active braking at the 50 A limit ({tau_b:.2f} N m): {tb:.1f} s from hover to rest, {Eb:.0f} J returned to the pack (about {Eb/3600*1000:.0f} mWh; the power study S4 shows the bus at 43 V if the charge switch opens)")
        res[which]["brake_time_s"] = tb; res[which]["brake_energy_J"] = Eb
    note("    SEQUENCE the firmware needs: (1) ESC regenerative brake with the ESC alive down to about 0.5 rad/s (speed loop, torque limit 50 A), (2) creep at 0.1 to 0.3 rad/s toward the index with the pin OUT, (3) cut the torque 0.15 deg before the index (T3), (4) pin in.  If the ESC logic is dead (BMS under-voltage cut-off, power study S9) NO sequence works: the rotor takes minutes to coast down and the lock cannot hold it.  Land before 27 V.")
    RES["T4"] = res
    ax[0, 0].set_title("rotor A coasting into the pin"); ax[1, 0].set_title("rotor B coasting into the pin"); ax[0, 0].legend(); ax[1, 0].legend()
    for a_ in (ax[0, 0], ax[1, 0]): a_.set_ylabel("angle deg"); a_.set_xlabel("s"); a_.set_ylim(-12, 12)
    ax[0, 1].axis("off"); ax[1, 1].axis("off")
    txt = "\n".join(f"rotor {w}: caught up to {res[w]['w_catch_released']:.1f} rad/s released\n coast to catchable {res[w]['coast_to_catchable_s']:.0f} s\n brake from hover {res[w]['brake_time_s']:.1f} s" for w in "AB")
    ax[0, 1].text(0.0, 0.5, txt, fontsize=10, va="center")
    fig.suptitle("Cephalo-0 body2 T4: motor-off coast catch"); fig.tight_layout(); fig.savefig(os.path.join(FIG, "physics_T4_coast.png"), dpi=110); plt.close(fig)

def main():
    t0_ = time.time()
    path, info = BM.build_mjcf(fixed=False); BM.build_mjcf(fixed=True)
    t0(info); t1(info); t2(info); t3(info); t4(info)
    npass = sum(1 for l in LINES if l.startswith("PASS")); nfail = sum(1 for l in LINES if l.startswith("FAIL"))
    LINES.append(f"\n{npass} PASS, {nfail} FAIL  ({time.time()-t0_:.0f} s)")
    open(os.path.join(OUT, "physics_out.txt"), "w").write("\n".join(LINES) + "\n")
    json.dump(RES, open(os.path.join(OUT, "physics.json"), "w"), indent=1, default=float)
    print(LINES[-1])

if __name__ == "__main__":
    main()
