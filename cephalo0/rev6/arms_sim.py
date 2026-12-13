"""MuJoCo demos of the Cephalo-0 arm drives.  Joints move ONLY from actuator commands (winch voltage, crank servo voltage, bolt position, rotor
speed) and loads (gravity, centrifugal, an applied lift force).  Nothing is posed by script except the initial stowed state.
python3 arms_sim.py [cycle|leg|stance|all]   -> sim_results.json, sim_traces/*.npz, figures/*.png
"""
import os, sys, json, math, time
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import mujoco
import arms_common as AC, arms_cad as CD, arms_loads as LD, mjcf_gen as G

G_ACC = 9.81
KPW = 12.0 / 0.9e-3        # V per m of winch error (full voltage at 0.9 mm = 5 deg of spool) [assumed servo position loop]
KPC = 12.0 / math.radians(5.0)   # V per rad of crank error [assumed]
WINCH_SPEED = 0.020        # m/s slew of the winch target (the spool at 2 rad/s) [assumed command profile]
CRANK_SPEED = math.radians(40.0)   # rad/s crank slew [assumed]
HOVER_W = {"A": 1575.0 * math.pi / 30, "B": 1805.0 * math.pi / 30}
MAX_W = 2060.0 * math.pi / 30
OUT = os.path.join(HERE, "sim_traces"); os.makedirs(OUT, exist_ok=True)


class Sim:
    def __init__(self, g, mode, spin=False, stance=False, tag="", **kw):
        self.g = g; self.mode = mode
        name = f"arm_{g}_{mode}{tag}"
        xml, self.L0 = G.build(g, mode, spin=spin, stance=stance, name=name, **kw)
        self.m = mujoco.MjModel.from_xml_path(os.path.join(HERE, "mjcf", f"{name}.xml"))
        self.d = mujoco.MjData(self.m)
        m = self.m
        self.fm = G.DESIGN[g]["fm"]; self.n = AC.arm_params(g)["n_seg"]
        nm = lambda t, s: mujoco.mj_name2id(m, t, s)
        J = mujoco.mjtObj.mjOBJ_JOINT; A = mujoco.mjtObj.mjOBJ_ACTUATOR; B = mujoco.mjtObj.mjOBJ_BODY; GM = mujoco.mjtObj.mjOBJ_GEOM
        self.jid = {j: nm(J, f"j{j}") for j in range(self.fm, self.n) if nm(J, f"j{j}") >= 0}
        self.bid = {j: nm(B, f"seg{j}") for j in range(self.fm, self.n)}
        self.qadr = {j: m.jnt_qposadr[i] for j, i in self.jid.items()}
        self.dadr = {j: m.jnt_dofadr[i] for j, i in self.jid.items()}
        self.winch_j = nm(J, "winch"); self.wq = m.jnt_qposadr[self.winch_j]; self.wd = m.jnt_dofadr[self.winch_j]
        self.use_lk = (mode == "leg") or g == "A"
        self.act_w = nm(A, "winch_motor"); self.act_c = nm(A, "crank_motor") if self.use_lk else -1
        self.act_spin = nm(A, "rotor_speed") if spin else -1
        self.bolts = {}
        for k in range(m.nu):
            an = mujoco.mj_id2name(m, A, k)
            if an and an.startswith("bolt_"):
                self.bolts[an.split("_")[1]] = k
        self.bolt_geom = {ln: nm(GM, f"boltg_{ln}") for ln in self.bolts}
        self.bolt_j = {ln: nm(J, f"bolt_{ln}") for ln in self.bolts}
        self.crank_j = nm(J, "crank") if self.use_lk else -1
        self.spin_j = nm(J, "spin") if spin else -1
        self.lift_j = nm(J, "lift") if stance else -1
        self.w_target = 0.0; self.w_cmd = 0.0
        self.c_target = None; self.c_cmd = None
        self.omega_cmd = 0.0; self.omega_target = 0.0
        self.bolt_target = {ln: 0.0 for ln in self.bolts}       # 0 = extended (locked), stroke = retracted
        self.bolt_stroke = {ln: float(m.actuator_ctrlrange[k][1]) for ln, k in self.bolts.items()}
        self.lift_scale = 0.0
        self.fric_on = True
        self.cord_L = float(m.tendon_lengthspring[0, 1]); self.cord_k = float(m.tendon_stiffness[0])
        sid = lambda s: nm(mujoco.mjtObj.mjOBJ_SENSOR, s)
        self.sF = {j: m.sensor_adr[sid(f"F{j}")] for j in range(self.fm, self.n)}
        self.sT = {j: m.sensor_adr[sid(f"T{j}")] for j in range(self.fm, self.n)}
        self.rec = {}
        self.t_rec = []
        mujoco.mj_forward(m, self.d)
        if self.use_lk:
            self.c_cmd = self.c_target = float(self.d.qpos[m.jnt_qposadr[self.crank_j]])
        if spin: pass
        # lift forces per blade segment
        self.lift = None
        if mode == "prop":
            L = LD.lift_per_segment(g); npf = AC.arm_params(g)["prop_n_fixed"]
            self.lift = {npf + k: L[k] for k in range(len(L))}

    # ---------------- commands
    def set_winch(self, x_m): self.w_target = x_m
    def set_crank(self, ang_rad): self.c_target = ang_rad
    def set_bolt(self, ln, retracted):
        for k in self.bolts:
            if k == ln or (k.startswith(ln) and k[len(ln):] == "n"):          # "L0" also moves its mirror bolt "L0n"
                self.bolt_target[k] = self.bolt_stroke[k] if retracted else 0.0
    def set_spin(self, w): self.omega_target = w

    def q(self, j): return float(self.d.qpos[self.qadr[j]])
    def qdeg(self, j): return math.degrees(self.q(j))

    # ---------------- one control + physics step
    def step(self, dt_ctrl=None):
        m, d = self.m, self.d; dt = m.opt.timestep
        # winch servo: slewed target, voltage from a P loop, DC motor torque-speed inside the actuator
        dw = self.w_target - self.w_cmd; sl = WINCH_SPEED * dt
        self.w_cmd += max(-sl, min(sl, dw))
        d.ctrl[self.act_w] = max(-12.0, min(12.0, KPW * (self.w_cmd - d.qpos[self.wq])))
        if self.act_c >= 0:
            dc = self.c_target - self.c_cmd; sc = CRANK_SPEED * dt
            self.c_cmd += max(-sc, min(sc, dc))
            qc = d.qpos[m.jnt_qposadr[self.crank_j]]
            d.ctrl[self.act_c] = max(-12.0, min(12.0, KPC * (self.c_cmd - qc)))
        for ln, k in self.bolts.items():
            d.ctrl[k] = self.bolt_target[ln]
        if self.act_spin >= 0:
            da = self.omega_target - self.omega_cmd; sa = 60.0 * dt
            self.omega_cmd += max(-sa, min(sa, da))
            d.ctrl[self.act_spin] = self.omega_cmd
        # lift (aerodynamic) as applied forces at the segment CGs, scaling with spin^2
        if self.lift is not None:
            w = float(d.qvel[m.jnt_dofadr[self.spin_j]]) if self.spin_j >= 0 else 0.0
            sc = (w / HOVER_W[self.g]) ** 2 * self.lift_scale
            for j, F in self.lift.items():
                d.xfrc_applied[self.bid[j], :] = 0.0
                d.xfrc_applied[self.bid[j], 2] = F * sc
        # load dependent bush friction: mu * r_pin * |pin reaction| (previous step)
        if self.fric_on:
            for j, dof in self.dadr.items():
                Fn = float(np.linalg.norm(d.sensordata[self.sF[j]:self.sF[j] + 3]))
                m.dof_frictionloss[dof] = G.MU_BUSH * G.PIN_R * 1e-3 * Fn
        mujoco.mj_step(m, d)

    # ---------------- readings
    def tension(self):
        """cord tension (N): linear elastic cord, one-sided (zero when slack)"""
        return self.cord_k * max(0.0, float(self.d.ten_length[0]) - self.cord_L)

    def limit_torques(self):
        d = self.d; out = {}
        for i in range(d.nefc):
            if d.efc_type[i] == mujoco.mjtConstraint.mjCNSTR_LIMIT_JOINT:
                jn = mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_JOINT, int(d.efc_id[i]))
                out[jn] = out.get(jn, 0.0) + float(d.efc_force[i])
        return out

    def bolt_force(self, ln):
        """sum of contact normal forces on the bolt capsule (N)"""
        m, d = self.m, self.d; gid = self.bolt_geom[ln]; tot = 0.0; f6 = np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            if c.geom1 == gid or c.geom2 == gid:
                mujoco.mj_contactForce(m, d, i, f6); tot += abs(f6[0])
        return tot

    def pin_force(self, j): return float(np.linalg.norm(self.d.sensordata[self.sF[j]:self.sF[j] + 3]))

    def record(self):
        d = self.d; m = self.m
        r = self.rec
        def add(k, v): r.setdefault(k, []).append(v)
        add("t", d.time)
        for j in self.jid: add(f"q{j}", self.qdeg(j))
        add("winch", float(d.qpos[self.wq]) * 1e3)
        add("cord_len_mm", float(d.ten_length[0]) * 1e3)
        add("cord_slack_mm", (self.cord_L - float(d.ten_length[0])) * 1e3)
        add("cord_T", self.tension())
        add("omega", float(d.qvel[m.jnt_dofadr[self.spin_j]]) if self.spin_j >= 0 else 0.0)
        lt = self.limit_torques()
        for j in self.jid: add(f"lim{j}", lt.get(f"j{j}", 0.0))
        for j in self.jid: add(f"F{j}", self.pin_force(j))
        for ln in self.bolts:
            add(f"bolt_{ln}_act", float(d.actuator_force[self.bolts[ln]]))
            add(f"bolt_{ln}_x", float(d.qpos[m.jnt_qposadr[self.bolt_j[ln]]]) * 1e3)
            add(f"bolt_{ln}_F", self.bolt_force(ln))
        if self.crank_j >= 0:
            add("crank", math.degrees(float(d.qpos[m.jnt_qposadr[self.crank_j]])))
            add("crank_tau", float(d.actuator_force[self.act_c if self.act_c >= 0 else self.act_c_saved]))   # act_c is set to -1 while the servo is switched off: read the saved index, not the last actuator
            add("coupler_F", self.coupler_force())
        add("winch_F", float(d.actuator_force[self.act_w]))
        if self.lift_j >= 0:
            add("body_z_mm", float(d.qpos[m.jnt_qposadr[self.lift_j]]) * 1e3)
            add("foot_F", self.foot_force())

    def coupler_force(self):
        d = self.d; f = 0.0
        for i in range(d.nefc):
            if d.efc_type[i] == mujoco.mjtConstraint.mjCNSTR_EQUALITY:
                f += abs(float(d.efc_force[i])) ** 2
        return math.sqrt(f)

    def foot_force(self):
        m, d = self.m, self.d; gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "foot"); fl = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "floor"); tot = 0.0; f6 = np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            if {c.geom1, c.geom2} == {gid, fl}:
                mujoco.mj_contactForce(m, d, i, f6); tot += f6[0]
        return tot

    def run(self, seconds, rec_every=0.01, until=None):
        n = int(round(seconds / self.m.opt.timestep)); k = max(1, int(round(rec_every / self.m.opt.timestep)))
        for i in range(n):
            self.step()
            if i % k == 0: self.record()
            if until is not None and i % 50 == 0 and until(self): return i * self.m.opt.timestep
        return seconds

    def arr(self, k): return np.array(self.rec[k])

    def save(self, name):
        np.savez(os.path.join(OUT, name + ".npz"), **{k: np.array(v) for k, v in self.rec.items()})


def S(g, **kw):
    return Sim(g, "prop", spin=True, **kw)


# ======================================================================================================================
def prop_cycle(g, verbose=True):
    """Stowed -> spin-up with the cord taut -> cord payout (controlled deployment) -> stop and latch -> hover and max rpm -> spin down ->
    knuckle curl test by cord pull -> unlatch and cord reel-in to the stowed pose -> latch.  Everything by actuator commands."""
    sim = Sim(g, "prop", spin=True)
    d = sim.d; res = dict(group=g, events=[])
    jp = G.DESIGN[g]["jp"]; jl = G.DESIGN[g]["jl"]
    latch_names = list(sim.bolts)
    lock_ln = {"A": "L2", "B": "L1"}[g]
    prop_swing = G.DESIGN[g]["prop_swing"]
    payout = -(CD.cord_points(g)[jp]["lever"] * math.radians(abs(prop_swing)) + 0.0) * 1e-3 - 0.012     # m: cord path growth to propeller + margin
    pay_total = -(sum(-CD.cord_points(g)[j]["lever"] * math.radians(AC.deltas_mine(g, "propeller")[j]) for j in CD.cord_points(g)) * 1e-3) - 0.004
    ev = lambda s: (res["events"].append(f"t={d.time:6.2f}s  {s}"), print(f"  [{g}] t={d.time:6.2f}  {s}") if verbose else None)
    # 0. hold stowed
    sim.run(0.4)
    qs0 = {j: sim.qdeg(j) for j in sim.jid}
    res["stowed_hold"] = dict(max_abs_q_deg=max(abs(v) for v in qs0.values()), cord_T_N=sim.tension())
    ev(f"stowed hold: max |q| {res['stowed_hold']['max_abs_q_deg']:.3f} deg, cord tension {sim.tension():.1f} N")
    # 1. unlock the exit-hinge bolt
    sim.set_bolt(lock_ln, True)                      # only the exit-hinge latch retracts; B body-hinge bolts L0 stay extended in ball and propeller mode
    sim.run(0.5)
    ev("exit-hinge bolt retracted: x = " + ", ".join(f"{ln} {sim.arr('bolt_%s_x' % ln)[-1]:.1f} mm" for ln in latch_names))
    if g == "A":
        # 1b. rev 5: the single exit hinge is swung by the crank servo S_L through the coupler; the winch pays out in step; the hard up-stop pad (joint limit) ends the swing
        lk = G.linkage_for(g); phis = np.radians(lk["phis"]); ths = lk["ths"]; order = np.argsort(phis)
        phi_of_th = lambda th: float(np.interp(th, ths[::-1], phis[::-1])) if ths[0] > ths[-1] else float(np.interp(th, ths, phis))
        phi_dep = phi_of_th(prop_swing)
        lever_j = CD.cord_points(g)[jp]["lever"]
        sim.set_crank(phi_dep)
        th_of_phi = lambda p: float(np.interp(p, phis[order], ths[order]))
        n_steps = int(10.0 / sim.m.opt.timestep); t_end = None
        for i in range(n_steps):
            phi_now = float(d.qpos[sim.m.jnt_qposadr[sim.crank_j]])
            sim.set_winch(-(lever_j * math.radians(abs(th_of_phi(phi_now)))) * 1e-3 - 0.0002)
            sim.step()
            if i % 50 == 0: sim.record()
            if abs(phi_now - phi_dep) < math.radians(0.3) and abs(sim.c_cmd - sim.c_target) < 1e-9 and t_end is None: t_end = d.time
            if t_end is not None and d.time - t_end > 0.6: break
        res["crank_deploy"] = dict(t_s=t_end, swing_deg=sim.qdeg(jp), crank_tau_peak_Nm=float(np.max(np.abs(sim.arr("crank_tau")))), winch_F_peak_N=float(np.max(np.abs(sim.arr("winch_F")))),
                                   coupler_F_peak_N=float(np.max(sim.arr("coupler_F"))))
        ev(f"crank deployed the exit hinge to {sim.qdeg(jp):.2f} deg (stop at {prop_swing - 0.1:.1f}); crank torque peak {res['crank_deploy']['crank_tau_peak_Nm']:.2f} N m")
        sim.set_bolt(lock_ln, False); sim.run(0.6)
        ev(f"latch {lock_ln} extended in the propeller bore: bolt x {sim.arr('bolt_%s_x' % lock_ln)[-1]:.2f} mm")
        sim.act_c_saved = sim.act_c; sim.act_c = -1; d.ctrl[sim.act_c_saved] = 0.0          # crank servo unpowered for the rest: the bolt and the stop carry everything (conservative)
        sim.run(0.4)
    # 2. spin-up to 200 rpm with the cord taut: the cord holds the arm stowed against the centrifugal deploy moment
    sim.set_spin(20.94); sim.run(1.5)
    res["spin200_taut"] = dict(cord_T_N=sim.tension(), max_q_deg=max(abs(sim.qdeg(j)) for j in sim.jid), win_F=float(d.actuator_force[sim.act_w]),
                               q_deg={j: sim.qdeg(j) for j in sim.jid})
    ev(f"200 rpm, cord taut: cord tension {sim.tension():.1f} N, max |q| {res['spin200_taut']['max_q_deg']:.2f} deg: " + ", ".join(f"j{j} {sim.qdeg(j):.1f}" for j in sim.jid))
    # 3. pay out the cord slowly: controlled deployment
    sim.set_winch(pay_total)
    t_dep = sim.run(8.0, until=lambda s: abs(s.qdeg(jp) - prop_swing) < 0.7 and abs(s.d.qvel[s.dadr[jp]]) < 0.05 and all(abs(s.qdeg(j) - AC.deltas_mine(g, "propeller")[j]) < 1.0 for j in s.jid))
    ev(f"cord paid out to {pay_total * 1e3:.1f} mm: swing at {sim.qdeg(jp):.2f} deg (stop {prop_swing - 0.1:.1f})")
    sim.run(0.5)
    qd = {j: sim.qdeg(j) for j in sim.jid}
    ev("deployed q: " + ", ".join(f"j{j} {qd[j]:.1f}" for j in sorted(qd)))
    res["deploy"] = dict(q_deg=qd, t_deploy_s=d.time, swing_deg=qd[jp], cord_slack_mm=float(sim.arr("cord_slack_mm")[-1]), cord_T_N=sim.tension())
    # 4. latch the prop-exit swing (A: already latched before spin-up)
    if g != "A":
        sim.set_bolt(lock_ln, False); sim.run(0.6)
        ev(f"latch {lock_ln} extended: bolt x {sim.arr('bolt_%s_x' % lock_ln)[-1]:.2f} mm")
    # 5. spin to hover with lift, hold 1.2 s; then max rpm
    sim.lift_scale = 1.0
    sim.set_spin(HOVER_W[g]); sim.run(HOVER_W[g] / 60.0 + 1.5)
    hov = {}
    i0 = -int(0.5 / 0.01)
    for j in sim.jid:
        hov[j] = dict(q_deg=float(np.mean(sim.arr(f"q{j}")[i0:])), F_pin_N=float(np.mean(sim.arr(f"F{j}")[i0:])), limit_Nm=float(np.mean(sim.arr(f"lim{j}")[i0:])))
    res["hover"] = dict(rpm=HOVER_W[g] * 30 / math.pi, joints=hov, cord_T_N=float(np.mean(sim.arr("cord_T")[i0:])), cord_slack_mm=float(np.mean(sim.arr("cord_slack_mm")[i0:])),
                        bolt_F_N={ln: float(np.max(sim.arr(f"bolt_{ln}_F")[i0:])) for ln in latch_names},
                        bolt_hold_N={ln: float(np.max(np.abs(sim.arr(f"bolt_{ln}_act")[i0:]))) for ln in latch_names},
                        coupler_F_N=(float(np.mean(sim.arr("coupler_F")[i0:])) if "coupler_F" in sim.rec else None),
                        crank_deg=(float(np.mean(sim.arr("crank")[i0:])) if "crank" in sim.rec else None))
    ev(f"hover {res['hover']['rpm']:.0f} rpm: cord T {res['hover']['cord_T_N']:.2f} N, slack {res['hover']['cord_slack_mm']:.1f} mm; bolt F max " + str(res['hover']['bolt_F_N']))
    sim.set_spin(MAX_W); sim.run((MAX_W - HOVER_W[g]) / 60.0 + 1.2)
    mx = {}
    for j in sim.jid:
        mx[j] = dict(q_deg=float(np.mean(sim.arr(f"q{j}")[i0:])), F_pin_N=float(np.mean(sim.arr(f"F{j}")[i0:])), limit_Nm=float(np.mean(sim.arr(f"lim{j}")[i0:])))
    res["maxrpm"] = dict(rpm=MAX_W * 30 / math.pi, joints=mx, cord_T_N=float(np.mean(sim.arr("cord_T")[i0:])), cord_slack_mm=float(np.mean(sim.arr("cord_slack_mm")[i0:])),
                         bolt_F_N={ln: float(np.max(sim.arr(f"bolt_{ln}_F")[i0:])) for ln in latch_names},
                         bolt_hold_N={ln: float(np.max(np.abs(sim.arr(f"bolt_{ln}_act")[i0:]))) for ln in latch_names},
                         coupler_F_N=(float(np.mean(sim.arr("coupler_F")[i0:])) if "coupler_F" in sim.rec else None),
                         crank_deg=(float(np.mean(sim.arr("crank")[i0:])) if "crank" in sim.rec else None))
    ev(f"2060 rpm: cord T {res['maxrpm']['cord_T_N']:.2f} N, slack {res['maxrpm']['cord_slack_mm']:.1f} mm")
    # 6. spin down, lift off
    sim.set_spin(0.0); sim.run(MAX_W / 60.0 + 1.0); sim.lift_scale = 0.0; sim.run(0.5)
    ev("rest: q " + ", ".join(f"j{j} {sim.qdeg(j):.1f}" for j in sorted(sim.jid)))
    # 7. knuckle curl by cord pull (the prop-exit swing is latched)
    kn = [j for j in sim.jid if AC.group(g)[2][j]["kind"] == "knuckle"]
    q_before = {j: sim.qdeg(j) for j in kn}
    curl_x = -(CD.cord_points(g)[jp]["lever"] * math.radians(abs(prop_swing))) * 1e-3 + 0.0005     # cord taut with the knuckles at the flexion stops, swing still deployed
    sim.m.actuator_forcerange[sim.act_w] = [-100.0, 100.0]          # servo torque limit register set to about a third of stall for curling [assumed firmware choice]
    sim.set_winch(curl_x)
    t0 = d.time
    sim.run(8.0, until=lambda s: all(abs(s.qdeg(j)) < 0.3 for j in kn if j in s.jid) and abs(s.w_cmd - s.w_target) < 1e-6)
    sim.run(0.5)
    q_after = {j: sim.qdeg(j) for j in sim.jid}
    ev("cord reeled in (all bolts as is): q " + ", ".join(f"j{j} {q_after[j]:.1f}" for j in sorted(q_after)))
    res["curl_by_cord"] = dict(q_before=q_before, q_after=q_after, t_s=d.time - t0, cord_T_N=sim.tension(), winch_F_N=float(d.actuator_force[sim.act_w]))
    # 8. pay out again: back to straight (gravity opens the knuckles)
    sim.m.actuator_forcerange[sim.act_w] = [-294.0, 294.0]
    sim.set_winch(pay_total); sim.run(8.0)
    q_str = {j: sim.qdeg(j) for j in sim.jid}
    ev("cord paid out again: q " + ", ".join(f"j{j} {q_str[j]:.1f}" for j in sorted(q_str)))
    res["straighten_by_gravity"] = dict(q_deg=q_str)
    sim.save(f"prop_cycle_{g}")
    sim.res = res
    return sim, res


def stow_return(g, sim=None, verbose=True):
    """Continuation: unlatch, reel in, latch: the arm sits flush.  Run on a fresh deployment is not needed: continue from prop_cycle."""
    res = {}
    d = sim.d; jp = G.DESIGN[g]["jp"]
    lock_ln = {"A": "L2", "B": "L1"}[g]
    sim.set_bolt(lock_ln, True)
    sim.run(0.5)
    sim.m.actuator_forcerange[sim.act_w] = [-100.0, 100.0]
    if g == "A":
        # curl the knuckles with the cord (exit hinge held by the crank), then the crank swings the hinge back with the winch following the table
        lever_j = CD.cord_points(g)[jp]["lever"]; prop_swing = G.DESIGN[g]["prop_swing"]
        sim.act_c = sim.act_c_saved
        qc = float(d.qpos[sim.m.jnt_qposadr[sim.crank_j]]); sim.c_cmd = sim.c_target = qc
        sim.set_winch(-(lever_j * math.radians(abs(prop_swing))) * 1e-3 + 0.0005)
        sim.run(10.0, until=lambda s: all(abs(s.qdeg(j)) < 0.3 for j in s.jid if j != jp) and abs(s.w_cmd - s.w_target) < 1e-6)
        lk = G.linkage_for(g); phis = np.radians(lk["phis"]); ths = lk["ths"]; order = np.argsort(phis)
        th_of_phi = lambda p: float(np.interp(p, phis[order], ths[order]))
        sim.set_crank(math.radians(lk["phi0"]))
        for i in range(int(10.0 / sim.m.opt.timestep)):
            phi_now = float(d.qpos[sim.m.jnt_qposadr[sim.crank_j]])
            sim.set_winch(-(lever_j * math.radians(abs(th_of_phi(phi_now)))) * 1e-3 + 0.0005)
            sim.step()
            if i % 50 == 0: sim.record()
            if abs(phi_now - math.radians(lk["phi0"])) < math.radians(0.3) and abs(sim.c_cmd - sim.c_target) < 1e-9: break
        sim.run(0.5)
    else:
        sim.set_winch(0.0005)
        sim.run(12.0, until=lambda s: all(abs(s.qdeg(j)) < 0.3 for j in s.jid) and abs(s.w_cmd - s.w_target) < 1e-6)
        sim.run(0.5)
    sim.set_bolt(lock_ln, False)
    sim.run(0.6)
    q = {j: sim.qdeg(j) for j in sim.jid}
    res = dict(q_deg=q, max_abs_q_deg=max(abs(v) for v in q.values()), cord_T_N=sim.tension(), t_s=d.time,
               bolt_x_mm={ln: float(sim.arr(f"bolt_{ln}_x")[-1]) for ln in sim.bolts})
    # tip radius vs skin: farthest point of the last segment from the sphere centre (mesh vertices in the world frame)
    mujoco.mj_forward(sim.m, d)
    last = sim.bid[sim.n - 1]
    gid = [i for i in range(sim.m.ngeom) if sim.m.geom_bodyid[i] == last and sim.m.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH][0]
    mid = sim.m.geom_dataid[gid]; va = sim.m.mesh_vertadr[mid]; vn = sim.m.mesh_vertnum[mid]
    V = sim.m.mesh_vert[va:va + vn]; R_ = d.geom_xmat[gid].reshape(3, 3); P_ = d.geom_xpos[gid]
    W = (V @ R_.T + P_)
    res["last_segment_max_radius_mm"] = float(np.max(np.linalg.norm(W, axis=1)) * 1e3)
    res["sphere_radius_mm"] = 150.0
    if verbose:
        print(f"  [{g}] stowed again: max |q| {res['max_abs_q_deg']:.2f} deg, last segment max radius {res['last_segment_max_radius_mm']:.2f} mm (skin 150), bolt x {res['bolt_x_mm']}")
    sim.save(f"prop_cycle_{g}_full")
    return res


# ======================================================================================================================
def leg_swing_run(g, verbose=True):
    """Crank servo swings the leg-exit hinge from stowed to the leg end, the winch pays out in step (firmware table), the end is held at the toggle."""
    sim = Sim(g, "leg"); d = sim.d
    lk = G.linkage_for(g); jl = G.DESIGN[g]["jl"]
    cps = CD.cord_points(g)
    lever = cps[jl]["lever"]
    ths = lk["ths"]; phis = np.radians(lk["phis"])
    # table: crank angle -> swing angle (deg); winch payout = lever x |swing| (+ small slack)
    order = np.argsort(phis)
    th_of_phi = lambda p: float(np.interp(p, phis[order], ths[order]))
    res = dict(group=g, linkage=dict(a_mm=lk["a"], b_mm=lk["b"], c_mm=lk["c"], crank_sweep_deg=abs(lk["phi_end"] - lk["phi0"]),
                                     adv_min_mid=float(np.min(lk["adv"][int(0.2 * len(lk["adv"])):int(0.8 * len(lk["adv"]))])),
                                     worst_angle_mid_deg=float(np.max(lk["angle"][int(0.2 * len(lk["angle"])):int(0.8 * len(lk["angle"]))]))))
    ev = lambda s: print(f"  [{g}-leg] t={d.time:6.2f}  {s}") if verbose else None
    sim.run(0.3)
    res["stowed_hold"] = dict(max_abs_q_deg=max(abs(sim.qdeg(j)) for j in sim.jid), cord_T_N=sim.tension())
    sim.set_bolt("L0" if g == "B" else "L2", True)         # B: body-hinge bolts retract (leg-exit).  A (rev 5): the exit-hinge bolt L2 retracts too: one hinge does both swings
    sim.run(0.4)
    # command: crank target to the over-centre end; winch follows the table
    target_end = math.radians(lk["phi_end"] + np.sign(lk["phi_end"] - lk["phi0"]) * 1.5)
    sim.set_crank(target_end)
    ts = []; t_end = None
    tstart = d.time
    n = int(12.0 / sim.m.opt.timestep)
    for i in range(n):
        phi_now = float(d.qpos[sim.m.jnt_qposadr[sim.crank_j]])
        swing = th_of_phi(phi_now)                       # deg, <= 0
        # winch command from the kinematic table of the crank angle (cord path grows with the swing); knuckles stay at the flexion stop
        sim.set_winch(-(lever * math.radians(abs(swing))) * 1e-3 - 0.0002)
        sim.step()
        if i % 50 == 0: sim.record()
        if abs(phi_now - target_end) < math.radians(0.3) and abs(sim.c_cmd - sim.c_target) < 1e-9 and t_end is None:
            t_end = d.time
        if t_end is not None and d.time - t_end > 1.0: break
    sim.run(0.5)
    qe = {j: sim.qdeg(j) for j in sim.jid}
    ev("end pose: q " + ", ".join(f"j{j} {qe[j]:.1f}" for j in sorted(qe)))
    # check against the kinematic table: swing from the engine vs the table at the recorded crank angle
    cr = np.radians(sim.arr("crank")); sw_eng = sim.arr(f"q{jl}")
    sw_tab = np.array([th_of_phi(p) for p in cr])
    res["swing_vs_table_max_err_deg"] = float(np.max(np.abs(sw_eng - sw_tab)[len(cr) // 20:]))
    res["end_pose_q_deg"] = qe
    res["swing_end_deg"] = qe[jl]; res["target_swing_deg"] = G.leg_swing(g)
    res["crank_tau_peak_Nm"] = float(np.max(np.abs(sim.arr("crank_tau")))); res["winch_F_peak_N"] = float(np.max(np.abs(sim.arr("winch_F"))))
    res["cord_T_peak_N"] = float(np.max(sim.arr("cord_T")))
    res["coupler_F_peak_N"] = float(np.max(sim.arr("coupler_F")))
    res["t_swing_s"] = (t_end - tstart) if t_end else None
    # hold at the toggle: servo off (command voltage 0) and check the swing does not creep
    sim.c_target = None
    ev(f"swing end {qe[jl]:.1f} deg (target {G.leg_swing(g):.1f}); crank torque peak {res['crank_tau_peak_Nm']:.2f} N m; winch force peak {res['winch_F_peak_N']:.1f} N")
    # servo unloaded hold: voltage off, add a probe by letting the sim run with ctrl 0
    sim.act_c_saved = sim.act_c; sim.act_c = -1; d.ctrl[sim.act_c_saved] = 0.0
    sim.run(1.0)
    res["hold_unpowered"] = dict(swing_deg=sim.qdeg(jl), crank_tau=float(d.actuator_force[sim.act_c_saved]))
    ev(f"servo unpowered 1 s: swing {sim.qdeg(jl):.2f} deg")
    # knuckle test in the leg pose: pay out +14 mm, gravity straightens?  then reel in
    sim.act_c = sim.act_c_saved
    sim.set_crank(float(d.qpos[sim.m.jnt_qposadr[sim.crank_j]])); sim.c_cmd = float(d.qpos[sim.m.jnt_qposadr[sim.crank_j]])
    kn = [j for j in sim.jid if AC.group(g)[2][j]["kind"] == "knuckle"]
    w0 = sim.w_target
    sim.set_winch(w0 - 0.016); sim.run(5.0)
    q_slack = {j: sim.qdeg(j) for j in kn}
    sim.set_winch(w0 + 0.002); sim.run(6.0)
    q_taut = {j: sim.qdeg(j) for j in kn}
    res["leg_pose_knuckles"] = dict(slack_q_deg=q_slack, taut_q_deg=q_taut, cord_T_N=sim.tension())
    ev("leg pose knuckles, cord paid out 16 mm: " + ", ".join(f"j{j} {q_slack[j]:.1f}" for j in kn))
    ev("leg pose knuckles, cord taut: " + ", ".join(f"j{j} {q_taut[j]:.1f}" for j in kn))
    sim.save(f"leg_swing_{g}")
    return sim, res


# ======================================================================================================================
def stance_run(g, verbose=True, share=0.25, weight_N=4.745 * G_ACC):
    """Stand-up from the belly: rotor (mass = share of the robot) lies on the floor on its belly; the crank swings the leg; the foot meets the floor and the leg lifts the body."""
    m_arm = sum(r["mass_g"] for r in AC.segment_table(g) if r["i"] >= G.DESIGN[g]["fm"]) / 1000.0
    pk = json.load(open(os.path.join(HERE, "loads.json")))["pocket"][g]
    m_serv = sum(v["mass_g"] for v in pk.values()) / 1000.0
    m_rot = share * weight_N / G_ACC - m_arm - m_serv
    sim = Sim(g, "leg", stance=True, tag="_stance", rotor_kg=m_rot); d = sim.d
    lk = G.linkage_for(g); jl = G.DESIGN[g]["jl"]
    cps = CD.cord_points(g); lever = cps[jl]["lever"]
    phis = np.radians(lk["phis"]); ths = lk["ths"]; order = np.argsort(phis)
    th_of_phi = lambda p: float(np.interp(p, phis[order], ths[order]))
    res = dict(group=g, share=share, rotor_kg=m_rot, total_kg=m_rot + m_arm + m_serv)
    ev = lambda s: print(f"  [{g}-stance] t={d.time:6.2f}  {s}") if verbose else None
    sim.run(0.5)
    z0 = float(sim.arr("body_z_mm")[-1])
    sim.set_bolt("L0" if g == "B" else "L2", True)
    sim.run(0.4)
    target_end = math.radians(lk["phi_end"] + np.sign(lk["phi_end"] - lk["phi0"]) * 1.5)
    sim.set_crank(target_end)
    n = int(14.0 / sim.m.opt.timestep); t_end = None
    zmax = z0
    foot_first = None
    for i in range(n):
        phi_now = float(d.qpos[sim.m.jnt_qposadr[sim.crank_j]])
        swing = th_of_phi(phi_now)
        sim.set_winch(-(lever * math.radians(abs(swing))) * 1e-3 - 0.0002)
        sim.step()
        if i % 50 == 0:
            sim.record()
            if foot_first is None and sim.arr("foot_F")[-1] > 0.5:
                foot_first = (d.time, swing)
        if abs(phi_now - target_end) < math.radians(0.3) and abs(sim.c_cmd - sim.c_target) < 1e-9 and t_end is None:
            t_end = d.time
        if t_end is not None and d.time - t_end > 1.5: break
    zend = float(sim.arr("body_z_mm")[-1])
    ft = sim.arr("foot_F"); tau = sim.arr("crank_tau")
    res.update(body_lift_mm=zend - z0, foot_contact_at_swing_deg=(foot_first[1] if foot_first else None), foot_F_end_N=float(ft[-1]), weight_share_N=share * weight_N,
               crank_tau_peak_Nm=float(np.max(np.abs(tau))), crank_tau_end_Nm=float(tau[-1]), swing_end_deg=sim.qdeg(jl), foot_F_max_N=float(np.max(ft)),
               coupler_F_peak_N=float(np.max(sim.arr("coupler_F"))), t_reach_end_s=t_end)
    # unpowered hold at the end: servo off
    sim.act_c_saved = sim.act_c; sim.act_c = -1; d.ctrl[sim.act_c_saved] = 0.0
    zb = float(d.qpos[sim.m.jnt_qposadr[sim.lift_j]]) * 1e3
    sim.run(1.5)
    za = float(d.qpos[sim.m.jnt_qposadr[sim.lift_j]]) * 1e3
    res["unpowered_sag_mm"] = zb - za; res["unpowered_foot_F_N"] = float(sim.arr("foot_F")[-1])
    ev(f"body lifted {res['body_lift_mm']:.1f} mm, foot F {res['foot_F_end_N']:.1f} N (share {res['weight_share_N']:.1f} N), crank tau peak {res['crank_tau_peak_Nm']:.2f} N m, "
       f"first foot contact at swing {res['foot_contact_at_swing_deg']}; unpowered sag {res['unpowered_sag_mm']:.2f} mm")
    sim.save(f"stance_{g}")
    return sim, res


# ======================================================================================================================
def main(which="all"):
    out = {}
    path = os.path.join(HERE, "sim_results.json")
    if os.path.exists(path): out = json.load(open(path))
    t0 = time.time()
    if which in ("cycle", "all"):
        for g in "AB":
            print(f"== propeller cycle, arm {g}")
            sim, r = prop_cycle(g)
            r["stow_return"] = stow_return(g, sim)
            out[f"prop_cycle_{g}"] = r
            print(f"   ({time.time() - t0:.0f} s)")
    if which in ("leg", "all"):
        for g in "AB":
            print(f"== leg swing, arm {g}")
            sim, r = leg_swing_run(g); out[f"leg_swing_{g}"] = r
            print(f"   ({time.time() - t0:.0f} s)")
    if which in ("stance", "all"):
        for g in "AB":
            print(f"== stance, arm {g}")
            sim, r = stance_run(g); out[f"stance_{g}"] = r
            print(f"   ({time.time() - t0:.0f} s)")
    if which in ("sens", "all"):
        # rev 5: the lock play no longer sits in the leg ground loop (A's exit hinge ends on the crank toggle).  Where it matters now: the propeller
        # latches (A L2 at the up-stop pad, B L0 body-hinge bolts, B L1) and the crank servo backlash at the toggle.
        sens = {}
        for gap in (0.3, 0.05, 0.0):
            G.BOLT_GAP = gap
            row = {}
            for g in "AB":
                sim, r = prop_cycle(g, verbose=False)
                hv = r["hover"]; jx = G.DESIGN[g]["jp"]
                row[g] = dict(exit_hinge_q_deg=hv["joints"][jx]["q_deg"], exit_hinge_pin_N=hv["joints"][jx]["F_pin_N"], exit_hinge_limit_Nm=hv["joints"][jx]["limit_Nm"],
                              bolt_F_N=hv["bolt_F_N"], bolt_F_max_rpm_N=r["maxrpm"]["bolt_F_N"], q_j0_deg=hv["joints"].get(0, {}).get("q_deg"))
            sens[str(gap)] = row
            print(f"   lock gap {gap:.2f} mm: A exit hinge {row['A']['exit_hinge_q_deg']:.2f} deg bolt {row['A']['bolt_F_N']}; B j0 {row['B']['q_j0_deg']} deg bolts {row['B']['bolt_F_N']}")
        G.BOLT_GAP = 0.3
        out["lock_gap_sensitivity"] = sens
        # crank backlash 0.5 deg (servo table) turned into swing error through the linkage advantage (calc)
        bl = {}
        for g in "AB":
            lk = G.linkage_for(g); phis = lk["phis"]; ths = lk["ths"]
            order = np.argsort(phis)
            f = lambda p: float(np.interp(p, phis[order], ths[order]))
            e0 = abs(f(phis[0] + 0.5 * np.sign(phis[-1] - phis[0])) - ths[0]); e1 = abs(f(phis[-1] - 0.5 * np.sign(phis[-1] - phis[0])) - ths[-1])
            mid = len(phis) // 2; em = abs(f(phis[mid] + 0.5) - f(phis[mid]))
            bl[g] = dict(swing_error_at_stowed_end_deg=e0, swing_error_at_leg_end_deg=e1, swing_error_mid_deg=em)
            print(f"   crank backlash 0.5 deg: arm {g}: swing error {e0:.3f} deg at the stowed end, {e1:.3f} deg at the leg end, {em:.2f} deg mid-swing")
        out["crank_backlash_sensitivity"] = bl
    json.dump(out, open(path, "w"), indent=1, default=float)


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "all")
