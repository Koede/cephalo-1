"""Cephalo-2 single arm on the desk stand, FULL sim (2026-11-19): arm_desk.py + what it left out.

Added: detent clutches (j0, j2-j7) in series with each servo, winch line modes, a servo heating estimate, hand3 rotor thrust
and reaction torque, a shove on the hand, the fist (fingers folded) collision envelope, and a hold-up fold to Z-park on
power loss.  python3 arm_full.py -> arm_full_results.json, view/sim_data.js
Clutch model: saturating spring (stiff to the slip torque, then constant torque, springs back), +-travel stops.  (est.)
"""
import json, base64
import numpy as np
import mujoco
import arm_desk as AD
from arm_desk import (G, MM, S_J, TYP, SPIGOT, NJ, LIM, SV, SERVO, RATED, STALL, CLUTCH_FRAC, GEAR_LIMIT, ARMATURE, HAND, I_STALL, I_IDLE,
                      BACKDRIVE, BASE, rk, link_masses, inertial, POSES, deg)

T_LINE = {"soft": 25.0, "firm": 60.0, "tight": 150.0}
TRAVEL = np.radians([25, 0, 40, 40, 40, 40, 40, 40])
TAU_TH = 60.0                    # s, servo winding thermal time constant (est.); index 1.0 = steady state at rated torque
THRUST_MAX, Q_REACT = 21.5, 0.63  # hand3 low thrust estimate (N), motor reaction torque at full thrust (N m)
VBUS = 12.0
FIST = dict(r=0.045, L=0.045)    # fingers folded: envelope beyond the blade plane (est., not from the hand CAD)


def slip_torque(line):
    return np.where(CLUTCH_FRAC > 0, CLUTCH_FRAC * STALL * T_LINE[line] / 60.0, np.inf)


def build(backdrive, base_free=True, fist=False, base=BASE):
    parts, org, end = link_masses(); B = base
    m_base = B["m_print"] + B["ballast"] + inertial(parts[0])[0]
    xml = f"""<mujoco model="arm_full"><compiler angle="radian"/>
<option timestep="0.0005" gravity="0 0 -{G}" integrator="implicitfast" cone="elliptic" impratio="10"/>
<default><geom condim="3" friction="0.6 0.005 0.0001" solref="0.004 1"/><joint damping="0.05"/></default>
<worldbody><geom name="desk" type="plane" size="1.5 1.5 0.1" friction="{B['mu']} 0.005 0.0001"/>
<body name="base" pos="0 0 0">{'<freejoint name="base"/>' if base_free else ''}
 <inertial pos="0 0 0.022" mass="{m_base:.4f}" diaginertia="{m_base*B['half']**2/5:.5f} {m_base*B['half']**2/5:.5f} {m_base*B['half']**2/3:.5f}"/>
 <geom name="plate" type="box" pos="0 0 {B['t']/2}" size="{B['half']} {B['half']} {B['t']/2}" friction="{B['mu']} 0.005 0.0001" rgba="0.25 0.27 0.30 1"/>
 <geom name="ballast" type="cylinder" pos="0 0 {B['t']+B['ball_h']/2}" size="{B['ball_r']} {B['ball_h']/2}" rgba="0.12 0.12 0.13 1"/>
 <geom name="pedestal" type="cylinder" pos="0 0 {B['wall_z']/2}" size="{B['ped_r']} {B['wall_z']/2}" rgba="0.25 0.27 0.30 1"/>
 <body name="L0" pos="0 0 {B['wall_z']}" xyaxes="0 0 1 0 1 0">
  <geom name="g0" type="capsule" fromto="0.004 0 0 {S_J[0]-0.010} 0 0" size="{rk(0.025)}" rgba="0.9 0.9 0.88 1"/>
"""
    close = ""; tend = ""
    for k in range(1, 9):
        m, c, I = inertial(parts[k]); Lk = end[k] - org[k]; j = k - 1
        axis = "0 1 0" if TYP[j] == "p" else "0 0 1"; cl = CLUTCH_FRAC[j] > 0
        sj = (f'<joint name="j{j}" type="hinge" axis="{axis}" range="{LIM[j,0]} {LIM[j,1]}" limited="{"false" if cl else "true"}" armature="{ARMATURE[j]}" '
              f'frictionloss="{backdrive}" solreflimit="0.004 1"/>')
        if cl: tend += f'<fixed name="stop{j}" limited="true" range="{LIM[j,0]} {LIM[j,1]}" solreflimit="0.004 1"><joint joint="j{j}" coef="1"/><joint joint="c{j}" coef="1"/></fixed>'

        if CLUTCH_FRAC[j] > 0:
            xml += (f'<body name="H{k}" pos="{org[k]-org[k-1]} 0 0">{sj}<inertial pos="0 0 0" mass="0.001" diaginertia="1e-7 1e-7 1e-7"/>'
                    f'<body name="L{k}" pos="0 0 0"><joint name="c{j}" type="hinge" axis="{axis}" range="{-TRAVEL[j]} {TRAVEL[j]}" limited="true" '
                    f'armature="1e-4" damping="0.08" solreflimit="0.004 1"/>')
            close += "</body></body>"
        else:
            xml += f'<body name="L{k}" pos="{org[k]-org[k-1]} 0 0">{sj}'; close += "</body>"
        xml += f'<inertial pos="{c} 0 0" mass="{m:.5f}" diaginertia="{I[0]:.3e} {I[1]:.3e} {I[2]:.3e}"/>'
        s_mid = org[k] + Lk / 2
        if k < 8:
            xml += f'<geom name="g{k}" type="capsule" fromto="0.010 0 0 {Lk-0.010} 0 0" size="{rk(s_mid)}" rgba="{"0.9 0.9 0.88" if k % 2 else "0.22 0.40 0.78"} 1"/>'
        else:
            h = HAND; z0 = Lk + h["off"]; zb = z0 + h["blade_z"]
            tipg = (f'<geom name="fist" type="cylinder" fromto="{zb-0.006} 0 0 {zb+FIST["L"]} 0 0" size="{FIST["r"]}" rgba="0.22 0.40 0.78 1"/>' if fist else
                    f'<geom name="rotor" type="cylinder" fromto="{zb-0.006} 0 0 {zb+0.006} 0 0" size="{h["rotor_r"]}" rgba="0.22 0.40 0.78 0.35"/>')
            xml += (f'<geom name="g8" type="capsule" fromto="0.010 0 0 {Lk-0.006} 0 0" size="{rk(s_mid)}" rgba="0.95 0.55 0.15 1"/>'
                    f'<geom name="hand_body" type="cylinder" fromto="{Lk+0.012} 0 0 {zb-0.008} 0 0" size="{h["body_r"]}" rgba="0.2 0.2 0.22 1"/>{tipg}'
                    f'<site name="tip" pos="{zb} 0 0"/>')
    xml += close + "</body></body></worldbody><contact>" + "".join(f'<exclude body1="L{k-1}" body2="L{k}"/>' for k in range(1, 9)) + f"</contact><tendon>{tend}</tendon><actuator>"
    for j in range(NJ):
        xml += f'<motor name="m{j}" joint="j{j}" ctrlrange="{-STALL[j]} {STALL[j]}" ctrllimited="true"/>'
    return mujoco.MjModel.from_xml_string(xml + "</actuator></mujoco>"), xml


def lidx(n):
    if n in ("hand_body", "rotor", "fist"): return 8
    return int(n[1:]) if n[0] == "g" and n[1:].isdigit() else -1


FIXED = {"desk", "plate", "ballast", "pedestal"}


class Arm:
    KP, KD = 150.0, 2.7

    def __init__(self, backdrive="mid", line="tight", base_free=True, fist=False):
        self.m, self.xml = build(BACKDRIVE[backdrive], base_free, fist); m = self.m; self.d = mujoco.MjData(m); self.free = base_free
        self.sq = np.array([m.jnt_qposadr[m.joint(f"j{j}").id] for j in range(NJ)]); self.sd = np.array([m.jnt_dofadr[m.joint(f"j{j}").id] for j in range(NJ)])
        self.cl = [j for j in range(NJ) if CLUTCH_FRAC[j] > 0]
        self.cq = np.array([m.jnt_qposadr[m.joint(f"c{j}").id] for j in self.cl]); self.cd = np.array([m.jnt_dofadr[m.joint(f"c{j}").id] for j in self.cl])
        self.dof2j = {int(a): j for j, a in enumerate(self.sd)}
        self.set_line(line); self.power = True; self.qd = np.zeros(NJ); self.log = []; self.frames = []; self.t_rec = 0.0; self.mode = ""
        self.theta = np.zeros(NJ); self.thrust = 0.0; self.push = np.zeros(3); self.E = 0.0; self.b8 = m.body("L8").id; self.bb = m.body("base").id
        self.pairs = []
        for a in range(m.ngeom):
            for b in range(a + 1, m.ngeom):
                na, nb = m.geom(a).name, m.geom(b).name
                if {na, nb} <= FIXED | {"g0"}: continue
                la, lb = lidx(na), lidx(nb)
                if la >= 0 and lb >= 0 and abs(la - lb) <= 1: continue
                kind = "desk" if "desk" in (na, nb) else ("base" if {na, nb} & (FIXED | {"g0"}) else "self")
                self.pairs.append((a, b, kind, f"{na}-{nb}"))
        mujoco.mj_forward(m, self.d)

    def set_line(self, line):
        self.line = line; ts = slip_torque(line); self.TS = np.array([ts[j] for j in self.cl]); self.KC = self.TS / np.radians(2.0)

    qs = property(lambda s: s.d.qpos[s.sq]); qsv = property(lambda s: s.d.qvel[s.sd])

    def slip(self):
        out = np.zeros(NJ); out[self.cl] = self.d.qpos[self.cq]; return out

    def set_pose(self, q):
        self.d.qpos[self.sq] = q; self.d.qpos[self.cq] = 0; self.d.qvel[:] = 0; self.qd = np.array(q, float); mujoco.mj_forward(self.m, self.d)

    def clearance(self):
        out = dict(self=(1e9, ""), desk=(1e9, ""), base=(1e9, ""))
        for a, b, kind, nm in self.pairs:
            dist = mujoco.mj_geomDistance(self.m, self.d, a, b, 0.5, None)
            if dist < out[kind][0]: out[kind] = (dist, nm)
        return {k: [round(v[0] * 1000, 1), v[1]] for k, v in out.items()}

    def step(self):
        m, d = self.m, self.d
        d.ctrl[:] = np.clip(self.KP * (self.qd - self.qs) - self.KD * self.qsv, -STALL, STALL) if self.power else 0
        d.qfrc_applied[:] = 0; d.qfrc_applied[self.cd] = -np.clip(self.KC * d.qpos[self.cq], -self.TS, self.TS)
        x = d.xmat[self.b8].reshape(3, 3)[:, 0]; d.xfrc_applied[self.b8, :3] = self.thrust * x + self.push
        d.xfrc_applied[self.b8, 3:] = Q_REACT * self.thrust / THRUST_MAX * x + np.cross(d.site_xpos[0] - d.xipos[self.b8], self.push)
        mujoco.mj_step(m, d); dt = m.opt.timestep
        tau = d.qfrc_actuator[self.sd].copy(); fr = np.zeros(NJ)
        for i in range(d.nefc):
            if d.efc_type[i] == mujoco.mjtConstraint.mjCNSTR_FRICTION_DOF and int(d.efc_id[i]) in self.dof2j: fr[self.dof2j[int(d.efc_id[i])]] = d.efc_force[i]
        gear = tau + fr - ARMATURE * d.qacc[self.sd]
        cur = sum(I_IDLE + abs(tau[j]) / STALL[j] * (I_STALL[SERVO[j]] - I_IDLE) for j in range(NJ)) if self.power else 0.0
        self.E += VBUS * cur * dt; self.theta += dt / TAU_TH * (((tau / RATED) ** 2 if self.power else 0) - self.theta)
        hits = []
        for c in d.contact[:d.ncon]:
            if c.dist < 0:
                a, b = m.geom(c.geom1).name, m.geom(c.geom2).name
                if not {a, b} <= FIXED: hits.append((a, b, float(c.dist)))
        tilt = slide = 0.0
        if self.free:
            tilt = float(np.degrees(np.arccos(np.clip(d.xmat[self.bb].reshape(3, 3)[2, 2], -1, 1)))); slide = float(np.hypot(*d.qpos[:2]))
        v = np.zeros(6); mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_SITE, 0, v, 0)
        self.log.append(dict(t=d.time, mode=self.mode, power=self.power, tau=tau, gear=gear, cur=cur, hits=hits, tilt=tilt, slide=slide, tipz=float(d.site_xpos[0][2]),
                             tipv=float(np.linalg.norm(v[3:])), q=self.qs + self.slip(), slip=self.slip(), theta=self.theta.copy(), thrust=self.thrust, line=self.line))
        if d.time >= self.t_rec:
            self.t_rec += 1 / 20; X = np.zeros((10, 12))
            for i, n in enumerate(["base"] + [f"L{k}" for k in range(9)]):
                b = m.body(n).id; X[i] = np.c_[d.xmat[b].reshape(3, 3), d.xpos[b]].ravel()
            self.frames.append(X)

    def run(self, T, mode=""):
        self.mode = mode or self.mode
        for _ in range(int(T / self.m.opt.timestep)): self.step()

    def move(self, q1, hold=1.0, mode="", T=None):
        self.mode = mode or self.mode; qa = self.qd.copy(); q1 = np.clip(np.array(q1, float), LIM[:, 0], LIM[:, 1])
        T = T or max(0.6, 1.875 * np.abs(q1 - qa).max() / 1.2); n = int(T / self.m.opt.timestep)
        for i in range(n):
            u = (i + 1) / n; self.qd = qa + (q1 - qa) * u ** 3 * (10 - 15 * u + 6 * u * u); self.step()
        self.run(hold)


def summ(L):
    tau = np.array([r["tau"] for r in L]); gear = np.array([r["gear"] for r in L]); slip = np.array([r["slip"] for r in L]); hits = {}
    for r in L:
        for a, b, dist in r["hits"]: hits[f"{a}-{b}"] = min(hits.get(f"{a}-{b}", 0), dist)
    return dict(peak_frac_stall=round(float((np.abs(tau).max(0) / STALL).max()), 2), rms_frac_rated=[round(float(x), 2) for x in np.sqrt((tau ** 2).mean(0)) / RATED],
                gear_frac_limit=round(float((np.abs(gear).max(0) / GEAR_LIMIT).max()), 2), max_slip_deg=round(float(np.degrees(np.abs(slip).max())), 1),
                slip_stop=bool((np.abs(slip).max(0) > TRAVEL - 0.01)[TRAVEL > 0].any()), theta_max=round(float(max(r["theta"].max() for r in L)), 2),
                peak_A=round(float(max(r["cur"] for r in L)), 2), mean_A=round(float(np.mean([r["cur"] for r in L])), 2),
                tilt_deg=round(float(max(r["tilt"] for r in L)), 2), slide_mm=round(float(max(r["slide"] for r in L) * 1000), 1),
                tip_v=round(float(max(r["tipv"] for r in L)), 2), contacts={k: round(v * 1000, 2) for k, v in hits.items()})


def cut_test(pose, case, line):
    A = Arm(case, line); A.set_pose(POSES[pose]); A.run(0.5, pose); n = len(A.log); q0 = A.log[-1]["q"].copy(); z0 = A.log[-1]["tipz"]
    A.power = False; A.run(3.0); s = summ(A.log[n:])
    s.update(moved_deg=round(float(np.degrees(np.abs(A.log[-1]["q"] - q0).max())), 1), drop_mm=round((z0 - min(r["tipz"] for r in A.log[n:])) * 1000),
             hand_hits=bool([k for k in s["contacts"] if set(k.split("-")) & FIXED]), end_slip_deg=round(float(np.degrees(np.abs(A.log[-1]["slip"]).max())), 1))
    return s


def fold_test(pose, line="tight"):
    """Power lost in a pose: hold-up energy folds the arm to Z-park (via stand tall if the straight path collides)."""
    best = None
    for via in (None, "stand tall", "balanced S"):
        A = Arm("mid", line); A.set_pose(POSES[pose]); A.run(0.3, pose); n = len(A.log); E0 = A.E; t0 = A.d.time
        if via: A.move(POSES[via], hold=0.0)
        A.move(POSES["Z-park (on its stops)"], hold=0.3); s = summ(A.log[n:])
        r = dict(via=via or "direct", E_J=round(A.E - E0, 1), t_s=round(A.d.time - t0, 2), peak_A=s["peak_A"], contacts=list(s["contacts"]), peak_frac_stall=s["peak_frac_stall"],
                 cap_F=round((A.E - E0) * 1.5 / (0.5 * (VBUS ** 2 - 7.0 ** 2)), 2))
        if not r["contacts"]: return r
        best = best or r
    return best


def ramp_test(pose, kind, line, Fmax, T=4.0):
    """Ramp rotor thrust (along the hand axis) or a sideways shove on the hand; report the force at the first failure."""
    A = Arm("mid", line); A.set_pose(POSES[pose]); A.run(0.5, pose); n = int(T / A.m.opt.timestep); first = {}; q0 = A.qs.copy()
    for i in range(n):
        f = Fmax * (i + 1) / n
        if kind == "thrust": A.thrust = f
        else: A.push = np.array([f, 0, 0.0])
        A.step(); r = A.log[-1]
        for key, bad in (("base tilts > 2 deg", r["tilt"] > 2), ("base slides > 5 mm", r["slide"] > 0.005), ("a servo at stall", (np.abs(r["tau"]) >= STALL * 0.999).any()),
                         ("a clutch slips > 5 deg", np.degrees(np.abs(r["slip"]).max()) > 5), ("hand hits something", bool(r["hits"])),
                         ("arm pushed > 10 deg", np.degrees(np.abs(A.qs - q0).max()) > 10)):
            if bad and key not in first: first[key] = round(f, 1)
    s = summ(A.log[-n:])
    return dict(first=first, ok_to_N=round(min(first.values()), 1) if first else Fmax, peak_frac_stall=s["peak_frac_stall"], tilt_deg=s["tilt_deg"], slide_mm=s["slide_mm"], max_slip_deg=s["max_slip_deg"])


def sweep(fist, n=20000, seed=1):
    A = Arm(base_free=False, fist=fist); rng = np.random.default_rng(seed); cnt = dict(free=0, self=0, desk=0, base=0)
    for _ in range(n):
        A.set_pose(LIM[:, 0] + rng.random(NJ) * (LIM[:, 1] - LIM[:, 0])); c = A.clearance(); bad = [k for k in c if c[k][0] < 0]
        cnt["free"] += not bad
        for k in bad: cnt[k] += 1
    return {k: round(100 * v / n, 1) for k, v in cnt.items()}


def mission():
    A = Arm("mid", "tight"); A.set_pose(POSES["stand tall"]); marks = []; seg = {}

    def go(name, label=None, hold=1.2):
        label = label or name; n = len(A.log); marks.append((round(A.d.time, 2), label)); A.move(POSES[name], hold=hold, mode=label); seg[label] = summ(A.log[n:])

    def cut(label):
        n = len(A.log); marks.append((round(A.d.time, 2), label)); A.power = False; A.run(3.0, label); seg[label] = summ(A.log[n:]); A.power = True; A.qd = A.qs.copy()

    A.run(1.0, "stand tall")
    for nm in ["balanced S", "lean 20", "question mark", "cobra (hand level)", "side lean", "stand tall", "reach flat out", "reach + yaw left", "reach + yaw right",
               "look down at desk", "stand tall"]: go(nm)
    n_modes = len(A.log)
    n = len(A.log); marks.append((round(A.d.time, 2), "rotor thrust, standing tall")); A.mode = "rotor thrust, standing tall"
    for i in range(4000): A.thrust = THRUST_MAX * (i + 1) / 4000; A.step()
    A.run(1.0)
    for i in range(2000): A.thrust = THRUST_MAX * (1 - (i + 1) / 2000); A.step()
    seg["rotor thrust, standing tall"] = summ(A.log[n:])
    n = len(A.log); marks.append((round(A.d.time, 2), "shove on the hand")); A.mode = "shove on the hand"
    for i in range(3000): A.push = np.array([6.0 * np.sin(np.pi * (i + 1) / 3000), 0, 0]); A.step()
    A.push[:] = 0; A.run(1.0); seg["shove on the hand"] = summ(A.log[n:])
    go("reach flat out", "reach (firm line)"); A.set_line("firm"); A.run(1.0); cut("POWER OFF in the reach: falls"); A.set_line("tight")
    go("stand tall", "power on: stand back up")
    go("reach flat out", "reach again")
    n = len(A.log); marks.append((round(A.d.time, 2), "power lost: hold-up fold to Z-park")); E0 = A.E
    A.move(POSES["stand tall"], hold=0.0, mode="power lost: hold-up fold to Z-park"); A.move(POSES["Z-park (on its stops)"], hold=0.3)
    seg["power lost: hold-up fold to Z-park"] = dict(summ(A.log[n:]), E_J=round(A.E - E0, 1))
    cut("POWER OFF in Z-park"); go("stand tall", "power on: unfold and stand"); cut("POWER OFF standing tall")
    return A, dict(modes=summ(A.log[:n_modes]), seg=seg), marks


def export(A, marks, R):
    m = A.m; names = ["base"] + [f"L{k}" for k in range(9)]; bidx = {m.body(n).id: i for i, n in enumerate(names)}
    Tn = {int(mujoco.mjtGeom.mjGEOM_BOX): "box", int(mujoco.mjtGeom.mjGEOM_CAPSULE): "capsule", int(mujoco.mjtGeom.mjGEOM_CYLINDER): "cylinder"}; geoms = []
    f5 = lambda a: [round(float(x), 5) for x in a]
    for g in range(m.ngeom):
        if int(m.geom_type[g]) in Tn:
            geoms.append(dict(b=bidx[m.geom_bodyid[g]], t=Tn[int(m.geom_type[g])], s=f5(m.geom_size[g]), p=f5(m.geom_pos[g]), q=f5(m.geom_quat[g]), c=f5(m.geom_rgba[g]), n=m.geom(g).name, env=1))
    parts, org, end = link_masses()
    for k, n in enumerate(SERVO):
        L, W, H = np.array(SV[n][3:]) * MM; sk = S_J[k] - (L / 2 - 0.0114) - org[k]; sz = (L / 2, H / 2, W / 2) if TYP[k] == "p" else (L / 2, W / 2, H / 2)
        geoms.append(dict(b=k + 1, t="box", s=f5(sz), p=f5([sk, 0, 0]), q=[1, 0, 0, 0], c=[0.12, 0.12, 0.14, 1] if n == "STS3215" else [0.55, 0.1, 0.1, 1], n=f"servo j{k}", env=0))
        geoms.append(dict(b=k + 1, t="cylinder", s=[0.004, 0.026, 0], p=f5([S_J[k] - org[k], 0, 0]), q=[0.7071, 0.7071, 0, 0] if TYP[k] == "p" else [1, 0, 0, 0], c=[0.95, 0.55, 0.15, 1], n=f"pin j{k}", env=0))
    z0 = SPIGOT - S_J[7] + HAND["off"] + HAND["blade_z"]
    for i in range(4):
        a = np.pi / 4 + i * np.pi / 2
        geoms.append(dict(b=9, t="box", s=[0.0015, 0.055, 0.011], p=f5([z0, 0.059 * np.cos(a), 0.059 * np.sin(a)]), q=f5([np.cos(a / 2), np.sin(a / 2), 0, 0]), c=[0.22, 0.40, 0.78, 1], n=f"finger {i}", env=0))
    F = np.array(A.frames, np.float32)
    hud = [dict(mode=r["mode"], power=bool(r["power"]), frac=[round(float(abs(r["tau"][j]) / STALL[j]), 2) for j in range(NJ)], rated=[round(float(abs(r["tau"][j]) / RATED[j]), 2) for j in range(NJ)],
                cur=round(r["cur"], 2), tilt=round(r["tilt"], 2), hit=sorted({f"{a}-{b}" for a, b, _ in r["hits"]}), tipz=round(r["tipz"] * 1000),
                slip=round(float(np.degrees(np.abs(r["slip"]).max())), 1), th=round(float(r["theta"].max()), 2), thrust=round(r["thrust"], 1), line=r["line"]) for r in A.log[::100]][:len(F)]
    D = dict(geoms=geoms, nb=10, nf=int(F.shape[0]), fps=20, frames=base64.b64encode(F.tobytes()).decode(), hud=hud, marks=marks, tab=R["tab"], notes=R["notes"],
             meta=dict(servo=SERVO, rated=RATED.tolist(), stall=STALL.tolist()))
    open("view/sim_data.js", "w").write("window.SIM=" + json.dumps(D, separators=(",", ":")) + ";")


if __name__ == "__main__":
    R = {}; AD.fit_look(); st, mt = AD.static_table(); lines = {k: slip_torque(k) for k in T_LINE}
    R["static"] = {}
    for k, v in st.items():
        tau = np.abs(np.array(v["tau"])); r = float((tau / RATED).max())
        R["static"][k] = dict(rated=round(r, 2), stall=round(float((tau / STALL).max()), 2), hold_s=None if r <= 1 else round(float(-TAU_TH * np.log(1 - 1 / r ** 2)), 0),
                              clutch_holds={ln: bool((tau < ts).all()) for ln, ts in lines.items()}, clutch_margin_firm=round(float((lines["firm"] / np.maximum(tau, 1e-9)).min()), 2), clear=v["clear"])
    R["cut"] = {p: dict(tight={c: cut_test(p, c, "tight") for c in BACKDRIVE}, firm_mid=cut_test(p, "mid", "firm")) for p in POSES}
    R["fold"] = {p: fold_test(p) for p in POSES if "park" not in p}
    R["thrust"] = {p: {ln: ramp_test(p, "thrust", ln, THRUST_MAX) for ln in ("firm", "tight")} for p in ("stand tall", "lean 20", "cobra (hand level)", "reach flat out", "question mark")}
    R["shove"] = {ln: ramp_test("stand tall", "push", ln, 15.0) for ln in ("soft", "firm", "tight")}
    R["sweep"] = dict(fingers_out=sweep(False), fist=sweep(True))
    A, R["mission"], marks = mission(); R["marks"] = marks
    R["tab"] = [dict(n=k, rated=v["rated"], stall=v["stall"], hold=v["hold_s"], firm=v["clutch_holds"]["firm"], soft=v["clutch_holds"]["soft"], self=v["clear"]["self"][0], desk=v["clear"]["desk"][0],
                     moved=[R["cut"][k]["tight"][c]["moved_deg"] for c in BACKDRIVE], hit=[R["cut"][k]["tight"][c]["hand_hits"] for c in BACKDRIVE],
                     gear=max(R["cut"][k]["tight"][c]["gear_frac_limit"] for c in BACKDRIVE), fold=R["fold"].get(k)) for k, v in R["static"].items()]
    c = R["cut"]; worst = max(max(v["tight"][k]["gear_frac_limit"] for k in BACKDRIVE) for v in c.values()); sl = max(max(v["tight"][k]["max_slip_deg"] for k in BACKDRIVE) for v in c.values())
    fe = [v["E_J"] for v in R["fold"].values()]; ft = [v["t_s"] for v in R["fold"].values()]; fc = max(v["cap_F"] for v in R["fold"].values())
    th = R["thrust"]; sh = R["shove"]; sg = R["mission"]["seg"]
    R["notes"] = [
        f"Clutches: none slips while holding any mode on the tight or firm line; on the soft line (25 N) the level and reach modes slip. Thinnest margin on firm: reach flat out, {R['static']['reach flat out']['clutch_margin_firm']} x.",
        f"Power-cut falls with the clutches in: worst gear load {worst} x the assumed strip limit, largest clutch slip {sl} deg, no clutch reached its travel stop: {not any(v['tight'][k]['slip_stop'] for v in c.values() for k in BACKDRIVE)}.",
        f"Hold-up fold to Z-park from any mode: {min(fe):.0f}-{max(fe):.0f} J in {min(ft):.1f}-{max(ft):.1f} s, peak {max(v['peak_A'] for v in R['fold'].values())} A, no contact on the way: {all(not v['contacts'] for v in R['fold'].values())}. About {fc:.1f} F at 12 V covers the worst case with a 1.5 x margin (down to 7 V).",
        "Rotor thrust the stand takes before something gives (ramp to 21.5 N, tight line): " + "; ".join(f"{p}: {v['tight']['ok_to_N']} N" + (f" ({min(v['tight']['first'], key=v['tight']['first'].get)})" if v['tight']['first'] else " (full thrust OK)") for p, v in th.items()) + ".",
        "Sideways shove on the hand, standing tall: " + "; ".join(f"{ln} line {v['ok_to_N']} N ({min(v['first'], key=v['first'].get)})" for ln, v in sh.items()) + f"; the base starts to tip at {sh['tight']['first'].get('base tilts > 2 deg')} N.",
        f"Heating estimate (time constant {TAU_TH:.0f} s, index 1.0 = limit): this 66 s run ends at {max(v['theta_max'] for v in sg.values())}. Holds: " + ", ".join(f"{k} {v['hold_s']:.0f} s" for k, v in R["static"].items() if v["hold_s"]) + ".",
        f"Random joint sets that collide: fingers out {100 - R['sweep']['fingers_out']['free']:.1f} %, fist {100 - R['sweep']['fist']['free']:.1f} % (fist envelope is an estimate).",
    ]
    json.dump(R, open("arm_full_results.json", "w"), indent=1, default=float)
    for k, v in R["static"].items(): print("STATIC", k, v["rated"], v["stall"], v["hold_s"], v["clutch_holds"], v["clutch_margin_firm"])
    for p, v in R["cut"].items():
        for c, s in list(v["tight"].items()) + [("firm", v["firm_mid"])]:
            print(f"CUT {p:22s} {c:5s} moved {s['moved_deg']:6.1f} drop {s['drop_mm']:4d} v {s['tip_v']:.2f} hit {s['hand_hits']} gear {s['gear_frac_limit']} slip {s['max_slip_deg']} stop {s['slip_stop']} endslip {s['end_slip_deg']} tilt {s['tilt_deg']}")
    for p, v in R["fold"].items(): print("FOLD", p, v)
    for p, v in R["thrust"].items(): print("THRUST", p, v)
    for p, v in R["shove"].items(): print("SHOVE", p, v)
    print("SWEEP", R["sweep"]); print("MODES", R["mission"]["modes"])
    for k, v in R["mission"]["seg"].items(): print("SEG", k, v)
    export(A, marks, R); print("duration", round(A.d.time, 1), "frames", len(A.frames))
