"""Rev 6.1, item 2: minimal static test of the A leg-exit crank-rocker in MuJoCo against the analytic linkage.

One A arm (phys6/arm_gen.py, mode 'leg'), root segments fixed, L2 bolt retracted.  The crank is held at a chosen angle by a stiff position actuator (kp 1e5 N m/rad), a
vertical force F acts at the foot (tip of the last segment).  Analytic expectation (rigid links, ideal pins): the exit hinge angle theta equals theta_kin(phi), the kinematic solution of
the crank-rocker at that crank angle, whatever the load.  With a lost motion s in the coupler (slide joint of total travel s) the load can move the leg back by at most
s / (dL/dtheta), with L the coupler length at the fixed crank angle.  Everything is read at equilibrium (3 s, velocities below 1e-4).
python3 static_test.py          writes static_test_out.txt and static_test.json
"""
import os, sys, json, math, re, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); REV6 = os.path.dirname(HERE); PHYS = os.path.join(REV6, "phys6")
sys.path.insert(0, PHYS); sys.path.insert(0, REV6)
import mujoco
import arm_gen as MG
import arms_linkage as LK
RF = MG.RF; M = 1e-3


def build_model(half_mm, slot=True, solref=None, arm=None, fric=None, extra_xml=None):
    MG.SLOT_HALF = half_mm; 
    if solref is not None: MG.SLOT_SOLREF = solref
    if arm is not None: MG.SLOT_ARM = arm
    xml, L0 = MG.build("A", "leg", spin=False, stance=False, write=False, slot=slot)
    # crank: stiff position servo instead of the voltage-driven motor
    xml = re.sub(r'<general name="crank_motor"[^>]*/>', '<position name="crank_pos" joint="crank" kp="1e5" kv="300" ctrlrange="-7 7" ctrllimited="false"/>', xml)
    if fric is not None: xml = xml.replace('frictionloss="0.3"', 'frictionloss="%g"' % fric)
    meshes = MG.export_meshes("A")
    return mujoco.MjModel.from_xml_string(xml, assets=MG._mesh_assets(meshes))


def foot_site(m):
    return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "seg9")


def settle(m, d, T=3.0, tol=2e-4):
    n = int(T / m.opt.timestep)
    for i in range(n): mujoco.mj_step(m, d)
    return float(np.abs(d.qvel).max())


def run(half_mm, slot, F_N, phi_deg, **kw):
    m = build_model(half_mm, slot, **kw); d = mujoco.MjData(m)
    # bolt L2 retracted
    for i in range(m.nu):
        nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
        if nm and nm.startswith("bolt_L2"): d.ctrl[i] = m.actuator_ctrlrange[i, 1]
    ia = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "crank_pos")
    jc = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "crank"); j2 = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "j2")
    js = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "cslot") if slot else None
    ref = float(m.jnt_range[jc].mean())
    # ramp the crank target from the stowed angle to phi_deg slowly (the crank drives the leg out, as in the stand-up), no load
    phi0 = m.qpos0[m.jnt_qposadr[jc]]
    d.qpos[m.jnt_qposadr[jc]] = phi0
    lk = RF.linkage_for("A"); phi_start = math.radians(lk["phi0"])
    tgt0 = math.radians(lk["phi0"]); tgt1 = math.radians(phi_deg)
    nr = int(2.5 / m.opt.timestep)
    for i in range(nr):
        d.ctrl[ia] = tgt0 + (tgt1 - tgt0) * min(1.0, i / (0.8 * nr)) - math.radians(lk["phi0"]) * 0.0
        mujoco.mj_step(m, d)
    settle(m, d, 1.0)
    th_free = math.degrees(d.qpos[m.jnt_qposadr[j2]])
    # apply the foot load: upward force at the tip of segment 9 (world +z)
    bid = foot_site(m); xf = d.xfrc_applied
    body_ids = [bid]
    # point of application: body origin of seg9 shifted to the foot (centre of mass of the mesh is near; use the body frame origin: lever differences are below 5 mm)
    ramp = int(1.0 / m.opt.timestep)
    out = {}
    for i in range(ramp):
        xf[bid, 2] = F_N * min(1.0, i / (0.5 * ramp)); mujoco.mj_step(m, d)
    v = settle(m, d, 1.5)
    th = math.degrees(d.qpos[m.jnt_qposadr[j2]])
    slot_q = float(d.qpos[m.jnt_qposadr[js]]) / M if slot else 0.0
    eq = float(np.abs(d.efc_pos[:3]).max()) / M if m.neq else 0.0
    # coupler force: constraint force on the connect (first 3 efc rows of equality type)
    fe = 0.0
    for r in range(d.nefc):
        if d.efc_type[r] == mujoco.mjtConstraint.mjCNSTR_EQUALITY: fe += d.efc_force[r] ** 2
    return dict(half_mm=half_mm, slot=slot, F=F_N, phi=phi_deg, theta_free=th_free, theta=th, dtheta=th - th_free, slot_mm=slot_q, eq_violation_mm=eq, coupler_N=math.sqrt(fe), vmax=v, crank=math.degrees(d.qpos[m.jnt_qposadr[jc]]))


def table(tag):
    lk = RF.linkage_for("A"); phis = np.array(lk["phis"]); ths = np.array(lk["ths"])
    H, v0, O = lk["H"], lk["v0"], lk["O"]
    def Lof(th, phi):
        P = H + LK.rot(v0, th); Q = O + lk["a"] * np.array([math.cos(math.radians(phi)), math.sin(math.radians(phi))])
        return float(np.linalg.norm(P - Q))
    i = len(ths) - 1; dL = (Lof(ths[i] - 0.5, phis[i]) - Lof(ths[i] + 0.5, phis[i]))      # mm per deg at the leg end
    rows = []
    print(f"[{tag}] crank {lk['phi0']:.2f} -> {lk['phi_end']:.2f} deg, exit hinge 0 -> {ths[-1]:.3f} deg, crank a {lk['a']:.3f} coupler b {lk['b']:.3f} mm, dL/dtheta at the leg end {dL:.4f} mm/deg [calc]")
    print("play total   F foot  coupler   theta(loaded)-theta_kin   expected from the play   slot travel   connect stretch   residual")
    for slot, half in ((False, 0.0), (True, 0.0005), (True, 0.01), (True, 0.025), (True, 0.05), (True, 0.15)):
        for F in (13.0, 40.0):
            r = run(half, slot, F, lk["phi_end"])
            th_kin = float(ths[-1])
            shift = r["theta"] - th_kin; expect = (abs(r["slot_mm"]) / dL) if slot else 0.0
            resid = shift - expect
            rows.append(dict(play_total_mm=2 * half if slot else 0.0, slot=slot, F_N=F, coupler_N=r["coupler_N"], shift_deg=shift, expect_deg=expect, slot_mm=r["slot_mm"], stretch_mm=r["eq_violation_mm"], resid_deg=resid))
            print(f"{(2*half if slot else 0.0):8.4f} mm {F:5.0f} N {r['coupler_N']:7.0f} N   {shift:9.4f} deg   {expect:9.4f} deg   {r['slot_mm']:9.4f} mm   {r['eq_violation_mm']:8.4f} mm   {resid:8.4f} deg", flush=True)
    return rows


if __name__ == "__main__":
    tag = "stage 6 model (connect d 0.99, slot limit d 0.95)" if os.environ.get("REV61_CONNECT_OLD") else "rev 6.1 model (connect d 0.9999, slot limit d 0.9999)"
    rows = table(tag)
    out = os.path.join(HERE, "static_test_%s.json" % ("stage6" if os.environ.get("REV61_CONNECT_OLD") else "rev61"))
    json.dump(dict(tag=tag, rows=rows), open(out, "w"), indent=1)
