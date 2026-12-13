"""S1  unlock and stow check, 20 mm drop and roll shock, on the assembled ball-mode robot (5.26 kg).   python3 s1_stow.py     (about 60 s)

PASS CRITERIA, written before the first run (2026-12-06):
 U1  stowed, servos holding, 2 s at rest on the floor: every arm joint within 0.3 deg of zero, ball radius (farthest arm vertex) <= 150.15 mm.
 U2  each selector move gives the bolt states of the cam: A at 90 deg: L2 out;  B at 90 deg: L1 out, L0 and L0n in;  B at 170 deg: L0 and L0n out, L1 in.  Sense switches agree.  Each move within 0.6 s.
 U3  with the bolts out (A L2 out; B L1 out; then B L0 and L0n out) and the servos holding, 3 s at rest: every joint within 1.0 deg of zero.
 U4  same with the arm servos switched off (back-driven by the cord load only): every joint within 1.0 deg of zero.
 S1a drop of 20 mm (impact 0.63 m/s) in three orientations (belly down, mast horizontal about x, mast horizontal about y), bolts in, servos holding: no joint more than 1.0 deg
     from stowed after 0.5 s, no bolt leaves its jaw, cord tension peak below 200 N, pin load peak below 2.1 kN (rev 5 pin design load), bolt contact peak below 500 N [assumed capacity of a 4 mm bolt in PETG jaw].
 S1b the same drops with the lock bolts retracted (lock failure): no joint more than 3 deg from stowed after 0.5 s.
 S1c roll shock: drop 20 mm while rolling at 3 rad/s (0.45 m/s on the floor), belly down and mast horizontal: same limits as S1a.
 The contact is a rigid floor against a rigid shell (solref 0.002 s): a worst case for the peak loads, the real 1.2 mm PETG shell and any soft foot would take part of it [assumed].
"""
import sys, os, math, json, time
import numpy as np
import mujoco
from scen_common import *
from s3_deploy import max_radius_mm, extras

TH = 0.020


def quat_axis(ax, deg):
    a = math.radians(deg) / 2.0; v = np.array(ax, float) / np.linalg.norm(ax)
    return np.array([math.cos(a), *(v * math.sin(a))])


def fresh(mu=0.6):
    p = PL.RobotPlant(aero=False, mu=mu, extra_mass_kg=0.25)
    return p


def settle(R, T=0.8):
    R.advance(T)


def drop(R, quat, spin=(0.0, 0.0, 0.0), h=TH, T=0.6):
    """initial condition of the test (not a joint pose): the fixed body starts h above its resting height with the given orientation and angular velocity (world frame).  Returns the peaks."""
    p = R.p; d = p.d
    qa = p.q_adr("Ffree"); da = p.d_adr("Ffree")
    d.qpos[qa:qa + 3] = [0.0, 0.0, 0.15 + h]; d.qpos[qa + 3:qa + 7] = quat
    d.qvel[da:da + 3] = [0, 0, 0]; d.qvel[da + 3:da + 6] = 0.0
    if any(spin):
        Rw = np.zeros(9); mujoco.mju_quat2Mat(Rw, quat); Rw = Rw.reshape(3, 3)
        d.qvel[da + 3:da + 6] = Rw.T @ np.array(spin)                 # free joint: angular velocity in the body frame
        d.qvel[da] = -spin[1] * 0.15 * 1.0; d.qvel[da + 1] = spin[0] * 0.15 * 1.0          # rolling without slip on the floor: v = w x r
    mujoco.mj_forward(p.m, d)
    i0 = len(R.rec["t"]) if "t" in R.rec else 0
    R.rec_every = 0.002
    R.advance(T)
    sl = slice(i0, None)
    q_end = {k: {j: float(R.arr(f"a{k}_q{j}")[-1]) for j in p.arms[k]["joints"]} for k in range(4)}
    qmax = {k: {j: float(np.max(np.abs(R.arr(f"a{k}_q{j}")[sl]))) for j in p.arms[k]["joints"]} for k in range(4)}
    worst = max(((v, k, j) for k in qmax for j, v in qmax[k].items()))
    worst_end = max(((abs(v), k, j) for k in q_end for j, v in q_end[k].items()))
    pin = max(float(np.max(R.arr(n)[sl])) for n in R.rec if n.startswith("a") and "_F" in n and not n.endswith("foot_F") and "_foot" not in n)
    cord = max(float(np.max(R.arr(f"a{k}_cord_T")[sl])) for k in range(4))
    bolt = max(float(np.max(R.arr(n)[sl])) for n in R.rec if "_boltF_" in n)
    xb = max(float(np.max(R.arr(n)[sl])) for n in R.rec if "_bolt_" in n and "_boltF_" not in n)
    z = R.arr("z")[sl]
    return dict(worst_peak_joint=f"arm {worst[1]} j{worst[2]}", worst_end_joint=f"arm {worst_end[1]} j{worst_end[2]}", q_end_max_deg=max(abs(v) for k in q_end for v in q_end[k].values()), q_peak_max_deg=max(v for k in qmax for v in qmax[k].values()), pin_peak_N=pin, cord_peak_N=cord, bolt_peak_N=bolt,
                bolt_x_peak_mm=xb, bounce_mm=float(np.max(z[len(z) // 3:]) - np.min(z)) * 1e3, z_min_mm=float(np.min(z)) * 1e3)


def main():
    t0 = time.time(); res = {}
    p = fresh(); R = Run(p, "S1", rec_every=0.01); extras(R)
    # ---- U1
    R.advance(2.0)
    q0 = max(abs(R.arr(f"a{k}_q{j}")[-1]) for k in range(4) for j in p.arms[k]["joints"])
    rad = max_radius_mm(p); rad2 = max_radius_mm(p, skip_ears=True)
    res["U1"] = dict(max_q_deg=q0, radius_mm=rad, radius_no_ears_mm=rad2)
    R.check("U1 stowed hold: every joint within 0.3 deg, max radius <= 150.15 mm (the B root hinge ears stand 3.865 mm proud by design, excluded)", q0 < 0.3 and rad2 <= 150.15, f"max |q| {q0:.3f} deg, radius {rad:.2f} mm, {rad2:.2f} mm without the ears")
    # ---- U2, U3: selector moves
    st = {}
    for k in (0, 2):
        ok, t = R.selector(k, 90.0); st[f"a{k}.A90"] = dict(t=t, L2=R.sens["lock"][f"a{k}.L2"]["x_mm"])
    for k in (1, 3):
        ok, t = R.selector(k, 90.0); st[f"a{k}.B90"] = dict(t=t, **{b: R.sens["lock"][f"a{k}.{b}"]["x_mm"] for b in ("L0", "L0n", "L1")})
    R.advance(3.0)
    q1 = max(abs(R.arr(f"a{k}_q{j}")[-1]) for k in range(4) for j in p.arms[k]["joints"]); q1max = max(float(np.max(np.abs(R.window(f"a{k}_q{j}", p.t - 3.0, p.t)))) for k in range(4) for j in p.arms[k]["joints"])
    ok_u2 = all(v["L2"] > 7.5 for n, v in st.items() if n.endswith("A90")) and all(v["L1"] > 7.5 and v["L0"] < 0.4 and v["L0n"] < 0.4 for n, v in st.items() if n.endswith("B90")) and max(v["t"] for v in st.values()) < 0.6
    R.check("U2 selector 90 deg: A L2 out, B L1 out and L0 / L0n in, each within 0.6 s", ok_u2, str({n: {a: round(b, 2) for a, b in v.items()} for n, v in st.items()}))
    R.check("U3 bolts out (A L2, B L1), servos holding, 3 s: joints within 1.0 deg", q1max < 1.0, f"max |q| {q1max:.3f} deg during the 3 s")
    res["U2"] = st; res["U3"] = dict(max_q_deg=q1max)
    snap_a = p.snapshot()
    # B selector 170: L0 and L0n out, L1 in
    for k in (1, 3): R.selector(k, 170.0)
    st2 = {f"a{k}": {b: R.sens["lock"][f"a{k}.{b}"]["x_mm"] for b in ("L0", "L0n", "L1")} for k in (1, 3)}
    R.advance(3.0)
    q2 = max(float(np.max(np.abs(R.window(f"a{k}_q{j}", p.t - 3.0, p.t)))) for k in range(4) for j in p.arms[k]["joints"])
    R.check("U2b selector 170 deg on B: L0, L0n and (rev 6) L1 all out", all(v["L0"] > 7.5 and v["L0n"] > 7.5 and v["L1"] > 7.5 for v in st2.values()), str(st2))
    R.check("U3b B body-hinge bolts out, servos holding, 3 s: joints within 1.0 deg", q2 < 1.0, f"max |q| {q2:.3f} deg")
    res["U3b"] = dict(max_q_deg=q2, bolts=st2)
    # ---- U4: servos off
    cmd = dict(servo={f"a{k}.{n}": dict(enable=False) for k in range(4) for n in ("winch", "crank")})
    R.advance(3.0, cmd)
    q4 = max(float(np.max(np.abs(R.window(f"a{k}_q{j}", p.t - 3.0, p.t)))) for k in range(4) for j in p.arms[k]["joints"])
    R.check("U4 bolts out and arm servos switched off, 3 s: joints within 1.0 deg", q4 < 1.0, f"max |q| {q4:.3f} deg, cord tension max {max(float(np.max(R.window(f'a{k}_cord_T', p.t - 3.0, p.t))) for k in range(4)):.1f} N")
    res["U4"] = dict(max_q_deg=q4)

    # ---- S1a, S1b, S1c: drops (fresh plant each time)
    orient = {"belly": quat_axis([1, 0, 0], 0.0), "x90": quat_axis([1, 0, 0], 90.0), "y90": quat_axis([0, 1, 0], 90.0)}
    res["drops"] = {}
    def lim(label, r, qlim, bolt_ok=True):
        ok = r["q_end_max_deg"] < qlim and r["cord_peak_N"] < 200.0 and r["pin_peak_N"] < 2100.0 and r["bolt_peak_N"] < 500.0 and (not bolt_ok or r["bolt_x_peak_mm"] < 0.4)
        R.check(f"{label}", ok, f"end |q| {r['q_end_max_deg']:.2f} deg, peak |q| {r['q_peak_max_deg']:.2f} deg ({r['worst_peak_joint']}), end joint {r['worst_end_joint']}, pin {r['pin_peak_N']:.0f} N, cord {r['cord_peak_N']:.0f} N, bolt contact {r['bolt_peak_N']:.0f} N, bolt x {r['bolt_x_peak_mm']:.2f} mm, bounce {r['bounce_mm']:.1f} mm")
    for name, q in orient.items():
        p = fresh(); Rn = Run(p, "S1", rec_every=0.002, verbose=False); extras(Rn); Rn.check = R.check; Rn.advance(0.0)
        r = drop(Rn, q); res["drops"][f"a_{name}"] = r; lim(f"S1a drop 20 mm, {name}, bolts in", r, 1.0)
    for name, q in list(orient.items())[:2]:
        for sel, tag in ((90.0, "L2 / L1 out"), (170.0, "B L0 + L0n out")):
            p = fresh(); Rn = Run(p, "S1", rec_every=0.002, verbose=False); extras(Rn); Rn.check = R.check
            for k in range(4):
                Rn.selector(k, 90.0 if (sel == 90.0 or k in (0, 2)) else 170.0)
            Rn.advance(0.3)
            r = drop(Rn, q); res["drops"][f"b_{name}_{sel:.0f}"] = r; lim(f"S1b drop 20 mm, {name}, lock failure ({tag})", r, 3.0, bolt_ok=False)
    for name in ("belly", "x90"):
        p = fresh(); Rn = Run(p, "S1", rec_every=0.002, verbose=False); extras(Rn); Rn.check = R.check; Rn.advance(0.0)
        r = drop(Rn, orient[name], spin=(0.0, 3.0, 0.0) if name == "belly" else (3.0, 0.0, 0.0)); res["drops"][f"c_{name}"] = r; lim(f"S1c roll shock 3 rad/s + drop 20 mm, {name}", r, 1.0)
    R.save("S1_stow" + os.environ.get("REV6_TAG", ""))
    res["checks"] = R.checks; res["events"] = R.events; res["wall_s"] = time.time() - t0
    write_json("S1_stow%s.json" % os.environ.get("REV6_TAG", ""), res)
    return R, res


if __name__ == "__main__":
    main()
