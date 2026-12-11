"""Step 2: what carries the foot load.  Static, four equal feet, vertical foot force W/4, torque about every real joint axis of the posed CAD.
Writes results/s2_loads.json.   python3 s2_loads.py   (about 20 s)

Joint torque sign (rev 6 delta convention): positive torque about the joint axis pushes toward larger delta.  Knuckle: delta 0 = stowed curl = the end faces seated (flexion stop), delta -12.5 = back stop.
A positive knuckle torque therefore presses the end faces together (the stop carries it, the cord is slack); a negative one opens the knuckle (cord or back stop).
Exit/body hinge: negative delta = swing out; positive torque pushes the arm back toward the stowed pose (toggle / crank holds it).
"""
import os, sys, json, math
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import legs_lib as L

OUT = os.path.join(HERE, "results"); os.makedirs(OUT, exist_ok=True)
G = L.GRP
MASS = 5.421                          # kg, body 3 [task, physics note]
W4 = MASS * 9.81 / 4                  # N per foot, static
s1 = json.load(open(os.path.join(OUT, "s1_geometry.json")))
pickA = s1["variant_R_pick"]["A"]; pickB = s1["variant_R_pick"]["B"]


def joint_axes(g, d):
    """world (stowed-frame) position and right-handed axis of every joint of the posed arm."""
    P = L.Pa(g); M = L.J0.poses_from(d, P); pins = L.J0.pin_points(P); n = P["n_seg"]
    out = []
    for j in range(n):
        Mp = M[j - 1] if j > 0 else np.eye(4)
        pos = (Mp @ np.append(np.array([pins[j][0], 0.0, pins[j][1]]), 1.0))[:3]
        ax = Mp[:3, :3] @ L.J0.axis_dir(P, j)
        out.append((pos, ax / np.linalg.norm(ax)))
    return out


def foot_point(g, d):
    V = np.concatenate([L.verts(m) for m in L.posed(g, d)]); zk = V[:, 2].min(); near = V[V[:, 2] < zk + 0.5]
    return np.array([*near[:, :2].mean(0), zk])


def torques(g, d, F=W4):
    P = L.Pa(g); ja = joint_axes(g, d); pf = foot_point(g, d); Fv = np.array([0.0, 0.0, F]); out = {}
    for j in range(P["n_seg"]):
        if L.J0.kind_of(P, j) == "fixed": continue
        pos, ax = ja[j]; tau = float(ax @ np.cross(pf - pos, Fv))
        out[j] = dict(kind=L.J0.kind_of(P, j), torque_Nm=tau / 1000.0, lever_mm=float(np.linalg.norm(np.cross(pf - pos, [0, 0, 1])[:3])), dx_foot_minus_joint_mm=float(pf[0] - pos[0]))
    return out, pf


def thick(g, j):
    P = L.Pa(g); return L.C.thickness(P, L.C.joint_phis(P)[j])


res = dict(W4_N=W4, mass_kg=MASS)
cases = dict(today_A=("A", list(L.J0.deltas("leg", L.Pa("A")))), today_B=("B", list(L.J0.deltas("leg", L.Pa("B")))),
             R_A=("A", L.deltas("A", pickA["swing"], -12.0)), R_B=("B", L.deltas("B", pickB["swing"], -12.0)))
KLEVER = 10.5          # mm cord lever at a knuckle on the palm side [repo rev6_features KNUCKLE_LEVER]
BACK_LEVER = 2.5       # mm: a cord on the BACK side can sit at most 4.5 (pin depth) - 1.2 (wall) - 0.8 (half of the 1.6 channel) = 2.5 mm from the pin [calc, rev 6 joint kinds e = 4.5]
for name, (g, d) in cases.items():
    tq, pf = torques(g, d); rows = {}
    for j, v in tq.items():
        r = dict(v)
        if v["kind"] == "knuckle":
            t = thick(g, j); tq_ = v["torque_Nm"]
            if name.startswith("today"):
                if tq_ > 0: r["into"] = "flexion stop (end faces); cord slack"; r["stop_contact_force_N"] = tq_ * 1000.0 / max(t - 4.5, 1.0); r["cord_needed_N"] = 0.0
                else: r["into"] = "opening: held by the palm cord (lever 10.5) or the tail spring"; r["cord_needed_N"] = -tq_ * 1000.0 / KLEVER
            else:      # variant R: knuckles bent the other way (delta -24, hypothetical): the foot load closes them and nothing stops that until the end faces
                if tq_ > 0: r["into"] = "CLOSING toward straight and the stowed curl: no stop on this side; needs a back-side cord (lever 2.5 mm) or a lock per knuckle"; r["back_cord_needed_N"] = tq_ * 1000.0 / BACK_LEVER
                else: r["into"] = "opening toward the reverse stop (hypothetical)"; r["cord_needed_N"] = 0.0
        rows[str(j)] = {k: (round(x, 3) if isinstance(x, float) else x) for k, x in r.items()}
    res[name] = dict(foot=[round(float(x), 1) for x in pf], joints=rows)

# crank holding torque from the linkage of record
lk = {g: L.F.linkage_for(g) for g in "AB"}
def lin_at(g, th):
    l = lk[g]; ths = l["ths"]; i = int(np.argmin(np.abs(ths - th)))
    return dict(rocker_deg=float(ths[i]), crank_deg=float(l["phis"][i]), adv_rocker_torque_per_crank_torque=float(l["adv"][i]), transmission_angle_deg=float(l["angle"][i]))
res["linkage"] = {}
for g, th_list in (("A", [0.0, -30.0, pickA["swing"], -63.233, -100.0, -134.515]), ("B", [0.0, -50.0, pickB["swing"], -125.0, -156.0])):
    res["linkage"][g] = dict(crank_axis=[float(x) for x in lk[g]["O"]], a=float(lk[g]["a"]), b=float(lk[g]["b"]), crank_start=float(lk[g]["phi0"]), crank_end=float(lk[g]["phi_end"]),
                             rows=[{k: round(v, 3) for k, v in lin_at(g, th).items()} for th in th_list])
# hold torque at the crank
STALL = dict(A=4.9, B=4.9)      # STS3250 stall [repo actuators.json], "rated stall / 3 assumed in the repo" -> continuous about 1.6 N m [repo note]
hold = {}
for name, g, th in (("today_A", "A", -134.515), ("today_B", "B", -156.0), ("R_A", "A", pickA["swing"]), ("R_B", "B", pickB["swing"])):
    root = G[g]["root"]; Mroot = abs(res[name]["joints"][str(root)]["torque_Nm"]); li = lin_at(g, th)
    hold[name] = dict(root_moment_Nm=round(Mroot, 3), crank_angle=round(li["crank_deg"], 1), adv=round(li["adv_rocker_torque_per_crank_torque"], 2),
                      crank_torque_to_hold_Nm=round(Mroot / li["adv_rocker_torque_per_crank_torque"], 3), pct_of_stall=round(100 * Mroot / li["adv_rocker_torque_per_crank_torque"] / STALL[g], 1),
                      pct_of_continuous_1p63=round(100 * Mroot / li["adv_rocker_torque_per_crank_torque"] / 1.63, 1))
res["hold"] = hold
for k, v in hold.items(): print(k, v)
print("W/4 =", round(W4, 2), "N")
for name in cases:
    print(name, "foot", res[name]["foot"])
    for j, v in res[name]["joints"].items(): print("  j", j, {a: b for a, b in v.items()})
json.dump(res, open(os.path.join(OUT, "s2_loads.json"), "w"), indent=1, default=float)
