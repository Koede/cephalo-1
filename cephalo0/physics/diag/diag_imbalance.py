"""Rotor static imbalance of the plant from the CAD masses: subtree centre of mass of each rotor about the mast axis, in the hover pose, and the lateral hub force and the body acceleration it gives at the hover speed.  Analytic expectation for D6."""
import sys, os, math, pickle
import numpy as np, mujoco
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
from scen_common import *
snap, st = pickle.load(open(os.path.join(TRACE_ROOT, "ctl", "cmdnom", "snap_hover.pkl"), "rb"))
p = PL.RobotPlant(xml=os.path.join(PHYS, "mjcf", "cephalo0_phys_cup.xml"), aero=False, mu=0.6); p.reset(1, mu=0.6); p.restore(snap, seed=1)
m, d = p.m, p.d
mujoco.mj_forward(m, d)
bF = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "F")
RF = d.xmat[bF].reshape(3, 3); pF = d.xpos[bF]
Mtot = float(m.body_subtreemass[0]); print("total mass", Mtot)
for g in "AB":
    jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "hinge" + g); b = int(m.jnt_bodyid[jid])
    sub = [i for i in range(m.nbody) if (lambda x: x == b or (lambda: False)())(i)]
    # collect subtree bodies
    kids = {b}; changed = True
    while changed:
        changed = False
        for i in range(m.nbody):
            if m.body_parentid[i] in kids and i not in kids: kids.add(i); changed = True
    mass = sum(m.body_mass[i] for i in kids)
    com = sum(m.body_mass[i] * d.xipos[i] for i in kids) / mass
    # axis of the mast: hinge axis through the joint anchor, in world
    anchor = d.xanchor[jid]; axis = d.xaxis[jid]
    rel = com - anchor; lat = rel - (rel @ axis) * axis
    e = np.linalg.norm(lat)
    print(f"rotor {g}: mass {mass:.4f} kg, bodies {len(kids)}, COM offset from the mast axis {e*1e3:.3f} mm (lateral vector {lat.round(5)}), axial {rel@axis:.4f} m")
    W = {"A": 182.6, "B": 214.2}[g]
    F = mass * e * W**2
    print(f"   imbalance force at hover speed {W} rad/s: {F:.2f} N;  free-body acceleration of the whole vehicle {F/Mtot:.2f} m/s2;  of the fixed body alone {F/ (float(m.body_subtreemass[bF]) - sum(1 for _ in []) ) :.2f} (if the fixed-body subtree mass includes the rotors it is the same as the whole)")
print("fixed body F subtree mass", float(m.body_subtreemass[bF]), "own mass", float(m.body_mass[bF]))
