"""What the hand3 rotor head looks like, by material: aluminium (metal 3D print: root grips, hub plates), PA12 nylon
(service print: phalanges), TPU/rubber pads, steel lag tubes, motor; servo drum as a plain shell.  Two poses."""
import numpy as np, trimesh, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import hand3_design as H
from hand3_finger import cyl, box, rot, T, app, about, root_grip, phalanx, pad, to_trimesh
from hand3_metal import hub_lower, hub_upper

ZB = H.Z["blade"]; RL = H.R_LAG; FAZ = H.FINGER_AZ
P = dict(grip=root_grip(), ph=[phalanx(j) for j in range(3)], pad=[pad(j) for j in range(3)], hl=hub_lower(), hu=hub_upper(),
         tube=cyl(2.5, -5.0, 7.5, c=(RL, 0, 0)) - cyl(1.5, -6, 8, c=(RL, 0, 0)))
COL = dict(alu=(0.78, 0.80, 0.83), nylon=(0.22, 0.22, 0.25), pad=(0.55, 0.12, 0.10), steel=(0.55, 0.56, 0.58), motor=(0.12, 0.30, 0.55), pack=(0.85, 0.55, 0.20))


def frames(k, lag, fold):
    G = T(t=[0, 0, ZB]) @ T(rot("z", FAZ[k])) @ about("z", lag, [RL, 0, 0])
    C = G @ T(rot("x", H.PITCH)); out = [G]
    for j in range(3):
        C = C @ about("y", -fold[j], [H.KN[j], 0, 0]); out.append(C)
    return out


def scene(lag, fold):
    S = [(P["hl"], "alu"), (P["hu"], "alu"), (cyl(17, H.Z["pack1"], H.Z["motor_top"]), "motor"), (cyl(55, 0, H.Z["pack1"], n=64), "pack")]
    for k in range(4):
        F = frames(k, lag[k], fold)
        S += [(app(P["grip"], F[0]), "alu"), (app(P["tube"], T(t=[0, 0, ZB]) @ T(rot("z", FAZ[k]))), "steel")]
        for j in range(3):
            S += [(app(P["ph"][j], F[j + 1]), "nylon"), (app(P["pad"][j], F[j + 1]), "pad")]
    return S


def draw(ax, S, elev, azim, lim, z0):
    L = np.array([0.35, -0.45, 0.82]); L /= np.linalg.norm(L)
    for m, mat in S:
        t = to_trimesh(m); tri = t.vertices[t.faces]; n = t.face_normals
        sh = 0.35 + 0.65 * np.clip(n @ L, 0, 1); c = np.array(COL[mat])
        fc = np.c_[np.outer(sh, c), np.full(len(sh), 0.12 if mat == "pack" else 1.0)]
        ax.add_collection3d(Poly3DCollection(tri, facecolors=fc, linewidths=0))
    ax.set_xlim(-lim, lim); ax.set_ylim(-lim, lim); ax.set_zlim(z0 - lim, z0 + lim)
    ax.view_init(elev, azim); ax.set_axis_off(); ax.set_box_aspect((1, 1, 1))


fig = plt.figure(figsize=(16, 9), facecolor="white")
poses = [("Flight: fingers straight = a 10 in, 4-blade prop", (0, 0, 0, 0), (0, 0, 0), 30, -55, 85, 92),
         ("Grasp: pairs spread 47°, fold 55 / 60 / 50°", tuple(s * 47 for s in H.LAG_SIGN), (55, 60, 50), 18, -55, 75, 110),
         ("Rotor head close up (metal parts silver)", (0, 0, 0, 0), (0, 0, 0), 55, -35, 48, 92)]
for i, (title, lag, fold, el, az, lim, z0) in enumerate(poses):
    ax = fig.add_subplot(1, 3, i + 1, projection="3d"); draw(ax, scene(lag, fold), el, az, lim, z0); ax.set_title(title, fontsize=12)
import matplotlib.patches as mp
fig.legend(handles=[mp.Patch(color=COL[k], label=v) for k, v in (("alu", "aluminium, metal 3D print (root grips, hub plates): order"),
           ("nylon", "phalanges: PA12 nylon (service print) for flight, CF resin for the bench"), ("pad", "pads: TPU or 1 mm rubber"),
           ("steel", "lag tubes: 5 x 1 mm stainless tube (bought)"), ("motor", "motor BrotherHobby SE 2816 810KV"),
           ("pack", "servo drum (14 servos), resin: shown as a shell"))], loc="lower center", ncol=3, fontsize=11, frameon=False)
fig.suptitle("hand3: what it looks like, and what each part is made of", fontsize=15)
plt.tight_layout(rect=(0, 0.08, 1, 0.95)); plt.savefig("hand3_look.png", dpi=110)
