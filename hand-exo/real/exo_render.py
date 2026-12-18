"""Renders of the real Pointer Half-Gauntlet. python3 exo_render.py [outdir]"""
import sys, os
from exo_assembly import *
import hand_view as V

COL = dict(skin=[0.93, 0.74, 0.62], shell=[0.78, 0.80, 0.84], pad=[0.20, 0.22, 0.25], battery=[0.80, 0.18, 0.15], electronics=[0.15, 0.55, 0.30],
           motor=[0.50, 0.30, 0.70], module=[0.15, 0.45, 0.85], tool=[0.95, 0.55, 0.12], steel=[0.65, 0.67, 0.72], cord=[0.95, 0.9, 0.3])


def items(A, hide=(), only=None, skin_alpha=True):
    out = []
    for n, (m, g, k) in A.items():
        if n in hide or (only and n not in only):
            continue
        c = COL.get(k, [0.7, 0.7, 0.7])
        if n in ("cell", "cell_protect"):
            c = COL["battery"]
        if n.startswith("laser_diode"):
            c = [1.0, 0.1, 0.1]
        if n in ("petal", "ulnar_wall", "tip_cap", "pad_near", "pad_far1", "pad_far2", "pod_pad"):
            c = [0.25, 0.27, 0.32] if n.startswith("pad") or n == "pod_pad" else [0.95, 0.55, 0.15]
        out.append((m, c))
    return out


def shot(A, eye, target, name, title, outdir, **kw):
    V.shot(items(A, **kw), eye, target, os.path.join(outdir, name), title, fov=kw.pop("fov", 30) if False else 28)


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "renders")
    os.makedirs(out, exist_ok=True)
    A0 = assembly(0.0, "driver", with_cords=True)
    shot(A0, [200, 330, 170], [20, 0, 10], "r1_extended.png", "Finger straight, bit out 27 mm (male 50th percentile hand model)", out, hide=("pod_pad",))
    Af = posed(assembly(65.0, "driver", with_cords=True), 65.0)
    shot(Af, [220, 330, 170], [20, 0, 0], "r2_curled.png", "Finger curled 65 deg: tendon has pulled the bit back", out)
    shot(A0, [30, 40, 420], [20, 0, 0], "r3_top.png", "Top view, driver module fitted", out, hide=("pod_pad",))
    Ah = assembly(0.0, None, with_cords=False)
    shot(Ah, [160, 300, 130], [30, 0, 10], "r4_module_off.png", "Module detached: dovetail seat and 6 pogo pins", out, hide=("pod_pad",))
    Al = assembly(0.0, "laser")
    shot(Al, [200, 330, 170], [20, 0, 10], "r5_laser.png", "Laser module (Class 2) on the same seat", out, hide=("pod_pad",))
    At = assembly(0.0, "tester")
    shot(At, [200, 330, 170], [20, 0, 10], "r6_tester.png", "Battery-tester module on the same seat", out, hide=("pod_pad",))
    Ao = assembly(0.0, "driver")
    shot(Ao, [260, -170, 90], [40, 0, 15], "r7_front.png", "Front three-quarter view from the ulnar side: bit, cup, rocker ring", out, hide=("pod_pad",))
    only_hand = {n: v for n, v in assembly(0.0, None).items() if v[2] == "skin"}
    shot(only_hand, [60, 260, 200], [-20, 0, 0], "r0_hand_only.png", "Hand model alone (published male 50th percentile data)", out)
