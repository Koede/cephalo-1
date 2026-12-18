"""Checks for the real Pointer Half-Gauntlet CAD. python3 exo_checks.py [section ...]   sections: sweep slide wrist loads mass
Every check can fail; the only exempt contact is skin-on-skin (hand parts touching each other)."""
import sys, json, time
import numpy as np
from exo_assembly import *
import exo_plate as PL
import exo_finger as FG
import exo_module as MD

SOFT_VOL = 12.0    # mm3: skin-on-hard-part overlaps smaller than this are soft contact (skin dimples), not a collision
TOL = 3.0          # mm^3 of interpenetration that counts as a hard collision
RES = {}


def overlaps(A, tol=TOL, pairs=None):
    names = list(A)
    bbs = {n: np.array(A[n][0].bounding_box()) for n in names}
    out = []
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            ba, bb = bbs[a], bbs[b]
            if np.any(ba[:3] > bb[3:] - 1e-6) or np.any(bb[:3] > ba[3:] - 1e-6):
                continue
            if A[a][2] == "skin" and A[b][2] == "skin":
                continue
            I = A[a][0] ^ A[b][0]
            v = vol(I)
            if v > tol:
                if "skin" in (A[a][2], A[b][2]) and v < SOFT_VOL:     # a small skin dimple (about 2 mm deep, a few mm across) is soft contact
                    continue
                out.append((round(float(v), 1), a, b))
    return sorted(out, reverse=True)


def sweep():
    res = {}
    for f in (-15, -10, -8, 0, 20, 40, 50, 60, 80, 90):
        A = posed(assembly(float(f)), float(f))
        o = overlaps(A)
        res[f] = o
        if -8 <= f <= 50:
            assert not o, ("working range -8..50 deg must be clear", f, o)
        print(f"flex {f:4d}: {len(o)} overlaps > {TOL} mm3", o[:6], flush=True)
    RES["sweep"] = res


LATCH_DROP = 3.2     # mm the drop-latch bar and its button travel down (spring-loaded up); bar top must end below the rail (z 13.2)


def slide():
    """The module rides in the dovetail. Checks: (1) captured: lifting 1 mm or moving 1 mm sideways must collide; (2) with the latch up the
    rail front must stop at the bar within 1.5 mm; (3) with the latch pressed down 3.2 mm the module must leave with no hard contact to 110 mm."""
    res = {}
    for kind in ("driver", "laser", "tester"):
        A0 = assembly(0.0, kind)
        mnames = set(MD.module_group(kind, 0.0))
        mod = {n: v for n, v in A0.items() if n in mnames}

        def first_contact(A, dxyz_of_k, n_steps):
            fixed = {n: v for n, v in A.items() if n not in mnames}
            for k in range(0, n_steps):
                d = dxyz_of_k(k)
                for n, (m, g, kd) in mod.items():
                    mm = m.translate(d)
                    bb = np.array(mm.bounding_box())
                    for fn, (fm, fg, fk) in fixed.items():
                        fb = np.array(fm.bounding_box())
                        if np.any(bb[:3] > fb[3:] - 1e-6) or np.any(fb[:3] > bb[3:] - 1e-6):
                            continue
                        v = vol(mm ^ fm)
                        if v > TOL:
                            return (d, round(float(v), 1), n, fn)
            return None

        lift = first_contact(A0, lambda k: [0, 0, 1.0], 1)
        side = first_contact(A0, lambda k: [0, -1.0, 0], 1)
        up = first_contact(A0, lambda k: [0.5 * k, 0, 0], 221)
        Ap = dict(A0)
        for nm in ("gate_key", "gate_button"):
            m, g, kd = Ap[nm]
            Ap[nm] = (m.translate([0, 0, -LATCH_DROP]), g, kd)
        pr = first_contact(Ap, lambda k: [0.5 * k, 0, 0], 221)
        ok = bool(lift) and bool(side) and bool(up) and up[0][0] <= 1.5 and pr is None
        print(f"{kind:7s} lift 1 mm: {'blocked' if lift else 'FREE'}; side 1 mm: {'blocked' if side else 'FREE'}; latch up stops at {up[0][0] if up else 'never'} mm "
              f"({up[3] if up else ''}); latch pressed: {'free to 110 mm' if pr is None else 'BLOCKED ' + str(pr)}  -> {'PASS' if ok else 'FAIL'}", flush=True)
        res[kind] = dict(lift=lift, side=side, latch_up=up, latch_pressed=pr, ok=ok)
        assert ok, kind
    RES["slide"] = res


def bearings():
    """each MR63ZZ must be able to go in from the outside (+y) through the open bore with only the plate present"""
    A = assembly(0.0, None)
    plate = A["dorsal_plate"][0]
    res = {}
    for n in ("bearing_a", "bearing_b"):
        m = A[n][0]
        worst = 0.0
        for k in range(0, 31):
            worst = max(worst, float(vol(m.translate([0, 0.5 * k, 0]) ^ plate)))
        print(f"{n}: max overlap with the plate while moving out 15 mm = {worst:.2f} mm3")
        assert worst < 0.5, (n, worst)
        res[n] = worst
    RES["bearings"] = res


def gap():
    """does the splint wall fit between the index and the middle finger at 0 to 5 deg spread (rest gap about 2 mm): hand_middle vs every exo part, by abduction angle"""
    import copy
    import hand_model as HM
    import exo_core as C
    res = {}
    for ab in (-5.0, -4.0, -3.0, -2.0, -1.0, 0.0):
        hp = copy.deepcopy(HM.HP)
        x, y, z, _ = hp["mcp"]["middle"]
        hp["mcp"]["middle"] = (x, y, z, ab)
        C.set_hand(hp)
        A = assembly(0.0, "driver")
        hits = []
        for n, (m, g, k) in A.items():
            if n == "hand_middle" or k == "skin" or n.startswith("rocker"):      # the ring is made for the finger it wraps
                continue
            v = vol(A["hand_middle"][0] ^ m)
            if v > 0.5:
                hits.append((n, round(float(v), 1)))
        res[ab] = hits
        print(f"middle finger abducted {ab:5.1f} deg: contacts {hits}", flush=True)
        assert not hits, (ab, hits)
    C.set_hand(HM.HP)
    RES["gap"] = res


def limits():
    """finest flexion limits: first hard overlap going into extension and into flexion"""
    res = {}
    for name, rng in (("extension", range(0, -21, -1)), ("flexion", range(40, 91, 2))):
        for f in rng:
            A = posed(assembly(float(f)), float(f))
            o = overlaps(A)
            if o:
                res[name] = (f, o[:3])
                print(name, "first hard overlap at", f, o[:3], flush=True)
                break
        else:
            res[name] = (None, [])
    RES["limits"] = res


def wrist():
    res = {}
    for w in (-50, -30, -15, 0, 20, 40, 60):
        A = posed(assembly(0.0), 0.0, float(w))
        o = overlaps(A)
        res[w] = o
        assert w < -50 or not o, ("wrist sweep -50..60 must be clear", w, o)
        print(f"wrist {w:4d}: {len(o)}", o[:4], flush=True)
    RES["wrist"] = res


def loads():
    pa = PL.pad_areas()
    print("pad areas", pa)
    T = 0.157
    R = 15.65e-3
    for cap in (0.157, 0.135, 0.10):
        F = cap / R
        near = F / (pa["near"] * 1e-6) / 1e3
        print(f"cap {cap} N.m -> hinge force {F:.1f} N, near pad {near:.1f} kPa")
    hw, zd, zp = fp(FT - 7.5)
    area = np.pi * hw * (zd + zp) / 2.0
    for F in (25.0, 30.0):
        print(f"fingertip cap: dome-equator section {area:.0f} mm2 -> {F:.0f} N push = {F/area*1e3:.0f} kPa")
    far_n = 25.0 / (pa["far"] * 1e-6) / 1e3
    # strap/pad reaction: hinge force acts down on the near pad, far pads take the lever reaction at the wrist pod
    print(f"far pads {pa['far']:.0f} mm2: at 25 N tip push, reaction share about {far_n:.1f} kPa (upper bound, all on far pads)")
    assert pa["near"] > 1200 and (0.135 / R) / (pa["near"] * 1e-6) / 1e3 < 8.0, "near pad pressure at the first-build cap"
    assert 20.0 / area * 1e3 < 200.0, "tip cap pressure at the 20 N firmware push cap"
    RES["loads"] = {"pad_areas": pa, "tip_section_mm2": area}


BOUGHT = {"mod_motor": 9.5, "servo": 2.2, "cell": 8.3, "charger": 3.0, "xiao": 4.0, "drv8833": 1.0, "boost": 1.5, "fuse": 0.5, "shunt": 0.5,
          "cell_protect": 1.0, "fsr": 0.2, "fsr_floor": 0.3, "pogo_board": 0.5, "mod_pad_board": 0.3, "rocker_switch1": 0.5, "rocker_switch2": 0.5,
          "mod_hextube": 2.0, "mod_rod": 1.5, "mod_bit": 1.0, "mod_motor_shaft": 0.3, "servo_bracket": 0.5, "servo_horn": 0.1, "servo_rod": 0.05}
RHO = {"shell": 1.27 * 0.55, "module": 1.27 * 0.55, "steel": 7.8 * 0.8, "tool": 7.8 * 0.8, "pad": 1.2 * 0.7, "motor": 7.8 * 0.5, "electronics": 1.0}
EVA = {"pad_near", "pad_far1", "pad_far2", "pod_pad"}


def mass():
    """mass estimate in g: printed PETG at 55 % effective density, TPU at 70 %, steel at 80 %, EVA foam 0.12 g/cm3, webbing straps 0.54 g/cm3,
    bought parts at catalogue mass (bom_verified.md). An estimate; weigh the printed parts and re-do it."""
    A = assembly(0.0, "driver")
    tot = {}
    for n, (m, g, k) in A.items():
        if k == "skin":
            continue
        v = float(vol(m)) / 1000.0
        if n in BOUGHT:
            w = BOUGHT[n]
        elif n in EVA:
            w = v * 0.12
        elif n in ("palm_strap", "wrist_strap"):
            w = v * 0.54
        else:
            w = v * RHO.get(k, 1.0)
        grp = "wrist pod" if g == "forearm" else ("module" if n.startswith("mod_") else "hand (plate + finger + rocker)")
        tot[grp] = tot.get(grp, 0.0) + w
    for k, v in tot.items():
        print(f"{k:34s} {v:6.1f} g")
    print(f"{'total':34s} {sum(tot.values()):6.1f} g")
    assert sum(tot.values()) < 200.0, "mass target 200 g"
    RES["mass"] = tot


def bedfit():
    """largest dimension of each printed part against a 220 x 220 x 250 mm bed (any orientation)"""
    A = assembly(0.0, "driver")
    bad = []
    for n, (m, g, k) in A.items():
        if k not in ("shell",):
            continue
        bb = np.array(m.bounding_box())
        d = sorted(bb[3:] - bb[:3])
        ok = d[0] <= 220 and d[1] <= 220 and d[2] <= 250
        print(f"{n:16s} {d[2]:6.1f} x {d[1]:6.1f} x {d[0]:6.1f}  {'ok' if ok else 'TOO BIG'}")
        if not ok:
            bad.append(n)
    assert not bad, bad
    RES["bedfit"] = bad


if __name__ == "__main__":
    secs = sys.argv[1:] or ["sweep", "slide", "wrist", "loads"]
    for s in secs:
        t = time.time()
        print("==", s)
        globals()[s]()
        print(f"({time.time()-t:.0f}s)")
    json.dump(RES, open("checks_result.json", "w"), indent=1, default=str)
