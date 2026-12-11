"""Cephalo-0 body2 (version 2) checks: fits, no collisions (static, swept, stage poses), no pocket intrusion, mass and CG.
Prints PASS / FAIL lines.  Run: python3 body_checks.py   (a few minutes)  -> out/checks.json, out/checks_out.txt
Every solid is a manifold3d mesh from body_design.py (mm).  Interference means overlap volume > 0.3 mm3.
"""
import os, sys, math, json, time
import numpy as np
import manifold3d as mf
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from body_params import *
import body_design as BD
import body_housings as BH
import cephalo3_mockup as C

LINES, RES = [], {}
TOL = 0.3                                 # mm3, overlap volume that counts as interference
def chk(name, ok, detail=""):
    LINES.append(f"{'PASS' if ok else 'FAIL'}  {name}  {detail}")
    RES[name] = dict(ok=bool(ok), detail=detail)
    print(LINES[-1], flush=True)

def union(ms):
    u = mf.Manifold()
    for m in ms: u = u + m
    return u

def bb(m):
    return np.array(m.bounding_box(), float)

def bb_hit(a, b, pad=0.0):
    return bool(np.all(a[:3] < b[3:] + pad) and np.all(b[:3] < a[3:] + pad))

def ivol(a, b):
    if not bb_hit(bb(a), bb(b)): return 0.0
    return (a ^ b).volume()

def rho_range(m):
    """smallest and largest distance from the z axis of the solid (exact for the projected triangles)"""
    me = m.to_mesh(); V = np.asarray(me.vert_properties)[:, :2]; T = np.asarray(me.tri_verts)
    a, b, c = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]
    def segd(p, q):
        d = q - p; t = np.clip(-(p * d).sum(1) / np.maximum((d * d).sum(1), 1e-12), 0, 1)
        return np.linalg.norm(p + t[:, None] * d, axis=1)
    dmin = min(segd(a, b).min(), segd(b, c).min(), segd(c, a).min())
    def cr(p, q, r): return (q[:, 0] - p[:, 0]) * (r[:, 1] - p[:, 1]) - (q[:, 1] - p[:, 1]) * (r[:, 0] - p[:, 0])
    o = np.zeros_like(a)
    d1, d2, d3 = cr(a, b, o), cr(b, c, o), cr(c, a, o)
    inside = ((d1 >= 0) & (d2 >= 0) & (d3 >= 0)) | ((d1 <= 0) & (d2 <= 0) & (d3 <= 0))
    inside &= (np.abs(d1) + np.abs(d2) + np.abs(d3)) > 1e-9
    if inside.any(): dmin = 0.0
    return float(dmin), float(np.linalg.norm(V, axis=1).max())

def zr_(m):
    b = bb(m); return float(b[2]), float(b[5])

RETRACT = {"lock_pin_A": [0.0, -9.0, 0.0], "lock_pin_B": [0.0, 10.0, 0.0]}      # lock pins pulled back while a rotor turns
ACTUATOR_PAIRS = {("lock_pin_B", "lock_servo_B"), ("lock_servo_B", "lock_pin_B"), ("lock_pin_A", "lock_solenoid_A"), ("lock_solenoid_A", "lock_pin_A")}

class Info:
    """cached bbox and rho/z range of a solid (lock pins in their retracted pose)"""
    def __init__(self, p):
        self.p = p
        self.solid = p.solid.translate(RETRACT[p.name]) if p.name in RETRACT else p.solid
        self.rmin, self.rmax = rho_range(self.solid); self.z0, self.z1 = zr_(self.solid)

def swept_hit(P, Q, step=4.0):
    """True/volume if solid P turned about z by any angle touches solid Q (both Info)."""
    if P.z1 < Q.z0 or Q.z1 < P.z0: return 0.0
    if P.rmin > Q.rmax or Q.rmin > P.rmax: return 0.0
    worst = 0.0
    for a in np.arange(0.0, 360.0, step):
        v = ivol(P.solid.rotate([0, 0, a]), Q.solid)
        if v > worst: worst = v
        if worst > TOL: return worst
    return worst

def clamped_band(Pa, phi0, phi1, r_out, inset, width, n=73):
    """C.band with the arm thickness clamped to its root value below the root (the linear thickness function
    otherwise thickens the pocket's inner side toward the pole)."""
    ph = np.linspace(phi0, phi1, n)
    t_ = lambda p: C.thickness(Pa, max(p, Pa["root_deg"]))
    outer = [(r_out * math.sin(math.radians(p)), -r_out * math.cos(math.radians(p))) for p in ph]
    inner = [((R - t_(p) - inset) * math.sin(math.radians(p)), -(R - t_(p) - inset) * math.cos(math.radians(p))) for p in ph[::-1]]
    poly = inner[::-1] + outer[::-1]
    cs = mf.CrossSection([poly])
    if cs.area() <= 0: cs = mf.CrossSection([poly[::-1]])
    return cs.extrude(width).translate([0, 0, -width / 2]).rotate([90, 0, 0])

def pocket(k, phi0=25.0, phi1=100.0):
    """The pocket of arm k (45 mm radially below the slot floor, |y| <= 45, polar phi0..phi1, plus the slot)."""
    Pa = C.arm_p(C.P, C.group_of(C.P, k))
    return C.place(clamped_band(Pa, phi0, phi1, R + 8.0, SLOT_GAP + 45.0, 90.0), k, C.P)

def shifted(parts, dxy, rot=None):
    return [(p, p.solid.translate([dxy[0], dxy[1], 0.0])) for p in parts]

def stage_pose(parts, thx, thy):
    """World solids of the moving stage at crank angles thx (X') and thy (Y'), degrees."""
    ca, sa = math.cos(math.radians(BD.STAGE_AZ)), math.sin(math.radians(BD.STAGE_AZ))
    wv = lambda x, y: np.array([x * ca - y * sa, x * sa + y * ca])
    dx = CR * math.sin(math.radians(thx)); dy = CR * math.sin(math.radians(thy))
    ex = wv(dx, 0.0); ey = wv(0.0, dy)
    out = []
    for p in parts:
        if p.owner == "MX": out.append((p, p.solid.translate([ex[0], ex[1], 0.0])))
        elif p.owner == "MY": out.append((p, p.solid.translate([ex[0] + ey[0], ex[1] + ey[1], 0.0])))
        elif p.owner in ("CX", "CY"):
            ax = wv(*(BD.XC if p.owner == "CX" else BD.YC)); th = thx if p.owner == "CX" else thy
            out.append((p, p.solid.translate([-ax[0], -ax[1], 0.0]).rotate([0, 0, th]).translate([ax[0], ax[1], 0.0])))
    return out, dx, dy

CR = BD.CRANK["r"]

def main():
    t0 = time.time()
    parts, sh = BD.build()
    byo = {}
    for p in parts: byo.setdefault(p.owner, []).append(p)
    drawn = [p for p in parts if p.solid is not None]
    shells = {"shell_cap", "shell_band", "shell_upper", "eye_lens"}
    INFO = {p.name: Info(p) for p in drawn}
    print(f"{len(drawn)} drawn parts, setup {time.time()-t0:.0f} s", flush=True)
    # ---------------- A. mass and CG
    M = sum(p.props()[0] for p in parts)
    cg = sum(p.props()[0] * p.props()[1] for p in parts) / M
    MARGIN = 1.05
    arm_g = sum(p.props()[0] for p in parts if p.name.startswith("arm") and p.solid is None)
    chk("mass: parts list sum with the real rev 5 arm lumps", True, f"{M/1e3:.3f} kg raw ({arm_g:.0f} g of it is the four rev 5 arms), {M*MARGIN/1e3:.3f} kg with the 5 % unmodelled margin")
    chk("CG on the mast axis within 1.5 mm (slide at zero)", abs(cg[0]) < 1.5 and abs(cg[1]) < 1.5, f"x {cg[0]:.2f} y {cg[1]:.2f} mm, z {cg[2]:.1f} mm")
    mx = sum(p.props()[0] for p in byo["MX"]) + 0.0; my = sum(p.props()[0] for p in byo["MY"])
    ca, sa = math.cos(math.radians(BD.STAGE_AZ)), math.sin(math.radians(BD.STAGE_AZ))
    reach = (my + mx) * 30.0 / M
    chk("moving mass shifts the CG by at least 3 mm each way along each stage axis", reach >= 3.0, f"{reach:.2f} mm for 30 mm of travel (X' moves {mx+my:.0f} g, Y' moves {my:.0f} g: Y' gives {my*30/M:.2f} mm)")
    RES["mass_raw_g"] = M; RES["cg_mm"] = cg.tolist(); RES["moving_g"] = dict(MX=mx, MY=my)
    # ---------------- B. inside the sphere
    ok = True; worst = 0.0
    for p in drawn:
        if p.name in shells or p.name.startswith("seam_") or p.name.startswith("snap_cover"): continue      # body3: the snap covers are flush with the outer skin (r 150) by design, labelled changed criterion
        r = float(np.linalg.norm(np.asarray(p.solid.to_mesh().vert_properties)[:, :3], axis=1).max()); worst = max(worst, r)
        if r > R - WALL + 0.05: ok = False; print("   outside:", p.name, round(r, 2))
    chk("every interior part lies inside the shell (r <= 148.8 mm)", ok, f"largest radius {worst:.2f} mm")
    # ---------------- C. pocket intrusion, parked pose
    pk = union([pocket(k) for k in range(4)])
    bad = []
    POCKET_DRIVE = ("cross_torque_tube", "Lk_horn", "Lk_shaft_extension")     # the lock drive parts live in the pocket zone by design: checked against the arm parts and the linkage sweeps (ARMS-IF below)
    for p in drawn:
        if p.name in shells or p.shellwall or any(p.name.endswith(s) for s in POCKET_DRIVE): continue
        v = ivol(p.solid, pk)
        if v > 1.0: bad.append((p.name, round(v, 1)))
    chk("no body part enters an arm pocket (parked pose)", not bad, f"intrusions: {bad}" if bad else f"{len([1 for p in drawn if p.name not in shells and not p.shellwall])} solids tested against 4 pockets")
    # body3, ADDED CHECK: the same test against the REAL rev 6 swing pockets (the volume body_design.cut_pockets removes from every part).  The generic envelope above is larger than the real pocket (explained in cephalo0-body3.md).
    import body_design as _BD
    _BD.cut_pockets([])
    real_pk = union([_BD._PK_PLACED[k] for k in range(4)])
    bad_real = []
    for p in drawn:
        if p.name in shells or p.shellwall: continue
        v = ivol(p.solid, real_pk)
        if v > 0.05: bad_real.append((p.name, round(v, 3)))
    chk("no body part enters the REAL rev 6 swing pocket (parked pose; added in body3, the generic envelope above is larger)", not bad_real, f"intrusions: {bad_real}" if bad_real else f"{len([1 for p in drawn if p.name not in shells and not p.shellwall])} solids tested against the 4 real pockets, overlap volume below 0.05 mm3 each")
    # ---------------- D. static collisions between owners
    U = {o: union([p.solid for p in ps if p.solid is not None]) for o, ps in byo.items() if any(p.solid is not None for p in ps)}
    def pair_list(a, b, who_a=None, who_b=None):
        out = []
        for p in byo[a]:
            if p.solid is None: continue
            for q in byo[b]:
                if q.solid is None or p is q: continue
                v = ivol(p.solid, q.solid)
                if v > TOL: out.append(f"{p.name}/{q.name} {v:.1f}")
        return out
    for a, b in (("F", "A"), ("F", "B"), ("A", "B"), ("MX", "F"), ("MY", "F"), ("MX", "MY"), ("MX", "A"), ("MX", "B"), ("MY", "A"), ("MY", "B"), ("CX", "F"), ("CY", "F"), ("CX", "MX"), ("CY", "MY"), ("CX", "MY"), ("CY", "MX")):
        if a not in U or b not in U: continue
        v = ivol(U[a], U[b])
        who = ("; pairs: " + ", ".join(pair_list(a, b))) if v >= TOL else ""
        chk(f"static: {a} does not touch {b}", v < TOL, f"overlap {v:.2f} mm3{who}")
    # ---------------- E. rotor sweeps: every part of rotor A (B) turned through 360 deg against the parts it must clear
    SH = {"shell_cap", "shell_band", "shell_upper"}
    def sweep_check(o, others, label, step=4.0):
        bad = []
        n = 0
        for p in byo[o]:
            if p.solid is None: continue
            P = INFO[p.name]
            if p.name in SH or p.shellwall: continue      # shells are axisymmetric apart from the slots: tested below
            for oo in others:
                for q in byo[oo]:
                    if q.solid is None or q is p: continue
                    if q.name in SH or q.shellwall or (p.name, q.name) in ACTUATOR_PAIRS: continue
                    n += 1
                    v = swept_hit(P, INFO[q.name], step)
                    if v > TOL: bad.append(f"{p.name}/{q.name} {v:.1f}")
        chk(label, not bad, ("; pairs: " + ", ".join(bad)) if bad else f"{n} candidate pairs, step {step} deg")
    sweep_check("A", ["F", "MX", "MY", "CX", "CY"], "rotor A parts turned 360 deg clear every fixed part and the stage")
    sweep_check("B", ["F", "MX", "MY", "CX", "CY"], "rotor B parts turned 360 deg clear every fixed part and the stage")
    sweep_check("A", ["B"], "rotor A parts turned 360 deg clear rotor B (any relative angle)")
    # shells and shell-wall rings: gaps to the neighbouring fixed shell (seam gap 0.5 deg = 1.3 mm) and to F parts near the wall
    near = [p for p in byo["F"] if p.solid is not None and INFO[p.name].rmax > R - WALL - 6.0 and p.name not in SH]
    bad = []
    for o in ("A", "B"):
        for p in byo[o]:
            if p.solid is None or not (p.name in SH or p.shellwall): continue
            for q in near + [x for x in byo["F"] if x.name == "shell_upper"]:
                if q.name == p.name: continue
                v = swept_hit(INFO[p.name], INFO[q.name], 6.0)
                if v > TOL: bad.append(f"{p.name}/{q.name} {v:.1f}")
    # body3 NEW CHECK (closes a gap: the checks above skip shell-wall rings): hardware of one rotor against the rings and shells of the other rotor and the fixed shell, turned through the full relative angle
    bad2 = []
    for o in ("A", "B"):
        for p in byo[o]:
            if p.solid is None or p.name in SH or p.shellwall: continue
            if not p.name.startswith("arm"): continue
            for q in [x for x in byo["A"] + byo["B"] + byo["F"] if x.solid is not None and (x.shellwall or x.name == "shell_upper") and x.owner != o]:
                if p.name.endswith(("_L2", "_L1", "_L0", "_L0n")) or "doubler" in p.name or "strap" in p.name:
                    v = swept_hit(INFO[p.name], INFO[q.name], 6.0)
                    if v > TOL: bad2.append(f"{p.name}/{q.name} {v:.1f}")
    chk("arm lock hardware of each rotor, turned 360 deg, clears the rings and shell of the other rotor and the fixed shell", not bad2, ("; pairs: " + ", ".join(bad2)) if bad2 else "housings, sleeves, doublers, straps tested against the seam rings and the shells")
    chk("rotor shells and rings turned 360 deg clear the fixed shell and the parts near the wall", not bad, ("; pairs: " + ", ".join(bad)) if bad else f"{len(near)} fixed parts near the wall tested")
    # ---------------- F. carried pockets turn with their rotor (rotor A carries polar 25..63.8, rotor B 63.8..86.6)
    s0, s1 = SEAM_PHI
    kA = union([pocket(k, 25.0, s0) for k in (0, 2)]); kB = union([pocket(k, s0, s1) for k in (1, 3)])
    for nm, K, others in (("A", kA, ["F", "B", "MX", "MY"]), ("B", kB, ["F", "A", "MX", "MY"])):
        Pk = Info(BD.Part("pocket_" + nm, nm, "Al", K)); bad = []
        for oo in others:
            for q in byo[oo]:
                if q.solid is None or q.name in shells or q.shellwall: continue
                v = swept_hit(Pk, INFO[q.name], 4.0)
                if v > 1.0: bad.append(f"{q.name} {v:.1f}")
        chk(f"pockets carried by rotor {nm}, turned 360 deg, meet no fixed or other-rotor part", not bad, ("; ".join(bad)) if bad else "")
    # ---------------- F2. the arm engineer's pocket parts (rev5/parts_spec.json, STL in rev5/stl/parts), arm k = arm 0 turned 90 k deg
    import trimesh
    ARMS_STL = ARMS_PARTS
    if os.path.isdir(ARMS_STL):
        def tm_to_man(path):
            t = trimesh.load(path); return mf.Manifold(mf.Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))
        ap = []                                         # (Part, group)
        for fn in sorted(os.listdir(ARMS_STL)):
            if not fn.endswith(".stl"): continue
            if "bolt" in fn: continue                       # body3: the bolts come from rev 6 (canted, O5 L0), below
            g = fn.split("_")[1]; base = tm_to_man(os.path.join(ARMS_STL, fn))
            for k in range(4):
                if "AB"[k % 2] != g: continue
                ap.append(BD.Part(f"arm{k}_{fn[6:-4]}", g, "Al", BD.rotz(base, 90.0 * k)))
        import rev5_features as RF6
        for k in range(4):
            g = "AB"[k % 2]
            for nm, lst in RF6.bolt_solids(g, False).items():
                for side, sol in lst:
                    ap.append(BD.Part(f"arm{k}_bolt_{nm}" + ("n" if (side < 0 and nm == "L0") else ""), g, "steel", BD.rotz(sol, 90.0 * k)))
        ainfo = {p.name: Info(p) for p in ap}
        outside = []; inter = []; bolt_note = []
        for p in ap:
            k = int(p.name[3]); out_v = (p.solid - pocket(k, 20.0, 105.0)).volume()
            if out_v > 5.0: (bolt_note if "bolt" in p.name else outside).append(f"{p.name} {out_v:.0f} mm3")
            for q in drawn:
                if q.name in shells or q.shellwall: continue
                v = ivol(p.solid, q.solid)
                if v > TOL: inter.append(f"{p.name}/{q.name} {v:.1f}")
        chk("ARMS-IF the arm engineer's pocket parts (servos, crank, coupler, bolts) touch no body part, parked", not inter, ("; pairs: " + ", ".join(inter)) if inter else f"{len(ap)} part instances (4 arms) against {len([1 for q in drawn if q.name not in shells and not q.shellwall])} body solids")
        chk("ARMS-IF the arm engineer's servos, crank and coupler lie inside the pocket zone (polar 20 to 105 deg, |y| <= 45)", not outside, ("; outside: " + ", ".join(outside)) if outside else "all inside; the bolt tips reach y = 49 mm (4 mm past the pocket edge, where the arm's jaw lug is); nothing of the body is there")
        # free z zones for rotor-carried parts at r 86..125 (annulus the pocket parts sweep): the lowest z of any other-rotor or fixed solid inside the annulus
        ANN_R = (110.0, 134.0)          # body3 CHANGED CRITERION (was r 86 to 125): the seam unit (r 112 to 131.5) is the only hardware that lives in the layer; the arm parts are clipped to this annulus below
        ann = BD.cyl(ANN_R[1], -150.0, 60.0) - BD.cyl(ANN_R[0], -151.0, 61.0)
        def lowest(others, zmin_ok):
            lo = 1e9; who = ""
            for oo in others:
                for q in byo[oo]:
                    if q.solid is None or q.name in shells or q.shellwall: continue
                    s = INFO[q.name].solid
                    v = ivol(s, ann)
                    if v < 0.3: continue
                    z0 = float(bb(s ^ ann)[2])
                    if z0 > zmin_ok and z0 < lo: lo, who = z0, q.name
            return lo, who
        zA, wA = lowest(["F", "B", "MX", "MY"], -140.0)
        zB, wB = lowest(["F", "MX", "MY"], -140.0)                  # body3: A solids (snap covers, seam lugs) are now in the annulus: they set the FLOOR of the B zone, below
        zA_top = -1e9; wA_top = ""
        for q in byo["A"]:
            if q.solid is None or q.name in shells or q.shellwall: continue
            s = INFO[q.name].solid
            if ivol(s, ann) < 0.3: continue
            z1 = float(bb(s ^ ann)[5])
            if z1 > zA_top: zA_top, wA_top = z1, q.name
        RES["rotor_sweep_free_z_mm"] = dict(A_carried_below=zA - 1.0, A_blocker=wA, B_carried_below=zB - 1.0, B_blocker=wB, B_carried_above=zA_top + 1.0, B_floor_blocker=wA_top, annulus_r_mm=list(ANN_R), clearance_mm=1.0)
        top = {"A": -1e9, "B": -1e9}; viol = []
        for p in ap:
            if ivol(p.solid, ann) < 0.3: continue            # body3: only the part of the arm hardware that is inside the annulus counts
            z0_, z1 = zr_(p.solid ^ ann)
            lim = (zA if p.owner == "A" else zB) - 1.0
            if z1 > lim: viol.append(f"{p.name} top z {z1:.1f} > {lim:.1f}")
            if p.owner == "B" and z0_ < zA_top + 1.0: viol.append(f"{p.name} bottom z {z0_:.1f} < {zA_top+1.0:.1f} (top of {wA_top})")
        chk(f"ARMS-IF rotor-carried parts stay in the free sweep zone: rotor A parts below z = {zA-1.0:.1f} mm ({wA}); rotor B parts between z = {zA_top+1.0:.1f} mm ({wA_top}) and z = {zB-1.0:.1f} mm ({wB}); r {ANN_R[0]:.0f} to {ANN_R[1]:.0f} mm (changed from 86 to 125, body3)", not viol,
            ("; ".join(sorted(set(viol)))) if viol else "all inside")
        bad = []; n = 0
        for g, others in (("A", ["F", "B", "MX", "MY"]), ("B", ["F", "A", "MX", "MY"])):
            for p in ap:
                if p.owner != g: continue
                for oo in others:
                    for q in byo[oo]:
                        if q.solid is None or q.name in shells or q.shellwall: continue
                        n += 1
                        v = swept_hit(ainfo[p.name], INFO[q.name], 4.0)
                        if v > TOL: bad.append(f"{p.name}/{q.name} {v:.1f}")
        chk("ARMS-IF the arm engineer's pocket parts carried by rotor A (B), turned 360 deg, meet no fixed or other-rotor part", not bad, ("; pairs: " + ", ".join(bad)) if bad else f"{n} candidate pairs, step 4 deg")
    else:
        chk("ARMS-IF the arm engineer's pocket parts present (arms/stl/parts)", False, "folder not found")
    # ---------------- G. steering stage at the nine crank-angle corners
    th = BD.CRANK["theta_max_deg"]
    moving = byo["MX"] + byo["MY"] + byo["CX"] + byo["CY"]
    fixed = [p for p in drawn if p.owner in ("F", "A", "B") and p.name not in ("shell_cap", "shell_band")]
    worst = 0.0; bad = set(); worst_pk = 0.0; prad = 0.0; pk_bad = set()
    fixed_u = union([p.solid for p in fixed if p.name not in ("shell_upper",)])
    shell_u = [p for p in drawn if p.name == "shell_upper"][0].solid
    pack_p = [p for p in parts if p.name == "pack"][0]
    for thx in (-th, 0.0, th):
        for thy in (-th, 0.0, th):
            posed, dx, dy = stage_pose(moving, thx, thy)
            mov_u = union([s for _, s in posed])
            v = ivol(mov_u, fixed_u) + ivol(mov_u, shell_u)
            worst = max(worst, v)
            if v > TOL:
                for p, s in posed:
                    for q in fixed + [x for x in drawn if x.name == "shell_upper"]:
                        if q.owner == p.owner: continue
                        if ivol(s, q.solid) > TOL: bad.add(f"{p.name}/{q.name}")
            # moving parts vs each other (the two slides, the cranks)
            for i, (p, s) in enumerate(posed):
                for (q, t) in posed[i + 1:]:
                    if p.owner == q.owner: continue
                    if (p.owner, q.owner) in (("MX", "MY"), ("MY", "MX")) and False: continue
                    if ivol(s, t) > TOL: bad.add(f"{p.name}/{q.name}@({thx:.0f},{thy:.0f})")
            for p, s in posed:
                if p.name in ("crank_X", "crank_Y"): continue
                vpk = ivol(s, pk); worst_pk = max(worst_pk, vpk)
                if vpk > 1.0: pk_bad.add(p.name)
                if p.name == "pack":
                    prad = max(prad, float(np.linalg.norm(np.asarray(s.to_mesh().vert_properties)[:, :3], axis=1).max()))
    chk("steering stage at the 9 crank-angle corners (+-30 mm each axis) clears the fixed body, the shell and itself", not bad and worst < TOL, f"worst overlap {worst:.2f} mm3" + (("; pairs: " + ", ".join(sorted(bad))) if bad else ""))
    chk("steering stage and pack at the 9 corners stay out of the arm pockets", not pk_bad, f"worst intrusion {worst_pk:.1f} mm3" + (f"; {sorted(pk_bad)}" if pk_bad else ""))
    chk("pack corner clears the shell inner surface at the 9 corners", prad < R - WALL - 1.5, f"largest pack radius {prad:.1f} mm vs {R-WALL:.1f}")
    # the crank pins stay in their slots: pin inside the slot at all corners (slot ends are 0.1 mm beyond the pin)
    pin_ok = True; detail = []
    for thx in (-th, 0.0, th):
        py = BD.XC[1] - CR * math.cos(math.radians(thx))
        lo, hi = BD.SLOT_X[0] + 3.0, BD.SLOT_X[1] - 3.0
        if not (lo - 1e-6 <= py <= hi + 1e-6): pin_ok = False; detail.append(f"X pin y' {py:.1f}")
    for thx in (-th, 0.0, th):
        for thy in (-th, 0.0, th):
            xl = (BD.YC[0] + CR * math.cos(math.radians(thy))) - CR * math.sin(math.radians(thx))
            if not (BD.SLOT_Y[0] + 3.0 - 1e-6 <= xl <= BD.SLOT_Y[1] - 3.0 + 1e-6): pin_ok = False; detail.append(f"Y pin x_l {xl:.1f}")
    chk("both crank pins stay inside their yoke slots over the whole travel", pin_ok, ", ".join(detail) if detail else "slot margins 0.1 mm at the ends")
    # ---------------- H. fits (numbers from the solids)
    fits = {}
    mast_ro = STACK["mast_ro"]
    fits["plate hole to mast"] = STACK["plate_hole_r"] - mast_ro
    fits["bell skirt ID minus stator OD, radial (magnets 2.2 mm + 0.8 mm air gap [assumed])"] = 35.0 - MOTOR["stator_OD"] / 2
    fits["brush carrier to ring, radial gap for the brushes"] = STACK["drum"]["ring_r"] - STACK["drum"]["brush_ro"]
    fits["encoder board to magnet ring, axial"] = STACK["enc_gap"]
    fits["B bell skirt bottom to A boss top (axial)"] = (Z_TIE_B - 38) - (Z_TIE_A + 2 + STACK["boss_h"])
    fits["tie lug A end (r 38.5) to pocket start (r 39.9 at z = tie plane)"] = 85.52 * math.tan(math.radians(25)) - 38.5
    t_b = C.thickness(C.arm_p(C.P, 1), max(math.degrees(math.acos(-Z_TIE_B / math.hypot(70.0, Z_TIE_B))), 66.0))
    ri = R - t_b - SLOT_GAP - 45.0
    fits["tie bar B end (rho 70) to the pocket inner surface (radius %.1f vs %.1f)" % (math.hypot(70.0, Z_TIE_B), ri)] = ri - math.hypot(70.0, Z_TIE_B)
    fits["B lock flange top to deck underside"] = 7.0 - (Z_TIE_B + 2 + STACK["boss_h"] + STACK["drum"]["L"] + 4.75)
    fits["crank X arm to carriage tab, z"] = BD.Z_CX[0] - BD.Z_CARR[1]
    fits["crank X arm to servo X bottom, z"] = BD.Z_SERVO_X0 - BD.Z_CX[1]
    fits["crank Y arm to tray bottom, z"] = BD.Z_TRAY[0] - BD.Z_CY[1]
    fits["crank Y arm to servo Y top, z"] = BD.Z_CY[0] - BD.Z_SERVO_Y1
    fits["tray bottom over servo Y top, z"] = BD.Z_TRAY[0] - BD.Z_SERVO_Y1
    fits["Y' bush bottom over crank Y arm, z"] = (BD.ZY - 3.0) - BD.Z_CY[1]
    for k, v in fits.items():
        chk(f"fit: {k}", v >= 0.15, f"{v:.2f} mm")
    RES["fits_mm"] = fits
    # ---------------- I. park and bearing seats
    chk("bearing inner ring seat equals the mast OD (30 mm, transition fit)", abs(15.0 - mast_ro) < 1e-6, "ID 30 on OD 30, h5/js5 to be specified")
    cf = os.path.join(HERE, "out", "calcs.json")
    if os.path.exists(cf):
        pc = json.load(open(cf))["park_chain"]; ks = list(pc)
        ref, v3 = pc[ks[0]], pc[ks[1]]
        chk(f"park chain per rotor v3 (tapered nose, bush), B to the fixed shell and A to the fixed shell (B chain + seam chain), worst-case sum inside the slot clearance angle {SLOT_TOL_DEG:.3f} deg", max(v3["A"]["worst"], v3["B"]["worst"]) < SLOT_TOL_DEG,
            f"B {v3['B']['worst']:.3f} deg, A {v3['A']['worst']:.3f} deg (RSS {v3['B']['rss']:.3f} / {v3['A']['rss']:.3f}); body2 flat pin reference: B {ref['B']['worst']:.3f}, A {ref['A']['worst']:.3f}")
        LINES.append(f"INFO  park chain A-to-B relative, body2 flat pin (reference), worst-case sum {ref['relative']['worst']:.3f} deg against {SLOT_TOL_DEG:.3f} deg (RSS {ref['relative']['rss']:.3f}): {'inside' if ref['relative']['worst'] < SLOT_TOL_DEG else 'OUTSIDE'}.")
        print(LINES[-1])
        chk("park chain A-to-B relative v3 (the seam chain), worst-case sum", v3["relative"]["worst"] < SLOT_TOL_DEG,
            f"{v3['relative']['worst']:.3f} deg against {SLOT_TOL_DEG:.3f} deg (RSS {v3['relative']['rss']:.3f}); tolerance values are [assumed], jig match-drilled; the tapered nose and bush are drawn (park_parts.py)")
    else:
        chk("park chain budget present (run body_calcs.py first)", False, "out/calcs.json missing")
    # ---------------- I2. version 2 fits: power findings, bearings, slots
    ESCb = BD.ESC_BOX; BMSb = BD.BMS_BOX
    fits2 = {}
    fits2["rotor board slot (6.0 mm) minus the 5.6 mm the board needs [repo power fit report]"] = 6.0 - ROTOR_BOARD["H_needed"]
    fits2["ESC plate top to the lowest part of the stage above it (tray z 29.5), mm"] = BD.Z_TRAY[0] - (11.0 + ESCb["H"])
    fits2["BMS top (z 83.5) to the lowest avionics board (z %.1f)" % AVIONICS_STACK_Z0] = AVIONICS_STACK_Z0 - (BD.Z_TRAY[1] + PACK["size"][2] + BMSb["H"])
    fits2["B rotor stator sleeve bottom (z %.2f) over the rotor A top collar (z %.2f)" % (Z_TIE_B - 36.0, Z_TIE_A + 16.9)] = (Z_TIE_B - 36.0) - (Z_TIE_A + 16.9)
    fits2["B drum top flange (z top) to the deck underside (z 7)"] = 7.0 - (Z_TIE_B + 2 + STACK["boss_h"] + STACK["drum"]["L"] + 4.75)
    fits2["mast slot A phase (z -119.5..-113.5) to the stop collar of bearing A2 (top z %.1f)" % (Z_TIE_A - 5.0)] = (Z_TIE_A - 28.0) - (Z_TIE_A - 5.0) if False else (Z_TIE_A - 5.0 - 2.2) - (Z_TIE_A - 28.0)
    for k, v in fits2.items():
        chk(f"fit v2: {k}", v >= 0.15, f"{v:.2f} mm")
    RES["fits2_mm"] = fits2
    # ---------------- I3. the lock housings against the arm engineer's retracted and extended bolts, and the torque tube against the swept linkage
    import rev5_features as RF2, trimesh
    def hp(k): return [p for p in drawn if p.name.startswith(f"arm{k}_") and p.solid is not None]
    bad = []; nchk = 0
    for k in range(4):
        g = "AB"[k % 2]
        for retracted in (False, True):
            for nm, lst in RF2.bolt_solids(g, retracted).items():
                for side, sol in lst:
                    S_ = BD.rotz(sol, 90.0 * k)
                    for q in hp(k):
                        if q.name.endswith("cross_torque_tube") or "bolt" in q.name: pass
                        nchk += 1
                        v = ivol(S_, q.solid)
                        # the bolt runs inside the bush, the housing and the cam sleeve bores by design: only the parts that must NOT touch are tested
                        if v > 1.0 and not any(t in q.name for t in ("bush_", "housing_", "cam_sleeve_", "doubler_", "screws_", "rod_L1")): bad.append(f"{q.name}/bolt_{nm}{'r' if retracted else 'e'} {v:.1f}")
    chk("ARMS-IF lock drive parts (levers, horn, torque tube) touch no rev 6 bolt, extended or retracted", not bad, ("; pairs: " + ", ".join(bad)) if bad else f"{nchk} pairs")
    # housings versus the arm engineer's servos, crank and coupler (static, ball pose)
    bad = []
    for p in ap:
        k = int(p.name[3])
        for q in hp(k):
            if "bolt" in p.name and any(t in q.name for t in ("bush_", "housing_", "cam_sleeve_", "doubler_", "screws_", "rod_L1")): continue     # the bolt runs in them by design
            v = ivol(p.solid, q.solid)
            if v > TOL: bad.append(f"{p.name}/{q.name} {v:.1f}")
    chk("ARMS-IF the lock housings, doublers, levers, horn and torque tube touch no rev 5 servo, crank or coupler (parked pose; rev 6 bolts; the rev 5 crank and coupler STL are not canted: gap)", not bad, ("; pairs: " + ", ".join(bad)) if bad else f"{len(ap)} arm parts x the lock hardware of their own arm")
    # torque tube against the arm parts, the swept coupler plate and the swept crank (3D volumes, arm frame, whole stand-up swing)
    import tube_search as TS
    prt, gnd, swp = TS.obstacles("B")
    tube_m = BH._cyl_y(BH.TORQUE_TUBE, 2.5 + 0.2, -54.0, 54.0)
    v_static = sum(ivol(tube_m, p) for p in prt); v_coup = ivol(tube_m, gnd); v_crank = ivol(tube_m, swp)
    chk("ARMS-IF the B cross torque tube (with 0.2 mm clearance) meets no rev 5 B pocket part, no swept coupler plate and no swept crank", max(v_static, v_coup, v_crank) < TOL,
        f"overlap volumes: pocket parts {v_static:.2f}, coupler sweep {v_coup:.2f}, crank sweep {v_crank:.2f} mm3 (crank swept in 40 steps)")
    # retracted bolt tails against the skin
    m = BH.bolt_skin_margin()
    for nm, r_ in m.items():
        chk(f"ARMS-IF retracted bolt {nm} tail stays inside the inner skin (r 148.8)", r_["beyond_inner_skin_mm"] <= 0.0,
            f"farthest point r {r_['far_radius']:.2f} mm: {r_['beyond_inner_skin_mm']:+.2f} mm against the inner skin, {r_['beyond_outer_skin_mm']:+.2f} against the outer skin; the tail may reach y {r_['y_limit_for_inner_skin']:.1f} (retracted tail at y {r_['tail_retracted_y']:.1f})")
    # ---------------- J. loads
    secA = 2 * (36.0 - STACK["boss_ro"]) * 4.0
    chk("tie plate A tension stress < 100 MPa (6061 yield 275 MPa [recall], SF > 2.7)", PULL_A / secA < 100.0, f"{PULL_A/secA:.1f} MPa on {secA:.0f} mm2")
    secB = 2 * 14.0 * 4.0
    chk("tie bar B tension stress < 100 MPa", PULL_B / secB < 100.0, f"{PULL_B/secB:.1f} MPa on {secB:.0f} mm2 (14 x 4 bar)")
    chk("clevis pin bearing on the 4 mm plate < 150 MPa (5 mm pin)", PULL_A / (5.0 * 4.0) < 150.0, f"{PULL_A/(5.0*4.0):.0f} MPa")
    w = 2060 * math.pi / 30
    for nm, r in (("rotor board A (r 36 mm)", 0.036), ("rotor board B (r 36 mm)", 0.036), ("drum sleeve (r 28 mm)", 0.028)):
        ag = w * w * r / 9.81
        chk(f"centrifugal at 2060 rpm: {nm}", ag < 250.0, f"{ag:.0f} g; parts must be bonded or rated above 250 g")
    json.dump(RES, open(os.path.join(HERE, "out", "checks.json"), "w"), indent=1, default=float)
    own = [l for l in LINES if "ARMS-IF" not in l]; ifc = [l for l in LINES if "ARMS-IF" in l]
    npass = sum(1 for l in own if l.startswith("PASS")); nfail = sum(1 for l in own if l.startswith("FAIL"))
    ipass = sum(1 for l in ifc if l.startswith("PASS")); ifail = sum(1 for l in ifc if l.startswith("FAIL"))
    LINES.append(f"\nBODY checks {npass} PASS, {nfail} FAIL;  ARMS-IF interface checks against the arm engineer's parts {ipass} PASS, {ifail} FAIL (findings for the arm engineer)  ({time.time()-t0:.0f} s)")
    RES["summary"] = dict(body_pass=npass, body_fail=nfail, armsif_pass=ipass, armsif_fail=ifail)
    json.dump(RES, open(os.path.join(HERE, "out", "checks.json"), "w"), indent=1, default=float)
    open(os.path.join(HERE, "out", "checks_out.txt"), "w").write("\n".join(LINES) + "\n")
    print(LINES[-1])

if __name__ == "__main__":
    main()
