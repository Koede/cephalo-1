"""Rev 5 features cut into the CAD of record: cord channels and guides, coupler lug slot and floor slit, lock bores, bolt bores in the body,
torsion spring seats on the tail knuckles, steel stop insert at the A exit hinge, pin retention grooves.

Everything is geometry in the stowed arm frame (x outward, z up, y across, mm; polar angle phi from the bottom pole), cut or added to the
hardware-fitted segments of rev6_joints.build_group through the FEATURES hook.  Nothing here poses a joint.

Design of the features (reasons in cephalo0-rev5.md):
  cord       one Ø1.0 cord per arm, straight Ø1.6 channels at y = 0 from joint to joint on the palm side, lever 10.5 mm at a knuckle, rb + 0.5 at
             the exit hinge, rb + 0.9 at B's swing hinge, rb + 0.9 at the B proud root hinge.  A guide channel runs from the first cord joint to the
             slot floor and on through the body wall to the winch spool.
  coupler    crank-rocker on the exit hinge (A joint 2, B joint 0).  The lever pin sits in the swinging segment at c, zeta from the hinge pin.  The
             swept coupler is cut out of the swinging segment (lug slot, relative frame) and out of the body (floor slit, ground frame).
  locks      Ø4 steel bolt on the shell wall, along y.  A exit hinge: two bores in the lug band (stowed and propeller position) at rho 11 mm.
             B joint 1: two bores at rho 6.2 mm.  B body hinge: two bolts (y = +-) in blind bores in segment 0 at rho 24 mm.
  tail       torsion spring seat (cavity + leg slot) in the centre barrel of the tail knuckles the cord cannot reach.
  retention  ring groove near the outer end of every pin.
"""
import os, sys, math, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import manifold3d as mf
import rev6_joints as J0
import arms_linkage as LK

C = J0.C; J = J0.J
R = C.P["R"]
M = 1e-3

# ------------------------------------------------------------------ design constants
CH_D = 1.6; CORD_D = 1.0; EXT = 3.0
KNUCKLE_LEVER = 10.5
CORD_FIRST = {"A": 2, "B": 0}
CORD_LAST = {"A": 6, "B": 4}
DESIGN = {
    "A": dict(fm=2, jp=2, jl=2, c=13.3, zeta=-5.0, O=(74.0, -58.0), prop_swing=-60.0),
    "B": dict(fm=0, jp=1, jl=0, c=10.0, zeta=-30.0, O=(99.1, -25.8), prop_swing=-84.0),
}
COUP_W = {"A": 5.0, "B": 6.0}      # coupler plate thickness along y
COUP_Y = {"A": -27.9, "B": 0.0}      # rev 6.1: A plate on the -y side (rev 6: +y).  The canted plane moves a +y plate 8.1 mm toward the tip, over the seam into rotor B (75.5 mm3); on -y it moves 8.1 mm toward the root
LEVER_PIN_Y = {"A": (-32.7, -24.0), "B": (-7.5, 7.5)}      # y of the coupler plate centre: A in the wide outer lug of the exit hinge, B on the centre line of segment 0
COUP_R = 2.5            # coupler capsule half width in the x-z plane
SLOT_CLR = 0.3
LEVER_PIN_D = 3.0
BORE_EXT = 8.0          # rev 6: the segment-side lock bores run this much past y = 40 (the arm width), so a canted bore always leaves through the lateral face
BOLT_D = 4.0            # lock bolt diameter
BORE_D = 4.4            # bore for it (0.2 mm per side)
# rev 6 (item 4): the B body-hinge bolts L0 / L0n are Ø5 hardened steel (bending 279 MPa instead of 937 MPa at 1369 N) in a steel insert Ø8 x 5.5 in the root segment; the bush nose of the body reaches in to y = 38.5.
LOCK_DIA = {"L0": (5.0, 5.4), "L1": (BOLT_D, BORE_D), "L2": (BOLT_D, BORE_D)}      # (bolt, bore) diameters
INS_OD = 8.0; INS_END = 38.5; INS_Y0 = 32.0       # insert Ø8 from y 32 to 38.5; counterbore Ø8.6 from 38.5 to the lateral face for the bush nose of the body
LOCK = {"A": [dict(name="L2", j=2, rho=11.0, y=(34.0, 40.0), side=1, positions=("stow", "prop"))],
        "B": [dict(name="L0", j=0, rho=23.5, y=(32.0, 40.0), side=0, positions=("stow",)),           # two bolts, y = +-, blind bores in segment 0
              dict(name="L1", j=1, rho=6.79, y=(23.9, 40.0), side=-1, positions=("stow", "prop"))]}
A_UPSTREAM_BORE = True     # rev 6.1: clearance hole for the A L2 bolt in the upstream segment (7.77 mm3 of the canted bolt lay in segment 1)
L0_ANGLE_DEG = 56.0     # B body-hinge bolts L0, L0n: direction of the bolt from the body-hinge pin, measured from the arm tangent toward the palm (rev 5 and rev 6: 50 deg)
SPRING_CAV_R = 4.2; SPRING_CAV_Y = 4.0
PIN_GROOVE = dict(depth=0.4, width=0.7, from_end=1.2)
BOLT_STROKE = {'L0': 9.0, 'L1': 8.0, 'L2': 8.0}; BOLT_LEN = {"L0": 14.0, "L1": 15.0, "L2": 16.0}; BOLT_TIP_Y = {'L0': 32.0, 'L1': 24.5, 'L2': 34.0}
# rev 6 (item 4): L2 rho 10.5 -> 11.0 and length 18 -> 16, L1 rho 6.2 -> 6.8 and length 18 -> 15: the retracted tails end inside the inner skin (r 148.8), see rev6_lockpath.py
GROUPS = {"A": 0, "B": 1}


def cant_cluster(g, j):
    """transform (callable on a manifold) that turns the straight rev 5 hardware of joint j of group g into the canted one (identity when the joint is not the canted exit hinge)."""
    T = J0.cant_T(Pa_of(g), j)
    return (lambda m: m.transform(T[:3])) if T is not None else (lambda m: m)


def prop_swing(g):
    """swing (deg, negative) of the exit hinge at the propeller stop: the canted-axis value when the hinge is canted, else the rev 5 design value"""
    return float(J0.deltas("propeller", Pa_of(g))[DESIGN[g]["jp"]])


def gname(Pa):
    return "A" if Pa["n_seg"] == C.P["n_seg"] and Pa["root_deg"] == C.P["root_deg"] else "B"


def Pa_of(g):
    return C.arm_p(C.P, GROUPS[g])


def frame(phi):
    return J0.frame(phi)


def ph_of(Pa):
    return C.joint_phis(Pa)


def lever_of(g, j):
    Pa = Pa_of(g); kd = J0.kind_of(Pa, j); k = J["kinds"].get(kd)
    if kd == "knuckle": return KNUCKLE_LEVER
    if kd == "exit": return k["rb"] + 0.5
    if kd == "swing": return k["rb"] + 0.9
    if kd == "body": return k["rb"] + 0.9
    if kd == "leg_swing": return k["rb"] + 0.5
    return None


def cord_points(g):
    Pa = Pa_of(g); ph = ph_of(Pa); pins = J0.pin_points(Pa); out = {}
    for j in range(CORD_FIRST[g], CORD_LAST[g] + 1):
        t, n = frame(ph[j]); l = lever_of(g, j)
        out[j] = dict(j=j, phi=ph[j], pin=pins[j], t=t, n=n, lever=l, P=pins[j] + l * n)
    return out


def cyl_between(p0, p1, r, y=0.0):
    p0 = np.asarray(p0, float); p1 = np.asarray(p1, float)
    L = np.linalg.norm(p1 - p0); d = (p1 - p0) / L
    alpha = math.degrees(math.atan2(d[1], d[0]))
    return mf.Manifold.cylinder(L, r, r, 24).rotate([0, 90, 0]).rotate([0, -alpha, 0]).translate([p0[0], y, p0[1]])


def capsule_prism(p, q, r, y0, y1, n=14):
    """Capsule (stadium) in the x-z plane from p to q, radius r, extruded over y in [y0, y1]."""
    p = np.asarray(p, float); q = np.asarray(q, float)
    pts = []
    for c in (p, q):
        for a in np.linspace(0, 2 * math.pi, 2 * n, endpoint=False):
            pts.append((c[0] + r * math.cos(a), c[1] + r * math.sin(a)))
    poly = mf.CrossSection.hull_points(pts).to_polygons()[0]
    return J0.prism([tuple(v) for v in poly], y0, y1)


# ------------------------------------------------------------------ linkage (crank-rocker on the exit hinge)
_LK = {}


def linkage_for(g):
    if g in _LK: return _LK[g]
    d = DESIGN[g]; Pa = Pa_of(g); jl = d["jl"]
    ph = ph_of(Pa)[jl]; H = J0.pin_points(Pa)[jl]
    n = np.array([-math.sin(math.radians(ph)), math.cos(math.radians(ph))])
    v0 = d["c"] * LK.rot(n, d["zeta"])
    th_end = float(J0.deltas("leg", Pa)[jl])
    O = np.array(d["O"], float)
    syn = LK.synthesize(H, v0, th_end, O)
    out = None
    for br in (0, 1):
        sw = LK.sweep(H, v0, O, syn["a"], syn["b"], th_end, n=240, start_branch=br)
        if sw is None: continue
        ths, phis, Qs = sw
        dd = np.diff(phis)
        if not (np.all(dd > 0) or np.all(dd < 0)): continue
        adv, tr = LK.advantage_and_transmission(H, v0, O, syn["a"], syn["b"], ths, Qs)
        out = dict(O=O, a=syn["a"], b=syn["b"], c=d["c"], zeta=d["zeta"], H=H, v0=v0, P0=H + v0, Q0=Qs[0], phi0=float(phis[0]), phi_end=float(phis[-1]),
                   ths=ths, phis=phis, Qs=Qs, adv=adv, angle=tr, branch=br, th_end=th_end)
        break
    _LK[g] = out
    return out


def coupler_sweeps(g, nstep=48):
    """(slot in the swinging segment's frame, slit in the ground frame): union of the coupler plate over the swing."""
    lk = linkage_for(g); H = lk["H"]
    ths = np.linspace(0.0, lk["th_end"], nstep)
    idx = np.linspace(0, len(lk["ths"]) - 1, nstep).astype(int)
    rel = mf.Manifold(); gnd = mf.Manifold()
    cl = cant_cluster(g, DESIGN[g]["jl"])
    for th, i in zip(ths, idx):
        Q = lk["Qs"][i]; P = H + LK.rot(lk["v0"], th)
        yc = COUP_Y[g]; hw_ = COUP_W[g] / 2 + SLOT_CLR
        cap_w = capsule_prism(Q, P, COUP_R + SLOT_CLR, yc - hw_, yc + hw_)
        gnd += cap_w
        rel += cap_w.transform(J0.mat(-th, H)[:3])
    return cl(rel), cl(gnd)          # rev 6: canted hinge turns the whole linkage plane about the radial line (identity for rev 5 / not canted)


# ------------------------------------------------------------------ lock geometry
def lock_axis(g, lt):
    """Bolt axis point (x, z) for each position of a lock (stowed frame) and the D-frame bore points."""
    Pa = Pa_of(g); j = lt["j"]; ph = ph_of(Pa)[j]; p = J0.pin_points(Pa)[j]
    t, n = frame(ph)
    if lt["name"] == "L0":
        ang = math.radians(L0_ANGLE_DEG)             # angle from the segment tangent toward the palm: down into the root segment (rev 6.1: see L0_ANGLE_DEG)
        v = math.cos(ang) * t + math.sin(ang) * n
        return dict(bolt=p + lt["rho"] * v, bores=[p + lt["rho"] * v], pin=p)
    th_b = math.degrees(math.atan2(n[1], n[0]))
    if g == "B":                                      # B joint 1: bore on the D side of the joint plane
        pass
    sw = prop_swing(g)
    bolt = p + lt["rho"] * np.array([math.cos(math.radians(th_b)), math.sin(math.radians(th_b))])
    bores = [bolt]
    if "prop" in lt["positions"]:
        a2 = th_b - sw                                # D turned by sw (negative): the bore that arrives at the bolt is at th_b - sw in the D frame
        bores.append(p + lt["rho"] * np.array([math.cos(math.radians(a2)), math.sin(math.radians(a2))]))
    return dict(bolt=bolt, bores=bores, pin=p)


def y_cyl(c, r, y0, y1, n=48):
    return J0.disc(c, r, y0, y1, n=n)


# ------------------------------------------------------------------ the hook applied by build_group
_FEAT = {}


def features(g):
    if g in _FEAT: return _FEAT[g]
    Pa = Pa_of(g); n = Pa["n_seg"]; ph = ph_of(Pa); pins = J0.pin_points(Pa)
    cut = [mf.Manifold() for _ in range(n)]; add = [mf.Manifold() for _ in range(n)]
    extra_hw = []; info = {}
    # --- cord channels (and the guide in the segment before the first cord joint)
    cps = cord_points(g)
    for i in range(n):
        if i in cps and (i + 1) in cps:
            a = cps[i]["P"]; b = cps[i + 1]["P"]; d = (b - a) / np.linalg.norm(b - a)
            cut[i] += cyl_between(a - EXT * d, b + EXT * d, CH_D / 2)
    first = CORD_FIRST[g]
    # guide: from the first cord joint's face point back to the slot floor, straight
    c0 = cps[first]; P0 = c0["P"]
    r_floor = R - max(C.P["arm_t_root"], C.P["arm_t_tip"]) - C.P["slot_gap"]
    if g == "A":
        # segment before the first cord joint: line from P0 to the palm face near its root end, then on to the floor
        phG = ph[first - 1] + 1.0
        tG = C.thickness(Pa, phG)
        rG = R - tG + 0.0
        G = rG * np.array([math.sin(math.radians(phG)), -math.cos(math.radians(phG))])
        d = (G - P0) / np.linalg.norm(G - P0)
        Pend = G + d * ((G @ G) ** 0.5 - (r_floor - 8.0)) / max(1e-6, -(d @ G) / (G @ G) ** 0.5) if False else None
        # extend the line below the floor until it is 8 mm under it
        Pend = G / np.linalg.norm(G) * (r_floor - 8.0)           # the body hole runs radially from G through the slot floor, 8 mm under it (the pocket is below)
        cut[first - 1] += cyl_between(P0 - EXT * d, G + 1.5 * d, CH_D / 2)
        guide_ground = (G, Pend)
    else:
        phG = ph[first] - 1.5
        G = (r_floor - 8.0) * np.array([math.sin(math.radians(phG)), -math.cos(math.radians(phG))])
        d = (G - P0) / np.linalg.norm(G - P0)
        guide_ground = (P0, G)
    info["cord_points"] = {int(j): dict(P=[float(c["P"][0]), float(c["P"][1])], lever=float(c["lever"])) for j, c in cps.items()}
    info["guide"] = dict(P0=[float(P0[0]), float(P0[1])], end=[float(guide_ground[1][0]), float(guide_ground[1][1])], dir=[float(d[0]), float(d[1])],
                         G=[float(guide_ground[0][0]), float(guide_ground[0][1])])      # G: where the cord leaves the arm (A: palm face of segment 1; B: the hinge face point itself)
    # --- spring seats on the tail knuckles
    tail = [j for j in range(CORD_LAST[g] + 1, n) if J0.kind_of(Pa, j) == "knuckle"]
    t_info = []
    for j in tail:
        p = pins[j]; t, nn = frame(ph[j])
        cut[j - 1] += y_cyl(p, SPRING_CAV_R, -SPRING_CAV_Y, SPRING_CAV_Y)
        # leg slot: from the pin axis back into the upstream segment, 1.5 wide, 7 mm long
        a = p - 7.0 * t; w = 0.75
        cut[j - 1] += J0.prism([tuple(p + w * nn), tuple(p - w * nn), tuple(a - w * nn), tuple(a + w * nn)], -1.2, 1.2)
        b2 = p + 9.5 * t        # and out through the barrel toward the downstream segment's end face: the moving leg bears there, and the seat is not a closed void
        cut[j - 1] += J0.prism([tuple(p + w * nn), tuple(p - w * nn), tuple(b2 - w * nn), tuple(b2 + w * nn)], -1.2, 1.2)
        t_info.append(j)
    info["spring_seats"] = t_info
    # --- lug slot (segment) and slit (body) for the coupler
    d_ = DESIGN[g]; jl = d_["jl"]
    lk = linkage_for(g)
    rel, gnd = coupler_sweeps(g)
    cut[jl] += rel                                           # swept coupler in the frame of the swinging segment
    if g == "A": cut[jl - 1] += gnd                          # and the upstream segment, where the plate passes its palm side near the joint
    yc = COUP_Y[g]; yp = LEVER_PIN_Y[g]                                                  # lever pin spans the slot and the lug cheeks
    clp = cant_cluster(g, jl)
    cut[jl] += clp(y_cyl(lk["P0"], LEVER_PIN_D / 2, yp[0], yp[1]))   # bore for the lever pin through the lug cheeks
    extra_hw.append(dict(name=f"leverpin_j{jl}", owner=jl, solid=clp(y_cyl(lk["P0"], LEVER_PIN_D / 2 - 0.02, yp[0] + 0.1, yp[1] - 0.1)), joint=jl))
    info["coupler"] = dict(O=[float(lk["O"][0]), float(lk["O"][1])], a=float(lk["a"]), b=float(lk["b"]), c=float(lk["c"]), zeta=float(lk["zeta"]),
                           P0=[float(lk["P0"][0]), float(lk["P0"][1])], Q0=[float(lk["Q0"][0]), float(lk["Q0"][1])], phi0=lk["phi0"], phi_end=lk["phi_end"], th_end=lk["th_end"])
    # --- lock bores (and steel stop insert at the A exit propeller position)
    locks = []
    for lt in LOCK[g]:
        ax = lock_axis(g, lt); j = lt["j"]
        cll = cant_cluster(g, j)
        y0, y1 = lt["y"]
        sides = (1, -1) if lt["side"] == 0 else (lt["side"],)
        for s_ in sides:
            ya, yb = (y0, y1 + BORE_EXT) if s_ > 0 else (-(y1 + BORE_EXT), -y0)
            if lt["name"] == "L0":
                bp = ax["bores"][0]
                yi0, yi1 = (INS_Y0, INS_END) if s_ > 0 else (-INS_END, -INS_Y0)
                yc0, yc1 = (INS_END, 40.0 + BORE_EXT) if s_ > 0 else (-(40.0 + BORE_EXT), -INS_END)
                cut[j] += y_cyl(bp, INS_OD / 2, yi0, yi1) + y_cyl(bp, INS_OD / 2 + 0.3, yc0, yc1)
                extra_hw.append(dict(name=f"lockinsert_L0{'' if s_ > 0 else 'n'}", owner=j, solid=y_cyl(bp, INS_OD / 2, yi0, yi1) - y_cyl(bp, LOCK_DIA["L0"][1] / 2, yi0 - 1, yi1 + 1), joint=j))
                continue
            # D lug band: bores of the lug (y 23.9 to 30.9), clearance hole in the upstream cheek (30.9 to 40) for the bolt
            ylo, yhi = 23.9, 31.9
            if g == "A": ylo, yhi = y0, y1                           # A: the wide outer lug is all downstream: blind bores from the side face, no hole in the upstream segment
            ya_d, yb_d = (ylo, yhi + (BORE_EXT if g == "A" else 0.0)) if s_ > 0 else (-(yhi + (BORE_EXT if g == "A" else 0.0)), -ylo)
            ya_u, yb_u = (yhi + 0.3, 40.0 + BORE_EXT) if s_ > 0 else (-(40.0 + BORE_EXT), -(yhi + 0.3))     # rev 6: the canted bore leaves the lateral face 40*(1-cos) + rho*sin(cant) later, so it runs on past y = 40
            for bi, bp in enumerate(ax["bores"]):
                cut[j] += cll(y_cyl(bp, BORE_D / 2, ya_d, yb_d))
            if j - 1 >= 0 and (g != "A" or A_UPSTREAM_BORE): cut[j - 1] += cll(y_cyl(ax["bolt"], BORE_D / 2, ya_u, yb_u))      # rev 6.1: A too, the canted L2 bolt runs 1.5 mm past the end of the lug barrel inside the arm width
            if g == "A" and len(ax["bores"]) > 1 and s_ > 0:      # steel stop insert (bush) at the propeller bore: the hard up-stop pad
                bp = ax["bores"][1]
                ins = cll(y_cyl(bp, 3.0, ya_d, yb_d) - y_cyl(bp, BORE_D / 2, ya_d - 1, yb_d + 1)) ^ mf.Manifold.cube([400, 80.0, 400], True)     # rev 6: the canted insert is cut off flush with the lateral face of the lug (y = 40)
                cut[j] += cll(y_cyl(bp, 3.0, ya_d, yb_d))
                extra_hw.append(dict(name=f"stoppad_j{j}", owner=j, solid=ins, joint=j))
        locks.append(dict(name=lt["name"], j=j, rho=lt["rho"], bolt=[float(ax["bolt"][0]), float(ax["bolt"][1])], bores=[[float(b[0]), float(b[1])] for b in ax["bores"]],
                          positions=list(lt["positions"]), sides=list(sides)))
    info["locks"] = locks
    F = dict(cut=cut, add=add, hw=extra_hw, info=info, rel=rel, gnd=gnd, guide_ground=guide_ground, lk=lk)
    _FEAT[g] = F
    return F


def apply_group_features(Pa, segs, hw, info, H):
    g = gname(Pa); F = features(g)
    segs = list(segs)
    for i in range(len(segs)):
        s = segs[i]
        if F["add"][i].num_vert() > 0: s = s + F["add"][i]
        if F["cut"][i].num_vert() > 0: s = s - F["cut"][i]
        segs[i] = s
    hw = list(hw) + [dict(h) for h in F["hw"]]
    # pin retention groove near the outer end of every pin (external ring groove)
    ya, yb = J["pin_y"]; gv = PIN_GROOVE
    for h in hw:
        if h["name"].startswith("pin_j"):
            j = h["joint"]; k = J["kinds"][J0.kind_of(Pa, j)]; pr = k["pin_d"] / 2
            p = np.array(info[j]["p"])
            sg = 1 if h["name"].endswith("_p") else -1
            yo = yb if sg > 0 else -yb
            y0 = (yo - gv["from_end"] - gv["width"]) if sg > 0 else (yo + gv["from_end"])
            ring = J0.disc(p, pr + 0.5, y0, y0 + gv["width"], n=48) - J0.disc(p, pr - gv["depth"], y0 - 1, y0 + gv["width"] + 1, n=48)
            h["solid"] = h["solid"] - cant_cluster(gname(Pa), j)(ring)
    info = [dict(i) for i in info]
    for i_ in info: i_["features"] = F["info"] if i_["j"] == 0 else None
    return segs, hw, info, H


# ------------------------------------------------------------------ rev 6: swing pocket in the slot walls
POCKET_CLR = 0.5        # mm: the pocket is the swept lateral overhang of the arm, grown by this much in y
POCKET_STEP = 1.0       # deg of joint rotation between swept poses (the scallop between two poses is r (1 - cos(step / 2)) <= 0.1 mm, inside the POCKET_CLR margin)
_POCKET = {}


def sweep_orders(g, mode):
    """the three joint orders of the deployment check (all together, root-end joint first, tip-end joint first): list of lists of joint groups"""
    Pa = Pa_of(g); d1 = np.array(J0.deltas(mode, Pa)); moving = [j for j in range(Pa["n_seg"]) if abs(d1[j]) > 1e-9]
    return d1, {"all": [moving], "root": [[j] for j in moving], "tip": [[j] for j in moving[::-1]]}


def _chunk_union(pieces, chunk=12):
    """union of many solids in small batches (one big batch_boolean crashed manifold3d with a segmentation fault on this input)"""
    pieces = [p for p in pieces if p.num_vert() > 0]
    while len(pieces) > 1:
        pieces = [mf.Manifold.batch_boolean(pieces[i:i + chunk], mf.OpType.Add) if len(pieces[i:i + chunk]) > 1 else pieces[i] for i in range(0, len(pieces), chunk)]
    return pieces[0] if pieces else mf.Manifold()


Y_WALL = 40.0 + 1.5     # mm, lateral face of the slot wall: the arm (half width 40) sits slot_gap 1.5 mm clear of it [CAD, body2 SLOT_GAP]
POCKET_CELL = 1.0       # mm, grid of the pocket height map
POCKET_Q = 0.25         # mm, quantisation of the pocket depth


def _surface_points(mesh_manifold, step=0.7):
    """points on the surface of a manifold (vertices plus a barycentric grid on every triangle, spacing about step mm) as an (n, 3) array in its frame.  Rev 6.1: vectorised per subdivision count (the whole surface of every segment is sampled now)."""
    me = mesh_manifold.to_mesh(); V = np.asarray(me.vert_properties)[:, :3].astype(float); T = np.asarray(me.tri_verts).astype(int)
    pts = [V]
    A, B, Cc = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]
    edge = np.maximum.reduce([np.linalg.norm(B - A, axis=1), np.linalg.norm(Cc - A, axis=1), np.linalg.norm(Cc - B, axis=1)])
    nn = np.maximum(1, np.ceil(edge / step)).astype(int)
    for n in np.unique(nn):
        if n < 2: continue
        sel = nn == n
        i, j = np.meshgrid(np.arange(n + 1), np.arange(n + 1)); k = i + j <= n
        u = (i[k] / n); v = (j[k] / n)
        a, b, c = A[sel], B[sel], Cc[sel]
        pts.append((a[:, None, :] + u[None, :, None] * (b - a)[:, None, :] + v[None, :, None] * (c - a)[:, None, :]).reshape(-1, 3))
    return np.vstack(pts)


def swing_pocket(g):
    """Rev 6.  The canted exit hinge swings the segment about an axis that is not perpendicular to the arm, so a corner of the segment moves sideways (up to 4 mm for the exit segment of A) and
    meets the straight slot wall.  The pocket is what the arm (segments + hardware) sweeps outside |y| = 40 mm (the stowed arm) over the ball -> propeller and ball -> leg deployment in all three joint orders, in
    the stowed frame of the arm.  Computed as a height map: for every cell of 1 mm in (x, z) the largest |y| any point of the arm reaches in any pose (surface points of the part of each solid
    outside |y| = 39, 3 deg steps), grown by POCKET_CLR and by one cell; the pocket is the union of boxes from y = 38.5 to that depth, merged along z.  The body engineer cuts it into the slot wall."""
    if g in _POCKET: return _POCKET[g]
    Pa = Pa_of(g); segs, hw, info, H = J0.build_group(Pa)
    shell = mf.Manifold.sphere(R + 1.0, C.SEG)
    loc = []                                                       # (owner index, points).  Rev 6.1: the WHOLE surface of every segment and every moving part is sampled (rev 6 sampled only the part of the surface beyond |y| = 40, which is the lateral face and left slivers of 0.03 to 0.39 mm3 in the deploy checks)
    for i, sg in enumerate(segs):
        pc = sg ^ shell
        if pc.num_vert() > 0: loc.append((i, _surface_points(pc, 1.0)))
    for h in hw:
        if h["owner"] < 0: continue                                  # body-fixed hardware lives in the wall
        pc = h["solid"] ^ shell
        if pc.num_vert() > 0: loc.append((h["owner"], _surface_points(pc, 1.0)))
    x0, x1, z0, z1 = -R, R, -R, R; nx = int((x1 - x0) / POCKET_CELL) + 1; nz = int((z1 - z0) / POCKET_CELL) + 1
    depth = {1: np.zeros((nx, nz)), -1: np.zeros((nx, nz))}
    seen = set()
    for mode in ("propeller", "leg"):
        d1, orders = sweep_orders(g, mode)
        for oname, grps in orders.items():
            d = np.zeros(Pa["n_seg"])
            for grp in grps:
                start = d.copy(); nst = max(2, int(math.ceil(max(abs(d1[j] - start[j]) for j in grp) / POCKET_STEP)))
                for t in np.linspace(0, 1, nst + 1)[1:]:
                    for j in grp: d[j] = start[j] + t * (d1[j] - start[j])
                    key = tuple(np.round(d, 3))
                    if key in seen: continue
                    seen.add(key)
                    Mx = J0.poses_from(list(d), Pa)
                    for own, P in loc:
                        M4 = Mx[own] if own >= 0 else np.eye(4)
                        yw = P @ M4[1, :3] + M4[1, 3]                         # posed y first: only the points that reach beyond the arm width are posed in full (rev 6.1: 2.8 M surface points per arm)
                        kk = np.abs(yw) > 40.0 + 1e-6
                        if not kk.any(): continue
                        W = P[kk] @ M4[:3, :3].T + M4[:3, 3]
                        for sg_ in (1, -1):
                            k = ((sg_ * W[:, 1]) > 40.0 + 1e-6) & (np.einsum('ij,ij->i', W, W) < R * R)          # only inside the sphere: outside it there is no body wall
                            if not k.any(): continue
                            ix = np.clip(((W[k, 0] - x0) / POCKET_CELL).astype(int), 0, nx - 1); iz = np.clip(((W[k, 2] - z0) / POCKET_CELL).astype(int), 0, nz - 1)
                            np.maximum.at(depth[sg_], (ix, iz), sg_ * W[k, 1])
    boxes = []
    for sg_ in (1, -1):
        Dm = depth[sg_]; Dm = np.where(Dm > 0, Dm + POCKET_CLR, 0.0); Dm = np.where(Dm > Y_WALL, Dm, 0.0)          # only where the wall is reached
        Dm = np.maximum.reduce([np.roll(np.roll(Dm, a_, 0), b_, 1) for a_ in (-1, 0, 1) for b_ in (-1, 0, 1)])         # one cell of margin
        Dq = np.where(Dm > 0, np.ceil(Dm / POCKET_Q) * POCKET_Q, 0.0)
        for ix in range(nx):
            row = Dq[ix]; iz = 0
            while iz < nz:
                if row[iz] <= 0: iz += 1; continue
                jz = iz
                while jz + 1 < nz and row[jz + 1] == row[iz]: jz += 1
                ya, yb = Y_WALL - 0.5, row[iz]
                bx = mf.Manifold.cube([POCKET_CELL, yb - ya, (jz - iz + 1) * POCKET_CELL]).translate([x0 + ix * POCKET_CELL, (ya if sg_ > 0 else -yb), z0 + iz * POCKET_CELL])
                boxes.append(bx); iz = jz + 1
    out = _chunk_union(boxes, 40)
    _POCKET[g] = out
    return out


# ------------------------------------------------------------------ the body side: slit, guide holes, bolt bores
def body_cutter(g, P):
    """Everything cut out of the body's rotor shell for one arm of group g, in that arm's stowed frame: coupler floor slit, cord guide hole, lock bolt
    bores (y 40 to 62).  For the B proud root hinge the plate path through the body's centre ear is included."""
    gi = "AB".index(g)
    r_floor = R - max(C.P["arm_t_root"], C.P["arm_t_tip"]) - C.P["slot_gap"]
    below = mf.Manifold.sphere(R - 1.2, C.SEG) - mf.Manifold.sphere(r_floor - 8.0, C.SEG)     # everything from 8 mm under the slot floor up to 1.2 mm under the skin (the pocket below is the body engineer's cavity)
    F = features(g)
    slit = F["gnd"] ^ below
    if J0.kind_of(C.arm_p(P, gi), 0) == "body":                      # B: the coupler plate passes the body's centre ear at the proud root hinge; cut the plate path through the ear (it keeps two ears 4.7 mm wide)
        slit += F["gnd"] ^ y_cyl(F["lk"]["H"], 6.0, -9.0, 9.0)
    gp, gq = F["guide_ground"]
    cutb = slit + cyl_between(gp, gq, 1.0)
    for lt in F["info"]["locks"]:
        bx, bz = lt["bolt"]; cll = cant_cluster(g, lt["j"])
        for s_ in lt["sides"]:
            ya, yb = (INS_END, 62.0) if (s_ > 0 and lt["name"] == "L0") else ((-62.0, -INS_END) if lt["name"] == "L0" else ((40.0, 62.0) if s_ > 0 else (-62.0, -40.0)))
            cutb += cll(y_cyl(np.array([bx, bz]), LOCK_DIA[lt["name"]][1] / 2 + (1.8 if lt["name"] == "L0" else 0.0), ya, yb))      # L0: the body bush Ø8 (+ clearance) nose runs in this bore
    return cutb


def apply_body_features(P, parts):
    parts = dict(parts)
    for gi in range(len(P["groups"])):
        g = "AB"[gi]; nm = C.ROTOR_PART[gi]
        cutb = body_cutter(g, P)
        pk = swing_pocket(g) if abs(J0.CANT[g]) > 1e-9 else None          # rev 6: pocket in the slot walls for the canted exit swing (cut from every body part it touches)
        for k in range(P["n_arms"]):
            if C.group_of(P, k) != gi: continue
            parts[nm] = parts[nm] - C.place(cutb, k, P)
            if pk is not None:
                pkk = C.place(pk, k, P)
                for pn in list(parts): parts[pn] = parts[pn] - pkk
    return parts


J0.FEATURES = apply_group_features
J0.BODY_FEATURES = apply_body_features


if __name__ == "__main__":
    import time
    t0 = time.time()
    for g in "AB":
        F = features(g)
        lk = F["lk"]
        print(g, "linkage a %.2f b %.2f c %.1f  O %s  crank %.1f -> %.1f" % (lk["a"], lk["b"], lk["c"], lk["O"], lk["phi0"], lk["phi_end"]), f"({time.time() - t0:.0f} s)")
        segs, hw, info, H = J0.build_group(Pa_of(g))
        print("  pieces", [len(s.decompose()) for s in segs], f"({time.time() - t0:.0f} s)")


def bolt_solids(g, retracted=False):
    """Lock bolts of group g in the stowed frame: dict name -> list of (side, solid).  Extended: tip at BOLT_TIP_Y; retracted: pulled out by the stroke."""
    out = {}
    for lt in features(g)["info"]["locks"]:
        nm = lt["name"]; bx, bz = lt["bolt"]; lst = []
        for s_ in lt["sides"]:
            tip = BOLT_TIP_Y[nm] + (BOLT_STROKE[nm] if retracted else 0.0)
            ya, yb = (tip, tip + BOLT_LEN[nm]) if s_ > 0 else (-(tip + BOLT_LEN[nm]), -tip)
            lst.append((s_, cant_cluster(g, lt["j"])(y_cyl(np.array([bx, bz]), LOCK_DIA[nm][0] / 2, ya, yb))))
        out[nm] = lst
    return out
