"""leg_cad4 y12: (1) overhung wrist-pin journal load as drawn, (2) chordal (polygon) path-length variation of the 9-tooth chain pair under rigid pads.  [calc]"""
import sys, json, math, numpy as np
sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad4")
RP, P, Z = 9.2831, 6.35, 9
out = {}
# (1) net chain force on W = T + T0 (both strands run towards E); T = M / RP
for legs, M in (("4legs", 0.908), ("3legs", 1.184)):
    T = M / (RP * 1e-3); d = {}
    for T0 in (0.0, 20.0):
        R = T + T0                          # N, along E-A
        # as drawn: force enters the claw through W/key at t ~ 9 (teeth) .. 19 (key), reacted by the 3 mm link-2 journal at t 1.4..4.4 (centre 2.9)
        for lab, tload in (("via_W_bore_t9", 9.0), ("via_key_t19", 19.0)):
            a = tload - 2.9; L = 3.0; dd = 4.0
            # contact reduces to an edge couple when a > L/6: reaction pair F = R*a/L at the two journal edges, each over ~0.5 L
            F_edge = R * a / L + R / 2
            p_edge = F_edge / (0.5 * L * dd)
            p_tri = R / (L * dd) * (1 + 6 * a / L)
            d[f"T0_{int(T0)}N_{lab}"] = dict(R_N=R, lever_mm=a, edge_reaction_N=F_edge, pressure_edge_contact_MPa=p_edge, pressure_linear_MPa_formula=p_tri, pin_bending_MPa_at_link2_face=R * a / ((math.pi * 4 ** 3) / 32))
    out[legs] = d
# required journal length for 19 MPa, linear contact, lever a (centre of W bore to journal centre) and bearing Ø4:  p = R/(L d) (1 + 6a/L) <= 19
def Lreq(R, a, d=4.0, p=19.0):
    lo, hi = 1.0, 80.0
    for _ in range(80):
        m = 0.5 * (lo + hi)
        if R / (m * d) * (1 + 6 * a / m) > p: lo = m
        else: hi = m
    return hi
out["journal_length_needed_mm_for_19MPa"] = {f"R{int(R)}N_lever{a}mm": Lreq(R, a) for R in (98.0, 138.0) for a in (6.1, 8.7)}
# (2) hull perimeter of two 9-gon roller-centre polygons (circumradius RP) at centre distance C, chain of N links; phase offset half a pitch (N even, Z odd)
def hull_perimeter(C, ph1, ph2):
    from scipy.spatial import ConvexHull
    pts = []
    for k in range(Z):
        a = ph1 + 2 * math.pi * k / Z; pts.append((RP * math.cos(a), RP * math.sin(a)))
        b = ph2 + 2 * math.pi * k / Z; pts.append((C + RP * math.cos(b), RP * math.sin(b)))
    h = ConvexHull(np.array(pts)); v = np.array(pts)[h.vertices]
    return float(sum(np.linalg.norm(v[i] - v[(i + 1) % len(v)]) for i in range(len(v))))
for nm, C, N in (("stage1", 92.0, 38), ("stage2", 53.9, 26)):
    for offs_name, off in (("half_pitch_offset", math.pi / Z), ("zero_offset", 0.0)):
        vals = [hull_perimeter(C, th, th + off) for th in np.linspace(0, 2 * math.pi / Z, 241)]   # the first sprocket turns one tooth step (40 deg)
        out[f"{nm}_{offs_name}"] = dict(perimeter_min_mm=min(vals), perimeter_max_mm=max(vals), peak_to_peak_mm=max(vals) - min(vals), chain_length_mm=N * P)
save = "/home/user/cephalo-1/cephalo0/claws/leg_cad4/results/y12_wrist_pin_poly.json"; json.dump(out, open(save, "w"), indent=1); print(json.dumps(out, indent=1))
