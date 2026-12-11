"""Skeptic check 1: independent re-derivation of lune geometry, pop-out collisions (own construction, not geom_lib), stance kinematics, tip angle."""
import sys, os, math, json
sys.dont_write_bytecode = True
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
import numpy as np
import manifold3d as mf
R = 150.0
out = {}

# ---- (1) lune volume: closed form vs two independent meshes (built with trim_by_plane, not box intersection) ----
def octant(n):
    s = mf.Manifold.sphere(R, n)
    s = s.trim_by_plane([1, 0, 0], 0)      # keep x>=0
    s = s.trim_by_plane([0, 1, 0], 0)      # keep y>=0
    s = s.trim_by_plane([0, 0, -1], 0)     # keep z<=0
    return s
for n in (128, 512):
    o = octant(n)
    out[f"octant_vol_n{n}"] = o.volume()
out["closed_form_4/3 pi R^3/8"] = 4/3*math.pi*R**3/8
out["ratio_n512"] = out["octant_vol_n512"]/out["closed_form_4/3 pi R^3/8"]
# centroid via moments of the 512 mesh
o = octant(512); me = o.to_mesh(); V = np.array(me.vert_properties)[:, :3]; T = np.array(me.tri_verts)
a, b, c = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]
v6 = np.einsum('ij,ij->i', a, np.cross(b, c)); cen = ((a+b+c)*v6[:, None]).sum(0)/(4*v6.sum())
out["centroid_n512"] = cen.tolist(); out["centroid_calc_3R/8"] = 3*R/8
out["solid_PETG_g_at_1.27"] = out["closed_form_4/3 pi R^3/8"]/1e3*1.27

# ---- (2) collision: own solids ----
rng = np.random.default_rng(1)
dome = mf.Manifold.sphere(R, 128).trim_by_plane([0, 0, 1], 0)
def lune(k, n=128):
    return octant(n).rotate([0, 0, 90*k])
L = [lune(k) for k in range(4)]
def vol(m): return 0.0 if m.is_empty() else m.volume()
def max_overlap(disp):
    # all four lunes displaced along their own (out, down) frames: lune k displaced by Rz(90k) disp
    Ls = []
    for k in range(4):
        ang = math.radians(90*k); c, s = math.cos(ang), math.sin(ang)
        d = [c*disp[0]-s*disp[1], s*disp[0]+c*disp[1], disp[2]]
        Ls.append(L[k].translate(d))
    worst = 0.0
    for i in range(4):
        worst = max(worst, vol(Ls[i] ^ dome))
        for j in range(i+1, 4): worst = max(worst, vol(Ls[i] ^ Ls[j]))
    return worst
free_worst = 0.0
for _ in range(60):
    d = [rng.uniform(0, 250), rng.uniform(0, 250), -rng.uniform(0, 250)]
    free_worst = max(free_worst, max_overlap(d))
out["random_out_and_down_displacements_60_max_overlap_mm3"] = free_worst
# controls: displacement with one component of the wrong sign must overlap
ctl = {}
for nm, d in (("up_3mm", [10, 10, 3]), ("both_in_3mm", [-3, -3, -10])):
    ctl[nm] = max_overlap(d)
for nm, d in (("single_lune0_in_x_3mm", [-3, 10, -10]), ("single_lune0_in_y_3mm", [10, -3, -10])):
    ctl[nm] = max(vol(L[0].translate(d) ^ L[k]) for k in (1, 2, 3))
out["wrong_sign_controls_overlap_mm3"] = ctl

# ---- (3) independent leg-chain test on the polar path with own geometry (extruded 2D polygons in the radial plane) ----
P0 = np.array([150.0, 0.0]); AC = 15.0; L1, L2, th1, ph2 = 90.0, 50.0, 15.0, 80.0
E_s = P0 + L1*np.array([math.cos(math.radians(th1)), -math.sin(math.radians(th1))])
A_s = E_s + L2*np.array([math.cos(math.radians(ph2)), -math.sin(math.radians(ph2))])
pole = A_s - np.array([AC, R])
out["stance"] = dict(E=E_s.tolist(), A=A_s.tolist(), foot_radius=float(pole[0]), dome_base_height=float(-pole[1]),
                     claw_top_below_dome=float(-A_s[1]), reach=float(np.linalg.norm(A_s-P0)))
def ik(P, A, l1, l2, sgn=+1):
    d = A-P; D = np.linalg.norm(d)
    if D > l1+l2 or D < abs(l1-l2): return None
    a = (l1**2-l2**2+D**2)/(2*D); h = math.sqrt(max(l1**2-a**2, 0)); ex = d/D; n = np.array([-ex[1], ex[0]])
    return P + a*ex + sgn*h*n
# closed state elbow: both branches
for sg, nm in ((+1, "branch_left_of_chord"), (-1, "branch_right")):
    E = ik(P0, np.array([AC, 0.0]), L1, L2, sg); out[f"closed_elbow_{nm}"] = None if E is None else E.tolist()
# which branch is continuous to the stance? stance elbow relative to chord
ch = A_s-P0; side = np.sign(ch[0]*(E_s[1]-P0[1]) - ch[1]*(E_s[0]-P0[0]))
out["stance_elbow_side_of_chord_sign (cross(chord,E-P0))"] = float(side)

def chain_polys(Es, As, w=14.0, t=24.0, cut=6.0):
    # each link: rectangle (length-2cut) x t in the plane, extruded tangentially w, azimuth 45 deg
    solids = []
    for p, q in ((P0, Es), (Es, As)):
        p = np.asarray(p, float); q = np.asarray(q, float); l = np.linalg.norm(q-p); u = (q-p)/l; nrm = np.array([-u[1], u[0]])
        a0 = p+u*cut; a1 = q-u*cut
        pts = [a0+nrm*t/2, a1+nrm*t/2, a1-nrm*t/2, a0-nrm*t/2]       # (u, z) corners
        # build in 3D: extrude polygon in the (x,z) plane then rotate about z by 45 deg
        cs = mf.CrossSection([[[float(x), float(z)] for x, z in pts]], mf.FillRule.EvenOdd)
        sol = mf.Manifold.extrude(cs, w)                              # extrude along +z (local) -> local coords (x, y=z_plane, z=width)
        # local (X, Y, Zext) -> world (u, tangential, z): map X->u, Y->z, Zext->tangential
        M = [[1, 0, 0, 0], [0, 0, 1, -w/2], [0, 1, 0, 0]]            # rows give x,y,z from (X,Y,Zext)
        sol = sol.transform(M)
        solids.append(sol.rotate([0, 0, 45]))
    return solids[0] + solids[1]
def polar_A(t, reach, hs):
    D0 = P0[0]-AC; r = D0 + t*(reach-D0); h = math.radians(180 + t*(hs-180)); return P0 + r*np.array([math.cos(h), math.sin(h)])
reach = float(np.linalg.norm(A_s-P0)); hs = math.degrees(math.atan2(ch[1], ch[0])) % 360
bis = lambda k: np.array([math.cos(math.radians(45+90*k)), math.sin(math.radians(45+90*k)), 0.0])
def run(w, t, label):
    rec = []; groove = None; slot = None; maxn = 0.0; maxd = 0.0; maxcc = 0.0; unreach = 0
    for tt in np.linspace(0, 1, 21):
        A = polar_A(tt, reach, hs); E = ik(P0, A, L1, L2, +1)
        if E is None: unreach += 1; continue
        s, d = A[0]-AC, -A[1]
        chn = chain_polys(E, A, w, t)
        own = L[0].translate(list(s*bis(0)+np.array([0, 0, -d])))
        og = chn ^ own
        if not og.is_empty():
            back = og.translate(list(-(s*bis(0)+np.array([0, 0, -d]))))
            groove = back if groove is None else groove + back
        od = chn ^ dome
        if not od.is_empty(): slot = od if slot is None else slot + od
        for k in (1, 2, 3):
            maxn = max(maxn, vol(chn ^ L[k].translate(list(s*bis(k)+np.array([0, 0, -d])))))
        maxcc = max(maxcc, vol(chn ^ chn.rotate([0, 0, 90])))
    return dict(label=label, unreachable_steps=unreach, groove_mm3=vol(groove) if groove is not None else 0, dome_slot_mm3=vol(slot) if slot is not None else 0,
                max_vs_neighbour_lunes_mm3=maxn, max_vs_next_leg_mm3=maxcc)
out["chain_14x24"] = run(14.0, 24.0, "14 wide x 24 thick, replicates geom assumption")
out["chain_20x30"] = run(20.0, 30.0, "bigger envelope")
out["chain_35x25_servo_class"] = run(35.0, 25.0, "servo-class width 35 tangential (as a bar, not the actual servo body)")
# elbow servo body (45.2 x 24.7 x 35 [repo]) centred on the elbow, long axis along the lower link, shaft axis tangential: closed state and path
def servo_box_at(E, A, long_=45.2, short=24.7, tang=35.0):
    u = (A-E)/np.linalg.norm(A-E); mid = E  # centred on the elbow
    nrm = np.array([-u[1], u[0]])
    pts = [mid-u*long_/2+nrm*short/2, mid+u*long_/2+nrm*short/2, mid+u*long_/2-nrm*short/2, mid-u*long_/2-nrm*short/2]
    cs = mf.CrossSection([[[float(x), float(z)] for x, z in pts]], mf.FillRule.EvenOdd); sol = mf.Manifold.extrude(cs, tang)
    sol = sol.transform([[1, 0, 0, 0], [0, 0, 1, -tang/2], [0, 1, 0, 0]]); return sol.rotate([0, 0, 45])
sv = {}
worst_dome = 0; worst_cc = 0; worst_n = 0; worst_prev = 0
for tt in np.linspace(0, 1, 21):
    A = polar_A(tt, reach, hs); E = ik(P0, A, L1, L2, +1); s, d = A[0]-AC, -A[1]
    sb = servo_box_at(E, A)
    worst_dome = max(worst_dome, vol(sb ^ dome))
    worst_cc = max(worst_cc, vol(sb ^ sb.rotate([0, 0, 90])))
    for k in (1, 2, 3): worst_n = max(worst_n, vol(sb ^ L[k].translate(list(s*bis(k)+np.array([0, 0, -d])))))
sv["servo_body_vs_dome_max_mm3"] = worst_dome; sv["servo_vs_next_leg_servo_mm3"] = worst_cc; sv["servo_vs_neighbour_lunes_mm3"] = worst_n
Ec = ik(P0, np.array([AC, 0.0]), L1, L2, +1); sb = servo_box_at(Ec, np.array([AC, 0.0]))
sv["closed_state_servo_vs_own_lune_mm3"] = vol(sb ^ L[0]); sv["closed_state_servo_volume_mm3"] = vol(sb); sv["closed_state_servo_vs_dome_mm3"] = vol(sb ^ dome)
out["elbow_servo_body_check"] = sv

# ---- (4) kinematics of the stance vs reported ----
# tip angle with the geom CG model replicated from scratch
M = 4.0; H = -pole[1]; drop = -A_s[1]
m_claw, m_links, m_es, cgb, zd = 0.200, 0.040, 0.055, 68.6, 45.0
m_leg = m_claw+m_links+m_es; m_dome = M-4*m_leg
z = (m_dome*zd + 4*(m_claw*(-drop-cgb) + m_links*((E_s[1]-drop)/2*1) + m_es*E_s[1]))/M
hcg = H+z
out["cg_model_4kg"] = dict(dome_mass=m_dome, cg_above_dome_base=z, cg_height=hcg, tip_edge_deg=math.degrees(math.atan2(pole[0]/math.sqrt(2), hcg)),
                           tip_if_cg_at_dome_base_deg=math.degrees(math.atan2(pole[0]/math.sqrt(2), H)))
for zd2 in (0.0, 15.0, 30.0, 45.0, 75.0, 100.0):
    z2 = (m_dome*zd2 + 4*(m_claw*(-drop-cgb) + m_links*((E_s[1]-drop)/2) + m_es*E_s[1]))/M
    out[f"tip_vs_dome_cg_{zd2}"] = math.degrees(math.atan2(pole[0]/math.sqrt(2), H+z2))
# rev 6.1 convention check: feet 261.6 / 271.0 at 90 deg, CG at 210.15 -> edge distance
a_, b_ = 261.6, 271.0; edge = a_*b_/math.hypot(a_, b_)
out["rev6.1_tip_recompute"] = dict(edge_margin=edge, tip_deg=math.degrees(math.atan2(edge, 210.15)), mean_radius_calc_tip=math.degrees(math.atan2(266.3/math.sqrt(2), 210.15)))
# one-leg-lift triangle
feet = np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]])*pole[0]/math.sqrt(2)
tri = feet[[1, 2, 3]]
# distance of origin to line through feet 1 and 3
p1, p3 = tri[0], tri[2]; d_=p3-p1; dline = abs(d_[0]*(-p1[1]) - d_[1]*(-p1[0]))/np.linalg.norm(d_)
legs = [np.linalg.norm(tri[0]-tri[1]), np.linalg.norm(tri[1]-tri[2]), np.linalg.norm(tri[0]-tri[2])]
out["one_leg_lift"] = dict(origin_to_hypotenuse=float(dline), incentre_radius=float((legs[0]+legs[1]-legs[2])/2))
json.dump(out, open("/home/user/cephalo-1/cephalo0/claws/check/c1_geom_check.json", "w"), indent=1)
print(json.dumps(out, indent=1))
