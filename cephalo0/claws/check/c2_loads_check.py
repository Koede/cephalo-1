"""Skeptic check 2: servo torque with horizontal foot force, parallelogram toggle margin, battery with geometry-consistent torques, sweep CSV recount, shell masses."""
import sys, os, math, json
sys.dont_write_bytecode = True
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
import numpy as np
out = {}
G = 9.81; P0 = np.array([150.0, 0.0]); AC = 15.0; L1, L2, th1, ph2 = 90.0, 50.0, 15.0, 80.0
E = P0 + L1*np.array([math.cos(math.radians(th1)), -math.sin(math.radians(th1))]); A = E + L2*np.array([math.cos(math.radians(ph2)), -math.sin(math.radians(ph2))])
pole = A - np.array([AC, 150.0])
STALL = 2.94
# --- (a) stance torques, vertical only vs with horizontal foot force H = mu_h * F (inward/outward, in the radial plane) ---
rows = []
for M in (2, 3, 4, 5):
    F = M*G/4
    t1v = F*(A[0]-P0[0])/1000; t2v = F*(A[0]-E[0])/1000
    # horizontal force H at the pole (u,z)=pole, pointing radially; moment about joint j = r_u*Fz - r_z*Fu with r = pole - joint
    def mom(joint, Fu, Fz): r = pole - joint; return (r[0]*Fz - r[1]*Fu)/1000
    # attach-point force carries it all: the claw is rigid and held upright, so use force at the pole transmitted through the chain (bars take the wrist moment).  Moment about joint from a force at the ATTACH point:
    def mom_att(joint, Fu, Fz): r = A - joint; return (r[0]*Fz - r[1]*Fu)/1000
    r = dict(M=M, F=F, shoulder_vertical=t1v, elbow_vertical=t2v)
    for mu in (0.2, 0.4):
        H = mu*F
        # worst sign: horizontal force in the direction that adds to the vertical moment
        s1 = [abs(mom_att(P0, h, F)) for h in (+H, -H)]; s2 = [abs(mom_att(E, h, F)) for h in (+H, -H)]
        r[f"shoulder_with_H_mu{mu}"] = max(s1); r[f"elbow_with_H_mu{mu}"] = max(s2)
        r[f"shoulder_over_cont_mu{mu}"] = max(s1)/(STALL/3); r[f"shoulder_over_stall_mu{mu}"] = max(s1)/STALL
    rows.append(r)
out["torque_with_horizontal_force_at_attach_point"] = rows
out["lever_vertical_distance_shoulder_to_attach_mm"] = float(-A[1]); out["lever_vertical_distance_elbow_to_attach_mm"] = float(E[1]-A[1])
# --- (b) peak over the polar pop-out path with friction ---
def polar(t):
    D0 = 135.0; reach = float(np.linalg.norm(A-P0)); ch = A-P0; hs = math.degrees(math.atan2(ch[1], ch[0])) % 360
    r = D0 + t*(reach-D0); h = math.radians(180 + t*(hs-180)); return P0 + r*np.array([math.cos(h), math.sin(h)])
pk = {}
for M in (4, 5):
    F = M*G/4
    for mu in (0.0, 0.3, 0.5):
        best = 0
        for t in np.linspace(0, 1, 201):
            Ap = polar(t); r = Ap-P0
            for sg in (+1, -1):
                best = max(best, abs(r[0]*F - r[1]*(sg*mu*F))/1000)
        pk[f"M{M}_mu{mu}"] = best
out["shoulder_peak_over_polar_path_Nm_with_sliding_friction_(mu_assumed)"] = pk
# --- (c) parallelogram singularity: link heading ranges vs allowed offset-vector directions ---
Ec = np.array([61.759259, -17.707955]); A0 = np.array([AC, 0.0])
h1c = math.degrees(math.atan2(Ec[1]-P0[1], Ec[0]-P0[0])) % 360; h1s = math.degrees(math.atan2(E[1]-P0[1], E[0]-P0[0])) % 360
h2c = math.degrees(math.atan2(A0[1]-Ec[1], A0[0]-Ec[0])) % 360; h2s = math.degrees(math.atan2(A[1]-E[1], A[0]-E[0])) % 360
out["link_headings_deg"] = dict(upper_closed=h1c, upper_stance=h1s, lower_closed=h2c, lower_stance=h2s)
def best_offset_dir(h_lo, h_hi):
    # heading sweeps ccw from h_lo to h_hi (mod 360); offset direction d (mod 180) must keep |sin(h-d)| as large as possible over the sweep
    hs_ = np.linspace(h_lo, h_hi if h_hi > h_lo else h_hi+360, 400)
    best = (0, None)
    for d in np.linspace(0, 179.5, 360):
        m = np.abs(np.sin(np.radians(hs_-d))).min()
        if m > best[0]: best = (m, d)
    return dict(best_offset_direction_deg_mod180=best[1], min_sin=float(best[0]), min_angle_deg=float(math.degrees(math.asin(best[0]))))
out["parallelogram_shoulder_best_offset"] = best_offset_dir(h1c, h1s)
out["parallelogram_elbow_best_offset"] = best_offset_dir(h2c, h2s)
out["vertical_offset_shoulder_min_sin"] = float(np.abs(np.sin(np.radians(np.linspace(h1c, h1s, 400)))).min())
out["bar_force_5kg_if_spacing_14mm_perp_N"] = 5*G/4*AC/14
s = out["parallelogram_shoulder_best_offset"]["min_sin"]
out["bar_force_5kg_at_best_offset_14mm_N"] = 5*G/4*AC/(14*s)
# --- (d) battery with geometry-consistent torques (8 servos), law A and B, repo constants ---
V = 12.0; I_ST, I_NL, I_Q = 2.7, 0.24, 0.06; ETA_BUCK = 0.92
OCV = [(0.0, 3.00), (0.02, 3.30), (0.10, 3.52), (0.25, 3.65), (0.50, 3.80), (0.75, 3.98), (0.90, 4.10), (1.0, 4.20)]
RP = 0.040; CAP = 2.7*3600; VCUT = 26.4
def ocv(soc):
    for (a, va), (b, vb) in zip(OCV[:-1], OCV[1:]):
        if soc <= b: return 8*(va+(vb-va)*(max(soc, a)-a)/(b-a))
    return 8*4.2
def runtime(P):
    soc, t = 1.0, 0.0
    while soc > 0 and t < 1e6:
        V0 = ocv(soc); disc = V0*V0-4*RP*P
        if disc <= 0: break
        I = (V0-math.sqrt(disc))/(2*RP); 
        if V0-I*RP < VCUT: break
        soc -= I/CAP; t += 1.0
    return t/60
def pA(tau): return V*(I_NL+(I_ST-I_NL)*min(tau, STALL)/STALL)
def pB(tau): x = min(tau, STALL)/STALL; return (V/I_ST)*(I_ST*x)**2 + V*I_Q
P_EL = 11.46   # camera-on electronics [mass agent / repo power_budget constants]
bat = {}
for M in (2, 3, 4, 5):
    F = M*G/4; t1 = F*(A[0]-P0[0])/1000; t2 = F*(A[0]-E[0])/1000
    for nm, fn in (("A", pA), ("B", pB)):
        Pst = P_EL + 4*(fn(t1)+fn(t2))/ETA_BUCK
        bat[f"M{M}_law{nm}"] = dict(P_W=Pst, minutes_pack_model=runtime(Pst), minutes_80pct=0.8*79.92/Pst*60)
out["standing_battery_8_servos_geometry_torques"] = bat
# mass agent's 12 joints x 1 N m for comparison
for nm, fn in (("A", pA), ("B", pB)):
    Pst = P_EL + 12*fn(1.0)/ETA_BUCK; out[f"mass_agent_12x1Nm_law{nm}"] = dict(P_W=Pst, minutes_pack_model=runtime(Pst))
out["idle_check"] = dict(P_W=P_EL-2.47+12*V*I_Q/ETA_BUCK, note="camera-off electronics 8.99 W + 12 x 12 V x 0.06 A / 0.92")
# --- (e) sweep CSV recount ---
import csv
rows = list(csv.DictReader(open("/home/user/cephalo-1/cephalo0/claws/geom/results/g3_sweep_all.csv")))
out["csv_rows"] = len(rows)
# --- (f) shell masses from own manifold build ---
import manifold3d as mf
R = 150.0
def octant_shell(n, w):
    def oct_(r, x0, y0, z1):
        s = mf.Manifold.sphere(r, n).trim_by_plane([1, 0, 0], x0).trim_by_plane([0, 1, 0], y0).trim_by_plane([0, 0, -1], -z1)
        return s
    outer = oct_(R, 0, 0, 0)
    inner = oct_(R-w, w, w, -w)
    return outer.volume(), (outer-inner).volume()
sh = {}
for w in (1.2, 2.0, 3.0):
    vo, vs = octant_shell(256, w); sh[f"w{w}"] = dict(solid_cm3=vo/1e3, closed_shell_g=vs*1.27e-3)
out["closed_hollow_lune_shell_own_build"] = sh
json.dump(out, open("/home/user/cephalo-1/cephalo0/claws/check/c2_loads_check.json", "w"), indent=1)
print(json.dumps(out, indent=1))
