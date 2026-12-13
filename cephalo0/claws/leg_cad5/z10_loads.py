"""leg_cad5 z10: loads, journal, sleeve, chain-length invariance and masses for round 3 (Z = 10 teeth, 40 / 28 links, a_c = 30).  [calc] arithmetic on the leg_cad3 x10 torques (claw weight included); [assumed] material allowables."""
import sys, os; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad5")
from z0_lib import *
from scipy.spatial import ConvexHull
X10 = json.load(open(f"{ROOT5}/../leg_cad3/results/x10_corrections.json")); X4 = json.load(open(f"{ROOT5}/../leg_cad3/results/x4_stance_mass.json"))
geo = dict(GEO_NEW, a_c=30.0); ly = layers(FINAL["WC"], FINAL["tc"]); out = dict(variant=dict(Z=ZT, RP=RP, R_OD=R_OD, HUB_R=HUB_R, N1=N1, N2=N2, L1=L1_NEW, L2=L2_NEW, a_c=30.0))
Mw = {lab: X10["statics_4kg_mu0p4"][lab]["with_claw_weight"]["wrist_Nm"] for lab in ("4legs", "3legs")}
# ---- 1 wrist key (bar intact, 19.5 mm)
L = KEY_Z1 - KEY_Z0; wk = {}
for lab, M in Mw.items():
    r = {}
    for Lc in (2.0, 3.0, 4.0, 6.0):
        F = M * 1000 / (L - Lc); pk = 2 * F / (Lc * KEY_H); r[f"Lc{Lc}"] = dict(face_force_N=F, peak_bearing_MPa=pk, SF_vs_19=19 / pk)
    F4 = M * 1000 / (L - 4.0); r["key_bar_root_bending_MPa"] = F4 * KEY_H / 2 / (L * KEY_W ** 2 / 6); r["key_bar_shear_MPa"] = F4 / (KEY_W * 4.0)
    wk[lab] = dict(wrist_Nm=M, **r)
out["wrist_key"] = wk
# ---- 2 wrist journal: link-2 boss + bush on the fixed pin
jt0 = ly["link2"][0] - BOSS_LEN; jt1 = ly["link2"][1]; Lj = jt1 - jt0; tW = mid(ly["stage2"]); tj = 0.5 * (jt0 + jt1); a = tW - tj; dpin = 4.0; jr = {}
for lab, M in Mw.items():
    dT = M * 1000 / RP
    for T0 in (0.0, 20.0):
        R_ = dT + 2 * T0                          # both strands pull W toward E: tight strand T + T0 plus slack strand T0 (same as the elbow calc)
        # reaction = force pair at the journal ends (eccentricity a > L/2), F1 - F2 = R, (F1 + F2) L/2 = R a
        F1 = 0.5 * (R_ + 2 * R_ * a / Lj); F2 = F1 - R_
        # pin bending: load R spread over the sprocket bore, reaction F1 at 1 mm inside the journal's +t end, F2 (opposite) at 1 mm inside the -t end
        x1 = jt1 - 1.0; x2 = jt0 + 1.0; xs = np.linspace(x2 - 0.01, tW + 4.6, 800)
        def Mpin(x):
            m = R_ * max(tW - x, 0.0)
            m -= F1 * max(x1 - x, 0.0) if x < x1 else 0.0
            m += F2 * max(x2 - x, 0.0) if x < x2 else 0.0
            return m
        Mmax = max(abs(Mpin(x)) for x in xs)
        jr[f"{lab}_T0_{int(T0)}N"] = dict(chain_net_force_N=R_, journal_length_mm=Lj, lever_mm=a, edge_reaction_N=F1, other_edge_N=F2,
            bush_ID_bearing_MPa_contact_2mm=F1 / (2.0 * dpin), bush_ID_bearing_MPa_contact_5p5mm=F1 / (5.5 * dpin), PETG_boss_bearing_MPa_OD6_contact_2mm=F1 / (2.0 * 2 * BUSH_R), PETG_boss_bearing_MPa_OD6_contact_5p5mm=F1 / (5.5 * 2 * BUSH_R),
            pin_max_bending_Nmm=Mmax, pin_bending_MPa_d4=Mmax / (math.pi * dpin ** 3 / 32),
            patch_model_edge_force_N=0.5 * (R_ + 2 * R_ * a / (Lj - 2.5)), patch_model_bush_bearing_MPa_contact_3mm=0.5 * (R_ + 2 * R_ * a / (Lj - 2.5)) / (3.0 * dpin))
out["wrist_journal"] = jr
# ---- 3 pads: pad force on the strands of the even-tooth chain
def defl(C, ds): h = C / 2; return math.sqrt((h + ds / 2) ** 2 - h ** 2)
C1, C2 = L1_NEW, L2_NEW; S_new = 0.45; pads = {}
for lab, M in Mw.items():
    dT = M * 1000 / RP; row = {}
    for st, C in (("stage1", C1), ("stage2", C2)):
        d_ = defl(C, S_new / 2)
        for T0 in (0.0, 20.0):
            T = dT + T0; F = 2 * T * d_ / math.hypot(C / 2, d_); row[f"{st}_T0_{int(T0)}N"] = dict(strand_tension_N=T, pad_deflection_mm=d_, pad_force_N=F, pad_pressure_MPa_6x4p7=F / (6.0 * 4.7))
    pads[lab] = row
out["pad_loads"] = pads
# ---- 4 chain path-length invariance (convex hull of roller centres), in-phase polygons for even Z, even N
def hullP(C, Z, rp, ph1, ph2):
    pts = []
    for kk in range(Z):
        a1 = ph1 + 2 * math.pi * kk / Z; pts.append((rp * math.cos(a1), rp * math.sin(a1))); a2 = ph2 + 2 * math.pi * kk / Z; pts.append((C + rp * math.cos(a2), rp * math.sin(a2)))
    h = ConvexHull(np.array(pts)); v = np.array(pts)[h.vertices]; return float(sum(np.linalg.norm(v[i] - v[(i + 1) % len(v)]) for i in range(len(v))))
poly = {}
for nm, N in (("stage1", N1), ("stage2", N2)):
    C0 = P_CH * (N - ZT) / 2; vals = [hullP(C0, ZT, RP, th, th) for th in np.linspace(0, 2 * math.pi / ZT, 241)]
    poly[nm] = dict(links=N, C0_mm=C0, hull_perimeter_min=min(vals), hull_perimeter_max=max(vals), peak_to_peak_mm=max(vals) - min(vals), chain_length_mm=N * P_CH, slack_at_C0_mm=N * P_CH - max(vals))
out["chain_path_variation"] = poly
# ---- 5 elbow sleeve, two-load vector model
el = {}
k1 = kin(1.0, geo, DP_NEW); E, P0, A = k1["E"], k1["P0"], k1["A"]; u1 = (P0 - E) / np.linalg.norm(P0 - E); u2 = (A - E) / np.linalg.norm(A - E)
horn_face = ly["horn"][1]; plate_mid = ly["stage1"][1] + 0.5 * (CAGE_T5[0] + CAGE_T5[1]); Ls = plate_mid - horn_face
a2 = mid(ly["stage2"]) - horn_face; a1 = mid(ly["stage1"]) - horn_face
Ssec = math.pi * ((2 * SLEEVE_R) ** 4 - SLEEVE_ID ** 4) / (32 * 2 * SLEEVE_R)
for lab, M in Mw.items():
    Fc = M * 1000 / RP + 40.0
    Fv2 = Fc * u2; Fv1 = Fc * u1
    R_plate = (Fv2 * a2 + Fv1 * a1) / Ls; R_root = (Fv2 * (Ls - a2) + Fv1 * (Ls - a1)) / Ls
    xs = np.linspace(0, Ls, 400); Ms = []
    for x in xs:
        m = R_root * x - (Fv2 * (x - a2) if x > a2 else 0.0) - (Fv1 * (x - a1) if x > a1 else 0.0); Ms.append(float(np.linalg.norm(m)))
    Mmax = max(Ms); Fres = float(np.linalg.norm(Fv1 + Fv2))
    el[lab] = dict(chain_force_each_N=Fc, resultant_on_spool_N=Fres, sleeve_span_mm=Ls, sleeve_bending_MPa=Mmax / Ssec, sleeve_section_modulus_mm3=Ssec, plate_reaction_N=float(np.linalg.norm(R_plate)), plate_bush_bearing_MPa_d8_3p4mm=float(np.linalg.norm(R_plate)) / (8.0 * 3.4),
                   horn_root_reaction_N=float(np.linalg.norm(R_root)), cantilever_bound_root_moment_Nm=float(np.linalg.norm(Fv2 * a2 + Fv1 * a1)) / 1000.0, spool_bore_bearing_MPa_8x17p5=Fres / (8.0 * (ly["stage1"][1] - ly["stage2"][0])),
                   angle_between_chains_deg_stance=math.degrees(math.acos(float(np.clip(u1 @ u2, -1, 1)))),
                   cantilever_case_sleeve_bending_MPa=float(np.linalg.norm(Fv2 * a2 + Fv1 * a1)) / Ssec)
    for tt, nm in ((0.5, 'mid'), (0.0, 'closed')):
        kk = kin(tt, geo, DP_NEW); v1 = (kk['P0'] - kk['E']) / np.linalg.norm(kk['P0'] - kk['E']); v2 = (kk['A'] - kk['E']) / np.linalg.norm(kk['A'] - kk['E'])
        el[lab][f'{nm}_angle_deg'] = math.degrees(math.acos(float(np.clip(v1 @ v2, -1, 1)))); el[lab][f'{nm}_resultant_N'] = float(np.linalg.norm(Fc * (v1 + v2)))
        el[lab][f'{nm}_cantilever_root_moment_Nm'] = float(np.linalg.norm(Fc * v2 * a2 + Fc * v1 * a1)) / 1000.0
out["elbow_sleeve"] = el
# ---- 6 masses from the solids
k = kin(1.0, geo, DP_NEW); sol = build5(k, DP_NEW, geo, ly, dict(s1=(defl(C1, S_new / 2),) * 2, s2=(defl(C2, S_new / 2),) * 2), 0.0, dict(which=("shoulder", "elbow")))
V = {n: vol(m) for n, (m, g) in sol.items()}; g = lambda n, rho: V[n] * rho / 1000.0
mass = dict(sprocket_W_alu=g("sprocket_W", 2.70), spool_E_alu=g("spool_E", 2.70), sprocket_S_alu=g("sprocket_S", 2.70), lug_alu=g("lug_S", 2.70), wrist_pin_steel=g("wrist_pin", 7.85), wrist_bush_bronze=g("wrist_bush", 8.8),
            elbow_sleeve_alu=g("elbow_sleeve", 2.70), elbow_sleeve_if_steel_extra=g("elbow_sleeve", 7.85) - g("elbow_sleeve", 2.70), cage_posts_steel=g("cage_post_205", 7.85) + g("cage_post_245", 7.85), cage_plate_alu=g("cage_plate", 2.70), pads_posts_petg_est=1.6, adjust_screws_inserts_est=1.5,
            link2_whole_petg=g("link2", 1.27), lock_bracket_elbow_petg=g("lock_bracket_elbow", 1.27), lock_rib_shoulder_petg=g("lock_rib_shoulder", 1.27))
per_link = X4["parts_g"]["chain_g"] / 64.0; mass["chain_g"] = per_link * (N1 + N2)
keys = ("chain_g", "sprocket_W_alu", "spool_E_alu", "sprocket_S_alu", "lug_alu", "wrist_pin_steel", "wrist_bush_bronze", "elbow_sleeve_alu", "cage_posts_steel", "cage_plate_alu", "pads_posts_petg_est", "adjust_screws_inserts_est")
mass["chain_drive_per_leg_g"] = sum(mass[x] for x in keys); mass["round2b_chain_drive_per_leg_g"] = 94.44; mass["extra_for_lock_brackets_g"] = mass["lock_bracket_elbow_petg"] + mass["lock_rib_shoulder_petg"]
out["mass_g"] = mass
save5("z10_loads", out); print(json.dumps({k_: v for k_, v in out.items()}, indent=0, default=float)[:7000])
