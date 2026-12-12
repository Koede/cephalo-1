"""leg_cad3 x4: stance with a CORRECTED claw centre-of-gravity, leg masses from the solids, statics at the new geometry.  usage: python3 x4_stance_mass.py"""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad3")
from x0_lib import *
G = 9.81
WC, A_C, TC = FINAL['WC'], FINAL['a_c'], FINAL['tc']
geo = dict(GEO_NEW, a_c=A_C); ly = layers(WC, TC)
def centroid(m):
    me = m.to_mesh(); V = np.asarray(me.vert_properties)[:, :3].astype(float); T = np.asarray(me.tri_verts).astype(int)
    a, b, c = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]; vv = np.einsum("ij,ij->i", a, np.cross(b, c)) / 6.0
    cen = ((a + b + c) / 4.0 * vv[:, None]).sum(0) / vv.sum(); return float(vv.sum()), cen
claw, info = claw3(geo, ly)
vc, cc = centroid(claw)                                    # world frame, lune 0: x,y >= 0, top plane z = 0; centroid z = height above the claw top plane (negative = below)
RHO_PETG, RHO_AL, RHO_ST = 1.27e-3, 2.70e-3, 7.85e-3
env = Env3(DP_NEW, geo, ly, tens=dict(s1=(3.0, 3.0), s2=(2.5, 2.5)))
k1, sol1 = env.sol(1.0); k0 = kin(0.0, geo, DP_NEW)
V = {n: vol(m) for n, (m, g) in sol1.items()}
m_claw = vc * RHO_PETG
chain_g = (N1 + N2) * P_CH * 0.133937      # ANSI 25 chain 133.9 g/m [web, earlier note]
spr_g = (V["sprocket_W"] + V["sprocket_S"] + V["spool_E"]) * RHO_AL
parts_g = dict(claw_shell_block_g=m_claw, link1_g=V["link1"] * RHO_PETG, link2_g=V["link2"] * RHO_PETG, chain_g=chain_g, sprockets_alu_g=spr_g, pin_stud_dowels_steel_g=(V["wrist_pin"] + V["elbow_stud"] + V["dowels"]) * RHO_ST,
               lug_S_g=V["lug_S"] * RHO_AL, tensioner_pads_posts_g=(V["tens1"] + V["tens2"]) * RHO_PETG, springs_g=0.4)
res = dict(tags="[CAD] volumes, [assumed] densities PETG 1.27, aluminium 2.70, steel 7.85 g/cm3; chain 133.9 g/m [web via earlier note]", claw_volume_mm3=vc, claw_centroid_world_mm=cc.tolist(), parts_g=parts_g)
leg_g = sum(v for k_, v in parts_g.items() if k_ != "claw_shell_block_g")
res["leg_parts_without_claw_and_servos_g"] = leg_g; res["chain_drive_system_per_leg_g"] = chain_g + spr_g + parts_g["pin_stud_dowels_steel_g"] + parts_g["lug_S_g"] + parts_g["tensioner_pads_posts_g"] + parts_g["springs_g"]
res["earlier_chain_drive_per_leg_g"] = 74.25
# ---- stance with the corrected claw CG.  Frame: dome base plane z = 0, +z up.  claw top plane height at stance = A_s_z - zp; claw CG height = that + centroid z (below the top plane)
Aq = k1["A_s"]; Eq = k1["E_s"]; zp = geo["z_pin"]
H = (R + zp) - Aq[1]                                       # dome base plane height above the floor [calc, as leg_cad]
z_claw_cg = (Aq[1] - zp) + cc[2]                           # claw CG height relative to the dome base plane
m_dome_leg = 0.055                                         # S2 servo at E [repo]
Mtot = 4.0                                                 # kg planned [earlier mass study; 12-servo caveat]
m_clawk = m_claw / 1000.0
m_l1 = (parts_g["link1_g"] + 0.5 * (chain_g * N1 / (N1 + N2)) + parts_g["tensioner_pads_posts_g"] / 2) / 1000.0
m_l2 = (parts_g["link2_g"] + 0.5 * (chain_g * N2 / (N1 + N2)) + parts_g["tensioner_pads_posts_g"] / 2 + spr_g / 3.0) / 1000.0
m_leg = m_clawk + m_l1 + m_l2 + m_dome_leg
z_cg = ((Mtot - 4 * m_leg) * 45.0 + 4 * (m_clawk * z_claw_cg + m_l1 * 0.5 * (k1["P0"][1] + Eq[1]) + m_l2 * 0.5 * (Eq[1] + Aq[1]) + m_dome_leg * Eq[1])) / Mtot
hcg = H + z_cg; rho = float(Aq[0] - geo["a_c"])
tip = math.degrees(math.atan2(rho / math.sqrt(2), hcg))
res["stance"] = dict(foot_radius_mm=rho, dome_base_height_mm=H, cg_height_mm=hcg, tip_angle_deg=tip, leg_mass_g=m_leg * 1000, claw_mass_g=m_claw, claw_cg_above_pole_mm=float(cc[2] + R), overall_width_mm=2 * (rho + R),
                     note="CG of the rest of the robot assumed at +45 mm above the dome base plane (as before, [assumed]); legs from the solids; tip angle = atan(foot radius / sqrt 2 / CG height) for the square footprint, diagonal-edge tipping")
# the same formula with the earlier CG sign error, for the comparison
z_claw_cg_bad = Aq[1] + zp - 51.0
z_cg_bad = ((Mtot - 4 * 0.295) * 45.0 + 4 * (0.200 * z_claw_cg_bad + 0.04 * 0.5 * (Eq[1] + Aq[1]) + 0.055 * Eq[1])) / Mtot
res["stance_with_old_formula_for_comparison"] = dict(tip_deg=math.degrees(math.atan2(rho / math.sqrt(2), H + z_cg_bad)), note="the earlier formula, claw CG 23 mm too low (sign error)")
# ---- statics at 4 kg, mu 0.4: shoulder, elbow, wrist; 4-leg and 3-leg
P0 = k1["P0"]
def mom(j, Fu, Fz, pt): r = pt - j; return (r[0] * Fz - r[1] * Fu) / 1000.0
tq = {}
for legs in (4, 3):
    Fv = Mtot * G / legs; Fh = 0.4 * Fv
    sh = max(abs(mom(P0, h, Fv, Aq)) for h in (Fh, -Fh)); el = max(abs(mom(Eq, h, Fv, Aq)) for h in (Fh, -Fh))
    foot_arm = abs(zp - (-R))                              # vertical distance claw pole to pin
    wr = Fv * geo["a_c"] / 1000.0 + Fh * foot_arm / 1000.0 + m_clawk * G * (0.001 * abs(cc[0] - 0.0)) * 0.0
    tq[f"{legs}legs"] = dict(F_foot_N=Fv, shoulder_Nm=sh, elbow_Nm=el, wrist_Nm=wr, shoulder_over_cont_STS3215=sh / (2.94 / 3), elbow_over_cont_STS3215=el / (2.94 / 3), shoulder_over_cont_STS3250=sh / (4.9 / 3), shoulder_over_rated_STS3215_10kgcm=sh / 0.98, shoulder_over_rated_STS3250_16kgcm=sh / 1.57)
res["statics_4kg_mu0p4"] = tq
def standup_peak(M_, mu_):
    best = 0.0; F = M_ * G / 4
    for t in np.linspace(0, 1, 401):
        r = kin(t, geo, DP_NEW)["A"] - P0
        for sg in (1, -1): best = max(best, abs(r[0] * F - r[1] * sg * mu_ * F) / 1000)
    return best
res["standup_peak_shoulder_Nm_4kg_mu0p5"] = standup_peak(4.0, 0.5)
res["travels"] = {k_: v for k_, v in stance_block(geo, DP_NEW).items() if k_ in ("shoulder_travel_deg", "elbow_travel_deg", "link2_abs_travel_deg", "monotonic", "reach_min_max_mm")}
save3("x4_stance_mass", res)
print(json.dumps({k_: res[k_] for k_ in ("claw_volume_mm3", "claw_centroid_world_mm", "parts_g", "chain_drive_system_per_leg_g", "stance", "stance_with_old_formula_for_comparison", "statics_4kg_mu0p4", "standup_peak_shoulder_Nm_4kg_mu0p5", "travels")}, indent=0, default=str)[:3500])
