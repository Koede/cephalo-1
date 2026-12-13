"""check3 k1: independent re-derivation of chain arithmetic, stance, tip angle (with and without the inherited claw-CG sign), wrist stresses, links, spring, battery, mass.  Own code; reads only repo JSON."""
import sys, os, math, json
sys.dont_write_bytecode = True; os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
import numpy as np
out = {}
p, z = 6.35, 9
RP = p / (2 * math.sin(math.pi / z))
c0 = lambda N, zz=z: p * (N - zz) / 2
# exact polygon-free check: chain length = 2C + z p  ->  N = 2C/p + z
out["chain"] = dict(RP=RP, C38=c0(38), C26=c0(26), C24=c0(24), exact_links_at_90=2 * 90 / p + z, exact_links_at_50=2 * 50 / p + z,
                    excess_len_38_at_90=2 * (c0(38) - 90), excess_len_26_at_50=2 * (c0(26) - 50), short_24_at_50=50 - c0(24),
                    centre_at_L1_92=2 * (c0(38) - 92.0), centre_at_L2_53_9=2 * (c0(26) - 53.9))
# is there a 'nicer' count? list even N with C within +-3 mm of old lengths
out["chain"]["near_old"] = dict(stage1=[(N, c0(N)) for N in range(30, 46) if abs(c0(N) - 90) < 4], stage2=[(N, c0(N)) for N in range(20, 32) if abs(c0(N) - 50) < 5])
# ---- own kin / stance
def stance(L1, L2, th1=15.0, ph2=80.0, P0=(128.0, 0.0), a_c=20.0, z_pin=-11.5):
    P0 = np.array(P0); E = P0 + L1 * np.array([math.cos(math.radians(th1)), -math.sin(math.radians(th1))])
    A = E + L2 * np.array([math.cos(math.radians(ph2)), -math.sin(math.radians(ph2))])
    rho = A[0] - a_c; H = 150.0 + z_pin - A[1]
    return P0, E, A, rho, H
def cg_tip(P0, E, A, rho, H, z_pin=-11.5, fix=False):
    # claw CG = 51 below claw top plane (earlier assumption); claw top plane z = A_z - z_pin (wrist pin sits 11.5 below the claw top)
    claw_cg = (A[1] - z_pin) - 51.0 if fix else A[1] - 51.0 - z_pin * -1   # earlier code expression: A_s_z - 51 - z_pin*-1
    z_cg = ((4.0 - 4 * 0.295) * 45.0 + 4 * (0.200 * claw_cg + 0.04 * (E[1] + A[1]) / 2 + 0.055 * E[1])) / 4.0
    hcg = H + z_cg
    return math.degrees(math.atan2(rho / math.sqrt(2), hcg)), hcg, claw_cg
res = {}
for lab, L1, L2 in (("old", 90.0, 50.0), ("new", 92.0, 53.9)):
    P0, E, A, rho, H = stance(L1, L2)
    t_old, h_old, cgc_old = cg_tip(P0, E, A, rho, H, fix=False); t_fix, h_fix, cgc_fix = cg_tip(P0, E, A, rho, H, fix=True)
    res[lab] = dict(foot_radius=rho, dome_base=H, tip_as_built=t_old, hcg_as_built=h_old, claw_cg_z_as_built=cgc_old, tip_claw_cg_fixed=t_fix, hcg_fixed=h_fix, claw_cg_z_fixed=cgc_fix, A=A.tolist(), E=E.tolist())
out["stance"] = res
# CG height sanity from first principles: claw top plane at stance
P0, E, A, rho, H = stance(92.0, 53.9)
out["claw_top_plane_z_stance"] = A[1] + 11.5
# ---- shoulder torque new geometry (own): foot load Fv = M g /4, horizontal friction 0.4 Fv either sign; moment about P0
G = 9.81
def mom(j, Fu, Fz, pt): r = pt - j; return (r[0] * Fz - r[1] * Fu) / 1000.0
Fv = 4 * G / 4; Fh = 0.4 * Fv
sh = max(abs(mom(P0, h, Fv, A)) for h in (Fh, -Fh)); el = max(abs(mom(E, h, Fv, A)) for h in (Fh, -Fh))
# wrist moment (about A): claw load line offset a_c from the wrist pin?  earlier note: M_off = Fv*a_c, M_f = Fh*foot_arm; recompute with our foot arm = 51..? use claw tip 150 below claw top: tip z = A_z - z_pin - 150 -> arm = A_z - (tip z)
tip_z = (A[1] + 11.5) - 150.0; foot_arm = A[1] - tip_z
Mw = [abs(Fv * 20.0 + s_ * Fh * foot_arm) / 1000 for s_ in (1, -1)]
out["torque"] = dict(shoulder_Nm=sh, elbow_Nm=el, ratio_to_098=sh / 0.98, wrist_moments_Nm_offset_plus_friction=Mw, foot_arm_mm=foot_arm, wrist_Ft_N=[m * 1000 / RP for m in Mw])
# ---- wrist joint
M = 0.8416; Ft = M * 1000 / RP; RB = 5.2
out["wrist"] = dict(Ft=Ft, per_screw_equal=M * 1000 / (3 * RB), two=M * 1000 / (2 * RB), tau_equal=M * 1000 / (3 * RB) / 2.07, tau_two=M * 1000 / (2 * RB) / 2.07,
                    tau_core_d1p6=M * 1000 / (3 * RB) / (math.pi * 1.6 ** 2 / 4),
                    bear_equal_4=M * 1000 / (3 * RB) / (2 * 4), bear_two_4=M * 1000 / (2 * RB) / (2 * 4), bear_two_5p1=M * 1000 / (2 * RB) / (2 * 5.1),
                    bear_two_2p0_interface_only=M * 1000 / (2 * RB) / (2 * 2.0),
                    old_pin_force=M * 1000 / 2.0)
# bearing on sprocket tapped thread (if sprocket is PETG): thread engagement 2.8 mm, minor dia 1.6
out["wrist"]["sprocket_tapped_bearing_equal_2p8mm"] = M * 1000 / (3 * RB) / (2.0 * 2.8)
out["wrist"]["sprocket_tapped_bearing_two_2p8mm"] = M * 1000 / (2 * RB) / (2.0 * 2.8)
# ---- chain tooth/roller bearing on a PETG sprocket tooth (if printed): 3.3 mm roller x 2.8 mm sprocket width projected, load on 1..3 teeth
for n in (1, 2, 3): out["wrist"][f"tooth_bearing_{n}_teeth_MPa"] = (Ft + 40) / n / (3.3 * 2.8)
# ---- slotted clamp: M2 head bearing at 300 N preload
for dh, di, lab in ((3.8, 2.2, "M2 cap head 3.8 dia"), (5.0, 2.2, "M2 washer 5.0 dia")): out["wrist"][f"clamp_bearing_300N_{lab}"] = 300.0 / (math.pi / 4 * (dh ** 2 - di ** 2))
# ---- links (Euler)
E_ = 2000.0
def pcr(b, h, L, K=1.0): return math.pi ** 2 * E_ * (h * b ** 3 / 12) / (K * L) ** 2
dT = M * 1000 / RP; Fsum = dT + 40.0
out["links"] = dict(F=Fsum, link1=dict(Pcr=pcr(5, 14, 92.0), S=pcr(5, 14, 92.0) / Fsum), link2=dict(Pcr=pcr(3, 12, 53.9), S=pcr(3, 12, 53.9) / Fsum, S_L50=pcr(3, 12, 50.0) / Fsum),
                    link2_4mm=pcr(4, 12, 53.9) / Fsum,
                    link2_if_horn_clamped_K0p7=pcr(3, 12, 53.9, 0.7) / Fsum)
# if the chain tension on the loaded side is the repo peak: tight strand with mu 0.5 stand-up 1.34 Nm at the shoulder? the wrist moment scales; not repeated
# peak load check: at 5 kg / mu 0.5: wrist moment scale
out["links"]["F_at_5kg_mu0p5_estimate"] = dT * (5 / 4) * (0.5 / 0.4) ** 0.5 + 40.0
# ---- spring
def spring(d, D, k, Fnew, dn):
    C_ = D / d; Kw = (4 * C_ - 1) / (4 * C_ - 4) + 0.615 / C_
    Fret = Fnew + 2 * k * dn
    return dict(Kw=Kw, Fret=Fret, tau=Kw * 8 * Fret * D / (math.pi * d ** 3), n_a=81000 * d ** 4 / (8 * D ** 3 * k))
out["spring"] = dict(s1=spring(0.4, 3.2, 0.42, 2.79, 3.22), s2=spring(0.4, 3.2, 0.47, 3.64, 2.47))
# hard shear stress limit cyclic: Goodman-ish: music wire UTS ~2000 MPa at 0.4 mm [recall]; unpeened fatigue (0..max) ~ 0.3-0.35 UTS shear for 1e6 cycles [recall]
out["spring"]["fatigue_ref_tau_max_0to_max_MPa_recall_1e6cycles"] = (0.30 * 2000 * 0.8, 0.35 * 2000 * 0.8)
# ---- battery (law A repo linear, law B copper), own recompute
S15 = dict(st=2.94, Ist=2.7, Inl=0.24); WH = 0.8 * 79.92; Pb = 8.9934
pA = lambda t: 12 * (S15["Inl"] + (S15["Ist"] - S15["Inl"]) * t / S15["st"]); pB = lambda t: 12 / S15["Ist"] * (S15["Ist"] * t / S15["st"]) ** 2
out["battery"] = {nm: dict(all_held=WH / (Pb + 4 * f(sh) + 4 * f(el)) * 60, shoulder_locked=WH / (Pb + 4 * f(el)) * 60, both_locked_h=WH / Pb) for nm, f in (("A", pA), ("B", pB))}
# lock-servo SCS0009 idle with torque on/off not in repo: bound if it draws 0.1 A at 6 V (no-load current in repo) when powered-on-not-moving -> W
out["battery"]["lock_servos_if_each_draws_no_load_0p1A_6V_W"] = 4 * 0.1 * 6
out["battery"]["shoulder_locked_A_with_that"] = WH / (Pb + 4 * pA(el) + 2.4) * 60
# ---- mass
out["mass"] = dict(lock_four=4 * (14 + 1.4 + 5), planned_plus=3.91 + 0.0946 + 0.0816)
# ---- STS3250 torque ratios
out["servo_ratios"] = dict(r3250_4=sh / (4.9 / 3), r3250_3legs=(sh * 4 / 3) / (4.9 / 3), mass_limit_4=4 * 0.98 / sh, mass_limit_3=3 * 0.98 / sh)
json.dump(out, open("/home/user/cephalo-1/cephalo0/claws/check3/k1_results.json", "w"), indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
print(json.dumps(out, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)))
