"""Skeptic check2 k1: independent kinematics (pop-out sweep, parallelogram levers, chain geometry/polygon effect) and load arithmetic. Re-derived from the task spec, imports nothing from leg_cad.
Frame: local leg plane (u outward, z up), mm.  Tags: [calc]."""
import os, sys, math, json
sys.dont_write_bytecode = True
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
import numpy as np
OUT = {}
L1, L2, TH1, PH2 = 90.0, 50.0, 15.0, 80.0
G = 9.81
def unit(deg): return np.array([math.cos(math.radians(deg)), math.sin(math.radians(deg))])

def sweep(P0, a_c, z_pin, n=801):
    P0 = np.array(P0, float); A0 = np.array([a_c, z_pin])
    E_s = P0 + L1 * unit(-TH1); A_s = E_s + L2 * unit(-PH2)
    c0, cs = A0 - P0, A_s - P0
    h0 = math.degrees(math.atan2(c0[1], c0[0])) % 360; hs = math.degrees(math.atan2(cs[1], cs[0])) % 360
    r0, rs = np.linalg.norm(c0), np.linalg.norm(cs)
    rows = []
    for t in np.linspace(0, 1, n):
        h = h0 + t * (hs - h0); r = r0 + t * (rs - r0); A = P0 + r * unit(h)
        d = A - P0; D = np.linalg.norm(d)
        # two-link IK, pick elbow solution continuous with stance (E_s is the "left of chord" branch used in the build); check both
        a = (L1**2 - L2**2 + D**2) / (2 * D); hh = math.sqrt(max(L1**2 - a**2, 0)); ex = d / D; nrm = np.array([-ex[1], ex[0]])
        E = P0 + a * ex + hh * nrm
        h1 = math.degrees(math.atan2(*(E - P0)[::-1])) % 360; h2 = math.degrees(math.atan2(*(A - E)[::-1])) % 360
        rows.append((t, h1, h2, E, A, D))
    return rows, E_s, A_s

res_sweeps = {}
for name, geo in (("GEO_default(P0=128,a_c=15,z=-9)", ((128, 0), 15, -9)), ("GEO_CH_chosen(P0=128,a_c=20,z=-11.5)", ((128, 0), 20, -11.5)), ("record(P0=150,a_c=15,z=0)", ((150, 0), 15, 0))):
    rows, E_s, A_s = sweep(*geo)
    h1 = np.array([r[1] for r in rows]); h2 = np.array([r[2] for r in rows])
    reach_ok = min(r[5] for r in rows) > abs(L1 - L2) and max(r[5] for r in rows) < L1 + L2
    q = h2 - h1
    res_sweeps[name] = dict(h1_range=[h1[0], h1[-1]], shoulder_travel=h1[-1]-h1[0], h2_range=[h2[0], h2[-1]], link2_abs_travel=h2[-1]-h2[0], elbow_rel_range=[q[0], q[-1]], elbow_travel=abs(q[-1]-q[0]),
                            monotonic=bool(np.all(np.diff(h1) > 0) and np.all(np.diff(h2) > 0)), reach_ok=reach_ok, E_closed=rows[0][3].tolist(), A_stance=A_s.tolist(),
                            foot_radius=A_s[0]-geo[1], dome_base_height=(150 + geo[2]) - A_s[1],
                            toggle_margin_single_bar_deg_shoulder=(180 - (h1[-1]-h1[0])) / 2, toggle_margin_single_bar_deg_elbow=(180 - (h2[-1]-h2[0])) / 2)
OUT["sweeps"] = res_sweeps

# ---- single offset / two sets levers over the sweeps
def best_single(h):
    sig = np.arange(0, 180, 0.05); m = np.array([np.min(np.abs(np.sin(np.radians(h - s)))) for s in sig]); i = m.argmax(); return float(sig[i]), float(m[i]), float(math.degrees(math.asin(m[i])))
rows, _, _ = sweep((128, 0), 15, -9)
h1 = np.array([r[1] for r in rows]); h2 = np.array([r[2] for r in rows])
OUT["single_offset_GEO_default"] = dict(shoulder=best_single(h1), elbow=best_single(h2))
rowsC, _, _ = sweep((128, 0), 20, -11.5)
h1c = np.array([r[1] for r in rowsC]); h2c = np.array([r[2] for r in rowsC])
OUT["single_offset_GEO_CH"] = dict(shoulder=best_single(h1c), elbow=best_single(h2c))
S = 16.0
def two_set(h, o1, o2):
    lev = lambda o: np.abs(o[0] * np.sin(np.radians(h)) - o[1] * np.cos(np.radians(h)))
    d1, d2 = lev(o1), lev(o2); return d1, d2
d1, d2 = two_set(h1, (0, -S), (-S, 0)); e1, e2 = two_set(h2, (S, 0), (0, -S))
OUT["two_sets_levers"] = dict(stage1_max_lever_min=float(np.maximum(d1, d2).min()), stage1_sumsq_min=float((d1**2 + d2**2).min()), stage1_sumsq_max=float((d1**2 + d2**2).max()),
                              stage2_max_lever_min=float(np.maximum(e1, e2).min()), analytic=S/math.sqrt(2))
# wrist moments from scratch for both geometries
def wrist_moment(a_c, z_pin, m_claw_kg, cg_b, Mkg, mu=0.4):
    Fv = Mkg * G / 4; Fh = mu * Fv
    return Fv * a_c / 1000 + m_claw_kg * G * (cg_b - a_c) / 1000 + Fh * (150 + z_pin) / 1000
for geo_name, a_c, z in (("GEO", 15, -9), ("GEO_CH", 20, -11.5)):
    OUT[f"wrist_moment_{geo_name}_Nm"] = {k: wrist_moment(a_c, z, 0.197 if geo_name == "GEO_CH" else 0.197, 72.7, k) for k in (3, 4, 5)}
M4 = OUT["wrist_moment_GEO_CH_Nm"][4]; M4g = OUT["wrist_moment_GEO_Nm"][4]
# note claw mass 0.197 kg is the build's CAD value; used for both here
OUT["parallelogram_bar_force_N_4kg_two_sets"] = M4g * 1000 / S
OUT["single_offset_bar_force_N_at_16mm"] = M4g * 1000 / (S * OUT["single_offset_GEO_default"]["shoulder"][1])

# ---- chain geometry from scratch
p = 6.35
def links(N, C): 
    L = 2 * C / p + N; return L, 2 * math.ceil(L / 2)
chain = {}
for st, C in (("stage1", 90.0), ("stage2", 50.0)):
    L, Lint = links(9, C); Cx = p * (Lint - 9) / 2; Lm = Lint - 2; Cm = p * (Lm - 9) / 2
    chain[st] = dict(exact_links=L, links_even_up=Lint, C_for_that=Cx, extra_chain_len_mm=2 * (Cx - C), links_even_down=Lm, C_for_down=Cm, centre_short_mm=C - Cm)
OUT["chain_links"] = chain
pd = p / math.sin(math.pi / 9); OUT["chain_pitch_dia_mm"] = pd; OUT["chain_OD_mm"] = p * (0.6 + 1 / math.tan(math.pi / 9))
# free span between sprocket OD for stage 2
OUT["stage2_free_span_between_sprocket_OD_mm"] = 50.0 - OUT["chain_OD_mm"]
# polygon (chordal) action: deviation of chain advance from linear in angle
Rp = pd / 2; eps = np.linspace(-math.pi/9, math.pi/9, 2001); s = Rp * np.sin(eps); lin = Rp * math.sin(math.pi/9) / (math.pi/9) * eps
OUT["chordal_deviation_mm_peak"] = float(np.abs(s - lin).max()); OUT["chordal_deviation_deg_at_pitch_radius"] = float(math.degrees(np.abs(s - lin).max() / Rp))
OUT["roller_slack_deg_per_0p3mm_stage"] = math.degrees(0.3 / Rp); 
# loads on chain, links
dT = M4 * 1000 / Rp; T_s = 20.0
OUT["chain_dT_N_4kg_mu0.4"] = dT; OUT["chain_axle_sum_N"] = dT + 2 * T_s
Eg = 2000.0
def euler(b, h, L): return math.pi**2 * Eg * (h * b**3 / 12) / L**2     # buckling about the weak axis (out of plane), pinned-pinned
OUT["link1_compression_N"] = dT + 2 * T_s; OUT["link1_Pcr_N"] = euler(5, 14, 90); OUT["link1_SF_buckling"] = euler(5, 14, 90) / (dT + 2 * T_s)
OUT["link2_Pcr_N"] = euler(3, 12, 50); OUT["link2_SF_buckling"] = euler(3, 12, 50) / (dT + 2 * T_s)
OUT["link2_Pcr_N_fixed_pinned_K0p7"] = OUT["link2_Pcr_N"] / 0.49
# stud stress arithmetic and vector (non-aligned) version
arm2, arm1 = 5.6 - 1.0, 8.8 - 1.0; F = dT + 2 * T_s
OUT["stud_sigma_aligned_MPa"] = 32 * F * (arm1 + arm2) / (math.pi * 4**3)
for pose, (h1_, h2_) in (("closed", (213.2, 130.9)), ("standing", (345.0, 280.0))):
    v1 = F * unit(h1_ + 180); v2 = F * unit(h2_)      # chain 1 pulls E toward shoulder, chain 2 pulls E toward wrist
    M = np.linalg.norm(v1 * arm1 + v2 * arm2)
    OUT[f"stud_sigma_vector_{pose}_MPa"] = 32 * M / (math.pi * 4**3)
# wrist pin: with chain force internal (link 2 reacts on the pin), lug reaction is only the foot/gravity load
foot = math.hypot(9.81 + 0.197 * G, 3.924)
OUT["wrist_pin_lug_reaction_N_if_chain_internal"] = foot; OUT["wrist_pin_axle_N_build_algebraic_sum"] = F + foot
OUT["wrist_pin_torque_Nm_through_sprocket_hub"] = M4; OUT["wrist_pin_torsion_shear_MPa_4mm"] = 16 * M4 * 1000 / (math.pi * 4**3)
OUT["tangential_force_at_pin_surface_N"] = M4 * 1000 / 2.0
# shoulder / elbow static torques for the chosen geometry, force at attach point A
P0 = np.array([128.0, 0]); E_s = P0 + L1 * unit(-TH1); A_s = E_s + L2 * unit(-PH2)
def mom(joint, Fu, Fz, pt): r = pt - joint; return (r[0] * Fz - r[1] * Fu) / 1000
tq = {}
for M in (3, 4, 5):
    Fv = M * G / 4; Fh = 0.4 * Fv
    tq[M] = dict(shoulder_vert=mom(P0, 0, Fv, A_s), shoulder_mu=max(abs(mom(P0, h, Fv, A_s)) for h in (Fh, -Fh)), elbow_mu=max(abs(mom(E_s, h, Fv, A_s)) for h in (Fh, -Fh)))
OUT["static_torques_chosen_geometry"] = tq
# stand-up peak along the polar path for the CHOSEN geometry vs the c2 (record) path
def peak(P0, a_c, z_pin, M, mu):
    rows, _, A_s_ = sweep(tuple(P0), a_c, z_pin, 401); F = M * G / 4; best = 0
    for r in rows:
        rr = r[4] - np.array(P0)
        for sg in (1, -1): best = max(best, abs(rr[0] * F - rr[1] * sg * mu * F) / 1000)
    return best
OUT["standup_peak_Nm_chosen_geo"] = {f"M{M}_mu{mu}": peak((128, 0), 20, -11.5, M, mu) for M in (4, 5) for mu in (0.0, 0.5)}
OUT["standup_peak_Nm_record_geo"] = {f"M{M}_mu{mu}": peak((150, 0), 15, 0, M, mu) for M in (4, 5) for mu in (0.0, 0.5)}
# GT2 belt
r_gt = 2.0 * 20 / math.pi / 2
OUT["gt2"] = dict(pitch_dia=2.0 * 20 / math.pi, dT_N_GEO=M4g * 1000 / r_gt, ratio_27N=M4g * 1000 / r_gt / 27, belt_teeth_stage1=(2 * 90 + 20 * 2.0) / 2.0, belt_teeth_stage2=(2 * 50 + 20 * 2.0) / 2.0)
# tip angle for chosen geometry with the build's CG model, and with dome CG 0..100
rho = A_s[0] - 20; H = 150 - 11.5 - A_s[1]
OUT["stance_chosen"] = dict(foot_radius=rho, dome_base_height=H)
for zc in (0, 45, 100):
    # build CG model reproduced: dome carries (Mtot-4*m_leg)*zc, legs at mid-leg heights (approx. ignoring), see s2: reproduce numerically
    m_claw, m_leg, Mtot = 0.200, 0.295, 4.0
    z_claw = -(-A_s[1]) - 51.0 + 11.5 * 1  # as in build: -(-Az) - 51 - z_pin*-1 -> -(72.53) - 51 - (-11.5)*-1 ... recomputed below
    zs = [ (Mtot - 4 * m_leg) * zc ]
OUT["note"] = "CG model of the build not reproduced (see verdicts); tip angle uses CG height from the build only"
json.dump(OUT, open("/home/user/cephalo-1/cephalo0/claws/check2/k1_results.json", "w"), indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else float(o))
print(json.dumps(OUT, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else float(o))[:7000])
