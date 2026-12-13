"""leg_cad2 v4 (P4): shoulder servo options.  (i) STS3250, (ii) STS3215 with a mass / duty limit, (iii) mechanical stance hold (cam-driven lock bolt, repo precedent SCS0009 + cam).  [calc] + [CAD]."""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad2")
from v0_lib import *

G = 9.81
res = {"tags": "[repo] cephalo0/arms/actuators.json (mass, stall, current, backlash); [web] STS3250 body 45.22 x 24.72 x 35 mm, 74.5 g (openelab.io Feetech STS3250-C001 listing; one vendor, not a datasheet); [calc]; [CAD]; [assumed] where marked"}
S15 = dict(name="STS3215", mass_g=55.0, stall=2.94, I_st=2.7, I_nl=0.24)
S50 = dict(name="STS3250", mass_g=74.5, stall=4.9, I_st=4.2, I_nl=0.30)
for s in (S15, S50): s["cont"] = s["stall"] / 3.0
res["servo_data"] = dict(STS3215=S15, STS3250=S50, repo_note="continuous = stall / 3 is a repo convention, not a datasheet value", dimensions_STS3250="NOT in cephalo0/arms/actuators.json (mass 74.5 g, torque, current only). [web] one vendor lists 45.22 x 24.72 x 35 mm = the STS3215 box (45.2 x 24.7 x 35 [repo]); not a datasheet")
# ---------------------------------------------------------------- torques on the NEW geometry
def unit(d): return np.array([math.cos(math.radians(d)), math.sin(math.radians(d))])
k1 = kin(1.0, GEO_NEW, DP_NEW); P0, E_s, A_s = k1["P0"], k1["E_s"], k1["A_s"]
def mom(j, Fu, Fz, pt): r = pt - j; return (r[0] * Fz - r[1] * Fu) / 1000.0
tq = {}
for M in (3, 4, 5):
    for legs in (4, 3):
        Fv = M * G / legs; Fh = 0.4 * Fv
        tq[f"{M}kg_{legs}legs"] = dict(F_foot_N=Fv, shoulder_vertical_Nm=mom(P0, 0, Fv, A_s), shoulder_mu0p4_Nm=max(abs(mom(P0, h, Fv, A_s)) for h in (Fh, -Fh)), elbow_mu0p4_Nm=max(abs(mom(E_s, h, Fv, A_s)) for h in (Fh, -Fh)))
res["static_torques_new_geometry"] = tq
def standup_peak(M, mu):
    ts = np.linspace(0, 1, 401); best = 0.0; F = M * G / 4
    for t in ts:
        r = kin(t, GEO_NEW, DP_NEW)["A"] - P0
        for sg in (1, -1): best = max(best, abs(r[0] * F - r[1] * sg * mu * F) / 1000)
    return best
res["standup_peak_shoulder_Nm"] = {f"{M}kg_mu{mu}": standup_peak(M, mu) for M in (4, 5) for mu in (0.0, 0.5)}
tau4 = tq["4kg_4legs"]["shoulder_mu0p4_Nm"]; tau4_3 = tq["4kg_3legs"]["shoulder_mu0p4_Nm"]; tau_e = tq["4kg_4legs"]["elbow_mu0p4_Nm"]; tau_e3 = tq["4kg_3legs"]["elbow_mu0p4_Nm"]
# ---------------------------------------------------------------- (ii) STS3215 and limits
Mmax = 4.0 * S15["cont"] / tau4
res["opt_ii_limit_mass"] = dict(shoulder_torque_4kg_Nm=tau4, ratio_to_continuous=tau4 / S15["cont"], mass_for_continuous_4legs_kg=Mmax, mass_for_continuous_3legs_kg=Mmax * 3.0 / 4.0 * 1.0 * (tau4_3 / tau4) ** -1 * (3.0 / 4.0) ** 0 if False else 4.0 * S15["cont"] / tau4_3 * 1.0,
                                stance_over_stall=tau4 / S15["stall"], standup_peak_over_stall_mu0p5_4kg=res["standup_peak_shoulder_Nm"]["4kg_mu0.5"] / S15["stall"],
                                planned_mass_kg="3.91 planned [earlier mass study, calc], +0.077 chain net, + tensioners and wrist screws (v6): about 4.0 kg",
                                note="the stance sits at 1.25 x the repo continuous figure; a hold duty limit has no number to hang on: the repo has no thermal data for a held STS3215 (stall/3 is a convention); the bench measurement of one servo holding the lever load decides it. A mass limit of about 3.2 kg is below the planned mass, so (ii) means 'run it hot and measure'")
# ---------------------------------------------------------------- (i) STS3250: pocket and rim
def servo_out_of_sphere(u, dims, r=147.5, ly=LY_CH):
    return vol(servo_box2((u, 0.0), (-1.0, 0.0), *ly["body"], dims) - sphere(r, 96))
def max_u(dims):
    lo, hi = 100.0, 150.0
    for _ in range(30):
        mid = 0.5 * (lo + hi)
        if servo_out_of_sphere(mid, dims) < 0.05: lo = mid
        else: hi = mid
    return lo
d15 = (SERVO["L"], SERVO["W"], SERVO["horn_off"]); d50 = (45.22, 24.72, SERVO["horn_off"]); d50p = (45.22 + 2.0, 24.72 + 2.0, SERVO["horn_off"] + 1.0)
res["opt_i_sts3250_fit"] = dict(max_shoulder_pin_u_mm=dict(STS3215_box=max_u(d15), STS3250_web_box=max_u(d50), hypothetical_plus2mm_box_assumed=max_u(d50p)), pin_u_used_mm=GEO_NEW["P0"][0], rim_r_mm=147.5,
                                note="max u so the body (t -42.5 .. -7.5, horn 11 mm from the end) stays inside r = 147.5 [CAD bisection]; the 35 mm side is assumed along t as in the earlier CAD (repo gives only the box)")
for lab, dims in (("web_box", d50), ("plus2mm_assumed", d50p)):
    u_ok = min(GEO_NEW["P0"][0], max_u(dims)); geo = dict(GEO_NEW, P0=(u_ok, 0.0))
    st = stance_block(geo, DP_NEW, lab)
    env = Env(DP_NEW, geo, tb=PLATE_H, s1dims=dims); r = collide(env, 0.0)
    res["opt_i_sts3250_fit"][lab] = dict(pin_u_mm=u_ok, foot_radius_mm=st["foot_radius_mm"], dome_base_height_mm=st["dome_base_height_mm"], tip_angle_4kg_deg=st["tip_angle_4kg_deg"], shoulder_travel_deg=st["shoulder_travel_deg"], elbow_travel_deg=st["elbow_travel_deg"],
                                          closed_ball_raw_mm3={q: round(r[q], 1) for q in ("vs_dome", "vs_own_claw", "vs_other_claws", "vs_other_legs", "outside_R150")}, same_as_STS3215_by_construction=(lab == "web_box"))
res["opt_i_sts3250_fit"]["pop_out"] = "web box = the STS3215 box: pocket, closed-ball and 7 + 12 pose collisions are identical to the STS3215 numbers in v5 (not recomputed, the solid is the same); the hypothetical +2 mm box moves the pin inboard as shown and was run in the closed ball only"
res["opt_i_sts3250_torque"] = dict(shoulder_4kg_over_continuous=tau4 / S50["cont"], shoulder_4kg_3legs_over_continuous=tau4_3 / S50["cont"], shoulder_5kg_over_continuous=tq["5kg_4legs"]["shoulder_mu0p4_Nm"] / S50["cont"], standup_peak_over_stall_4kg_mu0p5=res["standup_peak_shoulder_Nm"]["4kg_mu0.5"] / S50["stall"],
                                  mass_added_per_leg_g=S50["mass_g"] - S15["mass_g"], mass_added_four_legs_g=4 * (S50["mass_g"] - S15["mass_g"]))
# ---------------------------------------------------------------- power / battery, both repo-style laws, 4 kg stance, 80 percent of 79.92 Wh [repo]
P_BASE = 8.9934            # W, torque-off electronics [calc, claws/mass/results/m3_battery.json idle.servos_torque_off]
WH = 0.8 * 79.92
def pA(tau, s): return 12.0 * (s["I_nl"] + (s["I_st"] - s["I_nl"]) * tau / s["stall"])
def pB(tau, s): return (12.0 / s["I_st"]) * (s["I_st"] * tau / s["stall"]) ** 2
cases = {}
for law, f in (("A_linear_repo_law", pA), ("B_copper_only", pB)):
    def run(sh, el, hold_sh=True, hold_el=True):
        P = P_BASE + (4 * f(tau4, sh) if hold_sh else 0.0) + (4 * f(tau_e, el) if hold_el else 0.0); return dict(P_W=P, minutes_at_80pct=WH / P * 60, hours=WH / P)
    cases[law] = dict(STS3215_all_held=run(S15, S15), STS3250_shoulder_held=run(S50, S15), STS3215_shoulder_locked_elbow_held=run(S15, S15, hold_sh=False), STS3215_both_locked=run(S15, S15, False, False))
    cases[law]["per_servo_hold_W"] = dict(S3215_shoulder=f(tau4, S15), S3250_shoulder=f(tau4, S50), S3215_elbow=f(tau_e, S15))
res["battery_stand_4kg"] = cases
res["battery_note"] = "P = 8.99 W torque-off electronics [calc, earlier m3_battery] + 4 shoulders + 4 elbows held; time = 63.9 Wh / P (simple division, no pack model); wrist servos do not exist here (chain). Laws A and B differ 2.5 times at the servo; the earlier note quoted 47 to 119 min on 12 servos at 1 N m, this is the 8-servo chain leg at the new torques. Lock servos draw nothing while the bolt holds [assumed, SCS0009 idle current not in the repo]"
# ---------------------------------------------------------------- (iii) lock: bolt + cam on a tab of link 1; choose the tab angle by swept collision volume
ENV = Env(DP_NEW, GEO_NEW, tb=PLATE_H)
RT, TAB_R = 22.0, 5.0
def tab_solid(k, alpha, rt=RT, ly=LY_CH):
    h = math.radians(k["h1"] + alpha); c = k["P0"] + rt * np.array([math.cos(h), math.sin(h)])
    return union([stadium(k["P0"], c, 8.0, *ly["link1"]), cyl_t(c, *ly["link1"], TAB_R)]), c
sweep = {}
ts41 = np.linspace(0, 1, 41)
for alpha in (90, 120, 150, 180, 210, 240, 270):
    sd = so = ob = 0.0; worst_out = 0.0
    for t in ts41:
        k = kin(t, GEO_NEW, DP_NEW); m, c = tab_solid(k, alpha); w = to_world(m, 0); T = (k["du"], k["dz"])
        sd = max(sd, inter(w, ENV.dome)); so = max(so, inter(w, claw_pos(ENV.claw0, *T, 0)));
        if t == 0.0: ob = vol(w - ENV.ball)
    k1_ = kin(1.0, GEO_NEW, DP_NEW); _, c1 = tab_solid(k1_, alpha); k0_ = kin(0.0, GEO_NEW, DP_NEW); _, c0_ = tab_solid(k0_, alpha)
    sweep[alpha] = dict(max_vs_dome_mm3=sd, max_vs_own_claw_mm3=so, closed_outside_R150_mm3=ob, stance_hole_uz=[float(c1[0]), float(c1[1])], closed_tab_uz=[float(c0_[0]), float(c0_[1])], closed_tab_r_from_ball_centre_mm=float(math.hypot(*c0_)))
    print(alpha, {q: round(v, 1) if isinstance(v, float) else v for q, v in sweep[alpha].items()}, flush=True)
res["lock_tab_angle_sweep"] = sweep
ok = {a: v for a, v in sweep.items() if v["stance_hole_uz"][1] >= 8.0 and v["closed_outside_R150_mm3"] < 0.5}
best = min(ok, key=lambda a: ok[a]["max_vs_dome_mm3"] + ok[a]["max_vs_own_claw_mm3"]) if ok else min(sweep, key=lambda a: sweep[a]["max_vs_dome_mm3"] + sweep[a]["max_vs_own_claw_mm3"])
res["lock_choice_alpha_deg"] = best
# lock loads
r_t = RT
F4, F43, F5 = tau4 * 1000 / r_t, tau4_3 * 1000 / r_t, tq["5kg_4legs"]["shoulder_mu0p4_Nm"] * 1000 / r_t
bolt_d, tab_t = 3.0, 5.0
res["opt_iii_lock"] = dict(device="cam-driven lock bolt: 3 mm steel pin in a dome housing slides along t through a 3.2 mm hole in a 5 mm tab on link 1 at the stance angle; an SCS0009-class servo turns a cam with rise angle under 8 deg (self-locking) [repo: LK lock bolts of the arm design, 14 g, 0.23 N m stall, 12 mm bolt stroke]",
                          tab_radius_mm=RT, tab_angle_to_link1_deg=best, bolt_force_N=dict(kg4=F4, kg4_3legs=F43, kg5=F5), bolt_shear_MPa_single=F43 / (math.pi * bolt_d ** 2 / 4), bolt_shear_safety_vs_260MPa=260.0 / (F43 / (math.pi * bolt_d ** 2 / 4)),
                          bearing_on_PETG_tab_MPa=F43 / (bolt_d * tab_t), bearing_safety_vs_19MPa=19.0 / (F43 / (bolt_d * tab_t)),
                          mass_per_leg_g=dict(SCS0009_repo=14.0, bolt_steel=1.4, tab_bracket_cam_petg=5.0, total=20.4), mass_four_legs_g=4 * 20.4,
                          adds=["4 extra bus servos (IDs, cables, 5 V supply and fault line each) and a lock-sense input (position read-back, as the repo uses for its park pin)", "a tab and a housing per leg, a relief for the tab sweep (volumes above)", "holds ONE stance angle only; any other shoulder angle needs the servo to hold",
                                "the elbow is not locked (it holds 0.28 N m = 0.29 of continuous, fine for the servo, but it keeps drawing power)", "the foot has to be unloaded to release the bolt (load on the bolt = friction jam): unlock needs the dome lifted first; not designed"],
                          alternatives=dict(ratchet_pawl="one-way: shoulder torque keeps one sign in stance (vertical 0.94, friction +/- 0.28, so 0.66 to 1.22 N m): a ratchet would hold, but it still needs a release servo and a 2 N m-class ratchet wheel on the horn: bigger than the bolt",
                                            over_centre_crank_rocker="repo precedent (arm0_SL STS3250 crank 9.79 mm, hinge torque per crank torque 1.02 to 8): self-locking at the dead centre, but it replaces the direct horn drive and the 129 deg shoulder travel needs a long coupler in the dome: not sketched",
                                            worm_gear="self-locking, but 1:20+ speed ratio, not available in a 35 mm servo footprint and the repo has none"))
# ---------------------------------------------------------------- radial shaft loads (reported, NOT a pass: the repo has no radial or axial load spec for the STS series)
Tt, Ts = 111.0, 20.0; Fc = Tt + Ts
def shaft_loads(t):
    k = kin(t, GEO_NEW, DP_NEW); P0, E, A = k["P0"], k["E"], k["A"]
    u1 = (P0 - E) / np.linalg.norm(P0 - E); u2 = (A - E) / np.linalg.norm(A - E)
    F1, F2 = Fc * u1, Fc * u2                      # chain pulls on the E cluster, N
    a1 = 0.5 * (LY_CH["stage1"][0] + LY_CH["stage1"][1]) - LY_CH["body"][1]; a2 = 0.5 * (LY_CH["stage2"][0] + LY_CH["stage2"][1]) - LY_CH["body"][1]
    return dict(t=t, S2_radial_N=float(np.linalg.norm(F1 + F2)), S2_bending_moment_Nm=float(np.linalg.norm(F1 * a1 + F2 * a2) / 1000), arms_from_servo_face_mm=[a1, a2],
                S1_radial_N_chain_through_link1=Fc, S1_arm_mm=float(0.5 * (LY_CH["link1"][0] + LY_CH["link1"][1]) - LY_CH["body"][1]), S1_bending_moment_Nm=float(Fc * (0.5 * (LY_CH["link1"][0] + LY_CH["link1"][1]) - LY_CH["body"][1]) / 1000))
res["shaft_loads_4kg"] = [shaft_loads(t) for t in (0.0, 0.5, 1.0)]
res["shaft_load_note"] = "NO radial or axial load rating for the STS series is in cephalo0/arms/actuators.json or the repo: these are reported numbers, not a pass. Chain pull per stage = tight 111 N + slack 20 N = 131 N [calc, earlier]; link 1 passes that compression into the shoulder horn (arm about 5 mm from the servo face), and the elbow stud passes both stages into the elbow horn (arms about 13 and 16 mm from the servo face) so the ELBOW shaft carries the larger bending moment. Mitigation not drawn: bridge the stud end to link 1, or carry link 1's pivot on a pin through the dome lug."
# ---------------------------------------------------------------- recommendation
res["recommendation"] = dict(choice="(iii) mechanical stance hold at the shoulder (cam-driven lock bolt), keep STS3215",
    why=[f"the shoulder holds {tau4:.2f} N m at 4 kg = {tau4 / S15['cont']:.2f} x the repo continuous figure; the lock takes the holding duty to zero; the STS3250 only moves the ratio to {tau4 / S50['cont']:.2f} and still holds",
         f"battery: standing 4 kg on servo torque is {cases['A_linear_repo_law']['STS3215_all_held']['minutes_at_80pct']:.0f} min (law A) to {cases['B_copper_only']['STS3215_all_held']['minutes_at_80pct']:.0f} min (law B); the STS3250 changes that to {cases['A_linear_repo_law']['STS3250_shoulder_held']['minutes_at_80pct']:.0f} / {cases['B_copper_only']['STS3250_shoulder_held']['minutes_at_80pct']:.0f} min only; the shoulder lock gives {cases['A_linear_repo_law']['STS3215_shoulder_locked_elbow_held']['minutes_at_80pct']:.0f} / {cases['B_copper_only']['STS3215_shoulder_locked_elbow_held']['minutes_at_80pct']:.0f} min and locking the elbow too {cases['A_linear_repo_law']['STS3215_both_locked']['hours']:.1f} h",
         "mass: the lock (+82 g) costs about what the STS3250 does (+78 g)", "the STS3250 is a drop-in on the web body size, so it stays the fallback if the bench says the STS3215 cannot do the 3-leg walking load (1.63 N m = 1.66 x continuous)"],
    open_risks=["the lock holds one angle; walking gaits have no design", "release under load", "SCS0009 size is [assumed] in the sketch (repo has no dimensions)"])
save2("v4_servo", res)
print(json.dumps(res["opt_i_sts3250_fit"], indent=0)[:1800]); print(json.dumps(cases)[:1800]); print(json.dumps(res["opt_iii_lock"])[:900]); print(res["lock_choice_alpha_deg"]); print(res["shaft_loads_4kg"])
