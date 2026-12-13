"""Rev 6, item 2: zero-play coupler.  Clearance budget, preload sizing and cost of the coupler joints (crank pin and lever pin of each exit-hinge crank-rocker).

  python3 rev6_coupler.py            -> rev6_coupler.json and the table on stdout (about 10 s)

What it does
  1. Clearance budget.  The lost motion of the coupler (rev 5 physics assumed 0.3 mm in total [assumed]) is the sum of the diametral clearances of the pin joints along the
     coupler chain: lever pin in the two cheeks of the printed lug, lever pin in the coupler eye, crank pin in the coupler eye (and the crank pin seat in the crank arm).
     Four builds are compared with realistic hole tolerances: as printed (rev 5 assumption), reamed H7 holes with h6 dowels, reamed holes plus Belleville-loaded
     cone seats at the two coupler eyes (CHOSEN), and a split-eye flexure clamp.  Worst case (stack of limits) and 95 % value (Monte Carlo, uniform tolerance zones).
  2. Cone seat and Belleville stack.  Half-angle 15 deg (not self-locking, tan 15 = 0.268 > friction), preload 30 N (A) and 45 N (B) at the nominal deflection, stack by the
     Almen-Laszlo formula of DIN 2093.  The axial travel that absorbs the tolerance of the seat is the radial tolerance / tan(half angle).
  3. What the preload costs: friction torque at the pin, as a share of the crank servo stall (STS3250 4.9 N m [repo arms_actuators.json]), mass, cost.
Provenance tags in every printed line.  The tolerance values are [assumed] (ISO 286 grades from [recall]; FDM hole oversize [assumed, 0.4 mm nozzle]); nothing here is measured.
"""
import json, math, os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
rng = np.random.default_rng(6)

# ---------------------------------------------------------------- loads at the coupler [repo rev5 sim, physics/cephalo0-physics.md section 4.2]
LOAD = {"A": dict(stand_up_peak_N=375.0, hover_N=10.0, max_rpm_N=18.0), "B": dict(stand_up_peak_N=1279.0, hover_N=0.0, max_rpm_N=0.0)}
PIN_D = 3.0                     # lever pin and crank pin [repo features]
STALL_CRANK = 4.90              # N m STS3250 [repo]
MU = 0.15                       # steel on bronze, lightly greased, static [recall 0.1 to 0.2]


def uni(lo, hi, n):
    return rng.uniform(lo, hi, n)


def budget(n=200000):
    """lost motion = sum of the diametral clearances (mm) of the pin joints in the chain.  Each entry: (name, lo, hi) of the diametral clearance."""
    builds = {
        "as printed (rev 5 assumption)": [("lever pin in cheek 1 (printed hole)", 0.05, 0.40), ("lever pin in cheek 2 (printed hole)", 0.05, 0.40),
                                           ("lever pin in coupler eye", 0.00, 0.03), ("crank pin in coupler eye", 0.00, 0.03)],
        "reamed H7 holes, h6 dowels": [("lever pin in cheek 1 (reamed in place)", 0.000, 0.016), ("lever pin in cheek 2", 0.000, 0.016),
                                        ("lever pin in coupler eye", 0.000, 0.016), ("crank pin in coupler eye", 0.000, 0.016)],
        "reamed + cone seats, Belleville preload (CHOSEN)": [("lever pin cheeks: pressed, reamed, pin fixed (no motion)", 0.000, 0.000),
                                                              ("lever cone seat: run-out and non-roundness of two cones", 0.000, 0.010),
                                                              ("crank cone seat", 0.000, 0.010)],
        "split-eye flexure clamp": [("lever pin cheeks reamed", 0.000, 0.016), ("lever pin in split eye (pinched)", 0.000, 0.008), ("crank pin in split eye (pinched)", 0.000, 0.008)],
    }
    out = {}
    for name, items in builds.items():
        worst = sum(hi for _, lo, hi in items)
        best = sum(lo for _, lo, hi in items)
        mc = sum(uni(lo, hi, n) for _, lo, hi in items) if items else np.zeros(n)
        out[name] = dict(worst_case_mm=round(worst, 3), best_case_mm=round(best, 3), mean_mm=round(float(mc.mean()), 3), p95_mm=round(float(np.percentile(mc, 95)), 3),
                         items=[dict(name=nm, lo=lo, hi=hi) for nm, lo, hi in items])
    return out


# ---------------------------------------------------------------- Belleville (DIN 2093, Almen and Laszlo) [recall formula]
def belleville_F(De, Di, t, h0, s, E=206e3, nu=0.3):
    C = De / Di
    K1 = (1 / math.pi) * ((C - 1) / C) ** 2 / ((C + 1) / (C - 1) - 2 / math.log(C))
    return 4 * E / (1 - nu ** 2) * t ** 4 / (K1 * De ** 2) * (s / t) * ((h0 / t - s / (2 * t)) * (h0 / t - s / t) + 1)


def stack_for(F_target, travel, De=8.0, Di=3.2, t=0.2, h0=0.35):
    """series / parallel stack that gives F_target at the working deflection and covers `travel` (mm) of axial tolerance.  Returns the best simple stack."""
    best = None
    for n_par in (1, 2, 3):
        for n_ser in (1, 2, 3, 4):
            # parallel: forces add; series: deflections add.  deflection per disc at the target:
            for s in np.linspace(0.02, 0.75 * h0, 200):
                F = n_par * belleville_F(De, Di, t, h0, s)
                if F >= F_target:
                    s_tot = s * n_ser
                    k = (belleville_F(De, Di, t, h0, min(s + 0.01, 0.75 * h0)) - belleville_F(De, Di, t, h0, s)) / 0.01 * n_par / n_ser     # N/mm of the stack at the working point
                    dF = k * travel
                    cand = dict(n_par=n_par, n_ser=n_ser, s_disc_mm=round(float(s), 3), s_stack_mm=round(float(s_tot), 3), F_N=round(float(F), 1), k_N_per_mm=round(float(k), 1), dF_N=round(float(dF), 1),
                                height_mm=round(n_ser * (h0 + t) - 0.0, 2) if n_par == 1 else round(n_ser * (h0 + n_par * t), 2))
                    if best is None or (cand["dF_N"] / F_target, cand["height_mm"]) < (best["dF_N"] / F_target, best["height_mm"]): best = cand
                    break
    return best


def main():
    res = {"loads": LOAD}
    print("1. Clearance budget of the coupler chain (diametral clearance summed along the chain, mm) [assumed tolerances: ISO 286 H7/h6 from recall, FDM hole oversize assumed]")
    b = budget(); res["budget"] = b
    for k, v in b.items():
        print(f"   {k:52s} worst {v['worst_case_mm']:.3f}  mean {v['mean_mm']:.3f}  95 % {v['p95_mm']:.3f}  best {v['best_case_mm']:.3f}   [assumed]")
    print("   rev 5 physics used 0.3 mm total [assumed].  With four printed or lightly reamed pin joints in the chain the realistic as-printed value is higher (mean %.2f, 95 %% %.2f): the rev 5 number was on the optimistic side." % (b["as printed (rev 5 assumption)"]["mean_mm"], b["as printed (rev 5 assumption)"]["p95_mm"]))

    print("\n2. Cone seat and preload")
    alpha = math.radians(15.0)
    res["cone"] = dict(half_angle_deg=15.0, tan=round(math.tan(alpha), 3), mu=MU, self_locking=bool(math.tan(alpha) < MU))
    print(f"   half angle 15 deg: tan = {math.tan(alpha):.3f} against friction mu {MU} [recall]: {'self-locking: NO, the pin stays free to rotate' if math.tan(alpha) > MU else 'SELF-LOCKING'}")
    rad_tol = 0.030      # radial position tolerance of the seat (cone diameter, cone angle, depth) in mm per side [assumed]
    travel = rad_tol / math.tan(alpha)
    print(f"   a radial tolerance of +-{rad_tol} mm at the seat moves the pin axially by +-{travel:.2f} mm: the preload spring must work over +-{travel:.2f} mm [calc]")
    res["axial_travel_mm"] = round(travel, 3)
    spring = {}
    for g, Fa in (("A", 30.0), ("B", 45.0)):
        st = stack_for(Fa, travel)
        spring[g] = dict(preload_N=Fa, stack=st)
        N = Fa / math.sin(alpha)
        r_m = 1.9            # mean radius of the cone contact (pin 1.5 + half the cone width) [calc]
        Tf = MU * N * r_m * 1e-3          # N m per joint
        Tc = 2 * Tf
        res_g = dict(normal_force_N=round(N, 0), friction_torque_per_joint_Nm=round(Tf, 3), at_crank_two_joints_Nm=round(Tc, 3), share_of_crank_stall=round(Tc / STALL_CRANK, 3))
        spring[g].update(res_g)
        print(f"   {g}: preload {Fa:.0f} N -> normal force on the cones {N:.0f} N, friction torque {Tf*1e3:.0f} N mm per joint, both joints {Tc*1e3:.0f} N mm = {100*Tc/STALL_CRANK:.1f} % of the crank stall [calc]")
        print(f"      Belleville stack (De 8, Di 3.2, t 0.2, h0 0.35, DIN 2093 A-class, formula of Almen and Laszlo): {st}   [calc]")
        # does the cone stay seated at the stand-up peak?  separation load of a cone seat F_sep = 2 F_a tan(alpha) (uniform pressure ring, pressure never below 0)
        Fsep = 2 * Fa * math.tan(alpha)
        print(f"      the cone keeps contact all round up to a radial load of 2 F_a tan(alpha) = {Fsep:.0f} N; the stand-up peak is {LOAD[g]['stand_up_peak_N']:.0f} N, so beyond {Fsep:.0f} N the pin leans on one side (contact on the loaded side only): that is elastic, not lost motion [calc]")
        spring[g]["separation_load_N"] = round(Fsep, 0)
        # elastic radial stiffness of a steel pin in a bronze bush of 5 mm length at the peak load
        E_eff = 80e3          # MPa, steel on bronze effective modulus [recall]
        L_c = 5.0
        k_rad = 0.5 * E_eff * L_c        # N/mm: line contact of a conforming cylinder pair is stiffer; this is a low estimate [assumed]
        spring[g]["elastic_deflection_at_peak_mm"] = round(LOAD[g]["stand_up_peak_N"] / k_rad, 4)
        print(f"      elastic radial deflection at the peak (k = {k_rad:.0f} N/mm, low estimate [assumed]): {spring[g]['elastic_deflection_at_peak_mm']:.4f} mm")
    res["spring"] = spring

    print("\n3. Remaining play and cost of the chosen build (cone seats + Belleville preload)")
    ch = b["reamed + cone seats, Belleville preload (CHOSEN)"]
    mass = 2 * (0.35 + 0.25 + 0.15)       # per arm: 2 cone pins (0.35 g), 2 Belleville stacks (0.25 g), 2 nuts or E-clips (0.15 g) [assumed]
    cost = 2 * (1.5 + 0.8 + 0.3)          # USD per arm: ground cone pin 1.5, Belleville stack 0.8, nut 0.3 [assumed]
    res["chosen"] = dict(remaining_play_mm_worst=ch["worst_case_mm"], remaining_play_mm_p95=ch["p95_mm"], mass_per_arm_g=round(mass, 2), mass_four_arms_g=round(4 * mass, 1), cost_per_arm_usd=round(cost, 1),
                         cost_four_arms_usd=round(4 * cost, 1), extra_parts_per_arm=6, assembly_note="reaming the cheek holes in place with the arm assembled (one setup), seat-cone cut with a 30 deg countersink reamer, preload set by the nut to a stack height (go/no-go gauge)")
    print(f"   remaining lost motion: worst {ch['worst_case_mm']:.3f} mm, 95 % {ch['p95_mm']:.3f} mm (rev 5 assumption 0.3 mm)  [assumed tolerances]; a design value of 0.02 mm total is used in the S2 run")
    print(f"   cost: {mass:.2f} g per arm ({4*mass:.1f} g for four), about {cost:.1f} USD per arm ({4*cost:.0f} USD for four) [assumed]; 6 extra parts per arm, one reaming setup")
    print("   wear: a cone seat takes up its own wear (the preload spring follows), a plain pin joint does not: that is the reason for the cone over the reamed plain pin [calc]")

    print("\n4. What the lost motion does to the A leg at the end of the swing (kinematics of the CAD linkage, no sim) [calc]")
    import numpy as np
    import rev6_features as RF
    lk = RF.linkage_for("A"); H = np.array(lk["H"]); v0 = np.array(lk["v0"]); Qe = np.array(lk["Qs"])[-1]; the = lk["ths"][-1]
    th = np.linspace(the - 12.0, the + 12.0, 4801)
    Pp = np.array([H + RF.LK.rot(v0, t) for t in th]); L = np.linalg.norm(Pp - Qe, axis=1); i0 = int(np.argmin(np.abs(th - the)))
    win = {}
    slope = abs(float(np.gradient(L, th)[i0]))
    print(f"   crank held at its end angle: coupler length L(theta); minimum (toggle) at theta {th[int(np.argmin(L))]:.2f} deg, leg end at {the:.2f} deg ({abs(th[int(np.argmin(L))] - the):.1f} deg past the toggle), dL/dtheta at the end {slope:.3f} mm/deg")
    for dl in (0.01, 0.02, 0.05, 0.1, 0.3):
        win[str(dl)] = round(dl / slope, 2)            # the leg can fall back from its rigid-coupler angle by up to the lost motion divided by the slope
        print(f"   lost motion {dl:.2f} mm: the leg can fall back by up to {win[str(dl)]:.2f} deg")
    res["leg_window_deg"] = win
    _f = os.path.join(HERE, "phys6", "out", "S2_play_p.json")      # rev 6.1: read from the S2 sweep (the stage 6 text here was hard-coded from the model with the soft coupler equality)
    if os.path.exists(_f):
        _S = json.load(open(_f)); _q = {k: v["q_end_deg"]["0"]["2"] for k, v in _S.items() if k.replace(".", "").isdigit()}
        if "0.0" in _q:
            print("   the S2 model (phys6/s2_play.py, rev 6.1 equality) ends the A leg at " + ", ".join(f"{k} mm: {v:.2f}" for k, v in sorted(_q.items(), key=lambda t: float(t[0]))) + f" deg; shift from the rigid case {', '.join(f'{k} mm: {v - _q['0.0']:.2f}' for k, v in sorted(_q.items(), key=lambda t: float(t[0])) if k != '0.0')} deg; the kinematics allow play / 2 / 0.114 mm per deg (0.09 deg at 0.02 mm, 1.32 deg at 0.3 mm)")
    json.dump(res, open(os.path.join(HERE, "rev6_coupler.json"), "w"), indent=1)
    return res


if __name__ == "__main__":
    main()
