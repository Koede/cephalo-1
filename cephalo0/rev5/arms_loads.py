"""Load cases that size the arm drives: leg stance, propeller (centrifugal, lift, pin offset), ball handling, pocket spin loads.
Everything from the CAD solids (arms_common), the flight study interface (flight_params.json, blade_loads_out.txt) and hand statics.
python3 arms_loads.py -> loads.json, loads_out.txt
"""
import os, sys, json, math
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import arms_common as AC
import arms_linkage as LK

C = AC.C; J0 = AC.J0; G = AC.G
OUT = []


def P(s=""):
    OUT.append(s); print(s)


W_ROBOT_KG = 4.745
HOVER_RPM = {"A": 1575.0, "B": 1805.0}; MAX_RPM = 2060.0           # [repo flight/flight_params.json]; 2060 rpm = 216 rad/s
STUDY_PULL = {"A": 2081.0, "B": 1822.0}                            # root pull N at hover, study blade mass [repo flight/blade_loads_out.txt]
LIFT_MOMENTS = {"A": [1.77, 1.49, 1.21, 0.94, 0.68, 0.43, 0.20, 0.05], "B": [1.61, 1.18, 0.80, 0.46, 0.21, 0.05]}   # N m about each blade joint root to tip [repo blade_loads_out.txt]
LSEG = 0.0314
MU = 0.2                    # brass bush on hardened steel pin, dry [assumed]


def world_cgs(g, deltas, table):
    Pa = AC.arm_params(g)
    M = J0.poses_from(deltas, Pa)
    out = []
    for i, row in enumerate(table):
        c = M[i] @ np.array([row["com"][0], 0.0, row["com"][2], 1.0])
        out.append(np.array([c[0], c[2]]))
    return out, M


def lift_per_segment(g):
    """Lift per blade segment (N), root to tip, from the lift moments about each blade joint: S_j = (M_j - M_j+1)/Lseg, L_j = S_j - S_j+1."""
    M = LIFT_MOMENTS[g] + [0.0]
    S = [(M[j] - M[j + 1]) / LSEG for j in range(len(M) - 1)] + [0.0]
    return [S[j] - S[j + 1] for j in range(len(M) - 1)]


def propeller_loads(g, table, rpm, study_mass=False):
    """Tension along the blade at each joint, the centrifugal moment about each pin due to the pin offset, and the lift moment (N m, CCW +)."""
    Pa = AC.arm_params(g); npf = Pa["prop_n_fixed"]
    d = AC.deltas_mine(g, "propeller")
    cgs, M = world_cgs(g, d, table)
    pins = [M[j - 1] @ np.array([AC.pins(g)[j][0], 0, AC.pins(g)[j][1], 1.0]) if j > 0 else np.array([AC.pins(g)[0][0], 0, AC.pins(g)[0][1], 1.0]) for j in range(Pa["n_seg"])]
    w = rpm * math.pi / 30.0
    blade = list(range(npf, Pa["n_seg"]))
    L = lift_per_segment(g)
    rows = []
    for j in blade:
        ten = 0.0; mom_c = 0.0; mom_l = 0.0; mom_g = 0.0; m_out = 0.0
        for k, i in enumerate(blade):
            if i < j: continue
            m = table[i]["mass_g"] / 1000.0; x, z = cgs[i] / 1000.0
            Fx = m * w * w * x; Fz_l = L[k]; Fz_g = -m * G
            px, pz = pins[j][0] / 1000.0, pins[j][2] / 1000.0
            ten += Fx; m_out += m
            mom_c += -(z - pz) * Fx                                  # tau_y = x Fz - z Fx
            mom_l += (x - px) * Fz_l
            mom_g += (x - px) * Fz_g
        rows.append(dict(joint=j, tension_N=ten, moment_centrifugal_Nm=mom_c, moment_lift_Nm=mom_l, moment_gravity_Nm=mom_g, mass_outboard_g=m_out * 1000))
    return rows, cgs, pins


def stance(g, mode_deltas, table, F):
    """Torque at every joint (N m, + = CCW = toward more curl / back toward the slot) for a vertical foot load F (N) at the lowest vertex, plus the
    weight of the leg segments themselves.  Also the foot position and the lowest point."""
    Pa = AC.arm_params(g); segs = AC.group(g)[0]
    cgs, M = world_cgs(g, mode_deltas, table)
    V = C.verts(segs[-1].transform(M[-1][:3]))
    foot = V[np.argmin(V[:, 2])][[0, 2]]
    out = []
    for j in range(Pa["n_seg"]):
        Mj = M[j - 1] if j > 0 else np.eye(4)
        p = Mj @ np.array([AC.pins(g)[j][0], 0, AC.pins(g)[j][1], 1.0]); px, pz = p[0], p[2]
        tau = (foot[0] - px) * F / 1000.0
        for i in range(j, Pa["n_seg"]):
            tau += (cgs[i][0] - px) * (-table[i]["mass_g"] / 1000.0 * G) / 1000.0
        out.append(dict(joint=j, pin=[float(px), float(pz)], lever_mm=float(foot[0] - px), torque_Nm=float(tau)))
    return foot, out


def run():
    res = {}
    P("# Cephalo-0 arm loads (arms_loads.py)\n")
    tabs = {g: AC.segment_table(g) for g in "AB"}
    P("Segment masses (printed shell at %.0f %% fill of the solid, PETG %.2f g/cm3, plus steel pins and brass bushes) [CAD, assumed fill]" % (AC.FILL * 100, AC.RHO["petg"]))
    for g in "AB":
        P(f"  arm {g}: " + ", ".join(f"{r['mass_g']:.1f}" for r in tabs[g]) + " g;  segments beyond the exit hinge: " +
          f"{sum(r['mass_g'] for r in tabs[g][AC.arm_params(g)['prop_n_fixed']:]):.0f} g")
    res["segment_mass_g"] = {g: [round(r["mass_g"], 2) for r in tabs[g]] for g in "AB"}

    # ---------------------------------------------------------------- (a) leg stance
    P("\n## a1. Leg stance: torque at each joint for a vertical foot load")
    shares = {"4 feet (W/4)": W_ROBOT_KG * G / 4, "3 feet (W/3)": W_ROBOT_KG * G / 3, "2 feet diagonal (W/2)": W_ROBOT_KG * G / 2}
    st = {}
    for g in "AB":
        Pa = AC.arm_params(g); n = Pa["n_seg"]
        d_new = AC.deltas_mine(g, "leg")
        for tag, d in (("new (12 deg curl)", d_new),):
            foot, rows = stance(g, d, tabs[g], shares["4 feet (W/4)"])
            P(f"  arm {g}, {tag}: foot at r={foot[0]:.1f} z={foot[1]:.1f} mm")
            j0 = Pa["leg_n_fixed"]
            for r in rows:
                if r["joint"] < j0: continue
                kind = AC.group(g)[2][r["joint"]]["kind"]
                P(f"    joint {r['joint']} ({kind:9s}) lever {r['lever_mm']:6.1f} mm, torque at W/4 {r['torque_Nm']:+.2f} N m "
                  f"(W/3 {r['torque_Nm'] * shares['3 feet (W/3)'] / shares['4 feet (W/4)']:+.2f}, W/2 {r['torque_Nm'] * 2:+.2f})")
            st[f"{g}_{'new' if 'new' in tag else 'old'}"] = dict(foot=[float(x) for x in foot], rows=rows)
    res["stance"] = st
    P("  Sign: + is CCW (x toward z) = the distal part turns back toward the stowed curl.  Every leg joint is loaded toward MORE curl.")
    P("  (The rev 4 comparison row 'Stage 0, 6 deg curl' was dropped: it read the same deltas as the new row and so was a false comparison.)")
    P("  With the relief removed the stowed end faces are a hard flexion stop and the leg posture equals the stowed curl, so the load presses the faces together.")

    # stand-up from the belly: torque at the leg-exit hinge vs swing angle (hinge swings, knuckles at stowed curl), vertical load F
    P("\n## a2. Stand-up from lying on the belly (ball on the ground, z = -150 at the bottom pole)")
    for g in "AB":
        Pa = AC.arm_params(g); n = Pa["n_seg"]; j0 = Pa["leg_n_fixed"]; segs = AC.group(g)[0]
        F = shares["4 feet (W/4)"]
        P(f"  arm {g}, joint {j0} swing, F = {F:.1f} N per foot:")
        best = 0.0; rows = []
        d_end = AC.deltas_mine(g, "leg")[j0]
        for th in np.arange(0.0, d_end - 0.01, -3.0):
            d = [0.0] * n; d[j0] = th
            cgs, M = world_cgs(g, d, tabs[g])
            lows = min(C.verts(s.transform(M[i][:3]))[:, 2].min() for i, s in enumerate(segs) if i >= j0)
            Mj = M[j0 - 1] if j0 > 0 else np.eye(4)
            px = (Mj @ np.array([AC.pins(g)[j0][0], 0, AC.pins(g)[j0][1], 1.0]))[0]
            V = np.concatenate([C.verts(s.transform(M[i][:3])) for i, s in enumerate(segs) if i >= j0])
            foot = V[np.argmin(V[:, 2])]
            rows.append((th, lows, foot[0] - px))
        td = [r for r in rows if r[1] <= -150.0]
        if td:
            th_td = td[0][0]
            tmax = max((r[2] / 1000.0 * F) for r in td)
            P(f"    the foot reaches the floor at swing {th_td:.0f} deg; torque at the hinge from there to the end: max {tmax:.2f} N m (lever {max(r[2] for r in td):.0f} mm)"
              f", at full swing {td[-1][2] / 1000.0 * F:.2f} N m")
            res.setdefault("standup", {})[g] = dict(touch_swing_deg=float(th_td), torque_max_Nm=float(tmax), torque_end_Nm=float(td[-1][2] / 1000.0 * F),
                                                    table=[(float(a), float(b), float(c)) for a, b, c in rows])
        else:
            P("    the foot never reaches the floor line")

    # ---------------------------------------------------------------- (a) propeller
    P("\n## a3. Propeller mode: blade loads from the CAD CGs (blade carries no servos)")
    res["propeller"] = {}
    for g in "AB":
        Pa = AC.arm_params(g); npf = Pa["prop_n_fixed"]
        for rpm_tag, rpm in (("hover", HOVER_RPM[g]), ("max", MAX_RPM)):
            rows, cgs, pins = propeller_loads(g, tabs[g], rpm)
            blade_m = sum(r["mass_g"] for r in tabs[g][npf:])
            P(f"  arm {g} at {rpm:.0f} rpm ({rpm * math.pi / 30:.0f} rad/s): blade mass {blade_m:.0f} g (study: {'335' if g == 'A' else '260'} g incl. servos)")
            for r in rows:
                j = r["joint"]; kd = AC.group(g)[2][j]["kind"]
                net = r["moment_centrifugal_Nm"] + r["moment_lift_Nm"] + r["moment_gravity_Nm"]
                P(f"    joint {j} ({kd:9s}): tension {r['tension_N']:7.0f} N | moments about the pin, CCW +: centrifugal offset {r['moment_centrifugal_Nm']:+7.2f}, "
                  f"lift {r['moment_lift_Nm']:+6.2f}, gravity {r['moment_gravity_Nm']:+5.2f}, net {net:+7.2f} N m")
            res["propeller"][f"{g}_{rpm_tag}"] = dict(rpm=rpm, rows=rows, blade_mass_g=blade_m)
        # scale to the study's mass
        r0 = res["propeller"][f"{g}_hover"]["rows"][0]["tension_N"]
        P(f"  arm {g}: hover root pull here {r0:.0f} N versus the study's {STUDY_PULL[g]:.0f} N (heavier blade with a servo in every segment). Pin loads below use the study's value (conservative).")

    # ---------------------------------------------------------------- pocket spin loads
    P("\n## a4. Spin loads in the pocket (a = w^2 x, x = distance from the mast axis)")
    w_max = MAX_RPM * math.pi / 30
    layout = pocket_layout()
    res["pocket"] = layout
    for g in "AB":
        for nm, it in layout[g].items():
            x = it["axis_x_mm"] / 1000.0
            a = w_max ** 2 * x; m = it["mass_g"] / 1000.0
            P(f"  arm {g} {nm:8s}: x = {it['axis_x_mm']:5.1f} mm, a = {a:6.0f} m/s2 = {a / G:4.0f} g at 2060 rpm; {it['mass_g']:.0f} g -> {m * a:5.0f} N on its mount")
            it["accel_g_max"] = a / G; it["force_N_max"] = m * a
    return res


def pocket_layout():
    """Servo shaft axis points in the pocket (arm frame x-z plane, mm), y centre of the body and mass.  S_L comes from the linkage search; W and Lk are
    placed by hand so the three bodies fit the 45 mm deep zone tangentially (arms_deliver.py checks fit and overlap by boolean)."""
    def pol(r, phi):
        a = math.radians(phi); return [r * math.sin(a), -r * math.cos(a)]
    # rev 5: A servos sit in the cap pocket (polar 25 to 63.8, parts below z = -32.8 so they clear rotor B's sweep); B servos in the band pocket (below z = +6.0)
    L = {"A": {"S_L": dict(model="STS3250", axis=[74.0, -58.0], mass_g=74.5, body_y_mm=20.0, pick="low"),
               "W": dict(model="STS3215", axis=pol(100.0, 38.0), mass_g=55.0, body_y_mm=-18.0),
               "Lk": dict(model="SCS0009", axis=pol(113.0, 50.0), mass_g=14.0, body_y_mm=30.0)},
         "B": {"S_L": dict(model="STS3250", axis=[99.1, -25.8], mass_g=74.5, body_y_mm=20.0, pick="low"),
               "W": dict(model="STS3215", axis=pol(100.0, 45.0), mass_g=55.0, body_y_mm=-18.0),
               "Lk": dict(model="SCS0009", axis=pol(104.0, 78.0), mass_g=14.0, body_y_mm=-20.0)}}
    for g in L:
        for nm, it in L[g].items():
            it["axis_x_mm"] = it["axis"][0]
            it["phi_deg"] = math.degrees(math.atan2(it["axis"][0], -it["axis"][1]))
            it["r_mm"] = math.hypot(*it["axis"])
    return L


if __name__ == "__main__":
    r = run()
    json.dump(r, open(os.path.join(HERE, "loads.json"), "w"), indent=1, default=float)
    open(os.path.join(HERE, "loads_out.txt"), "w").write("\n".join(OUT) + "\n")
