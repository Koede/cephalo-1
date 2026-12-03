"""Checks on tripod4 runs: phase times, rotor share, power, clearances (blade-swept surface vs arms, toes vs floor,
arm structure vs floor and body), IK-free since states come from the sim.
python3 tripod_checks.py base pess soc60   -> prints and writes tripod_checks.json"""
import sys, json, numpy as np
sys.argv = [sys.argv[0]] + (sys.argv[1:] or ["base"])
cases = sys.argv[1:]
sys.argv = [sys.argv[0], "base"]
import tripod4 as P
import cephalo4 as C
import trivet_checks as TC

out = {}
for case in cases:
    Z = np.load(f"tripod4_{case}.npz"); t = Z["t"]; ph = Z["ph"]
    first = {int(p): float(t[np.argmax(ph == p)]) for p in np.unique(ph)}
    g_blade = 1e9; g_floor = 1e9; g_unf = 1e9; g_body = 1e9; feet_unf = 1e9
    for j in range(len(t)):
        beta = float(np.mean(Z["beta"][j]))
        for i in range(8):
            g_blade = min(g_blade, TC.arm_gap(Z["q"][j][i], [beta]))
            Pc, r, _ = C.arm_capsules(i, Z["q"][j][i], Z["p"][j], Z["R"][j])
            if ph[j] >= 2:
                g_floor = min(g_floor, float((Pc[:, 2] - r).min()))
            elif ph[j] == 1:
                g_unf = min(g_unf, float((Pc[:-4, 2] - r[:-4]).min()))
            g_body = min(g_body, float(C.body_clearance(Pc, r, Z["p"][j]).min()))
        if ph[j] == 4:
            feet_unf = min(feet_unf, float(Z["feet_z"][j].min()))
    sym = max(float(np.abs(Z["q"][:, i] - Z["q"][:, 0]).max()) for i in range(8))
    hov = ph == 8
    o = dict(t_liftoff=first.get(3), t_unfold=first.get(4), t_spin=first.get(5), t_hover=first.get(6), t_end=float(t[-1]),
             unfold_dur=first.get(5, 0) - first.get(4, 0), rotor_T=float(Z["Tr"][hov].mean()), rotor_rpm=float(Z["rpm"][hov].mean()),
             claw_mean=float(Z["fan"][hov].mean()), lean=float(Z["lean"][hov].mean()), I_hover=float(Z["I"][hov].mean()),
             V_hover=float(Z["V"][hov].mean()), P_hover=float((Z["I"] * Z["V"])[hov].mean()),
             P_claw_only=float((Z["I"] * Z["V"])[(ph == 4)].mean()), soc_used=float(Z["soc"][0] - Z["soc"][-1]),
             gap_blade_arm_mm=g_blade * 1000, gap_arm_floor_mm=g_floor * 1000, gap_arm_body_mm=g_body * 1000,
             toes_at_unfold_mm=feet_unf * 1000, gap_arm_floor_unfurl_mm=g_unf * 1000, max_tilt=float(Z["tilt"].max()), max_yaw_airborne=float(np.abs(Z["yaw"][ph >= 3]).max()),
             arm_asym_deg=float(np.degrees(sym)))
    out[case] = o
    print(f"--- {case}: lift-off at {o['t_liftoff']:.2f} s, unfold {o['t_unfold']:.2f}-{o['t_spin']:.2f} s ({o['unfold_dur']:.2f} s), "
          f"hover from {o['t_hover']:.2f} s, end {o['t_end']:.1f} s")
    print(f"    hover: rotor {o['rotor_T']:.1f} N at {o['rotor_rpm']:.0f} rpm, claw-props {o['claw_mean']:.1f} N each, lean {o['lean']:.1f} deg, "
          f"{o['P_hover']/1000:.2f} kW ({o['I_hover']:.0f} A at {o['V_hover']:.1f} V) vs claw-props alone {o['P_claw_only']/1000:.2f} kW")
    print(f"    clearances: blade-swept surface to arms >= {o['gap_blade_arm_mm']:.0f} mm, arms above floor >= {o['gap_arm_floor_mm']:.0f} mm "
          f"(after the unfurl; {o['gap_arm_floor_unfurl_mm']:.0f} mm during it, pods excluded), arms to body >= {o['gap_arm_body_mm']:.0f} mm, toes above floor when the unfold starts {o['toes_at_unfold_mm']:.0f} mm")
    print(f"    max tilt {o['max_tilt']:.1f} deg, max yaw airborne {o['max_yaw_airborne']:.1f} deg, charge used {o['soc_used']*100:.1f} % "
          f"(arms differ by <= {o['arm_asym_deg']:.1f} deg)")
json.dump(out, open("tripod_checks.json", "w"), indent=1)
