"""Flight-side electrical check of the chore cycles at their documented thrust (chores4: 2-hand shovel/dishes; quad4).
Pack voltage solved with power4 (loaded V = (E + sqrt(E^2 - 4 P R)) / 2); thrust capped at the voltage ceiling."""
import numpy as np, power4 as PW
def solve(packs, soc, edf_frac, fans, prop, servo_W):
    R = PW.R_PACK / packs; E = 6 * np.interp(soc, PW.SOC_PTS, PW.OCV_PTS); V = E
    for _ in range(50):
        Tedf = edf_frac * PW.EDF_T_REF * (V / PW.V_REF) ** PW.EDF_EXP
        cap = PW.claw_max(prop, V); T = np.minimum(fans, cap)
        P = PW.EDF_K * Tedf ** 1.5 + PW.PROPS[prop]["K"] * np.sum(T ** 1.5) + servo_W / PW.BUS_EFF + PW.P_AVIONICS
        V = 0.5 * (V + (E + np.sqrt(max(E * E - 4 * P * R, 0))) / 2)
    I = P / V
    return dict(V=V, cell=V / 6, I=I, I_pack=I / packs, I_edf=PW.EDF_K * Tedf ** 1.5 / V, T_edf=Tedf,
                I_esc=PW.PROPS[prop]["K"] * T.max() ** 1.5 / V, T_need=max(fans), cap=cap, short=max(fans) > cap + 1e-6)
SERVO_W = 12 * 15   # servo bus during chores (est.: two working arms near stall + 6 holding; ~15 A)
cases = [("2-hand chores, 6 in props (as simulated)", 1, 1.0, 1.0, [12.6] * 6, "std"),
         ("2-hand chores, 6 in props, 60 % charge", 1, 0.6, 1.0, [12.6] * 6, "std"),
         ("2-hand chores, XL props, 1 pack", 1, 1.0, 1.0, [(10.15 + .6 + .4) * 9.81 / 6 - 0.0] * 6, "xl"),
         ("quad mode, XL, 2 packs, 100 %", 2, 1.0, 1.0, [0.76 * 26.5 * (23.0 / 21.3) ** 1.5] * 4, "xl"),
         ("quad mode, XL, 2 packs, 60 %", 2, 0.6, 1.0, [28.0] * 4, "xl"),
         ("quad mode, XL, 2 packs, 40 %", 2, 0.4, 1.0, [28.0] * 4, "xl")]
for nm, pk, soc, ef, fans, pr in cases:
    if "XL props, 1 pack" in nm:   # 6 claw-props + EDF carry robot + tool: subtract EDF at sagged V iteratively
        W = (10.15 + 0.6 + 0.4) * 9.81
        f = 10.0
        for _ in range(20):
            r = solve(pk, soc, ef, np.array([f] * 6), pr, SERVO_W); f = (W - r["T_edf"]) / 6
        fans = [f] * 6
    r = solve(pk, soc, ef, np.array(fans), pr, SERVO_W)
    print(f"{nm:42s} pack {r['I']:5.0f} A ({r['I_pack']:4.0f} A/pack = {r['I_pack'] / 5:3.0f} C) {r['V']:5.2f} V ({r['cell']:.2f} V/cell) | "
          f"EDF {r['I_edf']:5.1f} A | ESC {r['I_esc']:4.1f} A | claw-prop {r['T_need']:4.1f} N of {r['cap']:4.1f} N{'  ** SHORT OF THRUST' if r['short'] else ''}")
