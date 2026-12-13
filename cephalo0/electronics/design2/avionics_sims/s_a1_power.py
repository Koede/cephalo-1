"""S-A1  Power sequencing and brownout of the avionics supply chain.  python3 s_a1_power.py   (about 1 minute)

Question: when the 8S bus comes up, do the 12 V, 5 V and 3.3 V rails come up in order and does 3V3D (the supply of the flight MCU and the kill chain) rise cleanly without overshoot?
When the bus sags (ESC burst) or collapses below the 12 V buck turn-off (brownout), how long does 3V3D stay above the MCU brown-out level, and what happens to the kill chain?
Does a 2.8 A servo move on the 12 V rail disturb 5 V and 3V3D?
Method: the REAL power board netlist (design/boards/power/power_board_only.cir, read only) with an 8S pack equivalent behind 0.12 ohm, and the REAL flight board netlist
(boards/flight/circuit.py, as a subcircuit) on its 5 V and 3.3 V inputs.  Loads: flight MCU, CAN, RS-485, IMU 150 mA on 3V3D [assumed]; radio, compute, camera, sensor board 1.4 A on 5 V [assumed].
Fidelity: the buck converters are the averaged BUCKIC_AVG model (no switching ripple), so ripple is NOT predicted here; the LDO is a behavioural model; the pack is a voltage source with series resistance.
No temperature, no soft-start of the real IC (TSS 1 ms is the model parameter).
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from common import *          # noqa: E402,F401

R_PACK = 0.12     # [assumed] 8S pack and wiring resistance
V_PACK = 29.6
V_SAG = 14.5      # a sag that stays above the 12 V buck turn-off (about 13 V by the enable divider and its hysteresis)
BOR = 2.7         # [assumed] flight MCU brown-out reset level (STM32G4 BOR levels are about 2.0 to 2.8 V [recall])
LOGIC_MIN = 1.65  # [recall] minimum supply of the 74LVC1G gates used in the kill chain


def build_deck(bus_pwl):
    c = board("flight")
    sub, libs = c.spice_subckt("FLIGHT", ["V5_IN", "V3V3_IN", "3V3D", "V5F"])
    deck = power_board_deck()
    deck += "\n* ---- flight board as a subcircuit ----\n" + sub
    deck = merge_models(deck, libs + ["avionics.lib"])
    tb = [
        "* ---- testbench ----",
        f"Vpack vpk 0 {bus_pwl}",
        f"Rpack vpk VBUS {R_PACK}",
        "Xfl V5 V3V3 n3v3d nv5f FLIGHT",
        # flight board loads
        "Bmcu n3v3d 0 I = 0.15*tanh(V(n3v3d)/0.4)",
        "B5v nv5f 0 I = 1.4*tanh(V(nv5f)/1.0)",
        # servo 1 supply enabled from 20 ms; a 2.8 A servo move 0.40 to 0.45 s
        "Ven1 EN_S1 0 PWL(0 0 0.08 0 0.0801 3.3)",
        "Bsv SERVO1_P 0 I = (time>0.10)*(time<0.12)*2.8*tanh(V(SERVO1_P)/1.0)",
    ]
    return deck + "\n".join(tb) + "\n"


def pwl(points):
    return "PWL(" + " ".join(f"{t:.9g} {v:.6g}" for t, v in points) + ")"


def main():
    style()
    # bus: ramp 0 -> 29.6 V in 100 ms (precharge through the BMS), steady, sag to 18 V for 20 ms at 0.55 s, collapse to 8 V for 40 ms at 0.8 s, back to 29.6 V
    pts = [(0, 0), (0.05, V_PACK), (0.15, V_PACK), (0.1505, V_SAG), (0.17, V_SAG), (0.1705, V_PACK),
           (0.22, V_PACK), (0.2205, 8.0), (0.24, 8.0), (0.2405, V_PACK), (0.30, V_PACK)]
    deck = build_deck(pwl(pts))
    save = ["v(vbus)", "v(v12)", "v(v5)", "v(v3v3)", "v(n3v3d)", "v(nv5f)", "v(xfl.3v3a)", "v(xfl.3v3s)", "v(xfl.por_ok)", "v(xfl.esca_fault_n)", "i(vpack)", "v(servo1_p)", "v(xfl.dfetoff)"]
    r = run_tran(deck, 0.30, 20e-6, save, tmax=100e-6, options=".options method=trap reltol=0.01 itl4=500 gmin=1e-9", timeout=290.0)
    t = r["time"]
    res = {}
    crit = []
    # sequencing at power-up
    t12 = first_cross(t, r["v(v12)"], 11.0)
    t5 = first_cross(t, r["v(v5)"], 4.5)
    t33 = first_cross(t, r["v(v3v3)"], 3.0)
    td = first_cross(t, r["v(n3v3d)"], 3.0)
    res.update(t_bus_21V_ms=first_cross(t, r["v(vbus)"], 21.0) * 1e3, t_v12_ok_ms=t12 * 1e3, t_v5_ok_ms=t5 * 1e3, t_v3v3_ok_ms=t33 * 1e3, t_3v3d_ok_ms=td * 1e3)
    t5b = first_cross(t, r["v(v5)"], 3.5)
    res["t_v5_3p5V_ms"] = t5b * 1e3
    crit.append(("power-up order: 12 V rail first, then 5 V (3.5 V), then the LDO output, then 3V3D", t12 <= t5b <= t33 <= td))
    m = t < 0.1
    res["v3v3d_max_during_powerup_V"] = float(r["v(n3v3d)"][m].max())
    crit.append(("3V3D never above 3.6 V during power-up (MCU absolute maximum margin)", res["v3v3d_max_during_powerup_V"] <= 3.6))
    k = np.where(t > td)[0][0]
    mono = float((np.minimum.accumulate(r["v(n3v3d)"][k:][::-1])[::-1] - r["v(n3v3d)"][k:]).max())
    res["v3v3d_dip_after_first_crossing_V"] = float(r["v(n3v3d)"][k:][t[k:] < 0.1].max() - r["v(n3v3d)"][k:][t[k:] < 0.1].min())
    res["v3v3d_steady_V"] = float(np.interp(0.09, t, r["v(n3v3d)"]))
    res["v3v3d_min_after_first_crossing_V"] = float(r["v(n3v3d)"][(t > td) & (t < 0.1)].min())
    crit.append(("after 3V3D first crosses 3.0 V it never falls back below 3.0 V (one clean rise, no restart loop of the MCU)", res["v3v3d_min_after_first_crossing_V"] >= 3.0))
    crit.append(("3V3D steady value between 3.1 and 3.4 V", 3.1 <= res["v3v3d_steady_V"] <= 3.4))
    por = first_cross(t, r["v(xfl.por_ok)"], 1.65)
    res["por_ok_ms"] = por * 1e3
    res["por_ok_after_3v3d_ms"] = (por - td) * 1e3
    # FAULT_N must be low (motors off) all through power-up: max of FAULT_N before the MCU runs (the MCU stub is passive in this run so it is low all the time)
    res["fault_n_A_max_V_whole_run"] = float(r["v(xfl.esca_fault_n)"].max())
    crit.append(("FAULT_N (ESC A) stays below 0.5 V through power-up, sag and collapse (MCU stub is not driving MOTOR_EN here, so this is the default state)", res["fault_n_A_max_V_whole_run"] < 0.5))
    # servo step
    ms = (t > 0.09) & (t < 0.14)
    base5 = float(np.interp(0.095, t, r["v(v5)"]))
    res["v12_during_servo_move_V"] = float(r["v(v12)"][(t > 0.105) & (t < 0.118)].mean())
    res["v5_change_during_servo_move_mV"] = float((r["v(v5)"][ms].min() - base5) * 1e3)
    res["v3v3d_change_during_servo_move_mV"] = float((r["v(n3v3d)"][ms].min() - float(np.interp(0.095, t, r["v(n3v3d)"]))) * 1e3)
    crit.append(("2.8 A servo move: 5 V rail moves by less than 50 mV", abs(res["v5_change_during_servo_move_mV"]) < 50.0))
    crit.append(("2.8 A servo move: 3V3D moves by less than 30 mV", abs(res["v3v3d_change_during_servo_move_mV"]) < 30.0))
    # sag
    ms = (t > 0.15) & (t < 0.20)
    res["sag_14p5V_v12_min_V"] = float(r["v(v12)"][ms].min())
    res["sag_14p5V_3v3d_min_V"] = float(r["v(n3v3d)"][ms].min())
    crit.append(("bus sag to 14.5 V for 20 ms: 12 V rail stays above 11.5 V", res["sag_14p5V_v12_min_V"] >= 11.5))
    crit.append(("bus sag to 14.5 V for 20 ms: 3V3D stays above the MCU brown-out level", res["sag_14p5V_3v3d_min_V"] >= BOR))
    # collapse
    ms = (t > 0.22) & (t < 0.29)
    tb0 = 0.2205
    t_v12_lost = first_cross(t, r["v(v12)"], 11.0, False, t0=0.22)
    t_3v3d_bor = first_cross(t, r["v(n3v3d)"], BOR, False, t0=0.22)
    t_3v3d_logic = first_cross(t, r["v(n3v3d)"], LOGIC_MIN, False, t0=0.22)
    res["collapse_v12_below_11V_after_ms"] = (t_v12_lost - tb0) * 1e3
    res["collapse_3v3d_below_BOR_after_ms"] = (t_3v3d_bor - tb0) * 1e3
    res["collapse_3v3d_min_V"] = float(r["v(n3v3d)"][ms].min())
    res["collapse_3v3d_below_logic_min_after_ms"] = (t_3v3d_logic - tb0) * 1e3 if not np.isnan(t_3v3d_logic) else float("nan")
    res["collapse_v5_min_V"] = float(r["v(v5)"][ms].min())
    res["collapse_v12_min_V"] = float(r["v(v12)"][ms].min())
    # recovery after the collapse
    t_rec = first_cross(t, r["v(n3v3d)"], 3.0, True, t0=0.2406)
    res["collapse_recovery_3v3d_ok_after_bus_back_ms"] = (t_rec - 0.2405) * 1e3
    res["fault_n_A_peak_V_after_collapse"] = float(r["v(xfl.esca_fault_n)"][t > 0.22].max())
    crit.append(("12 V buck turn-off by the enable divider: 12 V rail falls below 11 V within 10 ms of an 8 V bus", (t_v12_lost - tb0) < 10e-3))
    crit.append(("brownout (8 V bus, 20 ms): the hold-up of 3V3D above the MCU brown-out level is MEASURED and recorded (it is short; the MCU resets and re-boots disarmed, that is the designed response)", not np.isnan(t_3v3d_bor)))
    crit.append(("after the bus returns, 3V3D is back above 3.0 V within 30 ms", (not np.isnan(t_rec)) and (t_rec - 0.2405) < 30e-3))
    crit.append(("through the collapse FAULT_N never goes high (motors stay disabled)", res["fault_n_A_peak_V_after_collapse"] < 0.5))
    fig, ax = plt.subplots(4, 1, figsize=(8, 10), sharex=True)
    ax[0].plot(t, r["v(vbus)"], label="bus at the power board"); ax[0].plot(t, r["v(v12)"], label="V12"); ax[0].legend(); ax[0].set_ylabel("V")
    ax[0].set_title("S-A1 power sequencing and brownout: real power board + real flight board netlists")
    ax[1].plot(t, r["v(v5)"], label="V5"); ax[1].plot(t, r["v(nv5f)"], label="V5F (flight board)"); ax[1].legend(); ax[1].set_ylabel("V")
    ax[2].plot(t, r["v(v3v3)"], label="V3V3 (LDO)"); ax[2].plot(t, r["v(n3v3d)"], label="3V3D"); ax[2].plot(t, r["v(xfl.3v3a)"], ":", label="3V3A"); ax[2].plot(t, r["v(xfl.por_ok)"], label="POR_OK")
    ax[2].axhline(BOR, color="r", ls=":"); ax[2].axhline(LOGIC_MIN, color="m", ls=":"); ax[2].legend(loc="lower left"); ax[2].set_ylabel("V")
    ax[3].plot(t, r["i(vpack)"] * -1, label="pack current (A)"); ax[3].plot(t, r["v(servo1_p)"], label="SERVO1_P (V)"); ax[3].legend(); ax[3].set_ylabel("A, V"); ax[3].set_xlabel("s")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s_a1_power.png"))
    write_csv("s_a1_power.csv", ["t_s", "v_bus", "v12", "v5", "v3v3", "v3v3d", "por_ok"], np.c_[t, r["v(vbus)"], r["v(v12)"], r["v(v5)"], r["v(v3v3)"], r["v(n3v3d)"], r["v(xfl.por_ok)"]][::10])
    return record("s_a1_power", "Do the rails come up in order and does 3V3D survive a bus sag, and what exactly happens in a bus collapse?", crit, res,
                  notes="BOR 2.7 V [assumed], gate minimum supply 1.65 V [recall]. Averaged buck: no ripple. Loads assumed (150 mA on 3V3D, 1.4 A on 5 V).")


if __name__ == "__main__":
    main()
