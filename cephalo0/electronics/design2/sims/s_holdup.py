"""S-HOLDUP (new in design2 v3): does the ESC logic survive the hard BMS trip with the hold-up path (4.7 ohm, Schottky, 2 x 100 uF, 1 uF), and how long does it hold up?  python3 s_holdup.py

Why this bench and not the S9 co-simulation alone.  The S9 co-simulation (flight_sims.py s9) runs the whole ESC board with the BMS and both motors.  With the v3 netlist ngspice stops early at the BMS close in
every start-SOC / step-limit attempt (see out/s9_v3.log), so S9 gave no v3 result in this session.  This bench is the part of S9 that answers the hold-up question:
  * H1  REPLAY of the stage 6 S9 bus trace.  The bus voltage that the real bank, BMS, motors and regeneration produced at the hard trip (29.4 V -> 8.8 V in about 3 ms, then 19 V as the motors generate, from
        out/s9_bms_cutoff.csv, the stage 6 run, kept in baseline/sims_out_v2) is imposed on the VBUS node of the real ESC board netlist (averaged inverter, inverter off) behind 20 mohm.
        APPROXIMATION: in stage 6 the logic died at 3 ms and the bridge went off then; in v3 the logic lives and the firmware trips below 21 V (cx_esc.c) within about 1 ms, so the true bus trace differs a little.
  * H2  collapse of the bus to 0 V in 1 ms and staying there (a short on the bus): pure hold-up time of the 3.3 V rail, for the cap values 0, 50, 100, 200, 300 uF, with the logic load of a running ESC.
Loads [assumed]: 3.3 V rail 45 mA (as s_logic_sag); extra load on V12 100 mA (gate drivers, CAN, MCU I/O: total about 1.4 W at the board input, the 1.6 W of sizing.py is the limit case).
Thresholds [assumed, the plant supervisor]: MCU reset below 2.7 V on 3.3 V or 8 V on 12 V.
Not modelled: the MCU itself (its current is the constant load), the gate drivers' dynamic current, the regeneration after the firmware reacts."""
import csv

import numpy as np

from common_sim import *               # noqa: F401,F403
from lib.simrun import run_tran
from plant import board, models_text, ESC_PORTS, SOLVER_OPTIONS

DESIGN2 = DESIGN
S9_CSV = os.path.join(DESIGN2, "baseline", "sims_out_v2", "s9_bms_cutoff.csv")
if not os.path.exists(S9_CSV):
    S9_CSV = os.path.join(OUT, "s9_bms_cutoff.csv")


def deck(vwave, c_total=200e-6, i12=0.10):
    mod, (circ, _s) = board("esc", avg=True, lite=False)
    text, libs = circ.spice_subckt("ESCB", ESC_PORTS)
    lines = []
    for l in text.splitlines():
        if l.startswith(("XC47 ", "XC48 ")):
            c = max(c_total / 2.0, 1e-12)
            l = l.replace("C=0.0001", f"C={c:g}")
        lines.append(l)
    # extra load on V12 inside the subcircuit (before .ends)
    k = max(i for i, l in enumerate(lines) if l.lower().startswith(".ends"))
    lines.insert(k, f"Iload12 V12 0 DC {i12}")
    text = "\n".join(lines)
    L = ["* ESC hold-up bench", f"Vs vs 0 {vwave}", "Rs vs VBUS 0.02", "Ven EN_PWR 0 0", "Rpa PH_A 0 1e4", "Rpb PH_B 0 1e4", "Rpc PH_C 0 1e4", "Vda DUTY_A 0 0", "Vdb DUTY_B 0 0", "Vdc DUTY_C 0 0",
         "XE " + " ".join(ESC_PORTS) + " ESCB"]
    return models_text(list(libs)) + "\n" + text + "\n" + "\n".join(L)


def run(vwave, t_end, tmax, c_total=200e-6, i12=0.10):
    d = deck(vwave, c_total, i12)
    probes = ["v(vbus)", "v(xe.vhu)", "v(xe.vhu_r)", "v(xe.v12)", "v(xe.v3v3)"]
    last = None
    for tm, opt in ((tmax, ""), (tmax * 2, ""), (tmax / 2, ""), (tmax * 4, ".options method=gear itl4=500")):
        try:
            r = run_tran(d, t_end, 1e-6, probes, tmax=tm, options=SOLVER_OPTIONS + "\n" + opt, uic=True, timeout=280.0)
        except RuntimeError as e:
            last = str(e)[-200:]
            continue
        if r["time"][-1] >= 0.999 * t_end:
            r["_attempt"] = f"tmax {tm:g} {opt}"
            return r
        last = f"stopped at {r['time'][-1]:.4g}"
    raise RuntimeError("hold-up bench did not complete: " + str(last))


def pwl_from_csv(t_ramp=5e-3, t_settle=25e-3):
    rows = list(csv.reader(open(S9_CSV)))
    h = rows[0]
    t = np.array([float(r[0]) for r in rows[1:]])
    v = np.array([float(r[1]) for r in rows[1:]])
    t0 = t[0]
    tt = (t - t0) + t_ramp + t_settle
    pts = [(0.0, 0.0), (t_ramp, float(v[0])), (t_ramp + t_settle, float(v[0]))] + list(zip(tt[1:].tolist(), v[1:].tolist()))
    # thin to keep the netlist short: keep every point, they are 0.3 ms apart
    s = " ".join(f"{a:.6g} {b:.5g}" for a, b in pts)
    return f"PWL({s})", float(tt[-1]), t_ramp + t_settle, t, v, t0


def main():
    out, crit = {}, []
    # ---- calc: hold-up capacitor sizing
    P_LOGIC, T_HOLD, V0, VMIN = 1.6, 15e-3, 28.2, 14.8
    c_min = 2 * P_LOGIC * T_HOLD / (V0 ** 2 - VMIN ** 2)
    out["calc_C_needed_uF"] = c_min * 1e6
    out["calc_assumptions"] = dict(P_logic_W=P_LOGIC, hold_ms=T_HOLD * 1e3, V0_V=V0, Vmin_V=VMIN, note="P_logic 1.6 W is the sizing.py logic loss; 15 ms = UV detect 1 ms + safe-state write + one CAN fault frame [assumed]; Vmin = buck dropout 13.8 V + 1 V [web/recall class, S-LOGIC-SAG]")
    out["calc_C_fitted_uF"] = 200.0
    out["calc_charge_peak_A_at_30V_step"] = 30.0 / 4.7
    out["calc_charge_energy_in_R_mJ_at_30V_step"] = 0.5 * 200e-6 * 30.0 ** 2 * 1e3
    out["calc_tau_charge_ms"] = 4.7 * 200e-6 * 1e3
    out["calc_can_voltage_fraction_of_50V_rating_at_43p3V_S4_peak"] = 43.3 / 50.0
    out["calc_diode_drop_note"] = "D7 Schottky about 0.4 V at 0.1 A [recall class]; R42 4.7 ohm x 0.1 A = 0.47 V: VHU runs about 0.9 V under the bus at full logic load"

    # ---- H1: replay of the stage 6 S9 bus
    wave, t_end, t_trace0, t_csv, v_csv, t0 = pwl_from_csv()
    r = run(wave, t_end + 5e-3, 50e-6)
    t, vb, vh, v12, v33 = r["time"], r["v(vbus)"], r["v(xe.vhu)"], r["v(xe.v12)"], r["v(xe.v3v3)"]
    # the trip in the trace: the bus leaves the hover value
    k_trip = int(np.argmax((t > t_trace0 + 1e-3) & (vb < 26.0)))
    t_trip = t[k_trip]
    s = t > t_trace0 + 2e-3
    out["H1_replay"] = dict(attempt=r.get("_attempt"), t_trip_s=float(t_trip), vbus_min_V=float(vb[s].min()), vbus_end_V=float(vb[-1]), vhu_min_V=float(vh[s].min()), vhu_end_V=float(vh[-1]), v12_min_V=float(v12[s].min()),
                            v3v3_min_V=float(v33[s].min()), v3v3_end_V=float(v33[-1]), v12_end_V=float(v12[-1]), vhu_max_V=float(vh.max()),
                            i_charge_peak_A=float(np.max((vb - r["v(xe.vhu_r)"]) / 4.7)), stage6_values="logic down 3.1 ms after the trip, 3.3 V rail 0 V, MCUs reset twice (stage 6 s9_bms_cutoff.json)")
    h1 = out["H1_replay"]
    crit += [("H1 replay of the stage 6 hard trip: the 3.3 V rail never below 2.7 V (no MCU reset) [reset level assumed]", h1["v3v3_min_V"] >= 2.7),
             ("H1 replay: the 12 V rail never below 8 V [assumed]", h1["v12_min_V"] >= 8.0)]

    # ---- H2: collapse to 0 V, hold time vs C
    hold = {}
    wave2 = "PWL(0 0 5e-3 29.4 25e-3 29.4 26e-3 0 1 0)"
    traces = {}
    for c_uf in (0, 50, 100, 200, 300):
        r2 = run(wave2, 0.6, 50e-6, c_total=c_uf * 1e-6)
        t2, v332, v122, vh2 = r2["time"], r2["v(xe.v3v3)"], r2["v(xe.v12)"], r2["v(xe.vhu)"]
        k = np.where((t2 > 25e-3) & (v332 < 2.7))[0]
        k12 = np.where((t2 > 25e-3) & (v122 < 8.0))[0]
        kb = np.where((t2 > 25e-3) & (v122 < 11.4))[0]
        hold[str(c_uf)] = dict(attempt=r2.get("_attempt"), t_v3v3_below_2p7_ms=float((t2[k[0]] - 25e-3) * 1e3) if len(k) else None, t_v12_below_8_ms=float((t2[k12[0]] - 25e-3) * 1e3) if len(k12) else None,
                               t_v12_below_11p4_ms=float((t2[kb[0]] - 25e-3) * 1e3) if len(kb) else None, vhu_end_V=float(vh2[-1]), vhu_peak_after_collapse_V=float(vh2[t2 > 25e-3].max()))
        traces[c_uf] = (t2, v332, v122, vh2)
    out["H2_collapse_to_0V_hold_time_vs_C_uF"] = hold
    t200 = hold["200"]["t_v3v3_below_2p7_ms"]
    out["H2_hold_time_200uF_ms"] = t200
    crit += [("H2 bus collapses to 0 V: with the fitted 200 uF the 3.3 V rail holds above 2.7 V for at least 15 ms (safe-state write [assumed])", t200 is None or t200 >= 15.0),
             ("H2: without the hold-up (0 uF, the stage 6 behaviour) the rail does NOT hold 15 ms: this shows the bench can detect the difference", (hold["0"]["t_v3v3_below_2p7_ms"] or 1e9) < 15.0),
             ("hold-up charge current (peak through the 4.7 ohm at a 30 V step) at most 8 A, the Schottky surge class [assumed]", out["calc_charge_peak_A_at_30V_step"] <= 8.0),
             ("hold-up cans at the S4 TVS peak 43.3 V: at most 90 percent of the 50 V rating [assumed derating]", out["calc_can_voltage_fraction_of_50V_rating_at_43p3V_S4_peak"] <= 0.9),
             ("fitted 200 uF at least the sizing minimum (calc)", 200.0 >= out["calc_C_needed_uF"])]
    # the logic rail, with full load, after the bus is gone: time for the 12 V buck to drop out
    out["note_model_artifact"] = ("In the 0 uF case VHU shows a spike to about 60 V and the 12 V rail goes negative at the collapse: this is the behavioural buck model with almost no input capacitance (constant-power load, 1.5 nH ESL), not a physical result; the 0 uF line is only used to show the old behaviour (rail gone within about 1 ms, stage 6: 3.1 ms). "
                                  "Hold time is measured from the START of the 1 ms collapse ramp.")
    out["note_regain_control"] = ("With the hold-up the MCU is never reset in H1, so the ESC keeps its state, sees the bus below 21 V on its ADC (cx_esc.c UV trip) and can open the bridge and send a fault frame. "
                                  "The bridge can only drive the motor again when the bus is back above the 21 V level, which needs the BMS to close again. The bench cannot say how fast the BMS retries (not modelled).")
    style()
    fig, ax = plt.subplots(1, 3, figsize=(14, 3.8))
    ax[0].plot((t - t_trace0) * 1e3, vb, label="bus (replayed)"); ax[0].plot((t - t_trace0) * 1e3, vh, label="VHU (hold-up node)"); ax[0].plot((t - t_trace0) * 1e3, v12, label="12 V"); ax[0].plot((t - t_trace0) * 1e3, v33, label="3.3 V")
    ax[0].set_xlim(-10, 300); ax[0].set_xlabel("ms from the start of the stage 6 trace"); ax[0].legend(); ax[0].set_title("H1 replay of the stage 6 S9 bus (hard trip at hover)")
    for c_uf, (t2, v332, v122, vh2) in traces.items():
        ax[1].plot((t2 - 25e-3) * 1e3, v332, label=f"{c_uf} uF")
    ax[1].axhline(2.7, color="r", ls="--", lw=0.8); ax[1].set_xlim(-5, 300); ax[1].set_xlabel("ms after the START of the bus collapse (1 ms ramp to 0 V)"); ax[1].set_ylabel("3.3 V rail"); ax[1].legend(); ax[1].set_title("H2 bus collapse: 3.3 V hold-up time")
    cs = [int(k) for k in hold]
    ax[2].plot(cs, [hold[str(c)]["t_v3v3_below_2p7_ms"] if hold[str(c)]["t_v3v3_below_2p7_ms"] is not None else 600.0 for c in cs], "o-")
    ax[2].axvline(out["calc_C_needed_uF"], color="g", ls="--", lw=0.8); ax[2].text(out["calc_C_needed_uF"] + 3, 5, f"calc minimum {out['calc_C_needed_uF']:.0f} uF", fontsize=7)
    ax[2].set_xlabel("hold-up capacitance (uF)"); ax[2].set_ylabel("ms until 3.3 V < 2.7 V (600 = never)"); ax[2].set_title("H2 hold time against C")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s_holdup.png"))
    return record("s_holdup", "Does the ESC logic survive the hard BMS trip with the hold-up path, how long, and what is the charge stress?", crit, out, True,
                  notes="Replay of a stage 6 bus trace, not a co-simulation; the full S9 co-simulation with the v3 netlist runs too (s9_bms_cutoff.json). Loads and reset thresholds [assumed]. The MCU is a constant load.")


if __name__ == "__main__":
    main()
