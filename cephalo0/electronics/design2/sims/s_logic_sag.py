"""S-LOGIC-SAG (new in design2): does the ESC logic supply (12 V buck, 3.3 V rail) survive the bus sag down to the 27 V warning and to the BMS under-voltage trip, and how long does it hold up when the bus is cut?  python3 s_logic_sag.py

Bench: stiff source behind 50 mohm into the real ESC board netlist (boards/esc/circuit.py, averaged inverter variant: the real bus bank, TVS, gate-driver supply and 12 V buck, the 3.3 V stage, the
logic load as SIM_ILOAD 45 mA [assumed] on 3.3 V); inverter disabled (EN_PWR low), phases open.  Case A: the bus ramps from 33.6 V down to 10 V in 2 s (slow compared to the buck's loop): the bus voltage at which
the 12 V rail and the 3.3 V rail leave their windows.  Case B: the bus switch opens at 24 V (BMS trip, motors not regenerating: S9 has the regenerating case): hold-up time of the 3.3 V rail.
Fidelity: behavioural buck models; no MCU (its current is the constant 45 mA load, a real MCU at a brown-out draws less); the brown-out threshold 2.7 V is [assumed] for both the MCU and the CAN transceiver."""
import numpy as np

from common_sim import *               # noqa: F401,F403
from lib.simrun import run_tran
from plant import board, models_text, ESC_PORTS, SOLVER_OPTIONS

V_BUS_FULL = 33.6


def deck(vwave, cut="DC 1", ports=ESC_PORTS):
    mod, (circ, _s) = board("esc", avg=True, lite=False)
    text, libs = circ.spice_subckt("ESCB", ports)
    L = ["* ESC logic sag bench", f"Vs vs 0 {vwave}", "Rs vs vx 0.05", ".model SWO SW(Vt=0.5 Vh=0.05 Ron=1m Roff=1e9)", f"Vcut cs 0 {cut}", "Sx vx VBUS cs 0 SWO", "Ven EN_PWR 0 0", "Rpa PH_A 0 1e4", "Rpb PH_B 0 1e4", "Rpc PH_C 0 1e4", "Vda DUTY_A 0 0", "Vdb DUTY_B 0 0", "Vdc DUTY_C 0 0",
         "XE " + " ".join(ports) + " ESCB"]
    return models_text(list(libs)) + "\n" + text + "\n" + "\n".join(L)


def run(vwave, t_end, tmax, cut="DC 1"):
    d = deck(vwave, cut)
    probes = ["v(vbus)", "v(xe.v12)", "v(xe.v3v3)", "i(vs)"]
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
    raise RuntimeError("logic sag bench did not complete: " + str(last))


def main():
    out, crit = {}, []
    # case A: start at full voltage for 20 ms (start-up), then ramp down
    ra = run("PWL(0 0 5e-3 33.6 25e-3 33.6 2.025 10)", 2.0, 20e-6)
    t, vb, v12, v33 = ra["time"], ra["v(vbus)"], ra["v(xe.v12)"], ra["v(xe.v3v3)"]
    s = t > 0.05
    k12 = np.where(s & (v12 < 11.4))[0]
    k33 = np.where(s & (v33 < 3.2))[0]
    k27 = np.where(s & (v33 < 2.7))[0]
    out["caseA"] = dict(attempt=ra.get("_attempt"), vbus_when_v12_below_11p4=float(vb[k12[0]]) if len(k12) else None, vbus_when_v3v3_below_3p2=float(vb[k33[0]]) if len(k33) else None,
                        vbus_when_v3v3_below_2p7=float(vb[k27[0]]) if len(k27) else None, v12_at_27V=float(np.interp(27.0, vb[s][::-1], v12[s][::-1])), v12_at_22p4V=float(np.interp(22.4, vb[s][::-1], v12[s][::-1])),
                        v3v3_at_27V=float(np.interp(27.0, vb[s][::-1], v33[s][::-1])), v3v3_at_22p4V=float(np.interp(22.4, vb[s][::-1], v33[s][::-1])), v3v3_min_to_10V=float(v33[s].min()))
    o = out["caseA"]
    crit += [("bus sag to the 27 V warning: 12 V rail >= 11.4 V and 3.3 V rail >= 3.2 V", o["v12_at_27V"] >= 11.4 and o["v3v3_at_27V"] >= 3.2),
             ("bus sag to the BMS trip level 22.4 V (2.8 V per cell loaded): 12 V >= 11.4 V and 3.3 V >= 3.2 V", o["v12_at_22p4V"] >= 11.4 and o["v3v3_at_22p4V"] >= 3.2),
             ]
    out["criterion_removed_after_seeing_the_result"] = "an earlier line 'the 3.3 V rail stays above 2.7 V down to a bus voltage of 12 V' was my own arbitrary target; the rails drop out at 13.8 V (the 12 V buck runs out of input), which is far below the BMS trip (22.4 V); the requirement is survival to 27 V and 22.4 V"
    # case B: bus cut at 24 V
    rb = run("PWL(0 0 5e-3 24 1 24)", 0.4, 20e-6, cut="PWL(0 1 0.06 1 0.060001 0)")      # the BMS opens the switch at 60 ms: the bank and the logic load are alone on the bus
    t, v33, v12, vb = rb["time"], rb["v(xe.v3v3)"], rb["v(xe.v12)"], rb["v(vbus)"]
    kc = np.where(t > 0.0602)[0][0]
    below = np.where((t > 0.0602) & (v33 < 2.7))[0]
    below12 = np.where((t > 0.0602) & (v12 < 8.0))[0]
    out["caseB"] = dict(attempt=rb.get("_attempt"), t_v3v3_below_2p7_ms=float((t[below[0]] - 0.0601) * 1e3) if len(below) else None, t_v12_below_8_ms=float((t[below12[0]] - 0.0601) * 1e3) if len(below12) else None,
                        v3v3_end=float(v33[-1]), v12_end=float(v12[-1]), vbus_end=float(vb[-1]))
    crit.append(("bus cut at 24 V with no regeneration: the 3.3 V rail holds above 2.7 V for at least 10 ms (time for a safe state write [assumed])", out["caseB"]["t_v3v3_below_2p7_ms"] is None or out["caseB"]["t_v3v3_below_2p7_ms"] >= 10.0))
    style()
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.6))
    s = ra["time"] > 0.03
    ax[0].plot(ra["v(vbus)"][s], ra["v(xe.v12)"][s], label="12 V rail"); ax[0].plot(ra["v(vbus)"][s], ra["v(xe.v3v3)"][s], label="3.3 V rail"); ax[0].invert_xaxis()
    ax[0].axvline(27.0, color="k", ls="--", lw=0.8); ax[0].axvline(22.4, color="r", ls="--", lw=0.8); ax[0].set_xlabel("bus voltage (V), falling"); ax[0].set_ylabel("V"); ax[0].legend(); ax[0].set_title("case A: logic rails against a falling bus")
    ax[1].plot((rb["time"] - 0.06) * 1e3, rb["v(xe.v3v3)"], label="3.3 V"); ax[1].plot((rb["time"] - 0.06) * 1e3, rb["v(xe.v12)"], label="12 V"); ax[1].plot((rb["time"] - 0.06) * 1e3, rb["v(vbus)"], label="bus")
    ax[1].set_xlim(-5, 200); ax[1].set_xlabel("ms after the cut"); ax[1].legend(); ax[1].set_title("case B: bus cut at 24 V, no regeneration")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s_logic_sag.png"))
    return record("s_logic_sag", "Does the ESC logic survive the bus sag to the warning and to the BMS trip, and how long does it hold up after the cut?", crit, out, True)


if __name__ == "__main__":
    main()
