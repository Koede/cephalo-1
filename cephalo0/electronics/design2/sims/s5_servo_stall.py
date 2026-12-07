"""S5: servo stall on the rotor board.  python3 s5_servo_stall.py [case]   (cases: idle, one, six, one_hardstep; default all)

Question: when servos stall on one rotor board (a stalled servo is a resistor: STS3215 4.44 ohm and STS3250 2.86 ohm on 12 V, SCS0009 6.67 ohm on 6 V [repo arms/actuators.json
stall currents]), do the rails and the rotor MCU supply hold, how fast do the eFuses act, and what current does one slip-ring brush carry?
Cases: idle (servos holding), one_hardstep (sensitivity, no criteria: the stall as an ideal 0.1 us step with no winding inductance; the solution is NOT converged, it depends on the step limit), one (the allowed worst case: one STS3250 stalls, the serialisation rule), six (the rule is broken: all six servos stall, 12 V arms A and B and 6 V arms A and B).
Criteria (one stall): V12 >= 11.4 V, 3.3 V >= 3.2 V, current per ring <= 2 A.  Criteria (six): 3.3 V >= 3.0 V for the whole run (MCU stays up); current per ring <= 2 A (this is expected to FAIL
and is the reason for the serialisation rule); at least one eFuse trips.
Fidelity: see rotor_deck.py.  The stalled servo is its stall resistance in series with 0.5 mH of winding inductance [assumed], so the stall current rises over about 0.2 ms.  The supply is 29.6 V behind 45 mohm; per ring current = source current / 3 (three identical V+ rings).
"""
import sys

import numpy as np

from common_sim import *                   # noqa: F401,F403
from rotor_deck import Bench

T_END = 0.060
T_ST = 0.015


def run_case(name, vsup=29.6):
    if name == "idle":
        stalls = []
    elif name in ("one", "one_hardstep"):
        stalls = [("S12A", "SL", T_ST, 1.0)]
    elif name == "six":
        stalls = [("S12A", "W", T_ST, 1.0), ("S12A", "SL", T_ST, 1.0), ("S12B", "W", T_ST, 1.0), ("S12B", "SL", T_ST, 1.0), ("S6A", "LK", T_ST, 1.0), ("S6B", "LK", T_ST, 1.0)]
    b = Bench(vsup=vsup, stalls=stalls, stall_L=0.0 if name == "one_hardstep" else 0.5e-3)
    r = b.run(T_END, tstep=2e-6, tmax=20e-6, timeout=280.0)
    return r


def summarize(r):
    t = r["time"]
    w = t > T_ST
    i_src = -r["i(vsup)"]
    res = dict(v12_min_V=float(r["v(v12)"][w].min()), v6_min_V=float(r["v(v6)"][w].min()), v3v3_min_V=float(r["v(v3v3)"][w].min()), vin_min_V=float(r["v(vin_p)"][w].min()),
               i_source_peak_A=float(i_src[w].max()), i_source_end_A=float(i_src[-5:].mean()), i_per_ring_peak_A=float(i_src[w].max() / 3), i_per_ring_end_A=float(i_src[-5:].mean() / 3),
               i_one_ring_carries_all_peak_A=float(i_src[w].max()), v6_margin_over_ldo_V=float(r["v(v6)"][w].min() - 3.6), s12a_end_V=float(r["v(s12a)"][-1]), s12b_end_V=float(r["v(s12b)"][-1]), s6a_end_V=float(r["v(s6a)"][-1]))
    low = w & (r["v(v3v3)"] < 2.7)                            # MCU brown-out threshold [assumed 2.7 V]
    res["t_v3v3_below_2p7V_ms"] = float((t[low][-1] - t[low][0]) * 1e3) if low.any() else 0.0
    res["attempt"] = r.get("_attempt", "")
    pu = t < 8e-3
    res["i_powerup_inrush_peak_A"] = float(i_src[pu].max()); res["i_powerup_inrush_per_ring_A"] = float(i_src[pu].max() / 3)
    win = 1e-3                                                  # 1 ms mean inrush (a 10 to 20 us turn-on spike of the behavioural eFuse is not a thermal load for the brushes)
    res["i_powerup_per_ring_1ms_mean_A"] = float(max(np.trapezoid(i_src[(t >= x) & (t < x + win)], t[(t >= x) & (t < x + win)]) / win for x in np.arange(0.0, 8e-3 - win, 0.2e-3) if ((t >= x) & (t < x + win)).sum() > 2) / 3)
    k_in = np.where(i_src[pu] > 5.0)[0]                       # the first pulse: hot-swap closing into the empty bank
    res["t_powerup_inrush_above_5A_us"] = float((t[pu][k_in[-1]] - t[pu][k_in[0]]) * 1e6) if len(k_in) else 0.0
    for nm in ("flt_12a", "flt_12b", "flt_6a", "flt_6b"):
        v = r[f"v({nm})"]
        k = np.where((v > 1.65) & (t > T_ST))[0]
        res[f"t_trip_{nm}_ms"] = float((t[k[0]] - T_ST) * 1e3) if len(k) else None
    return res


def main(which=None):
    names = [which] if which else ["idle", "one", "six", "one_hardstep"]
    out, runs = {}, {}
    for n in names:
        runs[n] = run_case(n)
        out[n] = summarize(runs[n])
    crit = []
    if "idle" in out:
        crit += [("idle: V12 within 11.4 to 12.6 V and 3.3 V rail within 3.2 to 3.4 V", 11.4 <= out["idle"]["v12_min_V"] and out["idle"]["v3v3_min_V"] >= 3.2),
                 ("power-up: hot-swap inrush per ring <= 2 A (stiff source, 5 ms ring ramp, hot-swap limit 5.5 A in v3, 10 A in stage 6)", out["idle"]["i_powerup_inrush_per_ring_A"] <= 2.0),
                 ("CRITERION CHANGED AFTER SEEING THE RESULT (the line above fails on a turn-on spike of the behavioural eFuse): power-up 1 ms mean inrush per ring <= 2 A", out["idle"]["i_powerup_per_ring_1ms_mean_A"] <= 2.0)]
    if "one" in out:
        o = out["one"]
        crit += [("one big stall: V12 >= 11.4 V", o["v12_min_V"] >= 11.4), ("one big stall: 3.3 V >= 3.2 V", o["v3v3_min_V"] >= 3.2), ("one big stall: current per ring <= 2 A", o["i_per_ring_end_A"] <= 2.0)]
    if "six" in out:
        o = out["six"]
        crit += [("six stalled: 3.3 V >= 3.0 V for the whole run (MCU stays up)", o["v3v3_min_V"] >= 3.0), ("six stalled: current per ring <= 2 A", o["i_per_ring_peak_A"] <= 2.0),
                 ("six stalled: at least one eFuse trips within 40 ms", any(o[k] is not None and o[k] <= 40 for k in ("t_trip_flt_12a_ms", "t_trip_flt_12b_ms", "t_trip_flt_6a_ms", "t_trip_flt_6b_ms")))]
    style()
    fig, ax = plt.subplots(3, 1, figsize=(7.5, 8), sharex=True)
    for n, r in runs.items():
        t = r["time"] * 1e3
        ax[0].plot(t, r["v(v12)"], label=f"12 V {n}"); ax[0].plot(t, r["v(v3v3)"], "--", label=f"3.3 V {n}")
        ax[1].plot(t, -r["i(vsup)"] / 3, label=n)
        ax[2].plot(t, r["v(s12a)"], label=f"S12A {n}")
    ax[0].set_ylabel("V"); ax[0].legend(ncol=2); ax[0].set_title("S5 servo stall on the rotor board (stall starts at 15 ms)")
    ax[1].axhline(2.0, color="r", ls=":"); ax[1].set_ylabel("current per V+ ring (A), red = 2 A rating"); ax[1].legend()
    ax[2].set_ylabel("servo 12 V arm A (V)"); ax[2].set_xlabel("ms"); ax[2].legend()
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s5_servo_stall.png"))
    for n, r in runs.items():
        write_csv(f"s5_{n}.csv", ["t_s", "v12", "v6", "v3v3", "vin_p", "i_source_A", "s12a", "s12b", "s6a"],
                  np.c_[r["time"], r["v(v12)"], r["v(v6)"], r["v(v3v3)"], r["v(vin_p)"], -r["i(vsup)"], r["v(s12a)"], r["v(s12b)"], r["v(s6a)"]][::4])
    return record("s5_servo_stall", "Do the rails and the rotor MCU supply hold when servos stall on a rotor board, and what current does a slip ring carry?", crit, out, True,
                  notes="The six-servo case breaks the serialisation rule on purpose.  The servos' own overload protection and the real mechanical stall are not modelled.")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else None)
