"""S8: a short on a servo supply.  python3 s8_short.py

Cases on the rotor board: (a) hard short (10 mohm) at the arm A 12 V connector, behind the eFuse (limit 5.0 A, 20 ms latch); (b) hard short at the arm A 6 V connector (limit 1.5 A);
(c) short on the board's 12 V rail itself (V12, in front of the eFuses, 10 mohm): this is the case the eFuses cannot help with.
Question: how far do the rails sag, does the rotor MCU (3.3 V) stay up, how long until the eFuse opens, what current flows in the rings?
Criteria: (a) and (b): 3.3 V >= 3.0 V throughout, the eFuse latches within 25 ms, source current per ring <= 2 A in steady state after the latch; (c) is REPORTED against the same criteria.
Fidelity: see rotor_deck.py; the buck is the averaged behavioural model with current limit and constant-current collapse (no hiccup, no thermal shutdown); a real short has inductance and an arc.
"""
import numpy as np

from common_sim import *                   # noqa: F401,F403
from rotor_deck import Bench

T0 = 0.015
T_END = 0.060


def run_case(name):
    if name == "a_12V_connector":
        sh = [("S12A", T0, 1.0, 0.010)]
    elif name == "b_6V_connector":
        sh = [("S6A", T0, 1.0, 0.010)]
    elif name == "c_12V_rail":
        sh = [("V12", T0, 1.0, 0.010)]
    return Bench(shorts=sh).run(T_END, tstep=2e-6, tmax=20e-6, timeout=280.0)


def summarize(r):
    t = r["time"]
    w = t > T0
    i_src = -r["i(vsup)"]
    res = dict(v12_min_V=float(r["v(v12)"][w].min()), v6_min_V=float(r["v(v6)"][w].min()), v3v3_min_V=float(r["v(v3v3)"][w].min()), vin_min_V=float(r["v(vin_p)"][w].min()),
               i_source_peak_A=float(i_src[w].max()), i_source_end_A=float(i_src[-5:].mean()), i_per_ring_peak_A=float(i_src[w].max() / 3), i_per_ring_end_A=float(i_src[-5:].mean() / 3),
               v12_end_V=float(r["v(v12)"][-1]), v3v3_end_V=float(r["v(v3v3)"][-1]))
    for nm in ("flt_12a", "flt_6a"):
        v = r[f"v({nm})"]
        k = np.where((v > 1.65) & (t > T0))[0]
        res[f"t_trip_{nm}_ms"] = float((t[k[0]] - T0) * 1e3) if len(k) else None
    return res


def main():
    names = ["a_12V_connector", "b_6V_connector", "c_12V_rail"]
    runs = {n: run_case(n) for n in names}
    out = {n: summarize(r) for n, r in runs.items()}
    crit = []
    for n in names[:2]:
        o = out[n]
        key = "t_trip_flt_12a_ms" if n.startswith("a") else "t_trip_flt_6a_ms"
        crit += [(f"{n}: 3.3 V stays >= 3.0 V", o["v3v3_min_V"] >= 3.0), (f"{n}: the eFuse latches within 25 ms", o[key] is not None and o[key] <= 25.0),
                 (f"{n}: current per ring <= 2 A after the latch", o["i_per_ring_end_A"] <= 2.0)]
    o = out["c_12V_rail"]
    crit += [("c_12V_rail: 3.3 V stays >= 3.0 V (short in front of the eFuses)", o["v3v3_min_V"] >= 3.0), ("c_12V_rail: current per ring <= 2 A", o["i_per_ring_end_A"] <= 2.0)]
    style()
    fig, ax = plt.subplots(3, 1, figsize=(7.5, 8), sharex=True)
    for n, r in runs.items():
        t = r["time"] * 1e3
        ax[0].plot(t, r["v(v12)"], label=f"12 V {n}"); ax[1].plot(t, r["v(v3v3)"], label=n); ax[2].plot(t, -r["i(vsup)"] / 3, label=n)
    ax[0].set_ylabel("12 V rail (V)"); ax[0].legend(fontsize=6); ax[0].set_title("S8 short circuit on a servo supply (short at 15 ms)")
    ax[1].set_ylabel("3.3 V rail (V)"); ax[2].axhline(2.0, color="r", ls=":"); ax[2].set_ylabel("current per ring (A)"); ax[2].set_xlabel("ms"); ax[2].legend(fontsize=6)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s8_short.png"))
    return record("s8_short", "What does a short on a servo supply do to the rails, the MCU and the slip rings, and who clears it?", crit, out, True)


if __name__ == "__main__":
    main()
