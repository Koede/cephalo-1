"""S6: slip ring dropout.  python3 s6_ring_dropout.py   (8 runs)

Question: when all three V+ rings lose contact for 1 ms or 10 ms, do the 12 V rail (servo bus supply), the 3.3 V rotor MCU rail and the buck survive, and how large is the recharge
inrush from the rings when the contact returns?  Compared: idle and one stalled STS3250 (the allowed worst case), without and with load shedding (the rotor MCU opens the two
12 V eFuses within 100 us when VIN_P falls below 20 V and closes them again when the input is back).
Criteria: 3.3 V never below 3.0 V (the MCU keeps running); 12 V never below 11.0 V for 1 ms drops (servo bus rail), no limit for 10 ms with shedding because the servos are off then;
source current after the contact returns <= 11 A (the 10 A hot-swap limit plus the load).
Fidelity: see rotor_deck.py.  The dropout is an ideal open of all three V+ rings.  Contact bounce shorter than a microsecond is not resolved at 2 us time step.
"""
import numpy as np

from common_sim import *                   # noqa: F401,F403
from rotor_deck import Bench

T_DROP = 0.020
SCEN = [(tl, load, shed) for tl in (1e-3, 10e-3) for load in ("idle", "one") for shed in (False, True)]


def run_one(tl, load, shed):
    stalls = [("S12A", "SL", 0.010, 1.0)] if load == "one" else []
    b = Bench(drops=[(T_DROP, tl, (1, 2, 3))], stalls=stalls, shed=shed)
    r = b.run(T_DROP + tl + 0.012, tstep=2e-6, tmax=20e-6, timeout=280.0)
    return r


def summarize(r, tl):
    t = r["time"]
    w = (t > T_DROP) & (t < T_DROP + tl + 0.010)
    after = t > T_DROP + tl
    i_src = -r["i(vsup)"]
    return dict(vin_min_V=float(r["v(vin_p)"][w].min()), v12_min_V=float(r["v(v12)"][w].min()), v3v3_min_V=float(r["v(v3v3)"][w].min()), v6_min_V=float(r["v(v6)"][w].min()),
                inrush_peak_A=float(i_src[after].max()), v12_end_V=float(r["v(v12)"][-1]), v3v3_end_V=float(r["v(v3v3)"][-1]), s12a_end_V=float(r["v(s12a)"][-1]))


def main():
    out, runs = {}, {}
    crit = []
    for (tl, load, shed) in SCEN:
        key = f"{int(tl * 1e3)}ms_{load}_{'shed' if shed else 'noshed'}"
        r = run_one(tl, load, shed)
        runs[key] = r
        out[key] = summarize(r, tl)
        o = out[key]
        crit.append((f"{key}: 3.3 V stays >= 3.0 V", o["v3v3_min_V"] >= 3.0))
        crit.append((f"{key}: inrush after the contact returns <= 11 A", o["inrush_peak_A"] <= 11.0))
        if tl <= 1e-3:
            crit.append((f"{key}: 12 V stays >= 11.0 V", o["v12_min_V"] >= 11.0))
    style()
    fig, ax = plt.subplots(3, 1, figsize=(7.5, 8), sharex=True)
    for key, r in runs.items():
        if not key.startswith("10ms"):
            continue
        t = (r["time"] - T_DROP) * 1e3
        ax[0].plot(t, r["v(vin_p)"], label=key)
        ax[1].plot(t, r["v(v12)"], label=key)
        ax[2].plot(t, r["v(v3v3)"], label=key)
    ax[0].set_ylabel("rotor board input (V)"); ax[0].legend(fontsize=6); ax[0].set_title("S6 slip ring dropout, 10 ms (all three V+ rings open at t = 0)")
    ax[1].set_ylabel("12 V rail (V)"); ax[2].set_ylabel("3.3 V rail (V)"); ax[2].set_xlabel("ms after the dropout begins")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s6_ring_dropout.png"))
    return record("s6_ring_dropout", "Do the 12 V rail and the rotor MCU survive a 1 ms and a 10 ms slip ring dropout, with and without load shedding, and how big is the recharge inrush?", crit, out, True)


if __name__ == "__main__":
    main()
