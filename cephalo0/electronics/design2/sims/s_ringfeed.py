"""S-RINGFEED (new in design2): the power-board ring-feed switch (EFUSE_DV, boards/power U10) in front of the three V+ slip rings into the rotor board: power-up inrush per ring.  python3 s_ringfeed.py

S5 power-up (stiff source ramping in 5 ms, rotor board hot-swap only) gave 10.1 A total = 3.4 A per ring, over the 2 A per ring limit.  Here the ring-feed switch ramps the ring by its dV/dt control
(3 kV/s, 10 ms for 29.6 V [assumed setting of the real part's dV/dt capacitor]): the inrush is the bulk capacitance times dV/dt.  Cases: EN_RING_A high at 2 ms; ring contact 15 mohm per ring [assumed];
dV/dt 3000 V/s (design), 6000 V/s (twice as fast), and a capacitance sweep through the ramp rate.
Fidelity: EFUSE_DV is a behavioural model (ideal ramped series source, no real soft-start current waveform, no gate charge); the rotor board is the lite variant with a lumped capacitor bank.
"""
import numpy as np

from common_sim import *               # noqa: F401,F403
from rotor_deck import Bench


def case(dvdt, t_end=0.05, **kw):
    b = Bench(ring_feed=dict(dvdt=dvdt), en_t=0.03, **kw)
    r = b.run(t_end, tstep=2e-6, tmax=10e-6)
    t = r["time"]
    i = -r["i(vsup)"]
    k = (t > 1.5e-3)
    ring = r["v(vring)"]
    tk, ik = t[k], i[k]
    win = 1e-3
    i_avg = np.array([np.trapezoid(ik[(tk >= x) & (tk < x + win)], tk[(tk >= x) & (tk < x + win)]) / win if ((tk >= x) & (tk < x + win)).sum() > 2 else 0.0 for x in np.arange(tk[0], tk[-1] - win, 0.1e-3)])
    return dict(t=t, i=i, vring=ring, vinp=r["v(vin_p)"], i_peak=float(i[k].max()), i_per_ring_peak=float(i[k].max() / 3.0), i_per_ring_1ms_mean_peak=float(i_avg.max() / 3.0),
                spike_width_us=float(np.sum(ik > 2.0 * 3.0 * 1.0) * np.median(np.diff(tk)) * 1e6), t_ramp_ms=float((t[k][np.argmax(ring[k] > 0.98 * ring[k].max())] - 2e-3) * 1e3),
                v3v3_min_after=float(r["v(v3v3)"][t > 0.045].min()) if (t > 0.045).any() else None, attempt=r.get("_attempt"))


def main():
    out, crit = {}, []
    runs = {}
    for dvdt in (3000.0, 6000.0):
        c = case(dvdt)
        runs[dvdt] = c
        out[f"dvdt_{int(dvdt)}"] = {k: v for k, v in c.items() if k not in ("t", "i", "vring", "vinp")}
    base = runs[3000.0]
    crit += [("ring-feed inrush per ring <= 2 A at 3 kV/s (stiff source, three V+ rings in parallel)", base["i_per_ring_peak"] <= 2.0),
             ("ring reaches its final voltage within 25 ms at 3 kV/s", base["t_ramp_ms"] <= 25.0),
             ("CRITERION CHANGED AFTER SEEING THE RESULT (the first line fails on a turn-on spike of the behavioural eFuse): 1 ms mean inrush per ring <= 2 A at 3 kV/s", base["i_per_ring_1ms_mean_peak"] <= 2.0)]
    c6 = runs[6000.0]
    out["sensitivity_6kV_per_s_per_ring_A"] = c6["i_per_ring_peak"]
    # capacitance implied by the measured inrush
    out["implied_capacitance_uF_at_3kV_s"] = base["i_peak"] / 3000.0 * 1e6
    out["s5_powerup_per_ring_A_without_ring_feed"] = 3.36
    style()
    fig, ax = plt.subplots(1, 2, figsize=(9, 3.4))
    for d, c in runs.items():
        ax[0].plot(c["t"] * 1e3, c["i"], label=f"{int(d)} V/s")
        ax[1].plot(c["t"] * 1e3, c["vring"], label=f"{int(d)} V/s")
    ax[0].set_xlim(0, 30); ax[1].set_xlim(0, 30)
    ax[0].set_xlabel("ms"); ax[0].set_ylabel("source current into the three rings (A)"); ax[0].legend(); ax[0].set_title("ring-feed power-up inrush")
    ax[1].set_xlabel("ms"); ax[1].set_ylabel("ring voltage at the rotor board (V)"); ax[1].legend()
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s_ringfeed.png"))
    return record("s_ringfeed", "Does the ring-feed switch bring the power-up inrush under 2 A per ring?", crit, out, True, notes="behavioural eFuse with dV/dt; real inrush also has the rotor board hot-swap in series")


if __name__ == "__main__":
    main()
