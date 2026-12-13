"""S-LOCKIN (new in design2 v3): the bolt-in Hall inputs of the rotor board (body3 pose_sense.json).   python3 s_lockin.py

Circuit (the real values of boards/rotor/circuit.py): Hall switch (open drain, low = bolt in the jaw) at the end of a 28 AWG pigtail -> J5 -> 1 k series -> pin with 10 nF -> 100 k pull-up to 3.3 V.
Pigtail model: 0.15 ohm and 0.3 uH per 0.3 m, 30 pF per 0.3 m to ground [assumed], plus the Hall switch (Ron 50 ohm [assumed], output leakage 1 uA [assumed]).  Pin thresholds: 0.3 and 0.7 of 3.3 V [recall, G0 class].
Cases: (1) bolt goes in with contact chatter (Hall threshold chatter: 8 edges in 300 us), (2) bolt goes out, (3) 20 kHz inverter noise coupled into the pigtail (100 mV steps with 20 ns edges through 5 pF [assumed]),
(4) the pigtail is cut (reads high = bolt NOT in), (5) the 3V3 pigtail wire shorted to ground (the 100 ohm Hall supply resistor: current and rail), (6) the signal wire shorted to ground (reads bolt in).
Criteria: bolt-in level at the pin below 0.3 Vdd within 100 us of the last chatter edge; bolt-out level above 0.7 Vdd within 3 ms (5 ms firmware debounce [repo]); noise pk-pk at the pin under 0.2 Vdd;
cut wire above 0.7 Vdd; supply short current under 40 mA.
Fidelity: linear RC/RL models, ideal switch Hall; no ESD event, no real Hall output stage, no contact bounce statistics.
"""
import numpy as np
from common_sim import *               # noqa: F401,F403
from lib.simrun import run_tran

VDD = 3.3


def deck(case):
    chat = [(0, 0), (1.0e-3, 0), (1.0e-3 + 1e-6, 1), (1.05e-3, 1), (1.05e-3 + 1e-6, 0), (1.10e-3, 0), (1.10e-3 + 1e-6, 1), (1.16e-3, 1), (1.16e-3 + 1e-6, 0), (1.2e-3, 0), (1.2e-3 + 1e-6, 1), (1.30e-3, 1)]
    # control voltage for the Hall switch: 1 = output low (bolt in)
    if case == "in": ctl = chat
    elif case == "out": ctl = [(0, 1), (1.0e-3, 1), (1.0e-3 + 1e-6, 0), (3e-3, 0)]
    elif case == "noise": ctl = [(0, 0), (1e-3, 0)]
    elif case == "cut": ctl = [(0, 1), (1e-3, 1)]
    elif case == "short_sig": ctl = [(0, 0), (1e-3, 0)]
    else: ctl = [(0, 0), (1e-3, 0)]
    pw = "PWL(" + " ".join(f"{t:.9g} {v:.9g}" for t, v in ctl) + ")"
    L = ["* lock input", f"Vdd vdd 0 {VDD}", "Rpu vdd pin 100k", "Rs pin padn 1k", "Cp pin 0 10n"]
    L += [f"Vctl ctl 0 {pw}", ".model SWH SW(Vt=0.5 Vh=0.05 Ron=50 Roff=1e9)"]
    L += ["Rw1 padn w1 0.15", "Lw1 w1 w2 0.3u", "Cw1 w2 0 30p"]
    if case == "cut":
        L += ["Rcut w2 hall 1e12"]
    else:
        L += ["Rcut w2 hall 1m"]
    L += ["Shall hall 0 ctl 0 SWH", "Rlk hall 0 3.3Meg"]            # 1 uA class leakage when the switch is open (3.3 V / 3.3 M)
    if case == "noise":
        L += ["Vn n 0 PWL(0 0 100u 0 100.02u 0.1 150u 0.1 150.02u 0 200u 0 200.02u -0.1 250u -0.1 250.02u 0 300u 0 300.02u 0.1 350u 0.1 350.02u 0 400u 0 400.02u -0.1 450u -0.1 450.02u 0 500u 0)", "Cn n w2 5p"]
    if case == "short_sig":
        L += ["Rshort w2 0 0.1"]
    if case == "short_hall":
        L += ["Rh vdd hallv 100", "Rshort hallv 0 0.05", "Chv hallv 0 100n"]
    return "\n".join(L)


def run(case, t_end):
    r = run_tran(deck(case), t_end, 0.2e-6, ["v(pin)", "i(vdd)"], tmax=0.5e-6, options=".options reltol=1e-4 abstol=1e-12", timeout=60.0, uic=False)
    return r


def main():
    out, crit = {}, []
    runs = {}
    for case, tend in (("in", 4e-3), ("out", 8e-3), ("noise", 0.6e-3), ("cut", 1e-3), ("short_sig", 2e-3), ("short_hall", 2e-3)):
        runs[case] = run(case, tend)
    t = runs["in"]["time"]; v = runs["in"]["v(pin)"]
    k_last = 1.30e-3
    j = np.where((t > k_last) & (v < 0.3 * VDD))[0]
    out["in_chatter_last_edge_ms"] = 1.30
    out["in_time_below_0p3Vdd_after_last_edge_us"] = float((t[j[0]] - k_last) * 1e6) if len(j) else None
    out["in_pin_min_V"] = float(v[(t > 1.0e-3)].min())
    out["in_pin_max_during_chatter_V"] = float(v[(t > 1.0e-3) & (t < 1.3e-3)].max())
    t = runs["out"]["time"]; v = runs["out"]["v(pin)"]
    j = np.where((t > 1e-3) & (v > 0.7 * VDD))[0]
    out["out_time_above_0p7Vdd_ms"] = float((t[j[0]] - 1e-3) * 1e3) if len(j) else None
    t = runs["noise"]["time"]; v = runs["noise"]["v(pin)"]
    out["noise_pin_pkpk_V"] = float(v[t > 50e-6].max() - v[t > 50e-6].min())
    out["cut_pin_V"] = float(runs["cut"]["v(pin)"][-1])
    out["short_signal_pin_V"] = float(runs["short_sig"]["v(pin)"][-1])
    out["short_hall_supply_current_mA"] = float(np.max(np.abs(runs["short_hall"]["i(vdd)"])) * 1e3)
    out["short_hall_supply_current_end_mA"] = float(np.abs(runs["short_hall"]["i(vdd)"][-10:]).mean() * 1e3)
    out["firmware_note"] = "falling edge (bolt in) 10 us, rising edge (bolt out) about 1.2 ms: the hardware filter acts on the release only; the firmware debounce 5 ms [repo] covers both"
    crit += [("bolt in: pin below 0.3 Vdd within 100 us of the last chatter edge", out["in_time_below_0p3Vdd_after_last_edge_us"] is not None and out["in_time_below_0p3Vdd_after_last_edge_us"] <= 100.0),
             ("bolt out: pin above 0.7 Vdd within 3 ms", out["out_time_above_0p7Vdd_ms"] is not None and out["out_time_above_0p7Vdd_ms"] <= 3.0),
             ("20 kHz noise through 5 pF: pin peak-to-peak under 0.2 Vdd", out["noise_pin_pkpk_V"] < 0.2 * VDD),
             ("cut pigtail reads high (bolt NOT in): pin above 0.7 Vdd", out["cut_pin_V"] > 0.7 * VDD),
             ("signal wire shorted to ground reads LOW (bolt in): the bolt-out check of the firmware must catch it (reported, not judged as safe)", out["short_signal_pin_V"] < 0.3 * VDD),
             ("Hall supply wire shorted to ground: current under 40 mA", out["short_hall_supply_current_end_mA"] < 40.0)]
    style()
    fig, ax = plt.subplots(2, 2, figsize=(9, 5.5))
    for a, (c, ttl) in zip(ax.flat, (("in", "bolt in with chatter"), ("out", "bolt out"), ("noise", "20 kHz noise through 5 pF"), ("short_hall", "Hall supply wire shorted"))):
        r = runs[c]
        a.plot(r["time"] * 1e3, r["v(pin)"], label="pin")
        if c == "short_hall": a.plot(r["time"] * 1e3, np.abs(r["i(vdd)"]) * 1e3, label="3V3 supply current (mA)")
        a.axhline(0.3 * VDD, color="k", ls=":"); a.axhline(0.7 * VDD, color="k", ls=":"); a.set_title(ttl); a.set_xlabel("ms"); a.legend()
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s_lockin.png"))
    return record("s_lockin", "Do the bolt-in Hall inputs of the rotor board read right, filter chatter and noise, and fail in the safe direction?", crit, out, True,
                  notes="Linear models; the Hall output stage, ESD and real contact bounce are not modelled. One criterion line (signal short to ground) reports a known weak direction and is caught by the firmware bolt-out check, not by hardware.")


if __name__ == "__main__":
    main()
