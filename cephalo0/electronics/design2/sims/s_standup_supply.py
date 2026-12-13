"""S-STANDUP-SUPPLY (new in design2 v3): can the rotor board v3 supply the stand-up?   python3 s_standup_supply.py [case]

Question (cosim D1): the stand-up puts two arms of one rotor board in motion at once.  The firmware v2 budget (11 A, sum of STALL currents) serialises that.  Here the rotor board v3
(boards/rotor: 12 V buck 12 A class, hot-swap 5.5 A, arm eFuses 5.0 A) is loaded with the servo current of both arms of one board as constant-current loads on S12A and S12B
(a servo under a torque limit is a current source to first order; a load that falls with the rail below 4 V, as in rotor_deck HOLD):
  budget     : both arms at the v3 torque-limited stall current, 2 x 4.14 A = 8.28 A  (the number the firmware may use: sims/s_budget.py)
  plant_peak : both arms at the plant stand-up peak of rotor A, 3.7 A + 3.3 A = 7.0 A  (sims/s_standup_current.py, physics S2 sync)
  stall_sum  : both arms at the firmware v2 stall sum, 2 x 6.9 A = 13.8 A  (what cosim D1 said the stand-up needs)
Each at the pack voltage 29.6 V and 26.4 V (the lowest pack voltage the flight rules allow a stand-up at).  Load applied at 15 ms, run to 70 ms.
Criteria for budget and plant_peak: V12 >= 11.4 V, 3.3 V rail >= 3.2 V, VIN_P >= 22 V (the hardware shed does not act), no eFuse fault, ring current <= 1.6 A per V+ ring (80 % of 2 A).
stall_sum is REPORTED, not judged: it shows what the hardware does with 13.8 A (the arm eFuses limit at 5 A and latch).
Fidelity: behavioural eFuse and buck models (lib/models), ideal current loads, ring contact 15 mohm per ring [assumed], no servo electronics, no thermal model.
"""
import sys
import numpy as np
from common_sim import *               # noqa: F401,F403
from rotor_deck import Bench

T_ON = 0.015
CASES = {"budget": (4.14, 4.14), "plant_peak": (3.7, 3.3), "stall_sum": (6.9, 6.9)}


def run_case(name, vsup):
    ia, ib = CASES[name]
    load = (f"Bsta S12A 0 I = {ia - 0.12}*(0.5+0.5*tanh((time-{T_ON})/0.1m))*min(1,max(0,V(S12A)/4))\n"
            f"Bstb S12B 0 I = {ib - 0.12}*(0.5+0.5*tanh((time-{T_ON})/0.1m))*min(1,max(0,V(S12B)/4))")
    b = Bench(vsup=vsup, extra=load, probes=("v(xr.xu1.a)",) if False else ())
    return b.run(0.070, tstep=2e-6, tmax=20e-6, timeout=280.0)


def summarize(r):
    t = r["time"]; w = t > T_ON + 2e-3
    i_src = -r["i(vsup)"]
    res = dict(v12_min_V=float(r["v(v12)"][w].min()), v3v3_min_V=float(r["v(v3v3)"][w].min()), vin_min_V=float(r["v(vin_p)"][w].min()), i_ring_total_peak_A=float(i_src[w].max()),
               i_ring_total_end_A=float(i_src[-5:].mean()), i_per_vplus_ring_end_A=float(i_src[-5:].mean() / 3), s12a_end_V=float(r["v(s12a)"][-1]), s12b_end_V=float(r["v(s12b)"][-1]),
               attempt=r.get("_attempt", ""))
    for nm in ("flt_12a", "flt_12b"):
        v = r[f"v({nm})"]; k = np.where((v > 1.65) & (t > T_ON))[0]
        res[f"t_trip_{nm}_ms"] = float((t[k[0]] - T_ON) * 1e3) if len(k) else None
    return res


def main(which=None):
    out, runs, crit = {}, {}, []
    for vs in (29.6, 26.4):
        for nm in ([which] if which else CASES):
            key = f"{nm}_{vs:g}V"
            runs[key] = run_case(nm, vs)
            out[key] = summarize(runs[key])
            o = out[key]
            if nm in ("budget", "plant_peak"):
                crit += [(f"{key}: V12 >= 11.4 V", o["v12_min_V"] >= 11.4), (f"{key}: 3.3 V rail >= 3.2 V", o["v3v3_min_V"] >= 3.2),
                         (f"{key}: VIN_P >= 22 V (hardware shed does not act)", o["vin_min_V"] >= 22.0),
                         (f"{key}: no arm eFuse fault", o["t_trip_flt_12a_ms"] is None and o["t_trip_flt_12b_ms"] is None),
                         (f"{key}: ring current <= 1.6 A per V+ ring (80 percent of the 2 A rating [assumed])", o["i_per_vplus_ring_end_A"] <= 1.6)]
    style()
    fig, ax = plt.subplots(3, 1, figsize=(7.5, 8), sharex=True)
    for k, r in runs.items():
        t = r["time"] * 1e3
        ax[0].plot(t, r["v(v12)"], label=k); ax[1].plot(t, -r["i(vsup)"] / 3, label=k); ax[2].plot(t, r["v(vin_p)"], label=k)
    ax[0].set_ylabel("12 V rail (V)"); ax[0].legend(ncol=2); ax[0].set_title("S-STANDUP-SUPPLY: both arms of one rotor board under load from 15 ms")
    ax[1].axhline(2.0, color="r", ls=":"); ax[1].set_ylabel("current per V+ ring (A), red = 2 A rating")
    ax[2].axhline(20.0, color="r", ls=":"); ax[2].set_ylabel("VIN_P (V), red = shed 20 V"); ax[2].set_xlabel("ms")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s_standup_supply.png"))
    return record("s_standup_supply", "Can the rotor board v3 supply the stand-up (two arms at once) and what does it do with the stall sum?", crit, out, True,
                  notes="stall_sum is reported only. Servo electronics, wire inductance of the arm harness, thermal limits are not modelled.")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else None)
