"""S-SOL (new in design2): park solenoid driver with economiser, and what the solenoid itself has to be.  python3 s_sol.py

Part 1 (ngspice): the REAL parts of the power board v2 solenoid driver (Q1, sense resistor RS2, flyback D2, chopper comparator U8, reference network R34/R35/C22/D3, hysteresis R36, pull-up
R32, gate R30/R31, sense filter R33/C21; selected by reference designator from boards/power/circuit.py) with a coil model: 12 ohm and 10 mH [assumed, the repo has no coil data]
between V12 and the driver (the connector J4).  EN_SOL goes high at 5 ms and stays high for 0.25 s.  Measured: pull-in current and time, hold current, chopping frequency, coil heating.
Part 2 (calc, [calc] from the repo park data): magnetic force of an ideal solenoid F = mu0 A (NI)^2 / (2 g^2) for the repo solenoid (8 mm diameter, 5 mm long, 6 g, 9 mm pin travel,
spring 1.5 N preload, 250 N/m [repo body2 body_spec.json park]), the ampere-turns needed to pull in over 9 mm and to hold at a closed gap, and the copper heating at the continuous hold.
Fidelity: Part 1 comparator, gate and MOSFET are behavioural/generic models (power2.lib, devices.lib); the coil is a series R-L with no saturation and no motion (pin motion changes L and the force: not modelled).
Part 2 is a first-order estimate with no iron reluctance, no leakage, no saturation: it gives the order of magnitude of the gap between the repo solenoid and the job, not a design.
"""
import math

import numpy as np

from common_sim import *                       # noqa: F401,F403
from lib.simrun import run_tran
from subset import part_subckt, SOLVER_OPTIONS
import importlib.util

REFS = ["Q1", "RS2", "D2", "R30", "R31", "R32", "R33", "C21", "R34", "R35", "C22", "D3", "R36", "U8", "C23"]
PORTS = ["V12", "V3V3", "EN_SOL", "SOL_N"]
R_COIL, L_COIL = 12.0, 10e-3


def pwl(points):
    return "PWL(" + " ".join(f"{t:.9g} {v:.9g}" for t, v in points) + ")"


def part1(t_end=0.30, t_on=5e-3, t_off=0.28, r_coil=R_COIL, l_coil=L_COIL, gain=1e4):
    text, models, parts = part_subckt("power", REFS, "SOLDRV", PORTS)
    text = text.replace("COMP2_OD TPD=1e-07", f"COMP2_OD TPD=1e-07 GAIN={gain:g}")
    assert f"GAIN={gain:g}" in text
    L = ["Vv12 V12 0 12", "Vv33 V3V3 0 3.3", f"Ven en_i 0 {pwl([(0, 0), (t_on, 0), (t_on + 1e-6, 3.3), (t_off, 3.3), (t_off + 1e-6, 0)])}", "Ren en_i EN_SOL 50",
         f"Rcoil V12 xc {r_coil}", f"Lcoil xc SOL_N {l_coil}", "XS V12 V3V3 EN_SOL SOL_N SOLDRV"]
    deck = models + "\n" + text + "\n" + "\n".join(L)
    probes = ["i(lcoil)", "v(xs.sol_gd)", "v(xs.sol_ref)", "v(xs.sol_s)", "v(sol_n)", "v(en_sol)"]
    last = None
    # the chopping edges can make ngspice abort ("timestep too small", MOSFET instance); the abort leaves a short result without an error: retry with other solver settings
    # FINE trapezoidal steps first.  A coarse step (1 us) with the gear method gave a numerically damped, non-physical LINEAR equilibrium (Q1 hot, no chopping); the 20 ns trapezoidal run chops at about 7 kHz.
    for tmax, opt in ((50e-9, SOLVER_OPTIONS), (20e-9, SOLVER_OPTIONS), (0.2e-6, SOLVER_OPTIONS)):
        r = run_tran(deck, t_end, 1e-6, probes, tmax=tmax, options=opt, uic=True, timeout=280.0)
        last = r
        if r["time"][-1] >= 0.999 * t_end:
            r["_attempt"] = (tmax, opt.split("\n")[-1])
            return r
    raise RuntimeError(f"s_sol: ngspice aborted at t={last['time'][-1]:.4g} in every attempt")


def part2():
    mu0 = 4e-7 * math.pi
    A = math.pi * 3e-3 ** 2                 # pole face 6 mm diameter inside the 8 mm body [assumed]
    f_pull_start, k, x, f0 = 1.5, 250.0, 9e-3, 1.5          # N at the extended pin; spring 250 N/m over 9 mm [repo]
    f_hold = f0 + k * x                                       # 3.75 N with the pin retracted
    f_hold_margin = 1.5 * f_hold
    ni = lambda f, g: g * math.sqrt(2 * f / (mu0 * A))
    out = dict(pole_area_mm2=A * 1e6, spring_force_retracted_N=f_hold, hold_force_with_1p5_margin_N=f_hold_margin,
               NI_pull_in_over_9mm_against_1p5N=ni(f_pull_start, 9e-3), NI_pull_in_over_9mm_for_6N_model=ni(6.0, 9e-3),
               NI_hold_closed_gap_0p3mm=ni(f_hold_margin, 0.3e-3), NI_hold_closed_gap_0p1mm=ni(f_hold_margin, 0.1e-3))
    rho, lmean = 1.72e-8, 2 * math.pi * 3.5e-3        # copper at 20 C; mean turn 22 mm [assumed winding at r 3 to 4 mm]
    window_cu = 2e-6                                   # 8 mm body: winding window about 1 mm radial x 4 mm axial = 4 mm2, fill 0.5 = 2 mm2 of copper [assumed]
    for key in ("NI_hold_closed_gap_0p3mm", "NI_pull_in_over_9mm_against_1p5N"):
        out[f"J_A_per_mm2_{key}"] = out[key] / (window_cu * 1e6)
        out[f"P_W_{key}"] = rho * out[key] ** 2 * lmean / window_cu
    # a solenoid that can do it: copper area for pull-in at 50 A/mm2 for 0.1 s [assumed], and for hold at 5 A/mm2 continuous [assumed]
    need_pull_cu = out["NI_pull_in_over_9mm_against_1p5N"] / 50.0
    need_hold_cu = out["NI_hold_closed_gap_0p3mm"] / 5.0
    out["needed_copper_area_mm2_pull_in_50A_mm2"] = need_pull_cu
    out["needed_copper_area_mm2_hold_5A_mm2"] = need_hold_cu
    out["needed_window_area_mm2_fill_0p5"] = max(need_pull_cu, need_hold_cu) / 0.5
    out["lever_table"] = [dict(lever_ratio=r, NI_pull_in=ni(1.5 * r, 9e-3 / r), NI_hold=ni(f_hold_margin * r, 0.3e-3 / r)) for r in (1, 2, 3, 4)]
    return out


def analyse(r):
    t, i = r["time"], r["i(lcoil)"]
    def seg(a, b):
        return (t > a) & (t < b)
    imax = float(i[seg(5e-3, 0.28)].max())
    k90 = np.where((t > 5e-3) & (i > 0.9 * 12.0 / R_COIL))[0]
    t_pull = float(t[k90[0]] - 5e-3) if len(k90) else None
    hold = seg(0.15, 0.27)
    th = t[hold]
    span = th[-1] - th[0]
    ih_mean = float(np.trapezoid(i[hold], th) / span)
    ih_rms = float(np.sqrt(np.trapezoid(i[hold] ** 2, th) / span))
    gd = r["v(xs.sol_gd)"][hold]
    f_chop = int(np.sum((gd[1:] > 1.65) & (gd[:-1] <= 1.65))) / span
    q1 = (r["v(sol_n)"][hold] - r["v(xs.sol_s)"][hold]) * i[hold]
    p_q1 = float(np.trapezoid(q1, th) / span)
    first = seg(5e-3, 0.105)
    return dict(coil_R_ohm=R_COIL, coil_L_mH=L_COIL * 1e3, i_peak_A=imax, t_to_90pct_of_V_over_R_ms=t_pull * 1e3 if t_pull else None, i_hold_mean_A=ih_mean, i_hold_rms_A=ih_rms,
                i_hold_pp_A=float(i[hold].max() - i[hold].min()), chop_freq_Hz=float(f_chop), p_coil_hold_W=ih_rms ** 2 * R_COIL,
                p_coil_continuous_full_voltage_W=144.0 / R_COIL, hold_power_fraction_of_continuous=ih_rms ** 2 * R_COIL / (144.0 / R_COIL),
                p_Q1_hold_W=p_q1, p_sense_resistor_hold_W=ih_rms ** 2 * 0.5, e_coil_first_100ms_J=float(np.trapezoid(i[first] ** 2 * R_COIL, t[first])),
                i_after_en_off_mA=float(abs(i[t > 0.29]).max() * 1e3))


def main():
    out, crit = {}, []
    runs = {g: part1(gain=g) for g in (100, 1e4)}
    for g, r in runs.items():
        out[f"part1_gain_{g:g}"] = analyse(r)
    o = out["part1_gain_10000"]
    out["part1_note"] = ("GAIN is the transition steepness of the behavioural comparator in 1/V.  1e4 (0.1 mV wide) is the criteria case: a real comparator is 100 dB.  100 is the model default "
                         "(10 mV wide); both are run with 50 ns trapezoidal steps.  A coarse-step gear run (1 us) showed a numerically damped linear equilibrium and is NOT used.")
    t, i = runs[1e4]["time"], runs[1e4]["i(lcoil)"]
    crit += [("pull-in reaches 90 percent of V/R within 20 ms", o["t_to_90pct_of_V_over_R_ms"] is not None and o["t_to_90pct_of_V_over_R_ms"] <= 20.0),
             ("hold current mean within 0.20 to 0.30 A (set 0.25 A) [GAIN 1e4]", 0.20 <= o["i_hold_mean_A"] <= 0.30),
             ("hold heating at most 10 percent of the continuous full-voltage heating", o["hold_power_fraction_of_continuous"] <= 0.10),
             ("chopping frequency between 1 kHz and 20 kHz (audible and EMI limits [assumed]) [GAIN 1e4]", 1e3 <= o["chop_freq_Hz"] <= 20e3),
             ("Q1 hold dissipation at most 0.5 W (SOT-223, no heat sink [assumed limit]) [GAIN 1e4]", o["p_Q1_hold_W"] <= 0.5),
             ("coil current is zero 10 ms after EN_SOL falls", o["i_after_en_off_mA"] < 5.0)]
    o100 = out["part1_gain_100"]
    crit.append(("SENSITIVITY with the soft default comparator (GAIN 100): chopping frequency between 1 kHz and 20 kHz", 1e3 <= o100["chop_freq_Hz"] <= 20e3))
    crit.append(("SENSITIVITY with the soft default comparator (GAIN 100): Q1 hold dissipation at most 0.5 W", o100["p_Q1_hold_W"] <= 0.5))
    out["part2"] = part2()
    p2 = out["part2"]
    rth = 40.0                                                 # K/W solenoid body to its surroundings [assumed: 8 mm x 5 mm body in a closed ball, aluminium holder]
    p2["dT_K_at_continuous_hold_NI_0p3mm"] = p2["P_W_NI_hold_closed_gap_0p3mm"] * rth
    p2["rth_K_per_W_assumed"] = rth
    p2["dT_K_economiser_hold_part1_coil"] = o["p_coil_hold_W"] * rth
    crit.append(("REPORTED, not a pass criterion of the driver: the repo solenoid (8 x 5 mm, 6 g) can pull in over 9 mm: ampere-turns needed <= 100 (heating-limited)",
                 p2["NI_pull_in_over_9mm_against_1p5N"] <= 100.0))
    style()
    fig, ax = plt.subplots(3, 1, figsize=(7.5, 8.5))
    ax[0].plot((t - 5e-3) * 1e3, i, lw=0.7); ax[0].set_xlim(-2, 280); ax[0].set_xlabel("ms after EN_SOL rises"); ax[0].set_ylabel("coil current (A)")
    ax[0].set_title("S-SOL economiser: pull-in, decay to hold (coil 12 ohm, 10 mH assumed)")
    m = (t > 0.2) & (t < 0.204)
    r = runs[1e4]
    ax[1].plot((t[m] - 0.2) * 1e3, i[m], label="coil current (A), GAIN 1e4"); ax[1].plot((t[m] - 0.2) * 1e3, r["v(xs.sol_ref)"][m] / 0.5, "--", label="reference / 0.5 ohm (A)")
    ax[1].set_xlabel("ms"); ax[1].legend(fontsize=7); ax[1].set_title("hold: current chopper, 4 ms window")
    r2 = runs[100]
    m2 = (r2["time"] > 0.2) & (r2["time"] < 0.204)
    ax[2].plot((r2["time"][m2] - 0.2) * 1e3, r2["i(lcoil)"][m2], label="coil current (A), GAIN 100 (soft comparator)"); ax[2].set_xlabel("ms"); ax[2].legend(fontsize=7)
    ax[2].set_title("same circuit, soft comparator (GAIN 100)")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s_sol.png"))
    return record("s_sol", "Does the economiser pull in and then hold at a low current, and can the repo solenoid do the job at all?", crit, out, True)


if __name__ == "__main__":
    main()
