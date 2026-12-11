"""S-ESC1 (new in design2): ESC over-current window, break logic and the dead-flight-board kill.  python3 s_ocbrk.py

Question: with the REAL parts of the ESC board v2 (three dual comparators, threshold dividers, OC_N pull-up, AND gate U14, FAULT_N pull-down, BRK_N pull-down; selected by net from
boards/esc/circuit.py) does (a) a dead or unpowered flight board pull BRK_N low in microseconds, (b) a phase current beyond +-60 A pull BRK_N low, (c) normal current up to the 50 A peak
leave BRK_N high, (d) BRK_N stay low while the ESC 3.3 V rail is still coming up?
Fidelity: comparators are behavioural (tanh transfer, 100 ns first-order lag, 40 ohm open-drain), the AND gate is the 5 ns / 20 ohm x 3 pF behavioural gate; the amplifier outputs ISNS_x are IDEAL
voltage sources (1.65 V + 0.02 V/A x I, 1 ohm source resistance) so the amplifier bandwidth (300 kHz in the model, 400 kHz class real part) is NOT in the delays below;
the flight board output is a 50 ohm push-pull source; wiring capacitance on FAULT_N is 100 pF [assumed].  The MCU break input and the gate drivers are NOT in this sim: the time from BRK_N low to the gates
off is estimated in cephalo0-power2.md from catalogue-class numbers [recall].  Window accuracy: Monte Carlo of the resistor, offset and amplifier tolerances at the end ([calc]).
"""
import random

import numpy as np

from common_sim import *                       # noqa: F401,F403
from lib.simrun import run_tran
from subset import part_subckt, parts_on_nets, SOLVER_OPTIONS

ALLOWED = {"TH_HI", "TH_LO", "OC_N", "FAULT_N", "BRK_N", "ISNS_A", "ISNS_B", "ISNS_C", "V3V3", "GND"}
PORTS = ["V3V3", "ISNS_A", "ISNS_B", "ISNS_C", "FAULT_N", "OC_N", "BRK_N"]
V_PER_A = 0.02


def pwl(points):
    return "PWL(" + " ".join(f"{t:.9g} {v:.9g}" for t, v in points) + ")"


def deck(isns_a, t_boot=3e-3, t_dead=None, c_fault=100e-12, t_end=0.02, ramp3v3=1e-3):
    refs = parts_on_nets("esc", ALLOWED, exclude=("C29", "C30", "C31", "C32", "C33", "C34", "C35", "C46", "C40", "C41"))
    text, models, parts = part_subckt("esc", refs, "ESC_BRK", PORTS)
    L = [f"Vdd V3V3 0 {pwl([(0, 0), (ramp3v3, 3.3)])}",
         f"Rsa ia_i ISNS_A 1", f"Via ia_i 0 {isns_a}",
         "Vb ib_i 0 1.65", "Rsb ib_i ISNS_B 1", "Vc ic_i 0 1.65", "Rsc ic_i ISNS_C 1",
         # flight board: push-pull 50 ohm output, high impedance until it boots (t_boot) and after it dies (t_dead)
         f"Vfc fc_i 0 {pwl([(0, 0), (t_boot, 0), (t_boot + 1e-6, 3.3)])}",
         ".model SWFC SW(Vt=0.5 Vh=0.05 Ron=50 Roff=1e9)",
         f"Vfe fc_e 0 {pwl([(0, 0), (t_boot, 0), (t_boot + 1e-6, 1)] + ([(t_dead, 1), (t_dead + 1e-7, 0)] if t_dead else []))}",
         "Sfc fc_i FAULT_N fc_e 0 SWFC", f"Cf FAULT_N 0 {c_fault}",
         "Rmcu1 BRK_N 0 1e8", "Rmcu2 OC_N 0 1e8",
         "XB " + " ".join(PORTS) + " ESC_BRK"]
    return models + "\n" + text + "\n" + "\n".join(L), refs


def isns(points_amp):
    return pwl([(t, 1.65 + V_PER_A * i) for t, i in points_amp])


def run(points_amp, **kw):
    d, refs = deck(isns(points_amp), **kw)
    return run_tran(d, kw.get("t_end", 0.02), 5e-8, ["v(brk_n)", "v(oc_n)", "v(fault_n)", "v(v3v3)", "v(isns_a)"], tmax=2e-7, options=SOLVER_OPTIONS, uic=True), refs


def first_cross(t, v, level, t0, falling=True):
    k = np.where((t > t0) & ((v < level) if falling else (v > level)))[0]
    return float(t[k[0]]) if len(k) else None


def window_mc(n=4000, seed=3):
    """Monte Carlo of the trip current: 1 % resistors (dividers, gain-setting is the amplifier gain error 0.5 %), shunt 1 %, comparator offset +-5 mV [assumed], V3V3 +-3 %."""
    rnd = random.Random(seed)
    hi, lo = [], []
    for _ in range(n):
        v3 = 3.3 * (1 + rnd.uniform(-0.03, 0.03))
        rt, rb = 1.5e3 * (1 + rnd.uniform(-.01, .01)), 9.53e3 * (1 + rnd.uniform(-.01, .01))
        rt2, rb2 = 9.53e3 * (1 + rnd.uniform(-.01, .01)), 1.5e3 * (1 + rnd.uniform(-.01, .01))
        th_hi, th_lo = v3 * rb / (rt + rb), v3 * rb2 / (rt2 + rb2)
        gain = 20 * (1 + rnd.uniform(-.005, .005))
        rsh = 1e-3 * (1 + rnd.uniform(-.01, .01))
        off = rnd.uniform(-5e-3, 5e-3)
        hi.append((th_hi + off - v3 / 2) / (gain * rsh))
        lo.append((v3 / 2 - (th_lo + off)) / (gain * rsh))
    return dict(hi_min=min(hi), hi_max=max(hi), lo_min=min(lo), lo_max=max(lo))


def main():
    out, crit = {}, []
    # (a) dead flight board at 12 ms (output goes high impedance); no over-current
    r, refs = run([(0, 0), (0.02, 0)], t_dead=12e-3)
    t = r["time"]
    brk = r["v(brk_n)"]
    t_fall = first_cross(t, brk, 1.0, 12e-3)
    out["a_dead_fc"] = dict(parts_in_subset=len(refs), brk_before_V=float(np.interp(11.9e-3, t, brk)), t_brk_below_1V_after_death_us=(t_fall - 12e-3) * 1e6 if t_fall else None,
                            fault_n_final_V=float(r["v(fault_n)"][-1]))
    crit += [("a: flight board running: BRK_N high (>= 3.0 V) before it dies", out["a_dead_fc"]["brk_before_V"] >= 3.0),
             ("a: dead flight board: BRK_N below 1.0 V within 10 us", t_fall is not None and (t_fall - 12e-3) <= 10e-6)]
    # (d) power-up: BRK_N low while V3V3 is below 1.5 V and while FC has not booted (t_boot 3 ms)
    k = (t < 2.9e-3)
    out["d_powerup"] = dict(brk_max_before_fc_boot_V=float(brk[k].max()))
    crit.append(("d: before the flight board drives FAULT_N high (3 ms) BRK_N never above 0.5 V", out["d_powerup"]["brk_max_before_fc_boot_V"] <= 0.5))
    # (b) over-current ramp +70 A in 70 us at 8 ms (1 A/us), negative ramp at 14 ms
    for name, sign, t0 in (("b_pos", +1, 8e-3), ("b_neg", -1, 14e-3)):
        pts = [(0, 0), (t0 - 1e-6, 0), (t0, 0), (t0 + 70e-6, sign * 70.0), (t0 + 100e-6, sign * 70.0), (t0 + 101e-6, 0), (0.02, 0)]
        r, _ = run(pts, t_boot=3e-3)
        t, brk, ia = r["time"], r["v(brk_n)"], (r["v(isns_a)"] - 1.65) / V_PER_A
        tf = first_cross(t, brk, 1.0, t0 - 1e-6)
        i_at = float(np.interp(tf, t, ia)) if tf else None
        out[name] = dict(t_brk_low_after_ramp_start_us=(tf - t0) * 1e6 if tf else None, current_at_brk_low_A=i_at,
                         oc_n_min_V=float(r["v(oc_n)"][(t > t0 - 1e-6) & (t < t0 + 200e-6)].min()))
        crit.append((f"{name}: BRK_N goes low and the current at that moment is within +-3 A of 60 A", i_at is not None and abs(abs(i_at) - 60.0) <= 3.0))
    # (c) 55 A peak sine at 20 kHz (PWM-like) with 1 A noise must not trip
    pts = [(0, 0)]
    n = 0
    for k in range(1, 200):
        tt = 6e-3 + k * 2.5e-6
        pts.append((tt, 55.0 * np.sin(2 * np.pi * 2e3 * tt) + 1.0 * np.sin(2 * np.pi * 300e3 * tt)))
    pts.append((0.02, 0))
    r, _ = run(pts, t_boot=3e-3)
    t, brk = r["time"], r["v(brk_n)"]
    k = (t > 4e-3) & (t < 6.5e-3)
    out["c_55A"] = dict(brk_min_V=float(brk[k].min()), oc_n_min_V=float(r["v(oc_n)"][k].min()))
    crit.append(("c: 55 A peak (below the 60 A trip) does not pull BRK_N low", out["c_55A"]["brk_min_V"] >= 3.0))
    out["window_mc"] = window_mc()
    crit.append(("window accuracy (1 % resistors, 5 mV offset, 0.5 % gain, 1 % shunt, V3V3 +-3 %): trip between 50 A and 75 A on both sides",
                 out["window_mc"]["hi_min"] > 50.0 and out["window_mc"]["hi_max"] < 75.0 and out["window_mc"]["lo_min"] > 50.0 and out["window_mc"]["lo_max"] < 75.0))
    style()
    fig, ax = plt.subplots(2, 1, figsize=(7.5, 6))
    ax[0].plot(r["time"] * 1e3, r["v(fault_n)"], label="FAULT_N"); ax[0].plot(r["time"] * 1e3, brk, label="BRK_N"); ax[0].set_xlim(0, 10); ax[0].set_xlabel("ms"); ax[0].set_ylabel("V"); ax[0].legend()
    ax[0].set_title("S-ESC1 break chain: 55 A sine does not trip (case c)")
    rr, _ = run([(0, 0), (7.999e-3, 0), (8e-3, 0), (8.07e-3, 70.0), (8.1e-3, 70), (8.101e-3, 0), (0.02, 0)])
    m = (rr["time"] > 7.95e-3) & (rr["time"] < 8.2e-3)
    ax[1].plot((rr["time"][m] - 8e-3) * 1e6, (rr["v(isns_a)"][m] - 1.65) / V_PER_A / 10, label="phase current / 10 (A)"); ax[1].plot((rr["time"][m] - 8e-3) * 1e6, rr["v(oc_n)"][m], label="OC_N"); ax[1].plot((rr["time"][m] - 8e-3) * 1e6, rr["v(brk_n)"][m], label="BRK_N")
    ax[1].set_xlabel("us after the ramp starts"); ax[1].legend(); ax[1].set_title("+70 A ramp at 1 A/us")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s_ocbrk.png"))
    return record("s_ocbrk", "Does the ESC v2 break chain stop the bridge on a dead flight board and on +-60 A, without false trips at 55 A?", crit, out, True)


if __name__ == "__main__":
    main()
