"""S7b (new in design2): the rotor board servo bus is now a single wire OPEN DRAIN line (GATE_OD driver U10/U11 + pull-up to 3.3 V, 1 k series into the RX pin) instead of a push-pull TTL line.
The rising edge is made by the pull-up only.  python3 s7b_servo_bus_od.py   (about 30 s)
Bench = the S7 TTL case (0.4 m cable at 100 pF/m as two pi sections, three servo input nodes of 15 pF [assumed, from S7], MCU pin 8 pF) with the master GATE_OD (25 ohm pull-down, avionics.lib) and a pull-up R.
Cases: R = 4.7 k (as built), 2.2 k, 1 k.  Criteria are those of the old S7 TTL case: far-servo high level >= 0.7 Vcc at the bit centre, low <= 0.3 Vcc, 10-90 percent rise <= 40 percent of a bit (400 ns), 0 bit errors.
Not modelled: the servo's own reply driver (push-pull in the servos [recall]); the servo input pull-up (some servo boards have one: it would lower the effective R); line reflections (lossless pi sections only)."""
import numpy as np

from common_sim import *               # noqa: F401,F403
from lib.simrun import run_tran
from s7_signal_integrity import prbs7, pwl_bits, models, BIT


def case(rpu, bits, cable_m=0.4):
    cw = 100e-12 * cable_m
    L = ["* S7b open drain servo bus", models("passives.lib", "power_ext.lib", "comms.lib", "avionics.lib"), "Vcc vcc 0 DC 3.3", f"Vtx txd 0 {pwl_bits(bits)}",
         "Xd txd bus1 vcc 0 GATE_OD", f"Rpu vcc bus1 {rpu}", "Cm bus1 0 8p",
         f"Xs1 bus1 bus2 0 BUS_SEG R=0.05 C={cw / 2:.4g}", f"Xs2 bus2 bus3 0 BUS_SEG R=0.05 C={cw / 2:.4g}",
         "Xn1 bus2 vcc 0 0 rx1 0 UART_NODE ROUT=33 CIN=15p", "Xn2 bus3 vcc 0 0 rx2 0 UART_NODE ROUT=33 CIN=15p", "Xn3 bus3 vcc 0 0 rx3 0 UART_NODE ROUT=33 CIN=15p",
         "Rr1 rx1 0 1e9", "Rr2 rx2 0 1e9", "Rr3 rx3 0 1e9"]
    return run_tran("\n".join(L), 5e-6 + len(bits) * BIT + 2e-6, 5e-9, ["v(bus1)", "v(bus3)", "v(rx3)", "v(txd)"], tmax=5e-9, options=".options method=gear", timeout=120.0)


def analyse(r, bits):
    t, v = r["time"], r["v(bus3)"]
    tc = 5e-6 + (np.arange(len(bits)) + 0.5) * BIT
    vc = np.interp(tc, t, v)
    b = np.array(bits)
    hi = vc[(b == 1)][4:-1]
    lo = vc[(b == 0)][4:-1]
    # 10-90 % rise times of the rising edges of the far node
    rises = []
    for k in range(1, len(bits)):
        if bits[k] == 1 and bits[k - 1] == 0:
            ts = 5e-6 + k * BIT
            m = (t > ts) & (t < ts + BIT)
            vv, tt = v[m], t[m]
            if vv.max() > 0.9 * 3.3 or True:
                i10 = np.where(vv >= 0.33)[0]
                i90 = np.where(vv >= 2.97)[0]
                if len(i10) and len(i90):
                    rises.append(tt[i90[0]] - tt[i10[0]])
                elif len(i10):
                    rises.append(BIT)          # never reaches 90 percent in the bit
    got = (np.interp(tc + 0.0, t, r["v(rx3)"]) > 1.65).astype(int)
    errs = int(np.sum(got[8:-1] != b[8:-1]))
    return dict(high_min_V=float(hi.min()), low_max_V=float(lo.max()), rise_10_90_ns_max=float(max(rises) * 1e9) if rises else None, rise_10_90_ns_mean=float(np.mean(rises) * 1e9) if rises else None, bit_errors=errs)


def main():
    bits = prbs7(127)
    out, crit, runs = {}, [], {}
    for rpu in (4700.0, 2200.0, 1000.0):
        r = case(rpu, bits)
        runs[rpu] = r
        out[f"R_{int(rpu)}"] = analyse(r, bits)
        o = out[f"R_{int(rpu)}"]
        crit += [(f"R {int(rpu)} ohm: far servo high level at the bit centre >= 0.7 Vcc (2.31 V)", o["high_min_V"] >= 2.31),
                 (f"R {int(rpu)} ohm: 10-90 percent rise time <= 400 ns (40 percent of a bit)", o["rise_10_90_ns_max"] is not None and o["rise_10_90_ns_max"] <= 400.0),
                 (f"R {int(rpu)} ohm: 0 bit errors", o["bit_errors"] == 0)]
    out["low_state_current_mA_at_1k"] = 3.3 / 1000.0 * 1e3
    style()
    fig, ax = plt.subplots(figsize=(7.5, 3.2))
    for rpu, r in runs.items():
        m = (r["time"] > 20e-6) & (r["time"] < 30e-6)
        ax.plot((r["time"][m] - 20e-6) * 1e6, r["v(bus3)"][m], label=f"pull-up {int(rpu)} ohm")
    ax.axhline(2.31, color="r", ls="--", lw=0.7); ax.axhline(0.99, color="r", ls="--", lw=0.7); ax.set_xlabel("us"); ax.set_ylabel("V at the far servo"); ax.legend(); ax.set_title("S7b open-drain servo bus at 1 Mbit/s, 0.4 m, three servos")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s7b_servo_bus_od.png"))
    return record("s7b_servo_bus_od", "Does the open-drain servo bus of the v2 rotor board keep its logic levels and rise time at 1 Mbit/s with the pull-up on the board?", crit, out, True,
                  notes="behavioural driver; the servo reply driver is not in the bench")


if __name__ == "__main__":
    main()
