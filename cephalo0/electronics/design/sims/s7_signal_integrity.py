"""S7: signal integrity of the data links at baud rate.  python3 s7_signal_integrity.py   (about 20 s)

Question: does the 1 Mbit/s RS-485 command link survive the slip ring (contact resistance and noise, ring-to-ring capacitance, a power ring carrying 2 A next to the data ring,
a brush bounce of 2 us), and does the 1 Mbit/s single-wire TTL servo bus on the rotor board meet logic levels with the cable and three servos?
Criteria: 0 bit errors and a differential eye of at least 400 mV at the receiver (twice the 200 mV RS-485 receiver threshold) in the clean case; with the 2 us bounce on both data rings the
errors are COUNTED, not hidden (the protocol needs a CRC and a retry); TTL levels at the far servo above 0.7 Vcc and below 0.3 Vcc at the bit centre, 10-90 % rise time under 40 percent of a bit.
Fidelity: behavioural transceivers (RS485_XCVR, UART_NODE), lossless transmission lines for the cables, the stage 1 slip ring model (white resistance noise, CX 20 pF, CG 30 pF per ring,
no wear, no real bounce physics: the bounce is a switch opening for 2 us, [assumed] duration).  No EMC test, no radiated coupling from the buck inductors.
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from common_sim import *                       # noqa: E402,F401
from lib.simrun import run_tran                # noqa: E402

LIB = os.path.join(DESIGN, "lib", "models")
BIT = 1e-6


def prbs7(n):
    s, out = 0x7F, []
    for _ in range(n):
        b = ((s >> 6) ^ (s >> 5)) & 1
        s = ((s << 1) | b) & 0x7F
        out.append(b)
    return out


def pwl_bits(bits, v1=3.3, t0=5e-6, tr=5e-9):
    pts = [(0, 0)]
    prev = 0
    for k, b in enumerate(bits):
        t = t0 + k * BIT
        if b != prev:
            pts += [(t, prev * v1), (t + tr, b * v1)]
            prev = b
    pts.append((t0 + len(bits) * BIT + 1e-6, prev * v1))
    return "PWL(" + " ".join(f"{t:.9g} {v:.6g}" for t, v in pts) + ")"


def ladder(name, a, b, z0, td, n=2):
    """Lumped LC ladder standing in for a lossless line of impedance z0 and delay td (ngspice limits the time step of T elements to a fraction of td, which made the runs 50 times slower)."""
    L, C = z0 * td / n, td / z0 / n
    out = [f"C{name}0 {a} 0 {C / 2:.5g}"]
    prev = a
    for k in range(n):
        nxt = b if k == n - 1 else f"{name}n{k}"
        out += [f"L{name}{k} {prev} {nxt} {L:.5g}", f"C{name}{k + 1} {nxt} 0 {C if k < n - 1 else C / 2:.5g}"]
        prev = nxt
    return out


def models(*names):
    return "\n".join(open(os.path.join(LIB, n)).read() for n in names)


def rs485_case(bits, bounce_t=None, bounce_len=2e-6, bounce_rings=(7, 8), cable_m=1.0, rotor_trace_m=0.25, ring_current=2.0, noise=True):
    tdp = 5.3e-9          # 5.3 ns per metre, twisted pair 66 % velocity [assumed]
    sig = 0.01 if noise else 0.0
    ring = f"Xr in1 in2 in3 in4 in5 in6 in7 in8 o1 o2 o3 o4 o5 o6 o7 o8 0 SLIPRING8 RC=0.03 NB=2 SIGR={sig} DTN=0.2u"
    L = [
        "* S7 RS-485 through the slip ring",
        models("passives.lib", "power_ext.lib", "comms.lib", "slipring8.lib"),
        "Vcc vcc 0 DC 3.3",
        f"Vdi di 0 {pwl_bits(bits)}",
        "Vde de 0 DC 3.3",
        "Vre reh 0 DC 3.3",
        "Xh roh reh de di ah bh vcc 0 RS485_XCVR",
        *ladder("la", "ah", "as7", 60.0, tdp * cable_m), *ladder("lb", "bh", "bs8", 60.0, tdp * cable_m),
        "Rth as7 bs8 120",
        # rings: data rings 7 and 8; power ring 6 (ground ring) carries the rotor board current; the other inputs are tied to ground
        "Vi1 in1 0 DC 0", "Vi2 in2 0 DC 0", "Vi3 in3 0 DC 0", "Vi4 in4 0 DC 0", "Vi5 in5 0 DC 0", "Vi6 in6 0 DC 0",
        "Rin7 as7 in7 0.001", "Rin8 bs8 in8 0.001",
        f"Iring 0 o6 DC {ring_current}",
        "Rl1 o1 0 1e9", "Rl2 o2 0 1e9", "Rl3 o3 0 1e9", "Rl4 o4 0 1e9", "Rl5 o5 0 1e9",
        ring,
    ]
    if bounce_t is None:
        L += ["Rb7 o7 ra 1m", "Rb8 o8 rb 1m"]
    else:
        L += [".model SWB SW(Vt=0.5 Vh=0.05 Ron=1m Roff=1e8)", f"Vbn bn 0 PWL(0 1 {bounce_t:.9g} 1 {bounce_t + 1e-9:.9g} 0 {bounce_t + bounce_len:.9g} 0 {bounce_t + bounce_len + 1e-9:.9g} 1)",
              "Vone one 0 DC 1"]
        L += ["Sb7 o7 ra bn 0 SWB" if 7 in bounce_rings else "Rb7 o7 ra 1m", "Sb8 o8 rb bn 0 SWB" if 8 in bounce_rings else "Rb8 o8 rb 1m"]
    L += [*ladder("lc", "ra", "ar", 60.0, tdp * rotor_trace_m, n=1), *ladder("ld", "rb", "br", 60.0, tdp * rotor_trace_m, n=1),
          "Rtr ar br 120", "Rbias1 vcc ar 1k", "Rbias2 br 0 1k", "Cesd1 ar 0 10p", "Cesd2 br 0 10p",
          "Xrx ror 0 0 dir ar br vcc 0 RS485_XCVR", "Vdir dir 0 DC 0", "Rro ror 0 1e9"]
    deck = "\n".join(L)
    tend = 5e-6 + len(bits) * BIT + 3e-6
    r = run_tran(deck, tend, 5e-9, ["v(ror)", "v(ar)", "v(br)", "v(ah)", "v(bh)", "v(o7)", "v(o8)"], tmax=5e-9, options=".options method=gear reltol=0.003", timeout=250.0)
    return r


def count_errors(r, bits, t0=5e-6):
    """Sample the receiver output at the bit centre + a delay found by alignment on the clean case.  Returns (errors, delay)."""
    best = None
    for dly in np.arange(0.0, 0.9e-6, 0.05e-6):
        t = t0 + (np.arange(len(bits)) + 0.5) * BIT + dly
        got = (np.interp(t, r["time"], r["v(ror)"]) > 1.65).astype(int)
        # invert nothing: transceiver gives ro high for A > B and the driver drives A high for di high
        err = int(np.sum(got[8:-1] != np.array(bits)[8:-1]))
        if best is None or err < best[0]:
            best = (err, dly)
    return best


def eye_min_mv(r, bits, delay, t0=5e-6):
    """Minimum |A-B| at the receiver at the bit centre over all bits (differential eye opening), mV."""
    t = t0 + (np.arange(len(bits)) + 0.5) * BIT + delay
    d = np.interp(t, r["time"], r["v(ar)"]) - np.interp(t, r["time"], r["v(br)"])
    d = d[8:-1]
    b = np.array(bits)[8:-1]
    signed = np.where(b == 1, d, -d)
    return float(signed.min() * 1e3), float(np.abs(d).mean() * 1e3)


def ttl_case(bits, cable_m=0.4):
    """MCU buffer (UART_NODE, ROUT 33 ohm) drives a single-wire bus: 0.4 m cable (100 pF/m, 5 mohm/m lumped as two pi sections) and three servo nodes (10 pF each, input only)."""
    cw = 100e-12 * cable_m
    L = ["* S7 TTL servo bus", models("passives.lib", "power_ext.lib", "comms.lib"),
         "Vcc vcc 0 DC 3.3", f"Vtx txd 0 {pwl_bits(bits)}", "Vte txen 0 DC 3.3",
         "Xm bus1 vcc 0 txd rxm txen UART_NODE ROUT=33 CIN=8p",
         f"Xs1 bus1 bus2 0 BUS_SEG R=0.05 C={cw / 2:.4g}",
         f"Xs2 bus2 bus3 0 BUS_SEG R=0.05 C={cw / 2:.4g}",
         "Xn1 bus2 vcc 0 0 rx1 0 UART_NODE ROUT=33 CIN=15p", "Xn2 bus3 vcc 0 0 rx2 0 UART_NODE ROUT=33 CIN=15p", "Xn3 bus3 vcc 0 0 rx3 0 UART_NODE ROUT=33 CIN=15p",
         "Rr1 rx1 0 1e9", "Rr2 rx2 0 1e9", "Rr3 rx3 0 1e9", "Rrm rxm 0 1e9"]
    r = run_tran("\n".join(L), 5e-6 + len(bits) * BIT + 2e-6, 5e-9, ["v(bus1)", "v(bus3)", "v(rx3)", "v(txd)"], tmax=5e-9, options=".options method=gear", timeout=120.0)
    return r


def main():
    bits = prbs7(127)
    clean = rs485_case(bits)
    err0, dly = count_errors(clean, bits)
    eye, mean = eye_min_mv(clean, bits, dly)
    # a bounce in the middle of the pattern on both data rings
    # place the bounce on the first run of three zeros after bit 40: during the bounce the rotor receiver sees only its own bias (A high), so zeros are the bits at risk
    k0 = next(k for k in range(40, len(bits) - 4) if bits[k:k + 3] == [0, 0, 0])
    tb = 5e-6 + k0 * BIT + 0.1e-6
    bounce = rs485_case(bits, bounce_t=tb, bounce_len=2e-6)
    errb, _ = count_errors(bounce, bits)
    bounce1 = rs485_case(bits, bounce_t=tb, bounce_len=2e-6, bounce_rings=(7,))
    errb1, _ = count_errors(bounce1, bits)
    # no noise reference, to see the contribution of the ring noise
    quiet = rs485_case(bits, noise=False)
    errq, dq = count_errors(quiet, bits)
    eyeq, _ = eye_min_mv(quiet, bits, dq)
    # TTL
    tt = ttl_case(bits)
    t = 5e-6 + (np.arange(len(bits)) + 0.5) * BIT
    vfar = np.interp(t, tt["time"], tt["v(bus3)"])
    b = np.array(bits)
    vh_min, vl_max = float(vfar[b == 1].min()), float(vfar[b == 0].max())
    # 10-90 percent rise time on a rising edge in the middle of the pattern
    k = 20 + int(np.where((b[20:-1] == 0) & (b[21:] == 1))[0][0])
    tt0 = 5e-6 + (k + 1) * BIT
    m = (tt["time"] > tt0 - 0.3e-6) & (tt["time"] < tt0 + 0.9e-6)
    tm, vm = tt["time"][m], tt["v(bus3)"][m]
    t10 = tm[np.argmax(vm > 0.33)]
    t90 = tm[np.argmax(vm > 2.97)]
    rise_ns = float((t90 - t10) * 1e9)
    got = (np.interp(t + 0.1e-6, tt["time"], tt["v(rx3)"]) > 1.65).astype(int)
    err_ttl = int(np.sum(got[4:-1] != b[4:-1]))
    res = dict(rs485_clean_bit_errors=err0, rs485_clean_eye_min_mV=eye, rs485_clean_mean_amplitude_mV=mean, rs485_no_ring_noise_eye_min_mV=eyeq, rs485_no_ring_noise_errors=errq,
               rs485_bounce_2us_both_rings_bit_errors=errb, rs485_bounce_2us_one_ring_bit_errors=errb1, bounce_bit_index=k0, ttl_far_servo_high_min_V=vh_min, ttl_far_servo_low_max_V=vl_max, ttl_rise_10_90_ns=rise_ns, ttl_bit_errors=err_ttl,
               bit_time_ns=BIT * 1e9, bits=len(bits))
    crit = [("RS-485 through the ring: 0 bit errors with ring noise and 2 A in the neighbouring power ring", err0 == 0),
            ("RS-485 eye opening >= 400 mV at the receiver (2 x the 200 mV threshold)", eye >= 400.0),
            ("TTL servo bus: high level at the far servo >= 0.7 Vcc (2.31 V)", vh_min >= 2.31),
            ("TTL servo bus: low level at the far servo <= 0.3 Vcc (0.99 V)", vl_max <= 0.99),
            ("TTL servo bus: 10-90 percent rise time <= 40 percent of a bit (400 ns)", rise_ns <= 400.0),
            ("TTL servo bus: 0 bit errors", err_ttl == 0)]
    style()
    fig, ax = plt.subplots(3, 1, figsize=(7.5, 8))
    sel = (clean["time"] > 5e-6 + (k0 - 10) * BIT) & (clean["time"] < 5e-6 + (k0 + 20) * BIT)
    ax[0].plot((clean["time"][sel]) * 1e6, clean["v(ar)"][sel] - clean["v(br)"][sel], lw=0.8, label="A-B at the rotor board, clean")
    selb = (bounce["time"] > 5e-6 + (k0 - 10) * BIT) & (bounce["time"] < 5e-6 + (k0 + 20) * BIT)
    ax[0].plot((bounce["time"][selb]) * 1e6, bounce["v(ar)"][selb] - bounce["v(br)"][selb], lw=0.8, label="with a 2 us brush bounce on both data rings")
    ax[0].plot((clean["time"][sel]) * 1e6, clean["v(ror)"][sel] - 4.0, lw=0.8, label="receiver output (shifted)")
    ax[0].set_xlabel("us"); ax[0].set_ylabel("V"); ax[0].legend(); ax[0].set_title("S7 RS-485 at 1 Mbit/s through the slip ring (PRBS7)")
    # eye diagram: overlay 2-bit windows
    for k in range(10, len(bits) - 2):
        t0 = 5e-6 + k * BIT
        m = (clean["time"] >= t0) & (clean["time"] <= t0 + 2 * BIT)
        ax[1].plot((clean["time"][m] - t0) * 1e9, clean["v(ar)"][m] - clean["v(br)"][m], "b", lw=0.3, alpha=0.4)
    ax[1].set_xlabel("ns"); ax[1].set_ylabel("A-B (V)"); ax[1].set_title("eye diagram at the rotor board receiver (2 bits)")
    for k in range(10, len(bits) - 2):
        t0 = 5e-6 + k * BIT
        m = (tt["time"] >= t0) & (tt["time"] <= t0 + 2 * BIT)
        ax[2].plot((tt["time"][m] - t0) * 1e9, tt["v(bus3)"][m], "g", lw=0.3, alpha=0.4)
    ax[2].axhline(2.31, color="r", ls=":"); ax[2].axhline(0.99, color="r", ls=":")
    ax[2].set_xlabel("ns"); ax[2].set_ylabel("V"); ax[2].set_title("single-wire TTL servo bus at the far servo, 1 Mbit/s (red = 0.7 and 0.3 Vcc)")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s7_signal_integrity.png"))
    write_csv("s7_eye_rs485.csv", ["t_s", "A_minus_B_V"], np.c_[clean["time"][sel], clean["v(ar)"][sel] - clean["v(br)"][sel]])
    return record("s7_signal_integrity", "Do the 1 Mbit/s RS-485 command link through the slip ring and the single-wire servo bus keep their logic levels and bit integrity?", crit, res, True,
                  notes="The brush bounce is a 2 us open of both data rings [assumed duration]; the bit errors it causes are counted and the protocol must carry a CRC and retry.")


if __name__ == "__main__":
    main()
