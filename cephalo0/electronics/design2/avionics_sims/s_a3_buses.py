"""S-A3  RS-485 and servo-bus termination of the flight board.  python3 s_a3_buses.py   (about 2 minutes)

Question: with the termination and fail-safe bias networks that are on the flight board (read from the circuit, not retyped), do the three links work at their baud rate?
  (1) ring link at 1 Mbit/s through the slip ring to the rotor board (the master end here, the far end as in the repo S7), including a 2 us brush bounce,
  (2) the sensor-board link at 1 Mbit/s up the 300 mm mast bore beside the phase leads, with injected common-mode and differential noise from the 20 kHz inverter,
  (3) the single-wire steering servo bus at 1 Mbit/s with the 33 ohm series resistor and 10 k idle pull-up of the flight board and two servos.
Pass: 0 bit errors in 127 bits of PRBS7 and a differential eye of at least 400 mV (2 x the 200 mV receiver threshold) for the clean links; TTL levels 0.7 / 0.3 Vcc and rise time under 400 ns.
Also reported, not a criterion: the idle differential voltage with the bias network (fail-safe: must be above +200 mV when nothing drives).
Fidelity: behavioural transceivers (RS485_XCVR, UART_NODE: no hysteresis, no real input threshold spread), lumped LC ladder for the cables (lossless, 60 ohm, 5.3 ns/m [assumed twisted pair]),
the stage 1 slip ring model (RC 30 mohm, noise 10 mohm rms, no wear), a 2 us bounce as a switch opening (duration [assumed]).  The injected noise amplitudes (common mode 0.5 V, differential 50 mV,
20 ns edges at 20 kHz) are [assumed]: they are not measured and not derived from field solving.  No EMC test.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from common import *          # noqa: E402,F401

BIT = 1e-6
TDP = 5.3e-9   # s per metre [assumed twisted pair, 66 % velocity]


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
    L, C = z0 * td / n, td / z0 / n
    out = [f"C{name}0 {a} 0 {C / 2:.5g}"]
    prev = a
    for k in range(n):
        nxt = b if k == n - 1 else f"{name}n{k}"
        out += [f"L{name}{k} {prev} {nxt} {L:.5g}", f"C{name}{k + 1} {nxt} 0 {C if k < n - 1 else C / 2:.5g}"]
        prev = nxt
    return out


def master_end(c, pre):
    """Passive parts of the flight board on the nets pre_A / pre_B (termination, bias): netlist lines with A -> ah, B -> bh, 3V3D -> vcc, GND -> 0."""
    mp = {f"{pre}_A": "ah", f"{pre}_B": "bh", "3V3D": "vcc", "GND": "0"}
    lines = []
    for p in c.parts.values():
        if p.pdef.spice_kind != "R":
            continue
        ns = [p.nets[k] for k in p.pdef.spice_order]
        if any(n in (f"{pre}_A", f"{pre}_B") for n in ns) and all(n in mp for n in ns):
            from lib.circuit import spice_value
            lines.append(f"Rm_{p.ref} {mp[ns[0]]} {mp[ns[1]]} {spice_value(p.value)}")
    return lines


def count_errors(r, bits, node="v(ror)", t0=5e-6):
    best = None
    for dly in np.arange(0.0, 0.9e-6, 0.05e-6):
        t = t0 + (np.arange(len(bits)) + 0.5) * BIT + dly
        got = (np.interp(t, r["time"], r[node]) > 1.65).astype(int)
        err = int(np.sum(got[8:-1] != np.array(bits)[8:-1]))
        if best is None or err < best[0]:
            best = (err, dly)
    return best


def eye_min_mv(r, bits, delay, a="v(ar)", b="v(br)", t0=5e-6):
    t = t0 + (np.arange(len(bits)) + 0.5) * BIT + delay
    d = np.interp(t, r["time"], r[a]) - np.interp(t, r["time"], r[b])
    d, bb = d[8:-1], np.array(bits)[8:-1]
    return float(np.where(bb == 1, d, -d).min() * 1e3)


def ring_case(c, bits, bounce_t=None, bounce_len=2e-6, cable_m=0.5, rotor_trace_m=0.25):
    sig = 0.01
    L = [
        "* S-A3 ring link", models("passives.lib", "power_ext.lib", "comms.lib", "slipring8.lib"),
        "Vcc vcc 0 DC 3.3", f"Vdi di 0 {pwl_bits(bits)}", "Vde de 0 DC 3.3", "Vre reh 0 DC 3.3",
        "Xh roh reh de di ah bh vcc 0 RS485_XCVR", "Cesdm1 ah 0 1p", "Cesdm2 bh 0 1p",
        *master_end(c, "RINGA"),
        *ladder("la", "ah", "as7", 60.0, TDP * cable_m), *ladder("lb", "bh", "bs8", 60.0, TDP * cable_m),
        "Vi1 in1 0 DC 0", "Vi2 in2 0 DC 0", "Vi3 in3 0 DC 0", "Vi4 in4 0 DC 0", "Vi5 in5 0 DC 0", "Vi6 in6 0 DC 0",
        "Rin7 as7 in7 0.001", "Rin8 bs8 in8 0.001", "Iring 0 o6 DC 2.0",
        "Rl1 o1 0 1e9", "Rl2 o2 0 1e9", "Rl3 o3 0 1e9", "Rl4 o4 0 1e9", "Rl5 o5 0 1e9",
        f"Xr in1 in2 in3 in4 in5 in6 in7 in8 o1 o2 o3 o4 o5 o6 o7 o8 0 SLIPRING8 RC=0.03 NB=2 SIGR={sig} DTN=0.2u",
    ]
    if bounce_t is None:
        L += ["Rb7 o7 ra 1m", "Rb8 o8 rb 1m"]
    else:
        L += [".model SWB SW(Vt=0.5 Vh=0.05 Ron=1m Roff=1e8)", f"Vbn bn 0 PWL(0 1 {bounce_t:.9g} 1 {bounce_t + 1e-9:.9g} 0 {bounce_t + bounce_len:.9g} 0 {bounce_t + bounce_len + 1e-9:.9g} 1)",
              "Sb7 o7 ra bn 0 SWB", "Sb8 o8 rb bn 0 SWB"]
    L += [*ladder("lc", "ra", "ar", 60.0, TDP * rotor_trace_m, n=1), *ladder("ld", "rb", "br", 60.0, TDP * rotor_trace_m, n=1),
          "Rtr ar br 120", "Rbias1 vcc ar 1k", "Rbias2 br 0 1k", "Cesd1 ar 0 10p", "Cesd2 br 0 10p",
          "Xrx ror 0 0 dir ar br vcc 0 RS485_XCVR", "Vdir dir 0 DC 0", "Rro ror 0 1e9"]
    tend = 5e-6 + len(bits) * BIT + 3e-6
    return run_tran("\n".join(L), tend, 5e-9, ["v(ror)", "v(ar)", "v(br)"], tmax=5e-9, options=".options method=gear reltol=0.003", timeout=250.0)


def mast_case(c, bits, noise=True, cable_m=0.35):
    """Sensor link: flight master (U9 net SENS), 0.35 m twisted pair in the mast bore, sensor board end 120 ohm.  Noise: common-mode and differential trapezoids, 20 kHz, 20 ns edges."""
    per = 50e-6
    def trap(amp, edge=20e-9):
        pts = [(0, 0)]
        t = 5e-6
        while t < 5e-6 + (len(bits) + 6) * BIT:
            pts += [(t, 0), (t + edge, amp), (t + per / 2, amp), (t + per / 2 + edge, 0)]
            t += per
        return "PWL(" + " ".join(f"{a:.9g} {b:.5g}" for a, b in pts) + ")"
    L = ["* S-A3 sensor link", models("passives.lib", "power_ext.lib", "comms.lib"),
         "Vcc vcc 0 DC 3.3", f"Vdi di 0 {pwl_bits(bits)}", "Vde de 0 DC 3.3", "Vre reh 0 DC 3.3",
         "Xh roh reh de di ah bh vcc 0 RS485_XCVR", "Cesdm1 ah 0 1p", "Cesdm2 bh 0 1p", *master_end(c, "SENS"),
         *ladder("la", "ah", "an1", 60.0, TDP * cable_m, n=2), *ladder("lb", "bh", "bn1", 60.0, TDP * cable_m, n=2)]
    if noise:
        L += [f"Vcm cmn 0 {trap(0.5)}", f"Vdm dmn 0 {trap(0.05)}", "Ecm1 an1 as1 cmn 0 1", "Ecm2 bn1 bs1 cmn 0 1", "Edm1 as1 as2 dmn 0 0.5", "Edm2 bs1 bs2 dmn 0 -0.5"]
    else:
        L += ["Rz1 an1 as2 1m", "Rz2 bn1 bs2 1m"]
    L += ["Rtr as2 bs2 120", "Rb1 vcc as2 1meg", "Rb2 bs2 0 1meg", "Cesd1 as2 0 3p", "Cesd2 bs2 0 3p", "Xrx ror 0 0 dir as2 bs2 vcc 0 RS485_XCVR", "Vdir dir 0 DC 0", "Rro ror 0 1e9"]
    if not noise:
        pass
    # idle bias check: no driver
    tend = 5e-6 + len(bits) * BIT + 3e-6
    return run_tran("\n".join(L), tend, 5e-9, ["v(ror)", "v(as2)", "v(bs2)"], tmax=5e-9, options=".options method=gear reltol=0.003", timeout=250.0)


def idle_bias(c, pre, far_term=True, far_bias=None):
    """DC idle differential voltage with no driver active: master bias + both terminations."""
    L = [models("passives.lib"), "Vcc vcc 0 DC 3.3", *master_end(c, pre), "Rt ah bh 120" if far_term else "Rt ah bh 1e9"]
    if far_bias:
        L += [f"Rfb1 vcc ah {far_bias}", f"Rfb2 bh 0 {far_bias}"]
    r = run_op("\n".join(L), ["v(ah)", "v(bh)"])
    return (r["v(ah)"] - r["v(bh)"]) * 1e3


def ttl_case(c, bits, cable_m=0.5):
    """Flight steering bus: UART_NODE 33 ohm buffer + the board's 33 R series and 10 k pull-up; two servos at 15 pF and 10 pF of cable per 0.1 m."""
    cw = 100e-12 * cable_m
    L = ["* S-A3 TTL servo bus", models("passives.lib", "power_ext.lib", "comms.lib"),
         "Vcc vcc 0 DC 3.3", f"Vtx txd 0 {pwl_bits(bits)}", "Vte txen 0 DC 3.3",
         "Xm busi vcc 0 txd rxm txen UART_NODE ROUT=15 CIN=8p",
         "Rser busi bus1 33", "Rpu vcc bus1 10k",
         f"Xs1 bus1 bus2 0 BUS_SEG R=0.05 C={cw / 2:.4g}", f"Xs2 bus2 bus3 0 BUS_SEG R=0.05 C={cw / 2:.4g}",
         "Xn1 bus2 vcc 0 0 rx1 0 UART_NODE ROUT=33 CIN=15p", "Xn2 bus3 vcc 0 0 rx2 0 UART_NODE ROUT=33 CIN=15p",
         "Rr1 rx1 0 1e9", "Rr2 rx2 0 1e9", "Rrm rxm 0 1e9"]
    return run_tran("\n".join(L), 5e-6 + len(bits) * BIT + 2e-6, 5e-9, ["v(bus1)", "v(bus3)", "v(rx2)"], tmax=5e-9, options=".options method=gear", timeout=120.0)


def main():
    style()
    c = board("flight")
    bits = prbs7(127)
    res, crit = {}, []
    # (1) ring
    clean = ring_case(c, bits)
    e0, d0 = count_errors(clean, bits)
    eye0 = eye_min_mv(clean, bits, d0)
    k0 = next(k for k in range(40, len(bits) - 4) if bits[k:k + 3] == [0, 0, 0])
    tb = 5e-6 + k0 * BIT + 0.1e-6
    bn = ring_case(c, bits, bounce_t=tb)
    eb, _ = count_errors(bn, bits)
    res.update(ring_clean_bit_errors=e0, ring_clean_eye_min_mV=eye0, ring_bounce_2us_bit_errors=eb, ring_master_end_parts=[ln.split()[0] for ln in master_end(c, "RINGA")])
    res["ring_idle_differential_mV_both_ends_terminated_far_bias_1k"] = idle_bias(c, "RINGA", True, "1k")
    crit.append(("ring link: 0 bit errors at 1 Mbit/s through the slip ring model (flight master end as on the board)", e0 == 0))
    crit.append(("ring link: eye at the rotor board at least 400 mV", eye0 >= 400.0))
    crit.append(("ring link: idle bus (no driver) above +200 mV differential: fail-safe bias works", res["ring_idle_differential_mV_both_ends_terminated_far_bias_1k"] >= 200.0))
    # (2) mast link
    mq = mast_case(c, bits, noise=False)
    eq, dq = count_errors(mq, bits)
    eyeq = eye_min_mv(mq, bits, dq, "v(as2)", "v(bs2)")
    mn = mast_case(c, bits, noise=True)
    en, dn = count_errors(mn, bits)
    eyen = eye_min_mv(mn, bits, dn, "v(as2)", "v(bs2)")
    res.update(mast_quiet_bit_errors=eq, mast_quiet_eye_mV=eyeq, mast_noisy_bit_errors=en, mast_noisy_eye_mV=eyen)
    res["sensor_link_idle_differential_mV_one_far_termination"] = idle_bias(c, "SENS", True, None)
    crit.append(("sensor link: 0 bit errors and eye >= 400 mV without noise", eq == 0 and eyeq >= 400.0))
    crit.append(("sensor link with injected 20 kHz inverter noise (0.5 V common mode, 50 mV differential, 20 ns edges): 0 bit errors", en == 0))
    crit.append(("sensor link idle (no driver) above +200 mV: the flight-end bias works with the sensor end terminated and unbiased", res["sensor_link_idle_differential_mV_one_far_termination"] >= 200.0))
    # (3) TTL
    tt = ttl_case(c, bits)
    t = 5e-6 + (np.arange(len(bits)) + 0.5) * BIT
    b = np.array(bits)
    vfar = np.interp(t, tt["time"], tt["v(bus3)"])
    vh, vl = float(vfar[b == 1].min()), float(vfar[b == 0].max())
    k = 20 + int(np.where((b[20:-1] == 0) & (b[21:] == 1))[0][0])
    tt0 = 5e-6 + (k + 1) * BIT
    mk = (tt["time"] > tt0 - 0.3e-6) & (tt["time"] < tt0 + 0.9e-6)
    tm, vm = tt["time"][mk], tt["v(bus3)"][mk]
    rise = float((tm[np.argmax(vm > 2.97)] - tm[np.argmax(vm > 0.33)]) * 1e9)
    got = (np.interp(t + 0.1e-6, tt["time"], tt["v(rx2)"]) > 1.65).astype(int)
    et = int(np.sum(got[4:-1] != b[4:-1]))
    res.update(ttl_far_high_min_V=vh, ttl_far_low_max_V=vl, ttl_rise_10_90_ns=rise, ttl_bit_errors=et)
    crit += [("steering bus: high level at the far servo >= 0.7 Vcc (2.31 V)", vh >= 2.31), ("steering bus: low level <= 0.3 Vcc (0.99 V)", vl <= 0.99),
             ("steering bus: 10-90 % rise <= 400 ns", rise <= 400.0), ("steering bus: 0 bit errors", et == 0)]
    fig, ax = plt.subplots(3, 1, figsize=(8, 9))
    sel = (clean["time"] > 5e-6 + (k0 - 10) * BIT) & (clean["time"] < 5e-6 + (k0 + 20) * BIT)
    ax[0].plot(clean["time"][sel] * 1e6, clean["v(ar)"][sel] - clean["v(br)"][sel], lw=0.8, label="A-B at the rotor board, clean")
    selb = (bn["time"] > 5e-6 + (k0 - 10) * BIT) & (bn["time"] < 5e-6 + (k0 + 20) * BIT)
    ax[0].plot(bn["time"][selb] * 1e6, bn["v(ar)"][selb] - bn["v(br)"][selb], lw=0.8, label="2 us brush bounce on both rings")
    ax[0].set_xlabel("us"); ax[0].set_ylabel("V"); ax[0].legend(); ax[0].set_title("S-A3 ring link at 1 Mbit/s (flight master end from the board, slip ring model, rotor far end)")
    for k2 in range(10, len(bits) - 2):
        t0 = 5e-6 + k2 * BIT
        m1 = (mn["time"] >= t0) & (mn["time"] <= t0 + 2 * BIT)
        ax[1].plot((mn["time"][m1] - t0) * 1e9, mn["v(as2)"][m1] - mn["v(bs2)"][m1], "b", lw=0.3, alpha=0.4)
    ax[1].axhline(0.2, color="r", ls=":"); ax[1].axhline(-0.2, color="r", ls=":"); ax[1].set_xlabel("ns"); ax[1].set_ylabel("A-B (V)")
    ax[1].set_title("sensor link eye with injected inverter noise (red: +-200 mV receiver threshold)")
    for k2 in range(10, len(bits) - 2):
        t0 = 5e-6 + k2 * BIT
        m1 = (tt["time"] >= t0) & (tt["time"] <= t0 + 2 * BIT)
        ax[2].plot((tt["time"][m1] - t0) * 1e9, tt["v(bus3)"][m1], "g", lw=0.3, alpha=0.4)
    ax[2].axhline(2.31, color="r", ls=":"); ax[2].axhline(0.99, color="r", ls=":"); ax[2].set_xlabel("ns"); ax[2].set_ylabel("V"); ax[2].set_title("steering servo bus at the far servo (red: 0.7 and 0.3 Vcc)")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s_a3_buses.png"))
    return record("s_a3_buses", "Do the ring link, the sensor-board link and the steering servo bus work at 1 Mbit/s with the flight board's own termination and bias?", crit, res,
                  notes="Noise amplitudes are assumed. A brush bounce causes counted errors; the protocol needs CRC and retry.")


if __name__ == "__main__":
    main()
