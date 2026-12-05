"""Closed-form checks: current-sense amplifier, ADC, half duplex UART bus, slip ring."""
import math
import numpy as np
import pytest
from helpers import *


def test_csa_gain_offset_and_bandwidth():
    G, BW, VB = 20.0, 300e3, 1.65
    d = deck("csa", ["sensing.lib"], f"Vcc vcc 0 DC 3.3\nVin inp 0 PWL(0 0 10n 0.010 1 0.010)\nX1 inp 0 out vcc 0 CSA GAIN={G} BW={BW} VBIAS={VB}\nRl out 0 100k\n")
    r = run_tran(d, 5e-6, 1e-9, ["v(out)"], tmax=5e-9)
    tau = 1 / (2 * math.pi * BW)
    assert abs(at(r, "v(out)", 5e-6) - (VB + G * 0.010)) < 2e-3
    v_tau = VB + (G * 0.010) * (1 - math.exp(-1))
    assert abs(at(r, "v(out)", 10e-9 + tau) - v_tau) < 0.01
    # bias with zero input and negative current
    d2 = d.replace("PWL(0 0 10n 0.010 1 0.010)", "DC -0.02")
    assert abs(run_op(d2, ["v(out)"])["v(out)"] - (VB - G * 0.02)) < 2e-3


def test_csa_clamps_to_supply():
    d = deck("csa", ["sensing.lib"], "Vcc vcc 0 DC 3.3\nVin inp 0 DC 0.2\nX1 inp 0 out vcc 0 CSA GAIN=20 BW=300k VBIAS=1.65\nRl out 0 100k\n")
    assert abs(run_op(d, ["v(out)"])["v(out)"] - 3.25) < 0.01


@pytest.mark.parametrize("vin", [0.0, 0.0004, 1.2345, 3.2999, 3.4])
def test_adc_code_is_floor(vin):
    d = deck("adc", ["sensing.lib"], f"Vin in 0 DC {vin}\nVs samp 0 DC 3.3\nX1 in samp code 0 ADC_SAR VREF=3.3 BITS=12 RSW=1k CS=5p\n")
    code = run_op(d, ["v(code)"])["v(code)"]
    assert code == min(4095, math.floor(vin / 3.3 * 4096))


def test_adc_sample_time_settling():
    # source resistance 10k + switch 1k into 5 pF: tau = 55 ns.  The input steps 0 -> 2 V before the sampling pulse; the
    # switch is closed for about 56.7 ns (pulse width 55 ns + half of each 1 ns edge at the 0.5 V threshold of a 3.3 V pulse).
    d = deck("adc", ["sensing.lib"], "Vin in0 0 PWL(0 0 50n 0 51n 2.0 1 2.0)\nRsrc in0 in 10k\nVs samp 0 PULSE(0 3.3 100n 1n 1n 55n 1u)\n"
                                      "X1 in samp code 0 ADC_SAR VREF=3.3 BITS=12 RSW=1k CS=5p\n")
    r = run_tran(d, 400e-9, 1e-10, ["v(x1.cs)"], tmax=5e-10)
    t_closed = 55e-9 + 1e-9 * (1 - 2 * 0.5 / 3.3)
    assert abs(at(r, "v(x1.cs)", 300e-9) - 2.0 * (1 - math.exp(-t_closed / 55e-9))) < 0.03


def _bit_waveform(byte, tbit, t0=2e-6, vhi=3.3):
    bits = [0] + [(byte >> i) & 1 for i in range(8)] + [1]
    pts = [(0, vhi)]
    t = t0
    cur = vhi
    for b in bits:
        v = vhi if b else 0.0
        if v != cur:
            pts += [(t, cur), (t + 5e-9, v)]
            cur = v
        t += tbit
    pts += [(t, cur)]
    return pts, t0, t


def _decode(res, tbit, t0, vcc=3.3):
    out = 0
    for i in range(8):
        ts = t0 + tbit * (1.5 + i)
        if at(res, "v(rxd2)", ts) > vcc / 2:
            out |= 1 << i
    start_ok = at(res, "v(rxd2)", t0 + 0.5 * tbit) < vcc / 2
    stop_ok = at(res, "v(rxd2)", t0 + 9.5 * tbit) > vcc / 2
    return out, start_ok and stop_ok


def _uart_deck(cline, rpu, byte, tbit):
    pts, t0, t1 = _bit_waveform(byte, tbit)
    pwl = " ".join(f"{t:.9g} {v}" for t, v in pts)
    body = (f"Vcc vcc 0 DC 3.3\nRpu bus vcc {rpu}\nXS1 bus b2 0 BUS_SEG R=2 C={cline}\n"
            f"Vtx txd1 0 PWL({pwl})\nVen1 txen1 0 DC 3.3\nVen2 txen2 0 DC 0\nVtd2 txd2 0 DC 3.3\n"
            "XN1 bus vcc 0 txd1 rxd1 txen1 UART_NODE OD=1 ROUT=50 CIN=10p\n"
            "XN2 b2 vcc 0 txd2 rxd2 txen2 UART_NODE OD=1 ROUT=50 CIN=10p\n")
    return deck("uart", ["comms.lib"], body), t0, t1


def test_uart_bus_rise_time_is_2p2_rc():
    rpu, cline = 4700.0, 100e-12
    d, t0, t1 = _uart_deck(cline, rpu, 0x00, 1e-6)      # 0x00: node 1 holds the bus low for 9 bit times, then releases it
    r = run_tran(d, t0 + 9e-6 + 6e-6, 1e-9, ["v(bus)"], tmax=1e-8)
    t = r["time"]; v = r["v(bus)"]
    m = t > t0 + 9e-6                       # bus is released at t0 + 9 bit times (start bit + 8 zero bits)
    t10 = t[m][np.argmax(v[m] > 0.33)]
    t90 = t[m][np.argmax(v[m] > 2.97)]
    ctot = cline + 10e-12 * 2          # line + two node input capacitances
    assert rel(t90 - t10, 2.2 * rpu * ctot) < 0.12


def test_uart_byte_decodes_at_1mbit_and_fails_with_huge_capacitance():
    d, t0, t1 = _uart_deck(60e-12, 2200.0, 0x5A, 1e-6)
    r = run_tran(d, t1 + 2e-6, 1e-9, ["v(rxd2)"], tmax=2e-8)
    byte, ok = _decode(r, 1e-6, t0)
    assert ok and byte == 0x5A
    d, t0, t1 = _uart_deck(3e-9, 10000.0, 0x5A, 1e-6)       # RC = 30 us >> 1 us bit
    r = run_tran(d, t1 + 2e-6, 1e-9, ["v(rxd2)"], tmax=2e-8)
    byte, ok = _decode(r, 1e-6, t0)
    assert not (ok and byte == 0x5A)


def _ring(extra, n=4, **p):
    from lib.slipring import slipring_subckt
    prm = " ".join(f"{k}={v}" for k, v in p.items())
    ins = " ".join(f"in{i}" for i in range(1, n + 1)); outs = " ".join(f"out{i}" for i in range(1, n + 1))
    return f"* ring\n" + slipring_subckt(n) + f"XR {ins} {outs} 0 SLIPRING{n} {prm}\n" + extra + "\n"


def test_slipring_dc_drop():
    d = _ring("Is 0 in1 DC 5\nRl out1 0 1.0\nRz1 in2 0 1\nRz2 in3 0 1\nRz3 in4 0 1\nRz4 out2 0 1\nRz5 out3 0 1\nRz6 out4 0 1\n", RC=0.03, NB=2, SIGR=0)
    # 5 A forced into in1: drop across the contact = I*RC/NB, out1 = 5 A * 1 ohm
    r = run_op(d, ["v(in1)", "v(out1)"])
    # current source forces 5 A into in1 -> out1 = 5 V, in1 = 5 + 5*0.015
    assert abs(r["v(out1)"] - 5.0) < 1e-6
    assert abs(r["v(in1)"] - r["v(out1)"] - 5 * 0.03 / 2) < 1e-6


def test_slipring_contact_noise_rms():
    sig, nb, I = 0.01, 1, 2.0
    dtn = 2e-6
    d = _ring(f"Is 0 in1 DC {I}\nRl out1 0 1.0\nRz1 in2 0 1\nRz2 in3 0 1\nRz3 in4 0 1\nRz4 out2 0 1\nRz5 out3 0 1\nRz6 out4 0 1\n", RC=0.03, NB=nb, SIGR=sig, DTN=dtn)
    r = run_tran(d, 6e-3, 1e-7, ["v(in1)", "v(out1)"], tmax=dtn / 4)
    ts = np.arange(200, 2900) * dtn          # exactly on the TRNOISE sample instants (it interpolates linearly in between)
    drop = np.interp(ts, r["time"], r["v(in1)"] - r["v(out1)"])
    assert abs(drop.mean() - I * 0.03 / nb) < I * sig / nb * 0.2 + 1e-3
    assert abs(drop.std() - I * sig / nb) / (I * sig / nb) < 0.15          # white resistance noise: v_rms = I*SIGR/NB


def test_slipring_crosstalk_is_capacitive_divider():
    CX, CG = 20e-12, 30e-12
    d = _ring("Vs1 in1 0 PWL(0 0 10n 3.3)\nRv in2 0 1Meg\nRg3 in3 0 1\nRg4 in4 0 1\n", RC=0.03, NB=1, SIGR=0, CX=CX, CG=CG)
    r = run_tran(d, 2e-6, 1e-9, ["v(out2)"], tmax=5e-9)
    # victim ring 2: neighbours ch1 (driven, low impedance) and ch3 (held at ground by 1 ohm): C to ground = CG + CX, coupling CX
    expect = 3.3 * CX / (CX + CX + CG)
    assert rel(at(r, "v(out2)", 100e-9), expect) < 0.05
