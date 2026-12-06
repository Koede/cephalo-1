"""Tests of the stage 2 SPICE models (power_ext.lib) against closed forms.  Each test states the formula it uses."""
import math
import numpy as np
import pytest
from helpers import deck, run_tran, at, rel, window

G = ".options method=gear"


def test_tvs_clamp_point():
    # 1.5 kW SMC class 36 V TVS [recall datasheet class]: about 58 V at 25.8 A.  Model: Bv 40 V + I * 0.7 ohm
    d = deck("tvs", ["power_ext.lib"], "I1 0 a DC 25.8\nD1 0 a D_TVS36\nR1 a 0 1e9")
    r = run_tran(d, 1e-6, 1e-7, ["v(a)"])
    v = float(r["v(a)"][-1])
    assert 55.0 < v < 61.0


def test_bldc_ext_backemf_and_torque_balance():
    P, KE, R, L, w = 14, 0.0525, 0.0425, 60e-6, 100.0
    body = f"""Vw w 0 DC {w}
Vth th 0 PWL(0 0 1 {w})
XM a b c w th te BLDC_EXT R={R} L={L} KE={KE} P={P} SHAPE=1
Ra a 0 1e7
Rb b 0 1e7
Rc c 0 1e7
"""
    # open circuit: line-to-line peak = sqrt(3) KE w
    r = run_tran(deck("emf", ["power_ext.lib"], body + "Bll ll 0 V = V(a)-V(b)\n"), 0.02, 2e-6, ["v(ll)"], options=G)
    pk = np.max(np.abs(r["v(ll)"][r["time"] > 0.005]))
    assert rel(pk, math.sqrt(3) * KE * w) < 0.03
    # shorted phases: mechanical power absorbed = copper loss
    body2 = f"""Vw w 0 DC {w}
Vth th 0 PWL(0 0 1 {w})
XM a b c w th te BLDC_EXT R={R} L={L} KE={KE} P={P} SHAPE=1
Vka a 0 0
Vkb b 0 0
Vkc c 0 0
"""
    r2 = run_tran(deck("short", ["power_ext.lib"], body2), 0.02, 2e-6, ["v(te)", "i(vka)", "i(vkb)", "i(vkc)"], options=G)
    m = r2["time"] > 0.01
    pw = -np.mean(r2["v(te)"][m]) * w
    pcu = R * np.mean(r2["i(vka)"][m] ** 2 + r2["i(vkb)"][m] ** 2 + r2["i(vkc)"][m] ** 2)
    assert pw > 0 and rel(pw, pcu) < 0.03


@pytest.mark.parametrize("vbus", [15.0, 30.0])
def test_inv3_avg2_switching_loss_is_linear_in_bus_voltage(vbus):
    """Closed form: switching power per phase = FSW * ESW * (|i| / IREF) * (Vbus / VREF).  The extra bus current is FSW*ESW/(VREF*IREF) * sum|i| and does not depend on Vbus
    (an earlier model had a second factor Vbus here: 30 W of false loss per ESC at 29 V, found by sims/s2_loss_audit.py)."""
    fsw, esw, vref, iref = 20e3, 1e-3, 30.0, 30.0           # large ESW so that the loss is easy to resolve
    body = f"""Vb vbus 0 DC {vbus}
Vda da 0 DC 0.6
Vdb db 0 DC 0.6
Vdc dc 0 DC 0.6
Ven en 0 DC 1
XI vbus 0 a b c da db dc en INV3_AVG2 RON=1u FSW={fsw} ESW={esw} VREF={vref} IREF={iref}
Ra a 0 1
Rb b 0 1
Rc c 0 1
"""
    r = run_tran(deck("swloss", ["power_ext.lib"], body), 1e-3, 1e-6, ["i(vb)"], options=G)
    i_phase = 0.6 * vbus
    i_bus = abs(float(r["i(vb)"][-1]))
    i_cond = 3 * 0.6 * i_phase
    i_sw = i_bus - i_cond
    expect = fsw * esw / (vref * iref) * 3 * i_phase
    assert rel(i_sw, expect) < 0.02
    p_sw = vbus * i_sw
    assert rel(p_sw, 3 * fsw * esw * (i_phase / iref) * (vbus / vref)) < 0.02


def test_inv3_avg2_dc_gain_and_coast():
    # enabled, duty 0.5 on all legs, no load: phase voltage = 0.5 Vbus.  Bus current with no motor = switching loss only (0 at zero current).
    body = """Vb vbus 0 DC 30
Vda da 0 DC 0.6
Vdb db 0 DC 0.6
Vdc dc 0 DC 0.6
Ven en 0 DC 1
XI vbus 0 a b c da db dc en INV3_AVG2 RON=3m
Ra a 0 1
Rb b 0 1
Rc c 0 1
"""
    r = run_tran(deck("inv", ["power_ext.lib"], body), 1e-3, 1e-6, ["v(a)", "i(vb)"], options=G)
    assert rel(float(r["v(a)"][-1]), 0.6 * 30 * 1 / (1 + 0.003)) < 0.01
    # bus current: 3 legs each 0.6 * 18 A = 10.8 A, drawn from the source (negative branch current convention)
    assert rel(abs(float(r["i(vb)"][-1])), 3 * 0.6 * 17.95 + 20e3 * 25e-6 / (30 * 30) * 3 * 17.95) < 0.01
    # disabled: motor at speed drives the six body diodes: bus charges to line-to-line peak minus two diode drops
    body2 = """Vw w 0 DC 200
Vth th 0 PWL(0 0 1 200)
XM a b c w th te BLDC_EXT R=0.0425 L=60u KE=0.0525 P=14 SHAPE=1
Vda da 0 DC 0.5
Vdb db 0 DC 0.5
Vdc dc 0 DC 0.5
Ven en 0 DC 0
XI vbus 0 a b c da db dc en INV3_AVG2
Cb vbus 0 1000u
Rl vbus 0 1000
"""
    r2 = run_tran(deck("coast", ["power_ext.lib"], body2), 0.05, 2e-6, ["v(vbus)"], options=G)
    vpk = math.sqrt(3) * 0.0525 * 200
    vb = float(r2["v(vbus)"][-1])
    assert vpk - 3.0 < vb < vpk


def test_efuse_limit_trip_and_reset():
    body = """Vin vin 0 DC 12
Ven en 0 PWL(0 3.3 0.2 3.3 0.201 0 0.21 0 0.211 3.3)
XU vin out en 0 flt EFUSE RON=25m ILIM=3 TTRIP=20m
Bld out 0 I = V(out)*(1e-3 + 19.999*u(time-0.01)*(1-u(time-0.1)))
"""
    r = run_tran(deck("efuse", ["power_ext.lib"], body), 0.3, 20e-6, ["v(out)", "i(vin)", "v(flt)"], options=G)
    t = r["time"]
    assert at(r, "v(out)", 0.005) > 11.9                           # normal, 12 mA load
    i_short = -at(r, "i(vin)", 0.015)
    assert 2.8 < i_short < 3.6                                      # constant-current limit near ILIM
    assert at(r, "v(flt)", 0.2) > 3.0 and at(r, "v(out)", 0.15) < 0.5   # tripped and latched open after the 20 ms timer, load released at 0.1 s
    assert at(r, "v(flt)", 0.29) < 0.5 and at(r, "v(out)", 0.29) > 11.5   # EN cycled: reset and back on


def test_buckic_regulation_power_and_limit():
    body = """Vin vin 0 DC 29.6
Ven en 0 PWL(0 0 10u 3.3)
XU vin en bst sw fb 0 BUCKIC_AVG VREF=0.8 DIV=15 ILIM=6.5 KI=100 KD=2.1u
L1 sw out 10u
XC out 0 CAP_ESR C=100u ESR=10m ESL=1n
Cb bst sw 100n
R1 out fb 14k
R2 fb 0 1k
Bld out 0 I = V(out)*(u(time-3m)*(1-u(time-6m))*(1/2.4) + u(time-6m)/1.2)
"""
    r = run_tran(deck("buck", ["power_ext.lib", "passives.lib"], body), 9e-3, 2e-6, ["v(out)", "i(vin)", "i(v.xu.vsns)"], options=G)
    assert abs(at(r, "v(out)", 2.9e-3) - 12.0) < 0.05
    assert abs(at(r, "v(out)", 5.9e-3) - 12.0) < 0.1
    pin = -at(r, "i(vin)", 5.9e-3) * 29.6
    assert 0.88 < (5 * 12.0) / pin < 1.0                              # efficiency 88..100 % from conduction loss only
    assert at(r, "v(out)", 8.9e-3) < 9.0                              # a 1.2 ohm load needs 10 A, beyond the 6.5 A limit: output collapses
    assert 6.0 < at(r, "i(v.xu.vsns)", 8.9e-3) < 7.5                  # inductor current held near the limit


def test_rs485_xcvr_levels():
    body = """V3 vcc 0 DC 3.3
Vdi di 0 PULSE(0 3.3 1u 5n 5n 1u 2u)
Vde de 0 DC 3.3
XT ro 0 de di a b vcc 0 RS485_XCVR
Rt a b 120
XR ro2 0 0 di2 a b vcc 0 RS485_XCVR
Rdi2 di2 0 1e8
"""
    r = run_tran(deck("rs485", ["power_ext.lib"], body), 6e-6, 5e-9, ["v(a)", "v(b)", "v(ro2)"], options=G)
    va, vb = at(r, "v(a)", 1.5e-6), at(r, "v(b)", 1.5e-6)
    assert va > 2.5 and vb < 0.8                                      # driven high: A high, B low, 120 ohm termination
    assert at(r, "v(ro2)", 1.5e-6) > 3.0 and at(r, "v(ro2)", 2.5e-6) < 0.3   # the second node receives both polarities


def test_efuse_closes_into_a_capacitor_when_enable_comes_from_a_slow_divider():
    """Regression: the pass resistance used to fall linearly from 1e9 ohm, which crossed all the decades in about 1 ns when EN rose slowly (a divider on a ramping ring); ngspice
    then stopped with 'timestep too small'.  With the log-linear fall the run completes, the capacitor charges at the current limit and ends at the input voltage."""
    body = """Vsup sp 0 PWL(0 0 5m 29.6)
Rs sp vin 0.05
Rt vin en 100k
Rb en 0 22k
XU vin out en 0 flt EFUSE RON=15m ILIM=10 TTRIP=20m VEN=1.2
Cb out 0 242u
"""
    r = run_tran(deck("efuse_slow", ["power_ext.lib"], body), 12e-3, 2e-6, ["v(out)", "i(vsup)", "v(flt)"], options=G, uic=True, tmax=5e-6)
    assert r["time"][-1] >= 11.99e-3                                  # the run reached the end
    assert at(r, "v(out)", 11.9e-3) > 29.4                            # capacitor charged to the supply through RON
    assert float(np.max(-r["i(vsup)"])) < 11.0                        # no more than the 10 A limit plus a little
    assert at(r, "v(flt)", 11.9e-3) < 0.5                             # no trip: the charge pulse is shorter than the 20 ms timer
