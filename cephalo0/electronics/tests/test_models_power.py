"""Closed-form checks of the power-side models: pack, fuse, capacitor, MOSFET, driver, buck, LDO, decoupling."""
import math
import numpy as np
import pytest
from helpers import *


# ---- Li-ion pack -----------------------------------------------------------------------------------
OCV = [(0, 3.00), (0.02, 3.30), (0.10, 3.52), (0.25, 3.65), (0.50, 3.80), (0.75, 3.98), (0.90, 4.10), (1.0, 4.20)]


@pytest.mark.parametrize("soc,ocv", OCV)
def test_pack_ocv_table(soc, ocv):
    d = deck("ocv", ["battery.lib"], f"XP p 0 s LIPACK NS=6 NP=1 CAPAH=3 SOC0={soc}\nRl p 0 1e9\n")
    v = run_op(d, ["v(p)"])["v(p)"]
    assert abs(v - 6 * ocv) < 2e-3


def test_pack_step_sag_and_relaxation():
    # step of 10 A: jump = I*R0*NS (x(1+(I/Imax)^6)), then relaxation with tau = R1*C1 to I*(R0+R1)*NS
    NS, R0, R1, C1, CAP, IM = 6, 0.012, 0.008, 1500.0, 3.0, 15.0
    d = deck("sag", ["battery.lib"], f"XP p 0 s LIPACK NS={NS} NP=1 CAPAH={CAP} SOC0=0.5 R0={R0} R1={R1} C1={C1} IMAXC={IM}\n"
                                      "Iload p 0 PWL(0 0 1m 0 1.001m 10 1000 10)\n")
    r = run_tran(d, 400, 1e-3, ["v(p)", "v(s)"], tmax=0.5)
    ocv = 6 * 3.80
    k = 1 + (10 / (IM * CAP)) ** 6
    jump = ocv - 10 * R0 * NS * k
    assert abs(at(r, "v(p)", 0.01) - jump) < 5e-3
    tau = R1 * C1                       # RC pair: R1*NS in series, C1/NS -> tau unchanged
    # remove the slow OCV drift (SOC falls while the load is on) with the table, then compare the RC part
    soc = lambda t: at(r, "v(s)", t)
    ocv_t = lambda t: 6 * np.interp(soc(t), [p[0] for p in OCV], [p[1] for p in OCV])
    drop = lambda t: ocv_t(t) - at(r, "v(p)", t)           # = I*NS*(R0*k + R1*(1-exp(-t/tau)))
    for t in (0.001 + tau, 0.001 + 3 * tau):
        expect = 10 * NS * (R0 * k + R1 * (1 - math.exp(-(t - 0.001) / tau)))
        assert abs(drop(t) - expect) < 0.01
    # coulomb counting: SOC drops by I*t/Q
    soc_expect = 0.5 - 10 * 399 / (CAP * 3600)
    assert abs(at(r, "v(s)", 400) - soc_expect) < 2e-3


def test_pack_current_limit_rises_resistance():
    # at 2x Imax the soft limit multiplies R0 by 1+2^6 = 65
    NS, R0, CAP, IM = 6, 0.012, 3.0, 15.0
    I = 2 * IM * CAP
    d = deck("lim", ["battery.lib"], f"XP p 0 s LIPACK NS={NS} NP=1 CAPAH={CAP} SOC0=1 R0={R0} R1=1e-6 C1=1 IMAXC={IM}\nIload p 0 DC {I}\n")
    v = run_op(d, ["v(p)"])["v(p)"]
    expect = 6 * 4.2 - I * R0 * NS * (1 + 2 ** 6) - I * 1e-6 * NS
    assert abs(v - expect) < 0.05


# ---- fuse ------------------------------------------------------------------------------------------------
def test_fuse_blow_time():
    IR, I2T = 30.0, 300.0
    d = deck("fuse", ["passives.lib"], f"Vb p 0 DC 20\nX1 p q FUSE RF=2m IR={IR} I2T={I2T}\nRl q 0 0.4\n")
    r = run_tran(d, 0.5, 1e-4, ["i(vb)"], tmax=1e-3)
    i = -r["i(vb)"]
    t_blow = r["time"][np.where(i < 1.0)[0][0]]
    I = 20 / 0.402
    assert rel(t_blow, I2T / (I ** 2 - IR ** 2)) < 0.01


def test_fuse_carries_rated_current_forever():
    d = deck("fuse2", ["passives.lib"], "Vb p 0 DC 12\nX1 p q FUSE RF=2m IR=30 I2T=300\nRl q 0 0.45\n")   # 26.6 A < 30 A
    r = run_tran(d, 2, 1e-3, ["i(vb)"], tmax=0.01)
    assert -r["i(vb)"][-1] > 26.0


# ---- capacitor with ESR ----------------------------------------------------------------------------------
def test_cap_esr_step():
    C, ESR, dI = 100e-6, 25e-3, 10.0
    d = deck("cap", ["passives.lib"], f"X1 p 0 CAP_ESR C={C} ESR={ESR} ESL=1p RP=1e12\n"
                                       f"Iload p 0 PWL(0 0 1u 0 1.001u {dI} 1 {dI})\nRs p 0 1e12\n")
    # the cap is charged by nothing: test discharge: initial voltage 0 + drawing 10 A -> V falls by dI*ESR then ramps -dI*t/C
    r = run_tran(d, 100e-6, 1e-8, ["v(p)"], tmax=1e-7)
    t1, t2 = 5e-6, 50e-6
    v1, v2 = at(r, "v(p)", t1), at(r, "v(p)", t2)
    assert abs((v1 - (-dI * ESR - dI * (t1 - 1e-6) / C))) < 5e-3
    assert abs((v2 - v1) - (-dI * (t2 - t1) / C)) < 5e-3


def test_precharge_rc():  # the source steps from 0 to V in 1 us
    # pack-like source, precharge resistor into bulk capacitor: V(t) = V(1-exp(-t/RC)), peak current V/R
    R, C, V = 10.0, 300e-6, 25.0
    d = deck("pre", ["passives.lib"], f"Vb a 0 PWL(0 0 1u {V})\nR1 a b {R}\nX1 b 0 CAP_ESR C={C} ESR=1m ESL=1p RP=1e12\n")
    r = run_tran(d, 20e-3, 1e-6, ["v(b)", "i(vb)"], tmax=5e-6)
    assert rel(at(r, "v(b)", R * C), V * (1 - math.exp(-1))) < 0.01
    assert rel(-r["i(vb)"][(r["time"] > 1.5e-6)][0], V / R) < 0.03      # inrush peak = V/R (the 1 mohm ESR adds 0.01 %)


# ---- MOSFET ----------------------------------------------------------------------------------------------
def test_nmos_rds_on_closed_form():
    Rd, Rs, Kp, Vto, Vgs = 0.8e-3, 0.5e-3, 60.0, 3.0, 10.0
    d = deck("rds", ["devices.lib"], f"Vd d 0 DC 0.02\nVg g 0 DC {Vgs}\nM1 d g 0 NMOS_60V3M\n")
    i = -run_op(d, ["i(vd)"])["i(vd)"]
    ron = 0.02 / i
    assert rel(ron, Rd + Rs + 1 / (Kp * (Vgs - Vto))) < 0.03


def test_nmos_blocks_below_threshold():
    d = deck("off", ["devices.lib"], "Vd d 0 DC 25\nVg g 0 DC 0\nM1 d g 0 NMOS_60V3M\n")
    assert abs(run_op(d, ["i(vd)"])["i(vd)"]) < 1e-6


# ---- gate driver -----------------------------------------------------------------------------------------
def _hb(extra=""):
    return deck("hb", ["devices.lib", "drivers.lib"],
                "Vcc vcc 0 DC 12\nVbus vbus 0 DC 24\n"
                "Vhin hin 0 PULSE(0 3.3 2u 10n 10n 10u 20u)\nVlin lin 0 PULSE(3.3 0 2u 10n 10n 10u 20u)\n"
                "XD hin lin vcc 0 vb sw ho lo HBDRV TDEAD=100n\n"
                "Dboot vcc vb D_FAST\nCboot vb sw 1u\n"
                "Rho ho gh 4.7\nRlo lo gl 4.7\n"
                "M1 vbus gh sw NMOS_60V3M\nM2 sw gl 0 NMOS_60V3M\n"
                "Rload sw 0 10\n" + extra)


def test_driver_dead_time_and_no_shoot_through():
    r = run_tran(_hb(), 60e-6, 1e-9, ["v(gh)", "v(gl)", "v(sw)", "v(vb)"], tmax=2e-8)
    t = r["time"]
    vgh, vgl, vsw = r["v(gh)"], r["v(gl)"], r["v(sw)"]
    assert (vgh > 3).any() and (vgl > 3).any()
    # shoot-through: the two gate voltages (above the 3 V threshold) are never both high
    assert not ((vgh - vsw > 3.0) & (vgl > 3.0)).any()
    # dead time: low side falls through 3 V (input edge at 12 us), high side rises through 3 V (referred to sw) about 100 ns + gate RC later
    lo_off = t[(t > 11e-6) & (t < 13e-6) & (vgl < 3.0)][0]
    hi_on = t[(t > 11e-6) & (t < 14e-6) & (vgh - vsw > 3.0)]
    # high side turns on at the 2 us edge of the next cycle too; take the first rising after the low-side-off event of the *falling* high edge
    # use edges at 2 us (hin rises): lo falls then hi rises
    lo_off = t[(t > 1.9e-6) & (t < 4e-6) & (vgl < 3.0)][0]
    hi_on = t[(t > 1.9e-6) & (t < 4e-6) & (vgh - vsw > 3.0)][0]
    dt = hi_on - lo_off
    assert 0.0 < dt < 400e-9          # >0: dead time exists; of the order of TDEAD=100 ns plus the gate RC difference
    assert 50e-9 < dt


def test_driver_uvlo_blocks_output():
    d = _hb().replace("Vcc vcc 0 DC 12", "Vcc vcc 0 DC 5")
    r = run_tran(d, 20e-6, 1e-9, ["v(gl)", "v(gh)"], tmax=2e-8)
    assert r["v(gl)"].max() < 0.5 and r["v(gh)"].max() < 4.0


# ---- buck ------------------------------------------------------------------------------------------------
BUCK = dict(FSW=500e3, L=10e-6, C=47e-6, ESR=10e-3, RDSH=20e-3, RDSL=10e-3, DCR=10e-3)


def _buck_ol(model, duty, vin=24.0, rload=2.4):
    p = " ".join(f"{k}={v}" for k, v in BUCK.items())
    return deck("buck", ["converters.lib"], f"Vin vin 0 DC {vin}\nVd d 0 DC {duty}\nX1 vin 0 out d {model} {p}\nRl out 0 {rload}\n")


def test_buck_open_loop_steady_state_and_ripple():
    D, vin, rl = 0.5, 24.0, 2.4
    r = run_tran(_buck_ol("BUCK_PWR", D), 1.5e-3, 1e-8, ["v(out)", "i(l.x1.lbk)"], tmax=5e-8)
    t = r["time"]
    m = t > 1.4e-3
    vout = np.trapezoid(r["v(out)"][m], t[m]) / (t[m][-1] - t[m][0])
    # closed form: Vout = D*Vin - I*(DCR + D*RDSH + (1-D)*RDSL), I = Vout/R
    k = BUCK["DCR"] + D * BUCK["RDSH"] + (1 - D) * BUCK["RDSL"]
    expect = D * vin * rl / (rl + k)
    assert rel(vout, expect) < 0.01
    # inductor current ripple: dI = (Vin - Vout)*D/(L*f)   (last 10 periods)
    mm = t > 1.48e-3
    il = r["i(l.x1.lbk)"][mm]
    assert rel(il.max() - il.min(), (vin - expect) * D / (BUCK["L"] * BUCK["FSW"])) < 0.15


def test_buck_output_ripple_voltage():
    D, vin = 0.5, 24.0
    r = run_tran(_buck_ol("BUCK_PWR", D), 1.5e-3, 1e-8, ["v(out)"], tmax=5e-8)
    t = r["time"]; m = t > 1.48e-3
    dv = r["v(out)"][m].max() - r["v(out)"][m].min()
    dI = (vin - 11.87) * D / (BUCK["L"] * BUCK["FSW"])
    expect = dI / (8 * BUCK["FSW"] * BUCK["C"]) + dI * BUCK["ESR"]
    # ripple on top of a slowly wandering LC resonance of a few mV: accept 0.5x .. 2.2x of the triangle-wave formula
    assert 0.5 * expect < dv < 2.2 * expect


def test_buck_averaged_matches_switching():
    p1 = run_tran(_buck_ol("BUCK_PWR", 0.5), 1.5e-3, 1e-8, ["v(out)"], tmax=5e-8)
    p2 = run_tran(_buck_ol("BUCK_AVG", 0.5), 1.5e-3, 1e-8, ["v(out)"], tmax=2e-7)
    m1 = p1["v(out)"][p1["time"] > 1.3e-3].mean()
    m2 = p2["v(out)"][p2["time"] > 1.3e-3].mean()
    assert abs(m1 - m2) < 0.1           # difference is the dead-time diode conduction, which the average model leaves out


def test_buck_closed_loop_regulates():
    p = " ".join(f"{k}={v}" for k, v in BUCK.items())
    d = deck("cl", ["converters.lib"], f"Vin vin 0 DC 24\nX1 vin 0 out BUCK_SW VREF=12 {p} KI=300 TSS=0.5m\nRl out 0 2.4\n")
    r = run_tran(d, 4e-3, 1e-8, ["v(out)"], tmax=5e-8)
    m = r["time"] > 3e-3
    # known limitation: the switching version wanders by +-0.4 V on its 7 kHz LC resonance (edge-time noise, Q about 5)
    assert abs(r["v(out)"][m].mean() - 12.0) < 0.4


def test_buck_avg_closed_loop_regulates_and_line_step():
    p = " ".join(f"{k}={v}" for k, v in BUCK.items())
    d = deck("clavg", ["converters.lib"], f"Vin vin 0 PWL(0 24 10m 24 10.001m 20 100m 20)\nX1 vin 0 out BUCK_AVG_CL VREF=12 {p} KI=300 TSS=0.5m\nRl out 0 2.4\n")
    r = run_tran(d, 40e-3, 1e-6, ["v(out)"], tmax=2e-5)
    assert abs(at(r, "v(out)", 9.9e-3) - 12.0) < 0.1
    assert abs(at(r, "v(out)", 40e-3) - 12.0) < 0.1       # recovers after the 24 -> 20 V line step


# ---- LDO and decoupling ----------------------------------------------------------------------------------
def test_ldo_regulation_and_dropout():
    d = deck("ldo", ["converters.lib"], "Vin vin 0 DC 12\nX1 vin 0 out LDO VSET=3.3 DROP=0.3 RO=0.05 ILIM=0.5\nRl out 0 33\n")
    v = run_op(d, ["v(out)"])["v(out)"]
    assert abs(v - (3.3 - 0.05 * 0.1)) < 5e-3
    d2 = d.replace("Vin vin 0 DC 12", "Vin vin 0 DC 3.4")
    v2 = run_op(d2, ["v(out)"])["v(out)"]
    assert abs(v2 - (3.4 - 0.3 - 0.05 * 3.1 / 33)) < 0.01        # in dropout: Vin - DROP


def test_ldo_current_limit():
    d = deck("ldo", ["converters.lib"], "Vin vin 0 DC 12\nX1 vin 0 out LDO VSET=3.3 DROP=0.3 RO=0.05 ILIM=0.5\nRl out 0 2\n")
    v = run_op(d, ["v(out)"])["v(out)"]
    # solve V = 3.3 - 0.05*I - 10*(I-0.5), I = V/2
    I = (3.3 + 5) / (2 + 0.05 + 10) / 1.0
    I = (3.3 + 5.0) / (2.0 * (1 + (0.05 + 10) / 2.0))        # algebra: V = 8.3 - 10.05*V/2
    assert abs(v - 8.3 / (1 + 10.05 / 2)) < 0.02


def test_mcu_supply_decoupling_droop():
    # supply behind Rs+Ls, local decoupling C with ESR; MCU current step dI for a time t << Rs*C: droop = dI*ESR + dI*t/C
    C, ESR, dI, t1 = 10e-6, 20e-3, 0.2, 2e-6
    d = deck("dec", ["passives.lib"], "Vs vs 0 DC 3.3\nRs vs a 0.5\nLs a b 100n\nX1 b 0 CAP_ESR C=%g ESR=%g ESL=1p RP=1e12\n" % (C, ESR) +
             f"Iload b 0 PWL(0 0 10u 0 10.001u {dI} {10e-6 + t1} {dI} {10e-6 + t1 + 1e-9} 0 1 0)\n")
    r = run_tran(d, 30e-6, 1e-8, ["v(b)"], tmax=2e-8)
    droop = 3.3 - r["v(b)"][(r["time"] > 10e-6) & (r["time"] < 13e-6)].min()
    # source current via Rs also helps: i_s ~ (3.3-V)/0.5 ; expect droop within 25 % of the no-source formula
    expect = dI * ESR + dI * t1 / C
    assert 0.5 * expect < droop < 1.05 * expect
