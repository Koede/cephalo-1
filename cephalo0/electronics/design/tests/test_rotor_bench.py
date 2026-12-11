"""Rotor board bench (sims/rotor_deck.py): the board powers up from a slow ring ramp, the rails are right, a stalled servo is held up and a 1 ms ring dropout is ridden through.
Each run is a batch ngspice job of about 2 s."""
import os
import sys

DESIGN = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(DESIGN, "sims"))
sys.path.insert(0, DESIGN)

import numpy as np          # noqa: E402

from rotor_deck import Bench   # noqa: E402


def test_idle_power_up_rails():
    r = Bench().run(0.030, tstep=2e-6, tmax=20e-6)
    t = r["time"]
    w = t > 0.020
    assert t[-1] >= 0.0299
    assert 11.8 < r["v(v12)"][w].mean() < 12.2
    assert 5.9 < r["v(v6)"][w].mean() < 6.1
    assert 3.25 < r["v(v3v3)"][w].mean() < 3.35
    assert 0.05 < (-r["i(vsup)"][w]).mean() < 0.2                       # about 3 W from the 29.6 V supply [sim]
    assert r["v(v3v3)"].min() > -0.5                                    # no large negative rail at the start (the LDO output is clamped at 0)


def test_one_stalled_servo_is_held_up():
    r = Bench(stalls=[("S12A", "SL", 0.015, 1.0)]).run(0.035, tstep=2e-6, tmax=20e-6)
    t = r["time"]
    w = t > 0.0155
    assert r["v(v12)"][w].min() > 11.4 and r["v(v3v3)"][w].min() > 3.2
    assert 1.5 < (-r["i(vsup)"][w]).mean() < 2.2                        # 4.2 A * 12 V / 29.6 V / 0.9 plus the idle load


def test_one_ms_dropout_is_ridden_through():
    r = Bench(drops=[(0.020, 1e-3, (1, 2, 3))]).run(0.032, tstep=2e-6, tmax=20e-6)
    t = r["time"]
    w = (t > 0.020) & (t < 0.030)
    assert r["v(v3v3)"][w].min() > 3.2 and r["v(v12)"][w].min() > 11.9
    assert r["v(vin_p)"][w].min() > 28.0                                # the 242 uF bank holds the input (idle load)
