"""Co-simulation bridge: closed forms, agreement with a plain ngspice run, and a Python mechanical model on the other side."""
import math
import numpy as np
import pytest
from cosim.ngspice_bridge import NgSim
from lib.simrun import run_tran
from helpers import lib, at, rel


def test_rc_step_with_external_source():
    net = "rc\nVin in 0 dc 0 external\nR1 in out 1k\nC1 out 0 1u\n"
    s = NgSim(net, ["v(out)"], {"vin": 0.0}, tmax=5e-6, tstep=1e-6)
    try:
        for _ in range(20):
            o = s.advance(100e-6, {"vin": 5.0})
        assert abs(o["time"] - 2e-3) < 1e-8
        assert abs(o["v(out)"] - 5 * (1 - math.exp(-2))) < 5e-4
    finally:
        s.close()


def test_two_simulations_in_one_process_and_window_end_times():
    net = "rc\nVin in 0 dc 0 external\nR1 in out 1k\nC1 out 0 1u\n"
    for k in range(2):
        s = NgSim(net, ["v(out)"], {"vin": 1.0 + k}, tmax=5e-6, tstep=1e-6)
        times = [s.advance(37e-6)["time"] for _ in range(5)]
        s.close()
        assert all(abs(t - 37e-6 * (i + 1)) < 5e-9 for i, t in enumerate(times))


def test_windowed_run_equals_plain_ngspice_run():
    # a driven RLC with a constant external source: the windowed co-simulation and one plain transient agree
    body = "Vin in 0 dc 0 external\nR1 in a 2\nL1 a out 100u\nC1 out 0 10u\nRl out 0 20\n"
    s = NgSim("rlc\n" + body, ["v(out)"], {"vin": 0.0}, tmax=1e-6, tstep=1e-7, trace=True)
    s.advance(10e-6)
    s.inputs["vin"] = 10.0
    for _ in range(40):
        s.advance(10e-6)
    h = {k: np.array(v) for k, v in s.history.items()}
    s.close()
    ref = run_tran("rlc\n" + body.replace("dc 0 external", "PWL(0 0 10u 0 10.001u 10 1 10)"), 410e-6, 1e-7, ["v(out)"], tmax=1e-6,
                   options=".options method=gear")
    for t in (60e-6, 150e-6, 300e-6, 400e-6):
        assert abs(np.interp(t, h["time"], h["v(out)"]) - np.interp(t, ref["time"], ref["v(out)"])) < 0.03


def test_python_mechanics_on_the_other_side_matches_closed_form():
    """Brushed motor electrical model in ngspice, rotor inertia and load in Python, 50 us exchange.
    omega(t) = V/Ke * (1 - exp(-t/tau_m)), tau_m = R*J/Ke^2 (inductance small)."""
    V, R, KE, J = 12.0, 1.0, 0.05, 2e-4
    net = (lib("motors.lib") + f"Vs p 0 dc {V}\nXM p 0 w th DCM R={R} L=20u KE={KE} J=1e-9 B=0 TC=0\nVw w 0 dc 0 external\n")
    s = NgSim("dcm\n" + net, ["i(vw)"], {"vw": 0.0}, tmax=2e-5, tstep=1e-6)
    w, dt, tau = 0.0, 50e-6, R * J / KE ** 2
    try:
        for k in range(int(5 * tau / dt)):
            o = s.advance(dt, {"vw": w})
            torque = o["i(vw)"]                        # torque current injected into node w leaves through the speed source: i(vw) = +torque
            w += dt * torque / J                       # inertia and (zero) load live in Python
        t = s.t
        assert rel(w, V / KE * (1 - math.exp(-t / tau))) < 0.02
    finally:
        s.close()
