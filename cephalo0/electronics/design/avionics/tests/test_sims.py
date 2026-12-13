"""Every circuit sim must have run and passed, with a plot.  Run sims/run_all.sh first (about 6 minutes) or the fast ones are run here."""
import json
import os
import subprocess
import sys

import pytest

AV = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(AV, "sims", "out")
SIMS = {"s_a1_power": "heavy", "s_a2_adc": "heavy", "s_a3_buses": "heavy", "s_a4_kill": "fast", "s_a5_imu_noise": "fast", "s_imu_mount": "fast"}


def result(name):
    p = os.path.join(OUT, f"{name}.json")
    if not os.path.exists(p) and SIMS[name] == "fast":
        subprocess.check_call([sys.executable, os.path.join(AV, "sims", f"{name}.py")], stdout=subprocess.DEVNULL)
    if not os.path.exists(p):
        pytest.skip(f"{name} not run yet: sims/run_all.sh")
    return json.load(open(p))


@pytest.mark.parametrize("name", sorted(SIMS))
def test_sim_passed_and_has_plot(name):
    r = result(name)
    failed = [c["text"] for c in r["criteria"] if not c["ok"]]
    assert not failed, failed
    assert os.path.getsize(os.path.join(OUT, f"{name}.png")) > 5000
    assert r["question"] and len(r["criteria"]) >= 3


def test_kill_chain_numbers_are_in_bounds():
    r = result("s_a4_kill")["results"]
    assert r["hang_to_fault_n_low_ms"] < 15
    assert r["hang_to_dfetoff_high_ms"] < 50
    assert r["estop_open_to_fault_low_us"] < 1000
    assert r["supply_lost_to_fault_low_us"] < 1000
    assert r["never_booted_dfetoff_V"] < 0.3


def test_power_sequencing_numbers():
    r = result("s_a1_power")["results"]
    assert 3.1 <= r["v3v3d_steady_V"] <= 3.4
    assert r["v3v3d_max_during_powerup_V"] <= 3.6
    assert r["collapse_3v3d_below_BOR_after_ms"] < 5.0       # the hold-up is short: recorded as a finding


def test_supply_noise_attenuation():
    r = result("s_a5_imu_noise")["results"]
    assert r["atten_3v3s_dB_at_10000Hz"] >= 40.0
