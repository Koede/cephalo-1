"""Pin allocation and the interface file."""
import json
import os

import pinmap_check

AV = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def test_pinmap_script_passes():
    npass, nfail = pinmap_check.main(verbose=False)
    assert nfail == 0
    assert npass >= 59


def test_every_mcu_has_free_pin_report_and_no_overuse():
    pm = json.load(open(os.path.join(AV, "pinmap.json")))["mcus"]
    assert set(pm) == {"FC", "ESC", "ROTOR", "SENSOR"}
    for k, m in pm.items():
        assert m["gpio_used"] <= m["gpio_total"], k
        pins = [s["pin"] for s in m["signals"]]
        assert len(pins) == len(set(pins)), k


def test_rotor_part_is_g071_not_g031():
    pm = json.load(open(os.path.join(AV, "pinmap.json")))
    assert "G071" in pm["mcus"]["ROTOR"]["part"]
    assert any("G031K8" in json.dumps(r) for r in pm["mcus"]["ROTOR"]["rejected_options"])


def test_hw_interface_covers_all_power_board_signals():
    hw = json.load(open(os.path.join(AV, "hw_interface.json")))
    cov = hw["coverage_of_hw_interface_power"]
    assert cov["covered"] == cov["total"] == 77
    assert cov["missing"] == []


def test_hw_interface_has_other_board_changes_and_kill_chain():
    hw = json.load(open(os.path.join(AV, "hw_interface.json")))
    txt = json.dumps(hw)
    assert "CAN FD" in txt and "pull-DOWN" in txt
    assert "kill_and_arm" in hw and "stage1" in hw["kill_and_arm"]
