"""Tests of the sizing, the power budget and the interface file.  Each test states the closed form or the file it checks against."""
import json
import math
import os
import sys

import pytest

DESIGN = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, DESIGN)
import common as K          # noqa: E402
import sizing as Z          # noqa: E402


def test_drive_point_closed_forms():
    om, tau, v = K.OM_B, K.Q_HOVER, 29.0
    d = Z.drive_point(om, tau, v)
    assert d["p_shaft"] == pytest.approx(tau * om)
    assert d["iq_pk"] == pytest.approx(tau / K.KT)
    assert d["vq"] == pytest.approx(K.KE * om + K.R_PH * d["iq_pk"])
    assert d["vd"] == pytest.approx(-K.P_POLES * om * K.L_PH * d["iq_pk"])
    assert d["p_cu"] == pytest.approx(1.5 * d["iq_pk"] ** 2 * K.R_PH)       # 3 x (iq/sqrt2)^2 R
    assert d["p_dc"] == pytest.approx(d["p_shaft"] + d["p_cu"] + d["p_fe"] + d["p_cond"] + d["p_sw"] + d["p_logic"])
    assert d["modulation"] == pytest.approx(d["vmag"] / (v / math.sqrt(3)))


def test_pack_state_is_the_constant_power_solution():
    for soc, p in ((0.9, 1200.0), (0.5, 1300.0), (0.15, 1500.0)):
        s = Z.pack_state(p, soc)
        assert not s["collapse"]
        assert s["v"] * s["i"] == pytest.approx(p, rel=1e-9)
        assert s["v"] == pytest.approx(s["voc"] - (K.PACK_R_TOTAL + Z.R_HARNESS) * s["i"], rel=1e-9)


def test_pack_collapses_when_power_exceeds_the_matched_load():
    voc = 8 * K.ocv_cell(0.5)
    r = K.PACK_R_TOTAL + Z.R_HARNESS
    assert Z.pack_state(voc ** 2 / (4 * r) * 1.05, 0.5)["collapse"]


def test_headline_numbers_are_consistent_with_each_other():
    h = Z.OUT["headline"]
    assert 38.0 < h["hover_bus_A_soc50"] < 48.0
    assert h["max_thrust_bus_A_soc15"] > h["max_thrust_bus_A_soc90"] > h["hover_bus_A_soc50"]
    assert h["max_thrust_mod_B_soc15"] > 1.0                  # the voltage limit is reached at the 2060 rpm cap on a nearly empty pack
    cl = Z.OUT["climb_limit"]
    assert cl["a_max_m_s2"] == pytest.approx(((K.OM_MAX_B / K.OM_B) ** 2 - 1) * 9.81)
    assert cl["a_max_m_s2"] < cl["flight_study_az_max"]       # the flight study's 3 m/s2 is not reachable


def test_sizing_json_matches_a_fresh_computation():
    stored = json.load(open(os.path.join(DESIGN, "sizing.json")))
    assert stored["headline"]["hover_bus_A_soc50"] == pytest.approx(Z.OUT["headline"]["hover_bus_A_soc50"], rel=1e-9)
    assert stored["precharge"]["i_peak_A"] == pytest.approx(Z.OUT["precharge"]["i_peak_A"], rel=1e-9)


def test_precharge_tau_is_rc():
    p = Z.OUT["precharge"]
    assert p["tau_ms"] == pytest.approx(p["r_pre_ohm"] * p["c_bus_total_uF"] * 1e-3)
    assert p["i_peak_A"] == pytest.approx(K.BUS_FULL / p["r_pre_ohm"])


def test_slip_ring_ratings_flag_the_all_stall_case():
    s = Z.OUT["slip_ring"]
    assert s["per_ring_A_all_stalled_at_cut"] > s["per_ring_rating_A"]        # the 2 A rating is exceeded when all six servos stall
    assert Z.OUT["rotor_board"]["i_per_ring_one_stall_A"] < s["per_ring_rating_A"]


def test_power_budget_energy_and_hover_time():
    import power_budget as B
    B.main()
    pb = json.load(open(os.path.join(DESIGN, "power_budget.json")))
    names = [r["name"] for r in pb["phases"]]
    for need in ("ball_idle", "deploy", "spool", "lift", "hover", "climb", "descent", "landing", "leg_stand"):
        assert need in names
    for r in pb["phases"]:
        assert r["energy_pack_terminal_Wh"] >= 0.0
        assert r["soc_end"] <= r["soc_start"] + 1e-9
        assert r["mean_bus_power_W"] == pytest.approx(r["energy_pack_terminal_Wh"] * 3600.0 / r["duration_s"], rel=1e-6)
    hov = pb["hover_endurance"]["minutes"]
    assert 1.5 < hov < 4.0
    # energy conservation: terminal energy from full to the cut-off is less than the nominal pack energy
    assert pb["usable_energy_Wh"]["to_26p4V_loaded_hover"] < K.PACK["Wh"]
    # monotone in the pack resistance
    h = [s["hover_min"] for s in pb["sensitivity_pack_resistance"]]
    assert all(a > b for a, b in zip(h, h[1:]))


def test_interface_nets_exist_on_the_boards():
    import importlib.util
    ifc = json.load(open(os.path.join(DESIGN, "hw_interface_power.json")))
    sys.path.insert(0, os.path.join(DESIGN, "boards"))

    def nets(board):
        spec = importlib.util.spec_from_file_location(f"b_{board}", os.path.join(DESIGN, "boards", board, "circuit.py"))
        m = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(m)
        c, _ = m.build()
        return set(c.nets())
    for key, board in (("esc", "esc"), ("rotor", "rotor"), ("power_board", "power"), ("bms", "bms")):
        have = nets(board)
        for s in ifc[key]["signals"]:
            assert s["net"] in have, (board, s["name"], s["net"])
        for a in ifc[key].get("adc", []):
            assert a["net"] in have, (board, a["name"], a["net"])


def test_interface_adc_scaling_closed_forms():
    ifc = json.load(open(os.path.join(DESIGN, "hw_interface_power.json")))
    a = {x["name"]: x for x in ifc["esc"]["adc"]}
    assert a["ADC_IA"]["amps_per_lsb"] == pytest.approx(3.3 / 4096 / (1e-3 * 20))
    assert a["ADC_IA"]["full_scale_A"] == pytest.approx(82.5)
    assert a["ADC_VBUS"]["divider"]["ratio"] == pytest.approx(1 / 11)
    assert a["ADC_VBUS"]["full_scale"] == pytest.approx(36.3)
    assert a["ADC_V12"]["full_scale"] == pytest.approx(13.2)
    # the 50 A peak phase current fits the converter range with margin (82.5 A)
    assert 50.0 < a["ADC_IA"]["full_scale_A"]
    # the interface file lists every servo of repo arms/actuators.json
    assert len(ifc["rotor"]["servo_ids"]) == 12
