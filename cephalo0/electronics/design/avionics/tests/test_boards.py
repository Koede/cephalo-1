"""The two KiCad boards: ERC, KiCad versus SPICE, BOM provenance, files, fit."""
import csv
import json
import os

import pytest

AV = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BOARDS = ("flight", "sensor")


def summ(b):
    return json.load(open(os.path.join(AV, "boards", b, "build_summary.json")))


@pytest.mark.parametrize("b", BOARDS)
def test_erc_zero_errors_and_consistent(b):
    s = summ(b)
    assert s["erc_errors"] == 0, s["erc_violations"]
    assert s["erc_warnings"] == 0
    assert s["consistent"] is True
    assert s["layout_problems"] == 0
    assert s["pins_compared"] > 100 and s["nets_compared"] > 20


@pytest.mark.parametrize("b", BOARDS)
def test_outputs_exist(b):
    for f in (f"{b}.kicad_sch", f"{b}.png", f"{b}.pdf", "bom.csv", f"{b}_netlist.xml", f"{b}_board_only.cir", "erc_report.txt", "consistency_report.txt"):
        p = os.path.join(AV, "boards", b, f)
        assert os.path.getsize(p) > 100, p


@pytest.mark.parametrize("b", BOARDS)
def test_consistency_report_says_consistent(b):
    txt = open(os.path.join(AV, "boards", b, "consistency_report.txt")).read()
    assert "overall: CONSISTENT" in txt


@pytest.mark.parametrize("b", BOARDS)
def test_bom_no_part_number_presented_as_verified(b):
    rows = list(csv.DictReader(open(os.path.join(AV, "boards", b, "bom.csv"))))
    assert len(rows) > 10
    for r in rows:
        if r["Candidate MPN"]:
            assert r["MPN tag"].strip(), r["Reference"]
            assert r["MPN verified"] == "no", r["Reference"]


def test_mcu_pin_numbers_in_schematic_match_pinmap():
    from kiutils.schematic import Schematic
    pm = json.load(open(os.path.join(AV, "pinmap.json")))["mcus"]
    for b, mk in (("flight", "FC"), ("sensor", "SENSOR")):
        sch = Schematic.from_file(os.path.join(AV, "boards", b, f"{b}.kicad_sch"))
        sym = [s for s in sch.libSymbols if s.entryName.startswith("MCU_")][0]
        nums = {p.number: p.name for u in sym.units for p in u.pins}
        for sg in pm[mk]["signals"]:
            assert sg["pin_number"] in nums, (b, sg["signal"])
            assert sg["pin"] in nums[sg["pin_number"]], (b, sg["signal"], nums[sg["pin_number"]])


def test_fit_report():
    r = json.load(open(os.path.join(AV, "boards", "fit_report.json")))
    assert r["flight"]["fits_area"] and r["flight"]["fits_height"]
    assert r["flight"]["fill_fraction"] < 0.9
    # the sensor board fits by area; its height need is larger than the 4 mm in the CAD: this is the recorded change request
    assert r["sensor"]["fits_area"]
    assert r["sensor"]["height_needed_mm"] > 4.0 and not r["sensor"]["fits_height"]
    assert r["sensor"]["height_needed_mm"] <= 8.0


def test_kill_chain_is_in_the_flight_netlist_not_the_mcu():
    txt = open(os.path.join(AV, "boards", "flight", "flight_board_only.cir")).read()
    for ref in ("XU18", "XU19", "XU20", "XU21", "XU22", "XU25", "XU26", "XU27", "XU28"):
        assert ref + " " in txt
