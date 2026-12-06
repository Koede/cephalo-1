"""Board tests: each of the four boards builds, passes its own ERC with 0 errors, the KiCad netlist equals the SPICE netlist, every candidate part number is tagged,
the numeric fit report is current and the ESC pcbnew board has no own-DRC violations.  The builds run kicad-cli (a few seconds each)."""
import csv
import importlib.util
import io
import json
import os
import sys

import pytest

DESIGN = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BOARDS = os.path.join(DESIGN, "boards")
sys.path.insert(0, BOARDS)
sys.path.insert(0, DESIGN)

NAMES = ["bms", "esc", "power", "rotor"]


def load_board(name):
    path = os.path.join(BOARDS, name, "circuit.py")
    spec = importlib.util.spec_from_file_location(f"board_{name}", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module", params=NAMES)
def built(request, tmp_path_factory):
    from _builder import build_outputs
    name = request.param
    mod = load_board(name)
    circ, sections = mod.build()
    out = tmp_path_factory.mktemp(name)
    res = build_outputs(name, circ, sections, str(out), png=False)
    return name, circ, res, str(out)


def test_erc_zero_errors(built):
    name, circ, res, out = built
    assert res["erc_errors"] == 0, res["erc_violations"]


def test_kicad_equals_spice(built):
    name, circ, res, out = built
    assert res["consistent"] is True
    assert res["pins_compared"] == sum(len(p.pdef.pins) for p in circ.parts.values())
    assert res["layout_problems"] == 0


def test_circuit_check_clean(built):
    name, circ, res, out = built
    assert circ.check() == []


def test_every_part_number_is_tagged_not_verified(built):
    """Rule: never present a recalled part number as fact.  Every MPN carries a tag and none is marked verified."""
    name, circ, res, out = built
    rows = list(csv.DictReader(open(os.path.join(out, "bom.csv"))))
    assert rows
    for r in rows:
        if r["Candidate MPN"]:
            assert r["MPN tag"] in ("[recall]", "[web]", "[datasheet]"), (name, r)
            assert r["MPN verified"] == "no", (name, r)


def test_part_counts_are_the_documented_ones(built):
    name, circ, res, out = built
    expected = {"bms": 59, "esc": 130, "power": 62, "rotor": 111}
    assert len(circ.parts) == expected[name]


def test_png_of_committed_build_exists():
    for n in NAMES:
        p = os.path.join(BOARDS, n, f"{n}.png")
        assert os.path.exists(p) and os.path.getsize(p) > 20000, p


def test_fit_report_numbers_present_and_honest():
    r = json.load(open(os.path.join(BOARDS, "fit_report.json")))
    assert set(r) >= set(NAMES)
    # the ESC does not fit the reserved 40 x 34 mm and the report says so
    assert r["esc"]["fits_area"] is False
    assert r["esc"]["fill_fraction"] > 1.0
    assert r["esc"]["fits_height"] is True
    assert r["bms"]["fits_area"] is True and r["power"]["fits_area"] is True


def test_esc_pcb_drc_clean_at_the_needed_outline():
    d = json.load(open(os.path.join(BOARDS, "esc", "drc_report.json")))
    assert d["n_violations"] == 0 and d["violations"] == [], d["violations"][:5]
    assert os.path.exists(os.path.join(BOARDS, "esc", "esc.kicad_pcb"))
    # the board outline that was needed is bigger than the reserved one, and the report says so
    assert d["outline_needed_mm"][0] * d["outline_needed_mm"][1] > 40.0 * 34.0
    assert d["fits_reserved_outline"] is False
    assert d["kicad_drc_engine_run"] is False
