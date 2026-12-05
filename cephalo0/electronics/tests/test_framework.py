"""Circuit description framework, SPICE and BOM generation, KiCad round trip, ERC, consistency check, example circuit."""
import os, re, sys, tempfile
import pytest
from lib.circuit import Circuit, spice_value
from lib import kicad_gen as K, erc
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "examples"))


@pytest.mark.parametrize("v,exp", [("4R7", "4.7"), ("4u7 50V", "4.7u"), ("10R 2W", "10"), ("100uF 35V", "100u"), ("1m 3W", "1m"), ("13k", "13k"), ("1k", "1k"), ("100n", "100n")])
def test_spice_value(v, exp):
    assert spice_value(v) == exp


def _small():
    c = Circuit("small", "small test")
    c.add("CONN2", "J1", pins={"1": "VIN", "2": "GND"}, pos=(25.4, 50.8))
    c.add("R", "R1", "1k", pins={"1": "VIN", "2": "OUT"}, pos=(63.5, 50.8))
    c.add("C", "C1", "1u", pins={"1": "OUT", "2": "GND"}, pos=(101.6, 50.8))
    c.power("VIN")
    return c


def test_circuit_spice_and_bom():
    c = _small()
    assert c.check() == []
    s = c.spice_netlist(["Vin VIN 0 DC 5"])
    assert re.search(r"^R1 VIN OUT 1k$", s, re.M) and re.search(r"^C1 OUT 0 1u$", s, re.M)
    bom = c.bom_csv().splitlines()
    assert bom[0].startswith("Reference,Qty,Value") and len(bom) == 4
    assert all("no (generic part)" in row for row in bom[1:])          # no manufacturer part number is claimed


def test_circuit_detects_errors():
    c = _small()
    with pytest.raises(ValueError):
        c.add("R", "R1", "2k", pins={"1": "A", "2": "B"})
    with pytest.raises(KeyError):
        c.add("R", "R9", "2k", pins={"X": "A"})
    c.add("R", "R2", "2k", pins={"1": "OUT"})
    assert any("R2.2 is not connected" in p for p in c.check())


def test_kicad_roundtrip_erc_and_consistency(tmp_path):
    c = _small()
    out = str(tmp_path / "small.kicad_sch")
    K.write_schematic(c, out, paper="A4")
    x = K.export_netlist_xml(out, str(tmp_path / "small.xml"))
    s = erc.run_erc(out, x)
    assert s["errors"] == 0, s["violations"]
    rep = K.compare_connectivity(c, x, c.spice_netlist())
    assert rep["ok"] and rep["pins_compared"] == 6 and rep["nets_compared"] == 3
    png = K.export_png(out, str(tmp_path / "small.png"))
    assert os.path.getsize(png) > 2000


def test_consistency_check_catches_a_wrong_spice_netlist(tmp_path):
    c = _small()
    out = str(tmp_path / "small.kicad_sch")
    K.write_schematic(c, out, paper="A4")
    x = K.export_netlist_xml(out, str(tmp_path / "small.xml"))
    bad = c.spice_netlist().replace("R1 VIN OUT 1k", "R1 VIN GND 1k")
    assert not K.compare_connectivity(c, x, bad)["ok"]


def test_erc_catches_conflicts(tmp_path):
    c = Circuit("bad", "bad")
    c.add("HB_GATE_DRIVER", "U1", pins={"HIN": "A", "LIN": "B", "VB": "VB1", "HO": "G", "VS": "S", "LO": "G", "VCC": "VCC", "GND": "GND"}, pos=(63.5, 63.5))
    c.add("R", "R1", "1k", pins={"1": "G"}, pos=(120.65, 63.5))     # pin 2 left unconnected
    c.add("CONN2", "J1", pins={"1": "A", "2": "B"}, pos=(25.4, 63.5))
    out = str(tmp_path / "bad.kicad_sch")
    K.write_schematic(c, out, paper="A4")
    x = K.export_netlist_xml(out, str(tmp_path / "bad.xml"))
    s = erc.run_erc(out, x)
    kinds = {v["type"] for v in s["violations"]}
    assert "pin_to_pin" in kinds                 # HO and LO are both outputs on net G
    assert "power_pin_not_driven" in kinds       # VCC has no source or flag
    assert s["errors"] >= 2


def test_example_circuit_is_clean(tmp_path):
    import rotor_drive_circuit as R
    c = R.build()
    assert c.check() == []
    out = str(tmp_path / "rd.kicad_sch")
    K.write_schematic(c, out, paper="A2")
    assert K.LAYOUT_PROBLEMS == []
    x = K.export_netlist_xml(out, str(tmp_path / "rd.xml"))
    assert erc.run_erc(out, x)["errors"] == 0
    rep = K.compare_connectivity(c, x, c.spice_netlist(R.testbench_lines(), extra_libs=R.TB_LIBS))
    assert rep["ok"], rep
    assert rep["pins_compared"] > 140 and rep["n_name_mismatches"] == 0
