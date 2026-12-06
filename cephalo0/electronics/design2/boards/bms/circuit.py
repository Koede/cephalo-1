"""BMS and discharge switch board for the 8S pack of Cephalo-0, design2 (rides on the pack, moving mass).

Change against design/boards/bms: precharge path is 3 x 68 ohm (was 2 x 47 ohm): the resistor energy at a full 33.6 V pack was 0.28 J per resistor against an assumed 0.3 J pulse rating.
The trip thresholds are CELL_MON parameters (UVC 2.8 V per cell with 0.1 s delay, OCD 110 A / 50 ms, SCD 300 A / 50 us, OCC 70 A): [assumed], see sims/s_pack.py for the warning-to-trip margin.

Function: cell monitor and protector (class of a 3 to 16 series cell monitor with high-side NFET drivers), 100 A fuse, back-to-back
discharge and charge switches (4 MOSFETs in parallel per position), pre-discharge (precharge) path 3 x 68 ohm, 0.5 mohm current shunt,
bus TVS and output capacitors, host link (I2C, alert, host-forced discharge-off, FET temperature).
Net names: CELL0..CELL8 cell taps (CELL8 = cells plus, CELL0 = cells minus), BATP after the fuse, CS common source of the switches, PACKP bus output, GND = pack minus (system ground).
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from lib.circuit import Circuit
from _builder import Sheet

N_FET = 4          # parallel MOSFETs per switch position
OUTLINE_MM = (62.0, 30.0)      # board outline, set after the fit check (see fitcheck.py)


def build():
    c = Circuit("bms", "Cephalo-0 BMS and discharge switch (8S, 100 A fuse, 4 x 80 V FET per position)", rev="A",
                comment="Rides on the pack. Candidate parts are [recall] tagged in the BOM; no datasheet was read.")
    c.power("CELL8", "CELL0", "PACKP", "V3V3B", "BATP", "CS")
    s = Sheet(c)
    # ---- pack side
    s.section("1  Pack connections: power pads, balance connector, fuse")
    s.add("CONN2", "J1", "PACK+ / PACK-", {"1": "CELL8", "2": "CELL0"}, spec="power pads, 8 AWG silicone leads soldered, 100 A")
    s.add("CONN9", "J2", "CELLS", {str(i + 1): f"CELL{i}" for i in range(9)}, spec="balance connector, 9 pins, JST-XH class, pin 1 = cells minus")
    s.add("FUSE", "F1", "100A", {"1": "CELL8", "2": "BATP"}, params={"IR": 100.0, "I2T": 800.0, "RF": 0.6e-3},
          spec="fast fuse, 100 A, 58 V DC or more, SMD or strap, blows within 30 ms at 200 A (class value, [assumed])")
    # ---- monitor
    s.section("2  Cell monitor, tap filters, current shunt filter, host link")
    pins = {"VC0": "CELL0", "VSS": "CELL0", "CS": "CS", "DSG": "DSG", "CHG": "CHG", "PDSG": "PDSG", "PACK": "PACKP", "DFETOFF": "DFETOFF",
            "ALERT": "ALERT", "SCL": "SCL", "SDA": "SDA", "REG": "V3V3B", "SRP": "SRP_F", "SRN": "SRN_F"}
    for i in range(1, 9):
        pins[f"VC{i}"] = f"VC{i}"
    s.add("CELL_MON", "U1", "cell monitor", pins, params={"NS": 8, "RSNS": 0.5e-3, "UVC": 2.8, "OVC": 4.3, "OCD": 110.0, "TUV": 0.1, "TOCD": 0.05, "SCD": 300.0, "OCC": 70.0, "TOCC": 0.01,
                                                          "VDRV": 10.0, "VPRE": 1.0, "TPRE0": 1e-3},
          mfr="Texas Instruments", mpn="BQ76952", tag="[recall]",
          spec="3 to 16 series cell monitor and protector, high-side NFET drivers with charge pump, pre-discharge driver, I2C, current sense +-200 mV")
    for i in range(1, 9):
        s.add("R", f"R{i}", "100R", {"1": f"CELL{i}", "2": f"VC{i}"}, spec="cell tap filter, 100 ohm 1 %, also sets the balancing current")
        s.add("C", f"C{i}", "100n", {"1": f"VC{i}", "2": "CELL0"})
    s.add("R", "R9", "100R", {"1": "SRP_F", "2": "GND"}, spec="current sense filter 100 ohm 1 %")
    s.add("R", "R10", "100R", {"1": "CELL0", "2": "SRN_F"}, spec="current sense filter 100 ohm 1 %")
    s.add("C", "C9", "100n", {"1": "SRP_F", "2": "SRN_F"})
    s.add("C", "C10", "1u 10V", {"1": "V3V3B", "2": "CELL0"})
    s.add("R", "R11", "4k7", {"1": "V3V3B", "2": "SCL"})
    s.add("R", "R12", "4k7", {"1": "V3V3B", "2": "SDA"})
    s.add("R", "R13", "10k", {"1": "V3V3B", "2": "TEMP_FET"})
    s.add("NTC", "RT1", "10k NTC", {"1": "TEMP_FET", "2": "CELL0"}, mfr="Murata", mpn="NCP18XH103F03RB", tag="[recall]", spec="NTC 10k 0603, B 3380, on the FET field")
    s.add("CONN8", "J3", "HOST", {"1": "SCL", "2": "SDA", "3": "ALERT", "4": "DFETOFF", "5": "TEMP_FET", "6": "V3V3B", "7": "CELL0", "8": "CELL0"},
          spec="host link: I2C, alert output, host forced discharge-off input (logic high = off), FET temperature, 3.3 V reference, ground")
    # ---- switch
    s.section("3  Discharge switch (4 MOSFETs), charge switch (4 MOSFETs), precharge path, shunt")
    fet_spec = "N-MOSFET 80 V, Rds(on) <= 3 mohm at 10 V, Qg about 55 nC, 5x6 mm power package, avalanche rated"
    for k in range(N_FET):
        s.add("R", f"R{20 + k}", "10R", {"1": "DSG", "2": f"GD{k + 1}"}, spec="gate resistor 10 ohm per FET")
        s.add("NMOS_PWR2", f"Q{1 + k}", "DSG FET", {"G": f"GD{k + 1}", "D": "BATP", "S": "CS"}, mfr="Infineon", mpn="BSC030N08NS5", tag="[recall]", spec=fet_spec)
    for k in range(N_FET):
        s.add("R", f"R{30 + k}", "10R", {"1": "CHG", "2": f"GC{k + 1}"}, spec="gate resistor 10 ohm per FET")
        s.add("NMOS_PWR2", f"Q{5 + k}", "CHG FET", {"G": f"GC{k + 1}", "D": "PACKP", "S": "CS"}, mfr="Infineon", mpn="BSC030N08NS5", tag="[recall]", spec=fet_spec)
    for k in range(3):
        s.add("R_PWR", f"R{40 + k}" if k < 2 else "R43", "68R 1W", {"1": "BATP", "2": "PRE_N"},
              spec="precharge resistor 68 ohm, 1 W, pulse rated 0.3 J [assumed]; three in parallel = 22.7 ohm (v1: two 47 ohm = 23.5 ohm, 0.28 J each at 33.6 V, no margin at full charge)")
    s.add("R", "R42", "10R", {"1": "PDSG", "2": "GP"}, spec="gate resistor")
    s.add("NMOS_PWR2", "Q9", "PRE FET", {"G": "GP", "D": "PRE_N", "S": "CS"}, mfr="Infineon", mpn="BSC030N08NS5", tag="[recall]", spec=fet_spec)
    s.add("R_PWR", "RS1", "1m 3W", {"1": "CELL0", "2": "GND"}, spec="current shunt 1 mohm, 3 W, 1 %, 4 terminal, low TCR (RS1 and RS2 in parallel = 0.5 mohm)")
    s.add("R_PWR", "RS2", "1m 3W", {"1": "CELL0", "2": "GND"}, spec="current shunt 1 mohm, 3 W, 1 %, 4 terminal, low TCR")
    # ---- output
    s.section("4  Output: bus capacitors, TVS, connector, test points")
    s.add("D_TVS36", "D1", "SMCJ36A", {"K": "PACKP", "A": "GND"}, mfr="Littelfuse / Vishay", mpn="SMCJ36A", tag="[recall]",
          spec="TVS 36 V stand-off, 1.5 kW SMC class, clamp about 58 V at 26 A")
    s.add("CMLCC", "C20", "22u 50V X7R", {"1": "PACKP", "2": "GND"}, params={"C": 12e-6, "ESR": 4e-3, "ESL": 1.5e-9}, spec="MLCC 22 uF 50 V X7R 1210, 12 uF at 30 V bias")
    s.add("CMLCC", "C21", "22u 50V X7R", {"1": "PACKP", "2": "GND"}, params={"C": 12e-6, "ESR": 4e-3, "ESL": 1.5e-9}, spec="MLCC 22 uF 50 V X7R 1210, 12 uF at 30 V bias")
    s.add("CONN2", "J4", "BUS OUT", {"1": "PACKP", "2": "GND"}, spec="power pads, 8 AWG silicone leads soldered, 100 A")
    s.add("TESTPOINT", "TP1", "PACKP", {"1": "PACKP"})
    s.add("TESTPOINT", "TP2", "CS", {"1": "CS"})
    s.add("TESTPOINT", "TP3", "BATP", {"1": "BATP"})
    s.add("TESTPOINT", "TP4", "GND", {"1": "GND"})
    return c, s.sections


PORTS = ["CELL8", "CELL0", "PACKP", "DFETOFF", "ALERT", "SCL", "SDA", "TEMP_FET", "V3V3B"] + [f"CELL{i}" for i in range(1, 8)]
