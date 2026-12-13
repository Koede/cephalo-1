"""(design2 copy of avionics/lib/avparts.py: reads pinmap_v2.json, adds the ESC and rotor MCU blocks with real pin numbers and four class blocks for the design2 boards.)
Part types of the avionics boards: block symbols (library Cephalo0), SPICE stubs and behavioural models.

Parts with real package pin numbers: the three MCUs (numbers and pin names read from the KiCad symbol library, see mcu_db.py).
All other ICs are class blocks: the pin numbers are block numbers 1..n, not package pins.  The footprint pin map has to be made from the datasheet.
No SPICE model is a vendor model: gates, the watchdog and the RS-485 transceiver are behavioural; everything else is a high-impedance stub, so the netlist stays connected.
"""
import json
import os
import re
import sys

from .circuit import PartDef
from .partdefs import PARTS, _p

HERE = os.path.dirname(os.path.abspath(__file__))
AVDIR = os.path.dirname(HERE)
if AVDIR not in sys.path:
    sys.path.insert(0, AVDIR)
import mcu_db

MODELS = os.path.join(HERE, "models")
G = 2.54

# class blocks: key -> (prefix, [(name, etype, side)], footprint, description, spice_model or None (stub), libs)
BLOCKS = {
    "IMU6": ("U", [("VDD", "power_in", "T"), ("VDDIO", "power_in", "T"), ("GND", "power_in", "B"), ("SCK", "input", "L"), ("SDI", "input", "L"), ("SDO", "output", "R"),
                   ("CS", "input", "L"), ("INT1", "output", "R"), ("INT2", "output", "R")], "Package_LGA:LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y",
             "6-axis MEMS IMU, SPI, gyro +-2000 dps, accel +-16 g, data-ready output, programmable filters (class of ICM-42688-P or LSM6DSO)", None, ()),
    "BARO": ("U", [("VDD", "power_in", "T"), ("VDDIO", "power_in", "T"), ("GND", "power_in", "B"), ("SCL", "input", "L"), ("SDA", "bidirectional", "L"),
                   ("ADDR", "input", "L"), ("CSB", "input", "L")], "Package_LGA:Bosch_LGA-8_2x2.5mm_P0.65mm_ClockwisePinNumbering",
             "barometric pressure sensor 300 to 1100 hPa, I2C or SPI (class of BMP388 or DPS310)", None, ()),
    "CAN_XCVR": ("U", [("TXD", "input", "L"), ("RXD", "output", "L"), ("STB", "input", "L"), ("VCC", "power_in", "T"), ("VIO", "power_in", "T"), ("GND", "power_in", "B"),
                       ("CANH", "bidirectional", "R"), ("CANL", "bidirectional", "R")], "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm",
                 "CAN FD transceiver, 3.3 V logic, 5 Mbit/s data rate, +-12 V bus common mode, bus ESD +-8 kV or more, standby pin (class of TCAN1042 or TJA1051T/3)", None, ()),
    "GATE_AND": ("U", [("A", "input", "L"), ("B", "input", "L"), ("Y", "output", "R"), ("VCC", "power_in", "T"), ("GND", "power_in", "B")], "Package_TO_SOT_SMD:SOT-23-5",
                 "single 2-input AND gate, 3.3 V, 5 ns (class of 74LVC1G08)", "GATE_AND", ("avionics.lib",)),
    "GATE_OR": ("U", [("A", "input", "L"), ("B", "input", "L"), ("Y", "output", "R"), ("VCC", "power_in", "T"), ("GND", "power_in", "B")], "Package_TO_SOT_SMD:SOT-23-5",
                "single 2-input OR gate, 3.3 V (class of 74LVC1G32)", "GATE_OR", ("avionics.lib",)),
    "GATE_NOR": ("U", [("A", "input", "L"), ("B", "input", "L"), ("Y", "output", "R"), ("VCC", "power_in", "T"), ("GND", "power_in", "B")], "Package_TO_SOT_SMD:SOT-23-5",
                 "single 2-input NOR gate, 3.3 V (class of 74LVC1G02)", "GATE_NOR", ("avionics.lib",)),
    "GATE_NAND": ("U", [("A", "input", "L"), ("B", "input", "L"), ("Y", "output", "R"), ("VCC", "power_in", "T"), ("GND", "power_in", "B")], "Package_TO_SOT_SMD:SOT-23-5",
                  "single 2-input NAND gate, 3.3 V (class of 74LVC1G00)", "GATE_NAND", ("avionics.lib",)),
    "GATE_OD": ("U", [("A", "input", "L"), ("Y", "open_collector", "R"), ("VCC", "power_in", "T"), ("GND", "power_in", "B")], "Package_TO_SOT_SMD:SOT-23-5",
                "single open-drain buffer, 3.3 V, output may be pulled to 5.5 V (class of 74LVC1G07)", "GATE_OD", ("avionics.lib",)),
    "WDOG": ("U", [("WDI", "input", "L"), ("SET0", "input", "L"), ("SET1", "input", "L"), ("WDO_N", "open_collector", "R"), ("VCC", "power_in", "T"), ("GND", "power_in", "B")],
             "Package_TO_SOT_SMD:SOT-23-8",
             "watchdog timer, timeout selectable below 10 ms (set pins), open-drain active-low output, 3.3 V supply (class of MAX6369 to MAX6374)", "WDOG_TIM", ("avionics.lib",)),
    "LOADSW": ("U", [("VIN", "power_in", "L"), ("EN", "input", "L"), ("VOUT", "power_out", "R"), ("GND", "power_in", "B")], "Package_TO_SOT_SMD:SOT-23-6",
               "load switch 5 V, 2 A, controlled turn-on slope, quick output discharge (class of TPS22810)", None, ()),
    "ESD4": ("U", [("IO1", "passive", "L"), ("IO2", "passive", "L"), ("IO3", "passive", "R"), ("IO4", "passive", "R"), ("GND", "power_in", "B")], "Package_TO_SOT_SMD:SOT-23-6",
             "4-line ESD protection array, 5 V working voltage, IEC 61000-4-2 +-15 kV air (class of TPD4E05U06)", None, ()),
    "TOF": ("U", [("VDD", "power_in", "T"), ("GND", "power_in", "B"), ("SCL", "input", "L"), ("SDA", "bidirectional", "L"), ("GPIO1", "output", "R"), ("XSHUT", "input", "L")],
            "Package_LGA:LGA-12_2x2mm_P0.5mm", "time-of-flight range sensor 4 m class, I2C (class of VL53L1X)", None, ()),
    "FLOW": ("U", [("VDD", "power_in", "T"), ("VDDIO", "power_in", "T"), ("GND", "power_in", "B"), ("SCK", "input", "L"), ("MOSI", "input", "L"), ("MISO", "output", "R"),
                   ("NCS", "input", "L"), ("MOTION", "output", "R"), ("NRESET", "input", "L")], "Package_LGA:LGA-16_3x3mm_P0.5mm",
             "optical flow sensor with lens, SPI, motion interrupt (class of PMW3901 or PAA5100)", None, ()),
    # ---- design2 additions (behavioural models in lib/models/power2.lib, none is a vendor model)
    "COMP2": ("U", [("INP1", "input", "L"), ("INN1", "input", "L"), ("INP2", "input", "L"), ("INN2", "input", "L"), ("OUT1", "open_collector", "R"), ("OUT2", "open_collector", "R"),
                    ("VCC", "power_in", "T"), ("GND", "power_in", "B")], "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm",
              "dual comparator, open-drain outputs, rail-to-rail inputs, 3.3 V, propagation delay 100 ns class (class of a fast 3.3 V dual comparator)", "COMP2_OD", ("power2.lib",)),
    "COMPREF": ("U", [("IN", "input", "L"), ("OUT", "output", "R"), ("VCC", "power_in", "T"), ("GND", "power_in", "B")], "Package_TO_SOT_SMD:SOT-23-5",
                "nano-power comparator with internal 1.2 V reference on the inverting input, push-pull output (class of a 1 uA comparator with reference)", "COMPREF_PP", ("power2.lib",)),
    "SIM_ILOAD": ("U", [("V", "power_in", "T"), ("GND", "power_in", "B")], "",
                  "SIMULATION ONLY: constant supply current of the parts the simulation variant leaves out (MCU, transceivers, comparators). Not on the real board", "SIM_ILOAD", ("power2.lib",)),
    "EFUSE_DV": ("U", [("VIN", "power_in", "L"), ("EN", "input", "L"), ("VOUT", "power_out", "R"), ("FLT", "output", "R"), ("GND", "power_in", "B")],
                 "Package_DFN_QFN:VQFN-16-1EP_3x3mm_P0.5mm_EP1.6x1.6mm",
                 "hot-swap eFuse for 40 V or more with adjustable current limit, output dV/dt control, reverse-current blocking, enable and fault output (class of a 4.5 to 60 V eFuse)", "EFUSE_DV", ("power2.lib",)),
}


def _stub_lib_text(stubs):
    out = ["* generated by lib/avparts.py: high-impedance stubs (every port 100 Mohm to ground).  Not vendor models."]
    for name, ports in stubs.items():
        out.append(f".subckt {name} " + " ".join(f"p{i + 1}" for i in range(len(ports))))
        for i in range(len(ports)):
            out.append(f"Rp{i + 1} p{i + 1} 0 1e8")
        out.append(f".ends {name}")
    return "\n".join(out) + "\n"


SYMBOLS = {}        # key -> dict(left,right,top,bottom,width,desc) for kicad_sym
_STUBS = {}


def mcu_block(key, mcu_key):
    pm = json.load(open(os.path.join(AVDIR, "pinmap_v2.json")))["mcus"][mcu_key]
    db = mcu_db.mcu(pm["library"], pm["part"])
    sig_by_pin = {s["pin"]: s for s in pm["signals"]}
    pins = {}      # logical name -> number
    left, right, top, bottom = [], [], [], []
    byname = {}
    for num, p in db["pins"].items():
        nm = p["name"].split("/")[0]
        if re.fullmatch(r"P[A-H]\d+", nm):
            s = sig_by_pin.get(nm)
            lname = s["signal"] if s else nm
            label = f"{nm} {s['signal']}" if s else f"{nm} (nc)"
            et = {"in": "input", "out": "output", "bidir": "bidirectional"}[s["dir"]] if s else "bidirectional"
            pins[lname] = num
            (left if (not s or s["dir"] != "out") else right).append((int(num), num, label, et, nm))
        elif nm.startswith("VSS"):
            ln = f"{nm}@{num}"
            pins[ln] = num
            bottom.append((int(num), num, nm, "power_in", nm))
        else:
            ln = f"{nm}@{num}" if nm in ("VDD",) else nm
            pins[ln] = num
            top.append((int(num), num, nm, "power_in", nm))
    # order the signal pins by pad name so that a bus group sits together
    def padkey(t):
        m = re.fullmatch(r"P([A-H])(\d+)", t[4])
        return (m.group(1), int(m.group(2)))
    left.sort(key=padkey)
    right.sort(key=padkey)
    top.sort()
    bottom.sort()
    SYMBOLS[key] = dict(left=[(a, c, d) for _, a, c, d, _ in left], right=[(a, c, d) for _, a, c, d, _ in right],
                        top=[(a, c, d) for _, a, c, d, _ in top], bottom=[(a, c, d) for _, a, c, d, _ in bottom], width=50.8, desc=f"{pm['part']} with real pin numbers")
    _STUBS[f"STUB_{key}"] = list(pins)
    _p(PartDef(key, "U", f"Cephalo0:{key}", pins, "X", spice_model=f"STUB_{key}", spice_order=tuple(pins), libs=("av_stubs.lib",), footprint=db["footprint"],
               description=f"{pm['part']} [kicad-lib pin numbers]: {db['description']}"))
    return pins


def register():
    mcu_block("MCU_FC", "FC")
    mcu_block("MCU_SENSOR", "SENSOR")
    mcu_block("MCU_ESC2", "ESC")
    mcu_block("MCU_ROTOR2", "ROTOR")
    for key, (prefix, plist, fp, desc, model, libs) in BLOCKS.items():
        pins = {n: str(i + 1) for i, (n, _, _) in enumerate(plist)}
        side = {s: [(str(i + 1), n, et) for i, (n, et, sd) in enumerate(plist) if sd == s] for s in "LRTB"}
        SYMBOLS[key] = dict(left=side["L"], right=side["R"], top=side["T"], bottom=side["B"], width=15.24, desc=desc)
        if model is None:
            _STUBS[f"STUB_{key}"] = list(pins)
            _p(PartDef(key, prefix, f"Cephalo0:{key}", pins, "X", spice_model=f"STUB_{key}", spice_order=tuple(pins), libs=("av_stubs.lib",), footprint=fp, description=desc))
        else:
            _p(PartDef(key, prefix, f"Cephalo0:{key}", pins, "X", spice_model=model, spice_order=tuple(p.lower() if False else p for p in pins), libs=libs, footprint=fp,
                       description=desc))
    # order of ports for the behavioural models (their .subckt port order)
    PARTS["GATE_AND"].spice_order = PARTS["GATE_OR"].spice_order = PARTS["GATE_NOR"].spice_order = PARTS["GATE_NAND"].spice_order = ("A", "B", "Y", "VCC", "GND")
    PARTS["GATE_OD"].spice_order = ("A", "Y", "VCC", "GND")
    PARTS["WDOG"].spice_order = ("WDI", "WDO_N", "SET0", "SET1", "VCC", "GND")
    PARTS["COMP2"].spice_order = ("INP1", "INN1", "OUT1", "INP2", "INN2", "OUT2", "VCC", "GND")
    PARTS["COMPREF"].spice_order = ("IN", "OUT", "VCC", "GND")
    PARTS["SIM_ILOAD"].spice_order = ("V", "GND")
    PARTS["SIM_ILOAD"].default_params = {"IDD": 45e-3}
    PARTS["EFUSE_DV"].spice_order = ("VIN", "VOUT", "EN", "GND", "FLT")
    PARTS["EFUSE_DV"].default_params = {"ILIM": 10.0, "RON": 15e-3, "DVDT": 3e3}
    PARTS["COMPREF"].default_params = {"VREF": 1.242, "TPD": 2e-6}
    PARTS["COMP2"].default_params = {"TPD": 100e-9}
    _p(PartDef("D_TVS5", "D", "Device:D_Zener", {"K": "1", "A": "2"}, "D", spice_model="D_TVS5", spice_order=("A", "K"), libs=("avionics.lib",),
               footprint="Diode_SMD:D_SOD-123F", description="unidirectional TVS diode, 5 V working voltage (class of SMF5.0A)"))
    _p(PartDef("FB", "FB", "Device:FerriteBead", {"1": "1", "2": "2"}, "R", spice_order=("1", "2"), footprint="Inductor_SMD:L_0603_1608Metric",
               description="ferrite bead 600 ohm at 100 MHz, 1 A, DCR 0.1 ohm (SPICE: its DC resistance only)"))
    _p(PartDef("XTAL", "Y", "Device:Crystal", {"1": "1", "2": "2"}, "none", footprint="Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm", description="crystal 8 MHz, 10 pF load, 3.2 x 2.5 mm"))
    _p(PartDef("BUZZ", "BZ", "Device:Buzzer", {"+": "1", "-": "2"}, "none", footprint="Buzzer_Beeper:Buzzer_CUI_CPT-9019S-SMT", description="piezo buzzer, 3 V drive, 9 mm SMD"))
    _p(PartDef("NMOS_LL", "Q", "Device:Q_NMOS_GDS", {"G": "1", "D": "2", "S": "3"}, "M", spice_model="NMOS_LL30", spice_order=("D", "G", "S"), libs=("power2.lib",),
               footprint="Package_TO_SOT_SMD:SOT-223", description="N-MOSFET 30 V, logic level (Vth about 1.6 V), Rds(on) under 100 mohm at Vgs 4.5 V, 3 A (generic model NMOS_LL30, assumed)"))
    _p(PartDef("PMOS_REV", "Q", "Device:Q_PMOS_GSD", {"G": "1", "S": "2", "D": "3"}, "M", spice_model="PMOS_40V10M", spice_order=("D", "G", "S"), libs=("devices.lib",),
               footprint="Package_TO_SOT_SMD:SOT-23", description="P-MOSFET for reverse-polarity protection, 20 V, 3 A, Rds(on) under 60 mohm at Vgs -4.5 V (generic model PMOS_40V10M)"))
    for n in (6, 8, 10):
        if f"CONN{n}" not in PARTS:
            _p(PartDef(f"CONN{n}", "J", f"Connector_Generic:Conn_01x{n:02d}", {f"{i}": f"{i}" for i in range(1, n + 1)}, "none",
                       footprint=f"Connector_PinHeader_2.54mm:PinHeader_1x{n:02d}_P2.54mm_Vertical", description=f"{n}-pin connector (generic)"))
    with open(os.path.join(MODELS, "av_stubs.lib"), "w") as f:
        f.write(_stub_lib_text(_STUBS))


def symbols(S):
    """called by lib/kicad_sym.custom_symbols(): adds the block symbols of this module"""
    from .kicad_sym import block
    for key, d in SYMBOLS.items():
        S[key] = block(key, "U", left=d["left"], right=d["right"], top=d["top"], bottom=d["bottom"], width=d["width"], desc=d["desc"])
    return S


register()
