"""Part types: KiCad symbol + pin map + SPICE model.  Add a new type by adding a PartDef here (and, for a generic
block with no standard symbol, an entry in kicad_sym.CUSTOM).  Footprints are KiCad standard-library names."""
from .circuit import PartDef

PARTS = {}


def _p(d: PartDef):
    PARTS[d.key] = d
    return d


# ---- standard-symbol passives --------------------------------------------------------------------
_p(PartDef("R", "R", "Device:R", {"1": "1", "2": "2"}, "R", spice_order=("1", "2"),
           footprint="Resistor_SMD:R_0603_1608Metric", description="resistor"))
_p(PartDef("R_PWR", "R", "Device:R", {"1": "1", "2": "2"}, "R", spice_order=("1", "2"),
           footprint="Resistor_SMD:R_2512_6332Metric", description="power resistor, pulse rated"))
_p(PartDef("C", "C", "Device:C", {"1": "1", "2": "2"}, "C", spice_order=("1", "2"),
           footprint="Capacitor_SMD:C_0805_2012Metric", description="ceramic capacitor (ideal in SPICE)"))
_p(PartDef("CP", "C", "Device:C_Polarized", {"+": "1", "-": "2"}, "X", spice_model="CAP_ESR", spice_order=("+", "-"),
           libs=("passives.lib",), footprint="Capacitor_SMD:CP_Elec_8x10",
           description="bulk electrolytic or polymer capacitor with ESR/ESL (CAP_ESR)", default_params={"C": 100e-6, "ESR": 20e-3, "ESL": 5e-9}))
_p(PartDef("L", "L", "Device:L", {"1": "1", "2": "2"}, "L", spice_order=("1", "2"),
           footprint="Inductor_SMD:L_Bourns-SRN8040", description="inductor (ideal in SPICE)"))
_p(PartDef("FUSE", "F", "Device:Fuse", {"1": "1", "2": "2"}, "X", spice_model="FUSE", spice_order=("1", "2"),
           libs=("passives.lib",), footprint="Fuse:Fuse_1812_4532Metric", description="fuse with I2t melt model",
           default_params={"RF": 2e-3, "IR": 30.0, "I2T": 300.0}))
_p(PartDef("D_SCHOTTKY", "D", "Device:D_Schottky", {"K": "1", "A": "2"}, "D", spice_model="D_SCHOTTKY", spice_order=("A", "K"),
           libs=("devices.lib",), footprint="Diode_SMD:D_SMA", description="Schottky diode"))
_p(PartDef("D_FAST", "D", "Device:D", {"K": "1", "A": "2"}, "D", spice_model="D_FAST", spice_order=("A", "K"),
           libs=("devices.lib",), footprint="Diode_SMD:D_SOD-123", description="fast switching diode"))
_p(PartDef("D_ZENER12", "D", "Device:D_Zener", {"K": "1", "A": "2"}, "D", spice_model="D_ZENER12", spice_order=("A", "K"),
           libs=("devices.lib",), footprint="Diode_SMD:D_SOD-123", description="12 V zener"))
_p(PartDef("NMOS_POWER", "Q", "Device:Q_NMOS_GDS", {"G": "1", "D": "2", "S": "3"}, "M", spice_model="NMOS_60V3M",
           spice_order=("D", "G", "S"), libs=("devices.lib",), footprint="Package_TO_SOT_SMD:TDSON-8-1",
           description="N-MOSFET, 60 V, about 3 mOhm at Vgs 10 V (generic)"))
_p(PartDef("PMOS_POWER", "Q", "Device:Q_PMOS_GSD", {"G": "1", "S": "2", "D": "3"}, "M", spice_model="PMOS_40V10M",
           spice_order=("D", "G", "S"), libs=("devices.lib",), footprint="Package_TO_SOT_SMD:TDSON-8-1",
           description="P-MOSFET, 40 V, about 10 mOhm at Vgs -10 V (generic)"))
_p(PartDef("NMOS_SS", "Q", "Device:Q_NMOS_GDS", {"G": "1", "D": "2", "S": "3"}, "M", spice_model="NMOS_SS",
           spice_order=("D", "G", "S"), libs=("devices.lib",), footprint="Package_TO_SOT_SMD:SOT-23",
           description="small signal N-MOSFET, 60 V (generic)"))

# ---- connectors, test points (no SPICE element) -------------------------------------------------
for n in (2, 3, 4, 8, 12):
    _p(PartDef(f"CONN{n}", "J", f"Connector_Generic:Conn_01x{n:02d}", {f"{i}": f"{i}" for i in range(1, n + 1)}, "none",
               footprint={2: "Connector_JST:JST_XH_B2B-XH-A_1x02_P2.50mm_Vertical", 3: "Connector_JST:JST_XH_B3B-XH-A_1x03_P2.50mm_Vertical",
                          4: "Connector_JST:JST_XH_B4B-XH-A_1x04_P2.50mm_Vertical", 8: "Connector_PinHeader_2.54mm:PinHeader_1x08_P2.54mm_Vertical",
                          12: "Connector_PinHeader_2.54mm:PinHeader_1x12_P2.54mm_Vertical"}[n],
               description=f"{n}-pin connector (generic; the real connector is chosen by the designer)"))
_p(PartDef("TESTPOINT", "TP", "Connector:TestPoint", {"1": "1"}, "none", footprint="TestPoint:TestPoint_Pad_D1.5mm",
           description="test point"))

# ---- generic blocks (custom symbols, library Cephalo0) ---------------------------------------------
_p(PartDef("HB_GATE_DRIVER", "U", "Cephalo0:HB_GATE_DRIVER",
           {"HIN": "1", "LIN": "2", "VB": "3", "HO": "4", "VS": "5", "LO": "6", "VCC": "7", "GND": "8"}, "X",
           spice_model="HBDRV", spice_order=("HIN", "LIN", "VCC", "GND", "VB", "VS", "HO", "LO"), libs=("drivers.lib",),
           footprint="Package_SO:SOIC-8_3.9x4.9mm_P1.27mm",
           description="half-bridge gate driver: 2 logic inputs, bootstrap high side, VCC 10-15 V, source/sink >= 1 A, "
                       "UVLO ~7 V, integrated dead time or external; max switch node voltage >= 60 V",
           default_params={"TDEAD": 100e-9}))
_p(PartDef("CURRENT_SENSE_AMP", "U", "Cephalo0:CURRENT_SENSE_AMP",
           {"INP": "1", "INN": "2", "OUT": "3", "VCC": "4", "GND": "5"}, "X", spice_model="CSA",
           spice_order=("INP", "INN", "OUT", "VCC", "GND"), libs=("sensing.lib",), footprint="Package_TO_SOT_SMD:SOT-23-6",
           description="bidirectional current-sense amplifier, gain 20 V/V, bandwidth >= 300 kHz, 3.3 V supply, output bias VCC/2",
           default_params={"GAIN": 20.0, "BW": 300e3}))
_p(PartDef("LDO", "U", "Cephalo0:LDO", {"VIN": "1", "GND": "2", "VOUT": "3"}, "X", spice_model="LDO",
           spice_order=("VIN", "GND", "VOUT"), libs=("converters.lib",), footprint="Package_TO_SOT_SMD:SOT-23-5",
           description="LDO regulator 3.3 V, >= 300 mA, input to 15 V, dropout < 0.3 V",
           default_params={"VSET": 3.3, "DROP": 0.3, "ILIM": 0.5}))
_p(PartDef("BUCK_SYNC", "U", "Cephalo0:BUCK_SYNC", {"VIN": "1", "GND": "2", "OUT": "3"}, "X", spice_model="BUCK_SW",
           spice_order=("VIN", "GND", "OUT"), libs=("converters.lib",), footprint="Module:Pololu_Breakout-16_15.2x20.3mm",
           description="synchronous buck module (switching model BUCK_SW; use BUCK_AVG_CL for long runs)",
           default_params={"VREF": 12.0}))
_p(PartDef("LIPACK", "BT", "Device:Battery", {"+": "1", "-": "2"}, "X", spice_model="LIPACK", spice_order=("+", "-", "soc"),
           libs=("battery.lib",), footprint="Connector:Banana_Jack_2Pin",
           description="Li-ion/LiPo pack (NS series, NP parallel) equivalent circuit",
           default_params={"NS": 6, "NP": 1, "CAPAH": 3.0, "SOC0": 1.0, "R0": 0.02, "R1": 0.015, "C1": 2000.0, "IMAXC": 10.0}))
for n in (4, 8, 12):
    pins = {f"IN{i}": f"{i}" for i in range(1, n + 1)}
    pins.update({f"OUT{i}": f"{n + i}" for i in range(1, n + 1)})
    pins["GND"] = f"{2 * n + 1}"
    _p(PartDef(f"SLIPRING{n}", "SR", f"Cephalo0:SLIPRING{n}", pins, "X", spice_model=f"SLIPRING{n}",
               spice_order=tuple(f"IN{i}" for i in range(1, n + 1)) + tuple(f"OUT{i}" for i in range(1, n + 1)) + ("GND",),
               libs=(f"slipring{n}.lib",), footprint="Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical",
               description=f"slip ring, {n} circuits, contact resistance with noise, ring-ring capacitance"))
