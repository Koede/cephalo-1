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
_p(PartDef("D_SCHOTTKY_HU", "D", "Device:D_Schottky", {"K": "1", "A": "2"}, "D", spice_model="D_SCHOTTKY_HU", spice_order=("A", "K"),
           libs=("devices.lib",), footprint="Diode_SMD:D_SMA", description="Schottky diode, hold-up path model without junction capacitance and transit time (see devices.lib)"))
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


# =====================================================================================================================
# Stage 2 (power design) additions.  Same rules: a PartDef is a KiCad symbol + pin map + SPICE model.
# =====================================================================================================================
_p(PartDef("NMOS_PWR2", "Q", "Device:Q_NMOS_GDS", {"G": "1", "D": "2", "S": "3"}, "M", spice_model="NMOS_80V3M",
           spice_order=("D", "G", "S"), libs=("power_ext.lib",), footprint="Package_DFN_QFN:DFN-8-1EP_6x5mm_P1.27mm_EP4x4mm",
           description="N-MOSFET 80 V, Rds(on) about 3 mohm max at Vgs 10 V, Qg about 55 nC, 5x6 mm power package (generic model NMOS_80V3M)"))
for _n, _m in (("D_TVS36", "D_TVS36"), ("D_TVS33", "D_TVS33"), ("D_TVS15", "D_TVS15")):
    _p(PartDef(_n, "D", "Device:D_Zener", {"K": "1", "A": "2"}, "D", spice_model=_m, spice_order=("A", "K"), libs=("power_ext.lib",),
               footprint="Diode_SMD:D_SMC", description="unidirectional TVS diode"))
_p(PartDef("NTC", "R", "Device:Thermistor_NTC", {"1": "1", "2": "2"}, "R", spice_order=("1", "2"),
           footprint="Resistor_SMD:R_0603_1608Metric", description="NTC thermistor 10k (constant in SPICE)"))
_p(PartDef("LED", "D", "Device:LED", {"K": "1", "A": "2"}, "D", spice_model="D_FAST", spice_order=("A", "K"), libs=("devices.lib",),
           footprint="LED_SMD:LED_0603_1608Metric", description="indicator LED"))
for n in (5, 6, 7, 9, 10, 14, 16, 20):
    _p(PartDef(f"CONN{n}", "J", f"Connector_Generic:Conn_01x{n:02d}", {f"{i}": f"{i}" for i in range(1, n + 1)}, "none",
               footprint=f"Connector_PinHeader_2.54mm:PinHeader_1x{n:02d}_P2.54mm_Vertical",
               description=f"{n}-pin connector (generic; the real connector is chosen by the designer)"))

def _blockdef(key, prefix, spice_model, pins, order, lib, fp, desc, params=None, kind="X"):
    _p(PartDef(key, prefix, f"Cephalo0:{key}", pins, kind, spice_model=spice_model, spice_order=tuple(order), libs=(lib,),
               footprint=fp, description=desc, default_params=params or {}))

# ESC motor-control MCU (28 signal pins; the timer and firmware are in the testbench)
ESC_MCU_PINS = ["PWM_AH", "PWM_AL", "PWM_BH", "PWM_BL", "PWM_CH", "PWM_CL", "ADC_IA", "ADC_IB", "ADC_IC", "ADC_VBUS", "ADC_NTC", "ADC_V12",
                "ENC_CS", "ENC_SCK", "ENC_MISO", "ENC_MOSI", "ENC_A", "ENC_B", "ENC_I", "CMD_TX", "CMD_RX", "CMD_DE", "FAULT_N",
                "SWDIO", "SWCLK", "NRST", "BMS_ALERT"]
_blockdef("MCU_ESC", "U", "MCU_STUB28", {**{n: str(i + 1) for i, n in enumerate(ESC_MCU_PINS)}, "V3V3": "28", "GND": "29"},
          ESC_MCU_PINS + ["V3V3", "GND"], "power_ext.lib", "Package_QFP:LQFP-48_7x7mm_P0.5mm",
          "motor-control MCU, Cortex-M4 class, advanced timer with 3 complementary PWM pairs and break input, 3 ADCs, SPI, UART (class of STM32G431/G474)")
ROT_MCU_PINS = ["RS485_RO", "RS485_DI", "RS485_DE", "BUSA_TX", "BUSA_RX", "BUSA_DIR", "BUSB_TX", "BUSB_RX", "BUSB_DIR",
                "EN_12A", "EN_12B", "EN_6A", "EN_6B", "FLT_12A", "FLT_12B", "FLT_6A", "FLT_6B",
                "ADC_I12", "ADC_VIN", "ADC_V12", "ADC_NTC", "LOCK1", "LOCK2", "LOCK3", "LOCK4", "LOCK5", "LOCK6", "SWDIO", "SWCLK", "NRST"]
_blockdef("MCU_ROTOR", "U", "MCU_STUB32", {**{n: str(i + 1) for i, n in enumerate(ROT_MCU_PINS)}, "V3V3": "31", "GND": "32"},
          ROT_MCU_PINS + ["V3V3", "GND"], "power_ext.lib", "Package_DFN_QFN:QFN-32-1EP_5x5mm_P0.5mm_EP3.1x3.1mm",
          "small Cortex-M0+/M4 MCU, 3 UARTs, 4 ADC channels, 20 GPIO (class of STM32G0/G4)")
CELLMON_PINS = ["VC0", "VC1", "VC2", "VC3", "VC4", "VC5", "VC6", "VC7", "VC8", "SRP", "SRN", "CS", "DSG", "CHG", "PDSG", "PACK", "DFETOFF",
                "ALERT", "SCL", "SDA", "REG", "VSS"]
_blockdef("CELL_MON", "U", "CELL_MON", {n: str(i + 1) for i, n in enumerate(CELLMON_PINS)}, CELLMON_PINS, "power_ext.lib",
          "Package_SO:TSSOP-38_4.4x9.7mm_P0.5mm" if False else "Package_SO:TSSOP-48_6.1x12.5mm_P0.5mm",
          "3 to 16 series cell monitor and protector with high-side NFET drivers and pre-discharge driver (class of BQ76952)",
          params={"NS": 8})
_blockdef("BUCK_IC", "U", "BUCKIC_AVG", {"VIN": "1", "EN": "2", "BST": "3", "SW": "4", "FB": "5", "GND": "6"},
          ["VIN", "EN", "BST", "SW", "FB", "GND"], "power_ext.lib", "Package_DFN_QFN:QFN-20-1EP_3x4mm_P0.5mm_EP1.65x2.65mm",
          "synchronous buck regulator IC, input to 42 V or more, current as the notes say, adjustable output by feedback divider",
          params={"VREF": 0.8, "DIV": 15.0, "ILIM": 6.5})
_blockdef("EFUSE", "U", "EFUSE", {"VIN": "1", "VOUT": "2", "EN": "3", "GND": "4", "FLT": "5"}, ["VIN", "VOUT", "EN", "GND", "FLT"],
          "power_ext.lib", "Package_DFN_QFN:VQFN-16-1EP_3x3mm_P0.5mm_EP1.6x1.6mm",
          "eFuse: 12 V class current-limited latching high-side switch with enable and fault output", params={"ILIM": 3.0})
_blockdef("RS485", "U", "RS485_XCVR", {"RO": "1", "RE_N": "2", "DE": "3", "DI": "4", "A": "5", "B": "6", "VCC": "7", "GND": "8"},
          ["RO", "RE_N", "DE", "DI", "A", "B", "VCC", "GND"], "power_ext.lib", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm",
          "3.3 V half-duplex RS-485 transceiver, 1 Mbit/s or more, +-12 V common mode, bus ESD +-8 kV or more")
_blockdef("UART_HD", "U", "UART_NODE", {"BUS": "1", "VCC": "2", "GND": "3", "TXD": "4", "RXD": "5", "TXEN": "6"},
          ["BUS", "VCC", "GND", "TXD", "RXD", "TXEN"], "comms.lib", "Package_TO_SOT_SMD:SOT-363_SC-70-6",
          "half-duplex servo-bus interface: tri-state transmit buffer plus receive buffer (class of 74LVC2G125), 3.3 V",
          params={"ROUT": 33.0, "CIN": 8e-12, "OD": 0.0})
_blockdef("INV3_AVG", "U", "INV3_AVG2", {"VBUS": "1", "GND": "2", "A": "3", "B": "4", "C": "5", "DA": "6", "DB": "7", "DC": "8", "EN": "9"},
          ["VBUS", "GND", "A", "B", "C", "DA", "DB", "DC", "EN"], "power_ext.lib", "",
          "averaged three-phase inverter (simulation stand-in for the six MOSFETs, three drivers and their parts)",
          params={"RON": 3e-3, "FSW": 20e3, "ESW": 25e-6})

_p(PartDef("CMLCC", "C", "Device:C", {"1": "1", "2": "2"}, "X", spice_model="CAP_ESR", spice_order=("1", "2"), libs=("passives.lib",),
           footprint="Capacitor_SMD:C_1210_3225Metric", description="ceramic capacitor, value derated for DC bias in SPICE (CAP_ESR)",
           default_params={"C": 10e-6, "ESR": 4e-3, "ESL": 1.5e-9}))
