"""Power board of Cephalo-0, design2 (fixed rails, on the deck, 50 x 50 x 8 mm reserved).

8S bus (26.4 to 33.6 V, TVS 36 V) -> 5 A fuse -> shunt and amplifier (input current) -> 12 V buck (6.5 A class) -> 5 V buck (3 A class) -> 3.3 V LDO.
Switched outputs: 2 steering-servo supplies (eFuse, 3 A limit each, 12 V), park solenoid, park servo B (eFuse, 5 V).
Interface to the avionics board: J6 (enables, fault flags, rail and input-current sense, 14 pins) and J8 (ring feed control and the under-voltage warning, 6 pins).

Changes against design/boards/power (each is a line in cephalo0-power2.md):
  * Ring-feed switches U10 (ring A) and U11 (ring B): eFuse class with output dV/dt control, from the bus behind their own 15 A fuse F2 to the brush carriers of rotor A and rotor B.
    EN_RING_A/B and FLT_RING_A/B are on the new connector J8 (the avionics pin map had them, the v1 power board had no pin for them).
  * Under-voltage warning UV_WARN_N: comparator on the bus voltage, falls below 27.0 V, returns above about 28.0 V; low = warning; J8.5 to the flight board (PB15).
  * Park solenoid driver with economiser: a current chopper (comparator, 0.5 ohm sense resistor, flyback diode).  EN_SOL high starts a pull-in current that decays with 32 ms to the hold
    current; the hold current is set by two resistors (0.25 A [assumed, the coil is not chosen]).  v1 had a plain low-side switch for a pulse.
  * J1 rating 20 A (was 10 A): the ring feeds add up to two rotor loads to the 5 A rail loads.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
DESIGN2 = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, DESIGN2)
sys.path.insert(0, os.path.dirname(HERE))
from lib.circuit import Circuit
import lib.avparts  # noqa: F401
from _builder import Sheet

OUTLINE_MM = (50.0, 50.0)

VREF_CMP = 1.242              # internal reference of the comparator class [assumed, see rotor board]
UV_FALL, UV_RISE = 27.0, 28.0 # V on the bus, flight warning


def hyst_resistors(r1, v_rise, v_fall, vref=VREF_CMP, vcc=3.3):
    """divider top r1, comparator output 0 / vcc: returns (r2 bottom, rh hysteresis from the output to the divider node) for the given rising and falling thresholds."""
    rp = vref * r1 / (v_rise - vref)
    k = vref * (1 / r1 + 1 / rp) - v_fall / r1
    rh = vcc / k
    r2 = 1 / (1 / rp - 1 / rh)
    return r2, rh


def thresholds(r1, r2, rh, vref=VREF_CMP, vcc=3.3):
    rp = r2 * rh / (r2 + rh)
    return vref * (r1 + rp) / rp, (vref * (1 / r1 + 1 / r2 + 1 / rh) - vcc / rh) * r1


# solenoid economiser values (also used by sims/s_sol.py)
SOL = dict(RSENSE=0.5, RD1=255e3, RD2=10e3, CB=3.3e-6, RHYS=1e6, RPU=10e3)


def build():
    c = Circuit("power", "Cephalo-0 power board v2: 12 V, 5 V, 3.3 V rails, servo and park switches, ring feeds, under-voltage warning", rev="B",
                comment="design2. Candidate parts [recall]; no datasheet read in this session.")
    c.power("VBUS", "V12", "V5", "V3V3", "VIN_F", "VIN_P", "RING_BUS", "RING_A", "RING_B")
    s = Sheet(c)
    n = {"R": 1}

    def R(val, a, b, spec=""):
        s.add("R", f"R{n['R']}", val, {"1": a, "2": b}, spec=spec)
        n["R"] += 1

    s.section("1  Bus input: connector, fuse, TVS, input current sense, bulk")
    s.add("CONN2", "J1", "BUS IN", {"1": "VBUS", "2": "GND"}, spec="power pads or 2-pin power connector, 10 AWG, 20 A (v1: 12 AWG 10 A; the ring feeds add up to 2 x 8 A)")
    s.add("FUSE", "F1", "5A", {"1": "VBUS", "2": "VIN_F"}, params={"IR": 5.0, "I2T": 20.0, "RF": 25e-3},
          spec="fuse 5 A, 58 V DC or more, fast acting, SMD (class value [assumed])")
    s.add("R_PWR", "RS1", "5m 1W", {"1": "VIN_F", "2": "VIN_P"}, spec="input current shunt 5 mohm 1 W 1 %, 2512")
    s.add("CURRENT_SENSE_AMP", "U1", "CSA x20", {"INP": "VIN_F", "INN": "VIN_P", "OUT": "ADC_IIN", "VCC": "V3V3", "GND": "GND"},
          params={"GAIN": 20.0, "BW": 300e3}, mfr="Texas Instruments", mpn="INA240A1", tag="[recall]",
          spec="bidirectional current-sense amplifier gain 20 V/V, common-mode range >= 36 V, 3.3 V supply, reference at Vcc/2")
    s.add("D_TVS36", "D1", "SMCJ36A", {"K": "VIN_P", "A": "GND"}, mfr="Littelfuse / Vishay", mpn="SMCJ36A", tag="[recall]", spec="TVS 36 V stand-off, 1.5 kW class")
    for k in range(2):
        s.add("CP", f"C{1 + k}", "47u 50V", {"+": "VIN_P", "-": "GND"}, params={"C": 47e-6, "ESR": 40e-3, "ESL": 8e-9}, footprint="Capacitor_SMD:CP_Elec_6.3x5.8",
              spec="polymer or hybrid aluminium 50 V, 47 uF, ripple current >= 2 A rms, can 6.3 mm x 5.8 mm or lower")
    for k in range(2):
        s.add("CMLCC", f"C{3 + k}", "10u 50V X7R", {"1": "VIN_P", "2": "GND"}, params={"C": 5.5e-6, "ESR": 5e-3, "ESL": 1.5e-9},
              spec="MLCC 10 uF 50 V X7R 1210 (5.5 uF at 30 V bias [assumed derating])")
    s.section("2  12 V buck (6.5 A class) and 5 V buck (3 A class), 3.3 V LDO")
    s.add("BUCK_IC", "U2", "12V buck", {"VIN": "VIN_P", "EN": "EN12", "BST": "BST12", "SW": "SW12", "FB": "FB12", "GND": "GND"},
          params={"VREF": 0.8, "DIV": 15.0, "ILIM": 6.5, "TSS": 1e-3}, mfr="Analog Devices", mpn="LT8640S", tag="[recall]",
          spec="synchronous buck, 42 V input or more, 6 A or more continuous, 12 V adjustable, enable pin, 400 to 500 kHz")
    R("100k", "VIN_P", "EN12", "enable divider top: turn-on at 21 V")
    R("6k04", "EN12", "GND", "enable divider bottom")
    R("133k", "V12", "EN12", "enable hysteresis, turn-off at about 13 V (see ESC board note)")
    s.add("C", "C5", "100n 25V", {"1": "BST12", "2": "SW12"})
    s.add("L", "L1", "10u", {"1": "SW12", "2": "V12"}, spec="inductor 10 uH, saturation >= 9 A, DCR <= 12 mohm")
    R("100k", "V12", "FB12", "feedback top 1 %")
    R("7k15", "FB12", "GND", "feedback bottom 1 % (gain 14.99 = DIV)")
    for k in range(2):
        s.add("CMLCC", f"C{6 + k}", "47u 25V X5R", {"1": "V12", "2": "GND"}, params={"C": 28e-6, "ESR": 3e-3, "ESL": 1.5e-9},
              spec="MLCC 47 uF 25 V 1210, about 28 uF at 12 V bias [assumed derating]")
    s.add("C", "C8", "10u 25V", {"1": "V12", "2": "GND"})
    s.add("BUCK_IC", "U3", "5V buck", {"VIN": "V12", "EN": "V12", "BST": "BST5", "SW": "SW5", "FB": "FB5", "GND": "GND"},
          params={"VREF": 0.8, "DIV": 6.25, "ILIM": 3.5, "TSS": 1e-3, "KD": 1e-6}, mfr="Texas Instruments", mpn="TPS54560B", tag="[recall]",
          spec="synchronous or Schottky buck, 15 V input or more, 3 A or more, 5 V adjustable (a smaller part than this is allowed)")
    s.add("C", "C9", "100n 25V", {"1": "BST5", "2": "SW5"})
    s.add("L", "L2", "4u7", {"1": "SW5", "2": "V5"}, spec="inductor 4.7 uH, saturation >= 4.5 A")
    R("52k3", "V5", "FB5", "feedback top 1 % (gain 1 + 52.3k/10k = 6.23, close to DIV 6.25)")
    R("10k", "FB5", "GND", "feedback bottom 1 %")
    for k in range(2):
        s.add("C", f"C{10 + k}", "22u 10V", {"1": "V5", "2": "GND"}, spec="output capacitor 22 uF 10 V X5R/X7R")
    s.add("LDO", "U4", "LDO 3V3", {"VIN": "V5", "GND": "GND", "VOUT": "V3V3"}, params={"VSET": 3.3, "DROP": 0.3, "ILIM": 0.5}, mfr="", mpn="", tag="",
          spec="LDO 3.3 V, 500 mA or more, input 5 V, dropout < 0.3 V, SOT-223 (0.8 W worst case)")
    s.add("C", "C12", "1u 10V", {"1": "V5", "2": "GND"})
    s.add("C", "C13", "10u 10V", {"1": "V3V3", "2": "GND"})
    R("30k", "V12", "V12_S", "12 V divider top 1 %")
    R("10k", "V12_S", "GND", "12 V divider bottom 1 %")
    s.add("C", "C14", "100n", {"1": "V12_S", "2": "GND"})
    R("10k", "V5", "V5_S", "5 V divider top 1 %")
    R("10k", "V5_S", "GND", "5 V divider bottom 1 %")
    s.add("C", "C15", "100n", {"1": "V5_S", "2": "GND"})
    s.section("3  Switched outputs: 2 steering servos (12 V eFuse), park servo B (5 V eFuse)")
    for k in (1, 2):
        s.add("EFUSE", f"U{4 + k}", f"eFuse servo {k}", {"VIN": "V12", "VOUT": f"SERVO{k}_P", "EN": f"EN_S{k}", "GND": "GND", "FLT": f"FLT_S{k}"},
              params={"ILIM": 3.0, "RON": 25e-3},
              spec="eFuse 12 V, adjustable current limit set to 3.0 A (STS3215 stall 2.7 A), latch-off or auto-retry, enable input, fault output, 5 V to 20 V")
        s.add("CMLCC", f"C{15 + k}", "10u 25V", {"1": f"SERVO{k}_P", "2": "GND"}, params={"C": 6e-6, "ESR": 5e-3, "ESL": 1.5e-9}, spec="MLCC 10 uF 25 V on the servo supply")
        R("100k", f"EN_S{k}", "GND", "enable pull-down, servo off by default")
        R("10k", "V3V3", f"FLT_S{k}", "fault pull-up")
    s.add("EFUSE", "U7", "eFuse lock B", {"VIN": "V5", "VOUT": "LOCKB_P", "EN": "EN_LOCKB", "GND": "GND", "FLT": "FLT_LOCKB"},
          params={"ILIM": 1.5, "RON": 40e-3}, spec="eFuse 5 V, current limit 1.5 A, enable input, fault output")
    R("100k", "EN_LOCKB", "GND", "enable pull-down")
    R("10k", "V3V3", "FLT_LOCKB", "fault pull-up")
    s.section("4  Ring feeds to the rotor boards (dV/dt-limited hot-swap), under-voltage warning")
    s.add("FUSE", "F2", "15A", {"1": "VBUS", "2": "RING_BUS"}, params={"IR": 15.0, "I2T": 200.0, "RF": 8e-3},
          spec="fuse 15 A, 58 V DC or more, fast acting, SMD or strap (class value [assumed]); feeds both ring switches, not behind F1")
    s.add("D_TVS36", "D4", "SMCJ36A", {"K": "RING_BUS", "A": "GND"}, mfr="Littelfuse / Vishay", mpn="SMCJ36A", tag="[recall]", spec="TVS 36 V stand-off, 1.5 kW class, at the ring feed")
    for a in "AB":
        s.add("EFUSE_DV", f"U{10 + (a == 'B')}", f"ring feed {a}", {"VIN": "RING_BUS", "VOUT": f"RING_{a}", "EN": f"EN_RING_{a}", "GND": "GND", "FLT": f"FLT_RING_{a}"},
              params={"ILIM": 10.0, "RON": 15e-3, "DVDT": 3e3}, mfr="", mpn="", tag="",
              spec="hot-swap eFuse rated 40 V or more, current limit set to 10 A, output slew set to about 3 V/ms (inrush into the 242 uF rotor bank 0.7 A), reverse-current blocking, "
                   "latching on overload, enable, fault output; a class such as TPS2663 [recall]. The slew control is an external capacitor on the real part")
        R("100k", f"EN_RING_{a}", "GND", "enable pull-down: ring off by default")
        R("10k", "V3V3", f"FLT_RING_{a}", "fault pull-up")
    r1 = 100e3
    r2, rh = hyst_resistors(r1, UV_RISE, UV_FALL)
    R("100k", "VBUS", "UV_N", "UV warning divider top (bus voltage seen at the connector, loaded)")
    R("4k7", "UV_N", "GND", f"UV warning divider bottom 4.7 k (ideal {r2 / 1e3:.2f} k): thresholds {thresholds(100e3, 4.7e3, 330e3)[0]:.2f} V rising, {thresholds(100e3, 4.7e3, 330e3)[1]:.2f} V falling [calc, comparator reference {VREF_CMP} V assumed]")
    R("330k", "UV_WARN_N", "UV_N", f"UV warning hysteresis 330 k (ideal {rh / 1e3:.1f} k)")
    s.add("C", "C20", "2u2 10V", {"1": "UV_N", "2": "GND"}, spec="filter on the warning input: 4.7 kohm x 2.2 uF = about 10 ms, so that 1 ms current spikes do not raise the warning")
    s.add("COMPREF", "U9", "UV warning", {"IN": "UV_N", "OUT": "UV_WARN_N", "VCC": "V3V3", "GND": "GND"}, params={"VREF": VREF_CMP, "TPD": 2e-6},
          spec="nano-power comparator with internal reference about 1.2 V, push-pull output, 3.3 V (class only): UV_WARN_N is low when the bus is below 27 V; low also if V3V3 is missing (fail-safe)")
    s.section("5  Park solenoid driver with economiser (current chopper)")
    s.add("NMOS_LL", "Q1", "solenoid FET", {"G": "SOL_G", "D": "SOL_N", "S": "SOL_S"}, spec="N-MOSFET 30 V or more, logic level, Rds(on) <= 100 mohm at 4.5 V and about 150 mohm at 3.3 V, 3 A, SOT-223 (the small-signal NMOS_SS model of v1 passes only 0.14 A at 3.3 V gate: wrong class)")
    s.add("R_PWR", "RS2", "0R5 1W", {"1": "SOL_S", "2": "GND"}, spec="current sense resistor 0.5 ohm 1 W 1 %, 2512; 0.5 W at 1 A pull-in for about 100 ms, 0.03 W at the 0.25 A hold")
    s.add("D_SCHOTTKY", "D2", "flyback", {"K": "V12", "A": "SOL_N"}, spec="Schottky diode 40 V, 3 A, flyback for the park solenoid")
    s.add("R", "R30", "100R", {"1": "SOL_GD", "2": "SOL_G"}, spec="gate resistor")
    s.add("R", "R31", "100k", {"1": "SOL_G", "2": "GND"}, spec="gate pull-down")
    s.add("R", "R32", "10k", {"1": "EN_SOL", "2": "SOL_GD"}, spec="comparator output pull-up taken from EN_SOL: no EN_SOL, no gate drive")
    s.add("R", "R33", "1k", {"1": "SOL_S", "2": "SOL_SNS"}, spec="sense filter 1 k, 100 pF: 0.1 us")
    s.add("C", "C21", "100p", {"1": "SOL_SNS", "2": "GND"})
    s.add("R", "R34", "255k", {"1": "EN_SOL", "2": "SOL_REF"}, spec="hold reference divider top 255 k: reference 0.1245 V = 0.25 A x 0.5 ohm at EN_SOL = 3.3 V [calc]")
    s.add("R", "R35", "10k", {"1": "SOL_REF", "2": "GND"}, spec="hold reference divider bottom 10 k")
    s.add("C", "C22", "3u3 10V", {"1": "EN_SOL", "2": "SOL_REF"}, spec="pull-in boost: couples the EN_SOL edge to the reference, decay 32 ms [calc]")
    s.add("D_SCHOTTKY", "D3", "ref clamp", {"K": "SOL_REF", "A": "GND"}, spec="Schottky 30 V small signal: clamps the reference when EN_SOL falls")
    s.add("R", "R36", "1M", {"1": "SOL_GD", "2": "SOL_REF"}, spec="chopper hysteresis 1 M: about 31 mV on the reference = 0.06 A band")
    s.add("COMP2", "U8", "chopper", {"INP1": "SOL_REF", "INN1": "SOL_SNS", "OUT1": "SOL_GD", "INP2": "V3V3", "INN2": "GND", "VCC": "V3V3", "GND": "GND"},
          nc=("OUT2",), params={"TPD": 100e-9}, spec="dual comparator, open-drain outputs, 3.3 V (class only); the second half is tied off")
    s.add("C", "C23", "100n", {"1": "V3V3", "2": "GND"}, spec="comparator bypass")
    s.section("6  Connectors")
    s.add("CONN2", "J2", "SERVO 1", {"1": "SERVO1_P", "2": "GND"}, spec="2-pin power, 22 AWG, 3 A")
    s.add("CONN2", "J3", "SERVO 2", {"1": "SERVO2_P", "2": "GND"}, spec="2-pin power, 22 AWG, 3 A")
    s.add("CONN2", "J4", "SOLENOID", {"1": "V12", "2": "SOL_N"}, spec="2-pin power, 22 AWG, 3 A")
    s.add("CONN2", "J5", "PARK SERVO B", {"1": "LOCKB_P", "2": "GND"}, spec="2-pin power, 22 AWG, 2 A")
    s.add("CONN14", "J6", "AVIONICS", {"1": "V5", "2": "V3V3", "3": "GND", "4": "EN_S1", "5": "EN_S2", "6": "EN_SOL", "7": "EN_LOCKB",
                                       "8": "FLT_S1", "9": "FLT_S2", "10": "FLT_LOCKB", "11": "ADC_IIN", "12": "V12_S", "13": "V5_S", "14": "GND"},
          spec="to the avionics board: 5 V and 3.3 V out, enables in (J6.6 EN_SOL is now a LEVEL: high = pull-in then hold), faults out, input current and rail sense out")
    s.add("CONN6", "J8", "RING CTRL", {"1": "EN_RING_A", "2": "EN_RING_B", "3": "FLT_RING_A", "4": "FLT_RING_B", "5": "UV_WARN_N", "6": "GND"},
          spec="to the avionics board: ring feed enables in, ring feed faults out, under-voltage warning out (low = warning), ground")
    s.add("CONN2", "J9", "RING A", {"1": "RING_A", "2": "GND"}, spec="2-pin power, 18 AWG, 10 A: to the brush carrier of rotor A (three V+ rings in parallel) and its ground rings")
    s.add("CONN2", "J10", "RING B", {"1": "RING_B", "2": "GND"}, spec="2-pin power, 18 AWG, 10 A: to the brush carrier of rotor B")
    s.add("CONN2", "J7", "12V AUX", {"1": "V12", "2": "GND"}, spec="12 V auxiliary output, 22 AWG")
    for k, nn in enumerate(("VBUS", "V12", "V5", "V3V3", "GND")):
        s.add("TESTPOINT", f"TP{k + 1}", nn, {"1": nn})
    return c, s.sections
