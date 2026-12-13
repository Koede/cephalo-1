"""Power board of Cephalo-0 (fixed rails, on the deck, 50 x 50 x 8 mm reserved).

8S bus (26.4 to 33.6 V, TVS 36 V) -> 5 A fuse -> shunt and amplifier (input current) -> 12 V buck (6.5 A class) -> 5 V buck (3 A class) -> 3.3 V LDO.
Switched outputs: 2 steering-servo supplies (eFuse, 3 A limit each, 12 V), park solenoid (low-side MOSFET with flyback diode, 12 V pulse), park servo B (eFuse, 5 V).
Interface to the avionics board: enables, fault flags, rail and input-current sense (J6, 14 pins).
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
sys.path.insert(0, os.path.dirname(HERE))
from lib.circuit import Circuit
from _builder import Sheet

OUTLINE_MM = (50.0, 50.0)


def build():
    c = Circuit("power", "Cephalo-0 power board: 12 V, 5 V, 3.3 V rails, servo and park switches", rev="A",
                comment="Candidate parts [recall]; no datasheet read in this session.")
    c.power("VBUS", "V12", "V5", "V3V3", "VIN_F", "VIN_P")
    s = Sheet(c)
    n = {"R": 1}

    def R(val, a, b, spec=""):
        s.add("R", f"R{n['R']}", val, {"1": a, "2": b}, spec=spec)
        n["R"] += 1

    s.section("1  Bus input: connector, fuse, TVS, input current sense, bulk")
    s.add("CONN2", "J1", "BUS IN", {"1": "VBUS", "2": "GND"}, spec="power pads or 2-pin power connector, 12 AWG, 10 A")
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
    s.section("3  Switched outputs: 2 steering servos (12 V eFuse), park solenoid (low side), park servo B (5 V eFuse)")
    for k in (1, 2):
        s.add("EFUSE", f"U{4 + k}", f"eFuse servo {k}", {"VIN": "V12", "VOUT": f"SERVO{k}_P", "EN": f"EN_S{k}", "GND": "GND", "FLT": f"FLT_S{k}"},
              params={"ILIM": 3.0, "RON": 25e-3}, mfr="Texas Instruments", mpn="TPS25947", tag="[recall]",
              spec="eFuse 12 V, adjustable current limit set to 3.0 A (STS3215 stall 2.7 A), latch-off or auto-retry, enable input, fault output, 5 V to 20 V")
        s.add("CMLCC", f"C{15 + k}", "10u 25V", {"1": f"SERVO{k}_P", "2": "GND"}, params={"C": 6e-6, "ESR": 5e-3, "ESL": 1.5e-9}, spec="MLCC 10 uF 25 V on the servo supply")
        s.add("R", f"R{n['R']}", "100k", {"1": f"EN_S{k}", "2": "GND"}, spec="enable pull-down, servo off by default"); n["R"] += 1
        s.add("R", f"R{n['R']}", "10k", {"1": "V3V3", "2": f"FLT_S{k}"}, spec="fault pull-up"); n["R"] += 1
    s.add("EFUSE", "U7", "eFuse lock B", {"VIN": "V5", "VOUT": "LOCKB_P", "EN": "EN_LOCKB", "GND": "GND", "FLT": "FLT_LOCKB"},
          params={"ILIM": 1.5, "RON": 40e-3}, mfr="Texas Instruments", mpn="TPS25947", tag="[recall]",
          spec="eFuse 5 V, current limit 1.5 A, enable input, fault output")
    s.add("R", f"R{n['R']}", "100k", {"1": "EN_LOCKB", "2": "GND"}, spec="enable pull-down"); n["R"] += 1
    s.add("R", f"R{n['R']}", "10k", {"1": "V3V3", "2": "FLT_LOCKB"}, spec="fault pull-up"); n["R"] += 1
    s.add("NMOS_SS", "Q1", "solenoid FET", {"G": "SOL_G", "D": "SOL_N", "S": "GND"}, spec="N-MOSFET 30 V or more, Rds(on) <= 100 mohm at 4.5 V, 3 A, SOT-23 or SOT-223")
    s.add("R", f"R{n['R']}", "100R", {"1": "EN_SOL", "2": "SOL_G"}, spec="gate resistor"); n["R"] += 1
    s.add("R", f"R{n['R']}", "100k", {"1": "SOL_G", "2": "GND"}, spec="gate pull-down"); n["R"] += 1
    s.add("D_SCHOTTKY", "D2", "flyback", {"K": "V12", "A": "SOL_N"}, spec="Schottky diode 40 V, 3 A, flyback for the park solenoid")
    s.section("4  Connectors")
    s.add("CONN2", "J2", "SERVO 1", {"1": "SERVO1_P", "2": "GND"}, spec="2-pin power, 22 AWG, 3 A")
    s.add("CONN2", "J3", "SERVO 2", {"1": "SERVO2_P", "2": "GND"}, spec="2-pin power, 22 AWG, 3 A")
    s.add("CONN2", "J4", "SOLENOID", {"1": "V12", "2": "SOL_N"}, spec="2-pin power, 22 AWG, 3 A")
    s.add("CONN2", "J5", "PARK SERVO B", {"1": "LOCKB_P", "2": "GND"}, spec="2-pin power, 22 AWG, 2 A")
    s.add("CONN14", "J6", "AVIONICS", {"1": "V5", "2": "V3V3", "3": "GND", "4": "EN_S1", "5": "EN_S2", "6": "EN_SOL", "7": "EN_LOCKB",
                                       "8": "FLT_S1", "9": "FLT_S2", "10": "FLT_LOCKB", "11": "ADC_IIN", "12": "V12_S", "13": "V5_S", "14": "GND"},
          spec="to the avionics board: 5 V and 3.3 V out, enables in, faults out, input current and rail sense out")
    s.add("CONN2", "J7", "12V AUX", {"1": "V12", "2": "GND"}, spec="12 V auxiliary output, 22 AWG")
    for k, nn in enumerate(("VBUS", "V12", "V5", "V3V3", "GND")):
        s.add("TESTPOINT", f"TP{k + 1}", nn, {"1": nn})
    return c, s.sections
