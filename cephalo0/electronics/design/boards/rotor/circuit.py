"""Rotor board of Cephalo-0 (one per rotor, A and B, same design; ring-shaped, OD 72 mm, ID 52 mm).

Input: 3 V+ rings and 3 GND rings (one 8-pin ring connector: 3 x V+, 3 x GND, 2 data rings for a differential RS-485 pair) -> TVS -> input hot-swap eFuse (10 A, limits the
recharge inrush after a ring dropout) -> ride-through bank 20 x 22 uF MLCC (242 uF effective at bias) -> 12 V buck (6.5 A class) -> 12 V rail shunt and amplifier -> 6 V buck.
Outputs: 4 eFuses (12 V arm A, 12 V arm B, 6 V arm A, 6 V arm B), 2 half-duplex servo buses (one per arm), RS-485 link to the ESC/avionics, 6 lock-sense inputs, rotor MCU.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
sys.path.insert(0, os.path.dirname(HERE))
from lib.circuit import Circuit
from _builder import Sheet

OUTLINE_MM = (72.0, 72.0)      # ring OD, see fitcheck for the annulus


def build(lite_bank=False):
    """lite_bank: simulation variant, the 20 identical bank capacitors are one part with 20 x C, ESR / 20, ESL / 20 (exact for identical parallel parts, 20 times fewer elements)."""
    c = Circuit("rotor", "Cephalo-0 rotor board: ring input, 12 V and 6 V servo rails, servo buses, rotor MCU", rev="A",
                comment="Same circuit on rotor A and rotor B. Candidate parts [recall]; no datasheet read in this session.")
    c.power("VRING", "VIN_P", "V12", "V6", "V3V3", "V12_B")
    s = Sheet(c)
    n = {"R": 1, "C": 1}

    def R(val, a, b, spec="", **kw):
        s.add("R", f"R{n['R']}", val, {"1": a, "2": b}, spec=spec, **kw)
        n["R"] += 1

    def C(val, a, b, spec=""):
        s.add("C", f"C{n['C']}", val, {"1": a, "2": b}, spec=spec)
        n["C"] += 1

    s.section("1  Ring input, TVS, hot-swap eFuse, ride-through bank")
    s.add("CONN8", "J1", "RINGS", {"1": "VRING", "2": "VRING", "3": "VRING", "4": "GND", "5": "GND", "6": "GND", "7": "RS_A", "8": "RS_B"},
          spec="brush block: 3 V+ rings, 3 GND rings, 2 data rings (RS-485 A, B); 2 A per power ring")
    s.add("D_TVS36", "D1", "SMCJ36A", {"K": "VRING", "A": "GND"}, mfr="Littelfuse / Vishay", mpn="SMCJ36A", tag="[recall]", spec="TVS 36 V stand-off, 1.5 kW class")
    s.add("EFUSE", "U1", "hot-swap 10A", {"VIN": "VRING", "VOUT": "VIN_P", "EN": "EN_IN", "GND": "GND", "FLT": "FLT_IN"}, params={"ILIM": 10.0, "RON": 15e-3},
          mfr="Texas Instruments", mpn="TPS25947", tag="[recall]",
          spec="hot-swap eFuse for 36 V, current limit set to 10 A, reverse-current blocking or ideal-diode behaviour (the bank must not feed the ring), Ron <= 20 mohm; "
               "if the real part cannot block reverse current the ride-through bank must be behind a diode")
    R("100k", "VRING", "EN_IN", "enable divider top")
    R("22k", "EN_IN", "GND", "enable divider bottom (enable at about 6.7 V on the ring)")
    R("10k", "V3V3", "FLT_IN", "fault pull-up")
    if lite_bank:
        s.add("CMLCC", f"C{n['C']}", "20 x 22u 50V X7R", {"1": "VIN_P", "2": "GND"}, params={"C": 20 * 12.1e-6, "ESR": 5e-3 / 20, "ESL": 1.5e-9 / 20}, spec="simulation stand-in for the 20 bank capacitors")
        n["C"] += 1
    else:
        for k in range(20):
            s.add("CMLCC", f"C{n['C']}", "22u 50V X7R", {"1": "VIN_P", "2": "GND"}, params={"C": 12.1e-6, "ESR": 5e-3, "ESL": 1.5e-9},
                  spec="MLCC 22 uF 50 V X7R 1210, height <= 2.7 mm (the 4 mm board slot rules out polymer cans); 12 uF at 30 V DC bias [assumed derating 55 percent]; 20 in parallel = 242 uF")
            n["C"] += 1
    s.section("2  12 V buck (6.5 A class), rail shunt and amplifier, 6 V buck")
    s.add("BUCK_IC", "U2", "12V buck", {"VIN": "VIN_P", "EN": "EN12", "BST": "BST12", "SW": "SW12", "FB": "FB12", "GND": "GND"},
          params={"VREF": 0.8, "DIV": 15.0, "ILIM": 6.5, "TSS": 1e-3}, mfr="Analog Devices", mpn="LT8640S", tag="[recall]",
          spec="synchronous buck, 42 V input or more, 6 A or more, 12 V adjustable, enable pin, 400 to 500 kHz")
    R("100k", "VIN_P", "EN12", "enable divider top: turn-on at 21 V")
    R("6k04", "EN12", "GND", "enable divider bottom")
    R("133k", "V12", "EN12", "enable hysteresis, turn-off at about 13 V (see ESC board note)")
    C("100n 25V", "BST12", "SW12")
    s.add("L", "L1", "10u", {"1": "SW12", "2": "V12_B"}, spec="inductor 10 uH, saturation >= 9 A, DCR <= 12 mohm, height <= 5 mm")
    s.add("CMLCC", f"C{n['C']}", "47u 25V", {"1": "V12_B", "2": "GND"}, params={"C": 28e-6, "ESR": 3e-3, "ESL": 1.5e-9}, spec="MLCC 47 uF 25 V 1210, 28 uF at 12 V bias [assumed]"); n["C"] += 1
    s.add("R_PWR", "RS1", "5m 1W", {"1": "V12_B", "2": "V12"}, spec="rail current shunt 5 mohm 1 W 1 %, 2512")
    s.add("CURRENT_SENSE_AMP", "U3", "CSA x20", {"INP": "V12_B", "INN": "V12", "OUT": "ADC_I12", "VCC": "V3V3", "GND": "GND"}, params={"GAIN": 20.0, "BW": 300e3},
          mfr="Texas Instruments", mpn="INA240A1", tag="[recall]", spec="bidirectional current-sense amplifier gain 20 V/V, common-mode range >= 18 V, 3.3 V supply, reference at Vcc/2")
    R("100k", "V12", "FB12", "feedback top 1 %")
    R("7k15", "FB12", "GND", "feedback bottom 1 % (gain 14.99 = DIV)")
    s.add("CMLCC", f"C{n['C']}", "47u 25V", {"1": "V12", "2": "GND"}, params={"C": 28e-6, "ESR": 3e-3, "ESL": 1.5e-9}, spec="MLCC 47 uF 25 V 1210"); n["C"] += 1
    s.add("BUCK_IC", "U4", "6V buck", {"VIN": "V12", "EN": "V12", "BST": "BST6", "SW": "SW6", "FB": "FB6", "GND": "GND"},
          params={"VREF": 0.8, "DIV": 7.5, "ILIM": 2.5, "TSS": 1e-3, "KD": 1e-6}, mfr="Texas Instruments", mpn="TPS54560B", tag="[recall]",
          spec="buck 15 V input or more, 2.5 A or more, 6 V adjustable (a smaller part than this is allowed), height <= 2 mm")
    C("100n 25V", "BST6", "SW6")
    s.add("L", "L2", "6u8", {"1": "SW6", "2": "V6"}, spec="inductor 6.8 uH, saturation >= 3.5 A, height <= 4 mm")
    R("64k9", "V6", "FB6", "feedback top 1 % (gain 1 + 64.9k/10k = 7.49, DIV 7.5)")
    R("10k", "FB6", "GND", "feedback bottom 1 %")
    s.add("CMLCC", f"C{n['C']}", "22u 10V", {"1": "V6", "2": "GND"}, params={"C": 14e-6, "ESR": 4e-3, "ESL": 1.5e-9}, spec="MLCC 22 uF 10 V"); n["C"] += 1
    s.add("CMLCC", f"C{n['C']}", "22u 10V", {"1": "V6", "2": "GND"}, params={"C": 14e-6, "ESR": 4e-3, "ESL": 1.5e-9}, spec="MLCC 22 uF 10 V"); n["C"] += 1
    s.add("LDO", "U5", "LDO 3V3", {"VIN": "V6", "GND": "GND", "VOUT": "V3V3"}, params={"VSET": 3.3, "DROP": 0.3, "ILIM": 0.5},
          spec="LDO 3.3 V, 300 mA or more, input 6 V, dropout < 0.3 V")
    C("1u 10V", "V6", "GND")
    C("10u 10V", "V3V3", "GND")
    s.section("3  Per-arm eFuses, servo buses, rotor MCU, RS-485, lock sense, dividers")
    for a, arm in (("A", 0), ("B", 2)):
        s.add("EFUSE", f"U{6 + (a == 'B')}", f"eFuse 12V {a}", {"VIN": "V12", "VOUT": f"S12{a}", "EN": f"EN_12{a}", "GND": "GND", "FLT": f"FLT_12{a}"},
              params={"ILIM": 5.0, "RON": 25e-3}, mfr="Texas Instruments", mpn="TPS25947", tag="[recall]",
              spec="eFuse 12 V, adjustable limit set to 5.0 A (STS3250 stall 4.2 A + STS3215 idle), latching, enable, fault output")
    for a in "AB":
        s.add("EFUSE", f"U{8 + (a == 'B')}", f"eFuse 6V {a}", {"VIN": "V6", "VOUT": f"S6{a}", "EN": f"EN_6{a}", "GND": "GND", "FLT": f"FLT_6{a}"},
              params={"ILIM": 1.5, "RON": 40e-3}, mfr="Texas Instruments", mpn="TPS25947", tag="[recall]",
              spec="eFuse 6 V, adjustable limit set to 1.5 A (SCS0009 stall 0.9 A), latching, enable, fault output")
    for a in ("12A", "12B", "6A", "6B"):
        R("100k", f"EN_{a}", "GND", "enable pull-down: servos off by default")
        R("10k", "V3V3", f"FLT_{a}", "fault pull-up")
    for a in "AB":
        s.add("UART_HD", f"U{10 + (a == 'B')}", f"servo bus {a}", {"BUS": f"BUS_{a}", "VCC": "V3V3", "GND": "GND", "TXD": f"BUS{a}_TX", "RXD": f"BUS{a}_RX", "TXEN": f"BUS{a}_DIR"},
              mfr="Texas Instruments", mpn="SN74LVC2G125", tag="[recall]", spec="half-duplex TTL servo bus interface: tri-state buffer on TX, 1 kohm series, receiver; 1 Mbit/s")
    mcu = {nm: nm for nm in ("RS485_RO", "RS485_DI", "RS485_DE", "BUSA_TX", "BUSA_RX", "BUSA_DIR", "BUSB_TX", "BUSB_RX", "BUSB_DIR", "EN_12A", "EN_12B", "EN_6A", "EN_6B",
                              "FLT_12A", "FLT_12B", "FLT_6A", "FLT_6B", "ADC_I12", "LOCK1", "LOCK2", "LOCK3", "LOCK4", "LOCK5", "LOCK6", "SWDIO", "SWCLK", "NRST")}
    mcu.update({"ADC_VIN": "VIN_S", "ADC_V12": "V12_S", "ADC_NTC": "NTC_S", "V3V3": "V3V3", "GND": "GND"})
    s.add("MCU_ROTOR", "U12", "rotor MCU", mcu, mfr="STMicroelectronics", mpn="STM32G031K8", tag="[recall]",
          spec="Cortex-M0+ or M4, 3 UARTs, 12-bit ADC with 4 or more channels, 20 or more GPIO, 3.3 V, QFN-32 or smaller")
    for k in range(3):
        C("100n", "V3V3", "GND")
    C("4u7 10V", "V3V3", "GND")
    R("10k", "V3V3", "NRST", "reset pull-up")
    s.add("CONN5", "J4", "SWD", {"1": "V3V3", "2": "SWDIO", "3": "SWCLK", "4": "NRST", "5": "GND"}, spec="SWD pads, 5 pin")
    s.add("RS485", "U13", "RS-485", {"RO": "RS485_RO", "RE_N": "RS485_DE", "DE": "RS485_DE", "DI": "RS485_DI", "A": "RS_A", "B": "RS_B", "VCC": "V3V3", "GND": "GND"},
          mfr="Texas Instruments", mpn="SN65HVD72", tag="[recall]", spec="3.3 V half-duplex RS-485 transceiver, 1 Mbit/s or more, +-12 V common mode, ESD +-8 kV or more")
    R("120R", "RS_A", "RS_B", "line termination (the rotor board is one end of the line)")
    R("1k", "V3V3", "RS_A", "fail-safe bias A high (fit on one end only)")
    R("1k", "RS_B", "GND", "fail-safe bias B low")
    s.add("D_TVS15", "D2", "TVS 15V", {"K": "RS_A", "A": "GND"}, spec="TVS 15 V stand-off, 400 W class")
    s.add("D_TVS15", "D3", "TVS 15V", {"K": "RS_B", "A": "GND"}, spec="TVS 15 V stand-off, 400 W class")
    for k in range(1, 7):
        R("10k", "V3V3", f"LOCK{k}_IN", f"lock input {k}: pull-up (contact closes to ground)")
        R("1k", f"LOCK{k}_IN", f"LOCK{k}", "lock input series resistor (ESD, current limit)")
        C("100n", f"LOCK{k}", "GND", "debounce about 1 ms with the 10 k pull-up")
    s.add("CONN7", "J5", "LOCKS", {"1": "LOCK1_IN", "2": "LOCK2_IN", "3": "LOCK3_IN", "4": "LOCK4_IN", "5": "LOCK5_IN", "6": "LOCK6_IN", "7": "GND"},
          spec="six lock-sense contacts (to ground when locked) and ground")
    R("100k", "VIN_P", "VIN_S", "input divider top 1 %")
    R("10k", "VIN_S", "GND", "input divider bottom 1 %")
    C("100n", "VIN_S", "GND")
    R("30k", "V12", "V12_S", "12 V divider top 1 %")
    R("10k", "V12_S", "GND", "12 V divider bottom 1 %")
    C("100n", "V12_S", "GND")
    R("10k", "V3V3", "NTC_S", "NTC pull-up 1 %")
    s.add("NTC", "RT1", "10k NTC", {"1": "NTC_S", "2": "GND"}, mfr="Murata", mpn="NCP18XH103F03RB", tag="[recall]", spec="NTC 10k 0603, B 3380")
    C("100n", "NTC_S", "GND")
    s.add("CONN4", "J2", "ARM A", {"1": "S12A", "2": "S6A", "3": "GND", "4": "BUS_A"}, spec="arm 0 (rotor A) or arm 1 (rotor B): 12 V, 6 V, ground, servo data")
    s.add("CONN4", "J3", "ARM B", {"1": "S12B", "2": "S6B", "3": "GND", "4": "BUS_B"}, spec="arm 2 harness (rotor A) or arm 3 (rotor B): 12 V, 6 V, ground, servo data")
    for k, nn in enumerate(("VRING", "VIN_P", "V12", "V6", "V3V3", "GND")):
        s.add("TESTPOINT", f"TP{k + 1}", nn, {"1": nn})
    return c, s.sections
