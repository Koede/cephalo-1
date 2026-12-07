"""Rotor board of Cephalo-0, design2 (one per rotor, A and B, same design; ring-shaped, OD 72 mm, ID 52 mm, 4 mm slot).

Changes against design/boards/rotor (each is a line in cephalo0-power2.md):
  * The MCU has its OWN 3.3 V buck (U5) straight from VIN_P (behind the hot-swap and the ride-through bank).  v1 made 3.3 V from the 12 V servo rail through the 6 V buck and an LDO:
    a stalled servo that pulled the 12 V rail down took the MCU with it.  Now the MCU lives until VIN_P falls to about 6.7 V.
  * MCU is the STM32G071KB block with real QFN32 pin numbers from pinmap_v2.json (v1 stub was the G031 class block).
  * Rotor enable ROT_EN (PC14): the MCU decides when the 12 V servo buck may run.  Default off (100 k pull-down, NOR gate and a pull-down transistor on the buck enable).
    No ring is added: the order to enable comes over the data ring pair (body2 decision), the enable itself is this MCU output.
  * Hardware load shedding: a comparator on VIN_P with 22 V rising / 20 V falling thresholds (VIN_OK) is ANDed with the MCU enables of the two 12 V eFuses.  v1 shed only in firmware
    (ADC polling).  The firmware thresholds 20 V / 22 V are kept and the MCU still reads VIN_S.
  * One-big-servo flag: comparator on the 12 V rail current amplifier output, flag I12_HI to PC15 (interrupt).  The rule cannot be enforced per servo in hardware (no pins left to
    sense each servo, see cephalo0-power2.md); the flag tells the MCU within microseconds that the rail carries more than one stalled big servo plus the idle others.
  * Servo buses: single wire.  TX goes through an open-drain buffer onto the bus with a 4.7 k pull-up, RX reads the bus (and hears its own bytes).  No direction pins: PC14 and PC15 are
    reused for ROT_EN and I12_HI.  The firmware HAL has no direction handling for the buses (UDE = 0xFF in hal_stm32.c), so this matches it; the feetech master has to drop the echo.
  * Hot-swap eFuse part class: 40 V or more (v1 named a part that is, by recall, a 23 V class part: wrong for a 29.6 to 33.6 V ring).
Unchanged: ring connector 8 pins, TVS, hot-swap 10 A limit, bank 20 x 22 uF, 12 V buck 6.5 A, 6 V buck, four eFuses 5 A / 5 A / 1.5 A / 1.5 A, RS-485 to the flight board, six lock inputs.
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
from mcunets import mcu_nets

OUTLINE_MM = (72.0, 72.0)      # ring OD, see fitcheck for the annulus

# ---- thresholds (all computed here, the build prints the values with the real E96 resistors)
VREF_CMP = 1.242              # internal reference of the nano-power comparator class [assumed: 1.2 V class, 1.242 V is a typical value of one such family, [recall]]
SHED_FALL, SHED_RISE = 20.0, 22.0          # V on VIN_P, firmware thresholds of the avionics/firmware documents
I12_FLAG = 5.8                # A on the 12 V rail: above one STS3250 stall (4.2 A) + five other servos idle (about 1.0 A) = 5.2 A, below the 6.5 A buck limit [calc, rotor_deck.py HOLD]
R_SHUNT12, G_CSA = 5e-3, 20.0


def shed_resistors(r1=100e3):
    """R2 and RH for a comparator with reference VREF_CMP, output 0 / 3.3 V, so that it rises at SHED_RISE and falls at SHED_FALL."""
    rp = VREF_CMP * r1 / (SHED_RISE - VREF_CMP)
    k = VREF_CMP * (1 / r1 + 1 / rp) - SHED_FALL / r1
    rh = 3.3 / k
    r2 = 1 / (1 / rp - 1 / rh)
    return r2, rh


def thresholds(r1, r2, rh, vref=VREF_CMP, vcc=3.3):
    """(rising, falling) input voltage of the comparator with the divider r1 (top), r2 (bottom), hysteresis rh from the output to the divider node."""
    rp = r2 * rh / (r2 + rh)
    rise = vref * (r1 + rp) / rp
    fall = (vref * (1 / r1 + 1 / r2 + 1 / rh) - vcc / rh) * r1
    return rise, fall


def build(lite_bank=False):
    """lite_bank: simulation variant, the 20 identical bank capacitors are one part with 20 x C, ESR / 20, ESL / 20, and the MCU, RS-485 and comparator supply current is one SIM_ILOAD."""
    c = Circuit("rotor", "Cephalo-0 rotor board v2: ring input, own MCU buck, 12 V and 6 V servo rails, servo buses, rotor MCU", rev="B",
                comment="Same circuit on rotor A and rotor B. design2. Candidate parts [recall]; no datasheet read in this session.")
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
    s.add("EFUSE_DV", "U1", "hot-swap 10A", {"VIN": "VRING", "VOUT": "VIN_P", "EN": "EN_IN", "GND": "GND", "FLT": "FLT_IN"}, params={"ILIM": 10.0, "RON": 15e-3, "DVDT": 3000.0},
          spec="hot-swap eFuse rated 40 V or more (ring 29.6 to 33.6 V plus TVS clamp), current limit set to 10 A, OUTPUT dV/dt CONTROL set to about 3 kV/s (v1 model had none: the 242 uF bank charged at the 10 A limit as soon as the ring passed the 6.7 V enable, 3.4 A per ring), reverse-current blocking or ideal-diode behaviour (the bank must not feed the ring), "
               "Ron <= 20 mohm; a part class such as TPS2663 [recall] is the kind of device meant. NOT the 23 V class part of v1. If the real part cannot block reverse current "
               "the ride-through bank must be behind a diode")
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
    s.section("2  Own MCU buck (3.3 V from VIN_P)")
    s.add("BUCK_IC", "U5", "MCU buck", {"VIN": "VIN_P", "EN": "EN33", "BST": "BST33", "SW": "SW33", "FB": "FB33", "GND": "GND"},
          params={"VREF": 0.8, "DIV": 4.125, "ILIM": 0.6, "TSS": 1e-3, "KD": 1e-6}, mfr="", mpn="", tag="",
          spec="small synchronous buck, input 36 V class or more (40 V), 0.5 A or more, 3.3 V adjustable, enable pin, hysteresis on the enable; class only, no part chosen")
    R("100k", "VIN_P", "EN33", "enable divider top: turn-on at about 6.7 V on VIN_P (MCU lives to a low input voltage)")
    R("22k", "EN33", "GND", "enable divider bottom")
    C("100n 25V", "BST33", "SW33")
    s.add("L", "L3", "22u", {"1": "SW33", "2": "V3V3"}, spec="inductor 22 uH, saturation >= 0.8 A, height <= 2 mm")
    R("31k6", "V3V3", "FB33", "feedback top 1 % (gain 4.16, DIV 4.125 within the reference tolerance)")
    R("10k", "FB33", "GND", "feedback bottom 1 %")
    C("22u 10V", "V3V3", "GND", "output capacitor 22 uF 10 V")
    C("10u 10V", "V3V3", "GND", "output capacitor 10 uF 10 V")
    s.section("3  12 V buck (6.5 A class), rail shunt and amplifier, one-big-servo flag, 6 V buck")
    s.add("BUCK_IC", "U2", "12V buck", {"VIN": "VIN_P", "EN": "EN12", "BST": "BST12", "SW": "SW12", "FB": "FB12", "GND": "GND"},
          params={"VREF": 0.8, "DIV": 15.0, "ILIM": 6.5, "TSS": 1e-3}, mfr="Analog Devices", mpn="LT8640S", tag="[recall]",
          spec="synchronous buck, 42 V input or more, 6 A or more, 12 V adjustable, enable pin, 400 to 500 kHz")
    R("100k", "VIN_P", "EN12", "enable divider top: turn-on at 21 V")
    R("6k04", "EN12", "GND", "enable divider bottom")
    R("133k", "V12", "EN12", "enable hysteresis, turn-off at about 13 V (see ESC board note)")
    s.add("NMOS_SS", "Q1", "enable pull-down", {"G": "ROT_OFF", "D": "EN12", "S": "GND"}, spec="small N-MOSFET 30 V, holds the 12 V buck enable low while ROT_EN is low or the MCU is not powered up to the point of driving it")
    s.add("GATE_NOR", "U15", "NOR as inverter", {"A": "ROT_EN", "B": "GND", "Y": "ROT_OFF", "VCC": "V3V3", "GND": "GND"}, spec="single 2-input NOR gate used as an inverter, 3.3 V (class of 74LVC1G02)")
    R("100k", "ROT_EN", "GND", "ROT_EN pull-down: the 12 V servo buck is off while the MCU is in reset")
    C("100n 25V", "BST12", "SW12")
    s.add("L", "L1", "10u", {"1": "SW12", "2": "V12_B"}, spec="inductor 10 uH, saturation >= 9 A, DCR <= 12 mohm, height <= 5 mm")
    s.add("CMLCC", f"C{n['C']}", "47u 25V", {"1": "V12_B", "2": "GND"}, params={"C": 28e-6, "ESR": 3e-3, "ESL": 1.5e-9}, spec="MLCC 47 uF 25 V 1210, 28 uF at 12 V bias [assumed]"); n["C"] += 1
    s.add("R_PWR", "RS1", "5m 1W", {"1": "V12_B", "2": "V12"}, spec="rail current shunt 5 mohm 1 W 1 %, 2512")
    s.add("CURRENT_SENSE_AMP", "U3", "CSA x20", {"INP": "V12_B", "INN": "V12", "OUT": "ADC_I12", "VCC": "V3V3", "GND": "GND"}, params={"GAIN": 20.0, "BW": 300e3},
          mfr="Texas Instruments", mpn="INA240A1", tag="[recall]", spec="bidirectional current-sense amplifier gain 20 V/V, common-mode range >= 18 V, 3.3 V supply, reference at Vcc/2")
    # flag comparator: ADC_I12 = Vcc/2 + 0.1 V/A x I; divider brings the flag level to the internal reference
    v_flag = 1.65 + G_CSA * R_SHUNT12 * I12_FLAG
    ratio = VREF_CMP / v_flag
    rt = 10e3
    rb = rt * ratio / (1 - ratio)
    R("10k", "ADC_I12", "I12_N", "flag divider top")
    R("12k7", "I12_N", "GND", f"flag divider bottom 12.7 k E96 (ideal {rb / 1e3:.2f} k): flag level {v_flag:.3f} V on ADC_I12 = {I12_FLAG} A [calc]")
    R("1M", "I12_HI", "I12_N", "flag hysteresis")
    C("1n", "I12_N", "GND", "noise filter on the flag input (7 kohm x 1 nF = 7 us)")
    s.add("COMPREF", "U16", "I12 flag", {"IN": "I12_N", "OUT": "I12_HI", "VCC": "V3V3", "GND": "GND"}, params={"VREF": VREF_CMP, "TPD": 2e-6},
          spec="nano-power comparator with internal reference about 1.2 V on the inverting input, push-pull output, 3.3 V (class only, no part chosen)")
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
    s.section("4  Hardware load shedding (VIN_OK) and per-arm eFuses")
    r1 = 100e3
    r2, rh = shed_resistors(r1)
    R("100k", "VIN_P", "VIN_N", "shed comparator divider top")
    R("6k19", "VIN_N", "GND", f"shed comparator divider bottom 6.19 k E96 (ideal {r2 / 1e3:.2f} k)")
    R("165k", "VIN_OK", "VIN_N", f"shed hysteresis 165 k E96 (ideal {rh / 1e3:.1f} k)")
    C("1n", "VIN_N", "GND", "noise filter, 6 kohm x 1 nF = 6 us")
    s.add("COMPREF", "U17", "shed comparator", {"IN": "VIN_N", "OUT": "VIN_OK", "VCC": "V3V3", "GND": "GND"}, params={"VREF": VREF_CMP, "TPD": 2e-6},
          spec="nano-power comparator with internal reference about 1.2 V, push-pull output, 3.3 V (class only): VIN_OK is high above 22 V (rising) and low below 20 V (falling) on VIN_P")
    for a in "AB":
        s.add("GATE_AND", f"U{18 + (a == 'B')}", f"shed AND {a}", {"A": f"EN_12{a}", "B": "VIN_OK", "Y": f"EN_12{a}_G", "VCC": "V3V3", "GND": "GND"},
              spec="single 2-input AND gate, 3.3 V (class of 74LVC1G08): the 12 V eFuse enable is the MCU enable AND VIN_OK")
    for a, arm in (("A", 0), ("B", 2)):
        s.add("EFUSE", f"U{6 + (a == 'B')}", f"eFuse 12V {a}", {"VIN": "V12", "VOUT": f"S12{a}", "EN": f"EN_12{a}_G", "GND": "GND", "FLT": f"FLT_12{a}"},
              params={"ILIM": 5.0, "RON": 25e-3},
              spec="eFuse 12 V, adjustable limit set to 5.0 A (STS3250 stall 4.2 A + STS3215 idle), latching, enable, fault output, 5 V to 20 V class (12 V rail)")
    for a in "AB":
        s.add("EFUSE", f"U{8 + (a == 'B')}", f"eFuse 6V {a}", {"VIN": "V6", "VOUT": f"S6{a}", "EN": f"EN_6{a}", "GND": "GND", "FLT": f"FLT_6{a}"},
              params={"ILIM": 1.5, "RON": 40e-3},
              spec="eFuse 6 V, adjustable limit set to 1.5 A (SCS0009 stall 0.9 A), latching, enable, fault output")
    for a in ("12A", "12B", "6A", "6B"):
        R("100k", f"EN_{a}", "GND", "enable pull-down: servos off by default")
        R("10k", "V3V3", f"FLT_{a}", "fault pull-up")
    for a in "AB":
        R("100k", f"EN_12{a}_G", "GND", "enable pull-down on the gated enable")
    s.section("5  Servo buses (single wire), rotor MCU, RS-485, lock sense, dividers")
    for a in "AB":
        s.add("GATE_OD", f"U{10 + (a == 'B')}", f"servo bus {a} TX", {"A": f"BUS{a}_TX", "Y": f"BUS_{a}", "VCC": "V3V3", "GND": "GND"},
              spec="single open-drain buffer, 3.3 V (class of 74LVC1G07): the bus wire is pulled low when TX is low")
        R("1k", "V3V3", f"BUS_{a}", f"servo bus {a} pull-up 1 k [sim: sims/s7b_servo_bus_od.py; 4.7 k (first design) gave a rise time of 1 us and a 2.21 V high level at 1 Mbit/s; the servo's own input pull-up is not in the repo]")
        R("1k", f"BUS_{a}", f"BUS{a}_RX", f"servo bus {a} RX series resistor 1 k (ESD, current limit); RX hears the bytes TX sends: the firmware drops the echo")
    nets, nc = mcu_nets("MCU_ROTOR2", "ROTOR", {"VDD": "V3V3", "VSS": "GND"})
    # MCU-side nets with their connector-side partners
    s.add("MCU_ROTOR2", "U12", "STM32G071KBU6", nets, nc=nc, mfr="STMicroelectronics", mpn="STM32G071KBU6", tag="[recall] (symbol and pin numbers from the KiCad library)",
          spec="Cortex-M0+ 64 MHz, 128 KB flash, 36 KB RAM, 4 USART, QFN32 5 x 5 [kicad-lib description]; all 30 pins are in use")
    for k in range(3):
        C("100n", "V3V3", "GND", "MCU supply decoupling")
    C("4u7 10V", "V3V3", "GND")
    R("10k", "V3V3", "NRST", "reset pull-up")
    s.add("CONN5", "J4", "SWD", {"1": "V3V3", "2": "SWDIO", "3": "SWCLK", "4": "NRST", "5": "GND"}, spec="SWD pads, 5 pin")
    s.add("RS485", "U13", "RS-485", {"RO": "RS485_RX", "RE_N": "RS485_DE", "DE": "RS485_DE", "DI": "RS485_TX", "A": "RS_A", "B": "RS_B", "VCC": "V3V3", "GND": "GND"},
          mfr="Texas Instruments", mpn="SN65HVD72", tag="[recall]", spec="3.3 V half-duplex RS-485 transceiver, 1 Mbit/s or more, +-12 V common mode, ESD +-8 kV or more; DE and RE_N tied: the MCU drives DE (PA0)")
    R("100k", "RS485_DE", "GND", "DE pull-down: the transceiver listens while the MCU is in reset")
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
    if lite_bank:
        s.add("SIM_ILOAD", "XL1", "MCU etc. 25 mA", {"V": "V3V3", "GND": "GND"}, params={"IDD": 25e-3},
              spec="SIMULATION ONLY: supply current of the MCU (15 mA, the v1 stub value) plus transceiver, comparators and gates (10 mA [assumed]). Not a part")
    return c, s.sections
