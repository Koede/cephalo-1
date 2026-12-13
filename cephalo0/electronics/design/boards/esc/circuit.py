"""ESC board of Cephalo-0 (one per rotor, two in total, on the deck).  FOC drive of one 14 pole-pair BLDC, 50 A peak phase current, 8S bus.

Power stage: 6 positions x 2 paralleled 80 V MOSFETs (12 in total), 3 half-bridge gate drivers with bootstrap, 3 low-side shunts (2 x 2 mohm in parallel)
with bidirectional current-sense amplifiers, bus bank 4 x 100 uF polymer + 8 x 22 uF X7R, bus TVS, local 12 V buck (gate drive) and 3.3 V buck (logic),
motor-control MCU, RS-485 command link, SPI/ABI encoder connector, SWD.
Nets: VBUS/GND (pack bus), PH_A/B/C, SN_A/B/C (low-side source, above the shunt), V12, V3V3, ISNS_A/B/C (amplifier outputs), IA/IB/IC (filtered, at the ADC).
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
sys.path.insert(0, os.path.dirname(HERE))
from lib.circuit import Circuit
from _builder import Sheet

OUTLINE_MM = (40.0, 34.0)      # reserved volume footprint, 12 mm high [repo body_spec.json, see fitcheck]


def build(avg=False, lite=False):
    """avg: averaged inverter instead of the 12 FETs (simulation variant).  lite (implies avg): bus bank, TVS and inverter only, for multi-second sims; the logic load is a
    constant-power source in the testbench."""
    avg = avg or lite
    c = Circuit("esc", "Cephalo-0 ESC (FOC, 50 A phase peak, 12 x 80 V MOSFET)", rev="A",
                comment="One per rotor. Candidate parts [recall]; no datasheet read in this session.")
    c.power("VBUS", "V12", "V3V3", "PH_A", "PH_B", "PH_C")
    if avg:
        c.power("DUTY_A", "DUTY_B", "DUTY_C", "EN_PWR")
    s = Sheet(c)
    fet_spec = "N-MOSFET 80 V, Rds(on) <= 3 mohm at 10 V, Qg about 55 nC, 5x6 mm power package, avalanche rated"
    # ------------------------------------------------------------------ connectors and bus bank
    s.section("1  Bus input, bus bank, TVS, connectors")
    s.add("CONN2", "J1", "BUS IN", {"1": "VBUS", "2": "GND"}, spec="power pads, 10 AWG silicone leads, 60 A")
    s.add("CONN3", "J2", "MOTOR", {"1": "PH_A", "2": "PH_B", "3": "PH_C"}, spec="three power pads, 10 AWG silicone phase leads, 50 A peak each")
    s.add("D_TVS36", "D1", "SMCJ36A", {"K": "VBUS", "A": "GND"}, mfr="Littelfuse / Vishay", mpn="SMCJ36A", tag="[recall]",
          spec="TVS 36 V stand-off, 1.5 kW SMC class; clamps the regeneration spike when the pack switch opens")
    for k in range(4):
        s.add("CP", f"C{1 + k}", "100u 50V", {"+": "VBUS", "-": "GND"}, params={"C": 100e-6, "ESR": 25e-3, "ESL": 8e-9},
              spec="polymer or hybrid aluminium capacitor, 50 V, 100 uF, ESR <= 30 mohm, ripple current >= 3 A rms, height <= 10 mm")
    for k in range(8):
        s.add("CMLCC", f"C{5 + k}", "22u 50V X7R", {"1": "VBUS", "2": "GND"}, params={"C": 12.1e-6, "ESR": 5e-3, "ESL": 1.5e-9},
              spec="MLCC 22 uF 50 V X7R 1210; 12 uF at 30 V DC bias (derating 55 percent, [assumed])")
    # ------------------------------------------------------------------ power stage, one block per phase
    if avg:
        s.section("2  Averaged inverter (simulation variant only; replaces the 12 MOSFETs, drivers and shunts)")
        s.add("INV3_AVG", "U1", "avg inverter", {"VBUS": "VBUS", "GND": "GND", "A": "PH_A", "B": "PH_B", "C": "PH_C", "DA": "DUTY_A", "DB": "DUTY_B", "DC": "DUTY_C", "EN": "EN_PWR"},
              params={"RON": 3.0e-3, "FSW": 20e3, "ESW": 25e-6, "VREF": 30.0, "IREF": 30.0})
        rn = 1
        if lite:
            return c, s.sections
    else:
        s.section("2  Power stage: 12 MOSFETs, 3 half-bridge drivers, bootstrap")
        qn = 1
        rn = 1
        for ph in "ABC":
            s.add("HB_GATE_DRIVER", f"U{'ABC'.index(ph) + 1}", "gate driver", {"HIN": f"PWM_{ph}H", "LIN": f"PWM_{ph}L", "VB": f"VB_{ph}", "HO": f"HO_{ph}",
                  "VS": f"PH_{ph}", "LO": f"LO_{ph}", "VCC": "V12", "GND": "GND"}, params={"TDEAD": 100e-9}, mfr="Texas Instruments", mpn="UCC27211", tag="[recall]",
                  spec="half-bridge gate driver, 4 A class, VDD 8 to 17 V, HB-HS voltage >= 100 V, TTL inputs, UVLO on both supplies")
            s.add("D_FAST", f"D{2 + 'ABC'.index(ph)}", "bootstrap", {"A": "V12", "K": f"VB_{ph}"}, spec="fast diode >= 50 V, 1 A, trr < 50 ns, SOD-123 or SMA")
            s.add("C", f"C{13 + 'ABC'.index(ph)}", "2u2 25V", {"1": f"VB_{ph}", "2": f"PH_{ph}"}, spec="bootstrap capacitor 2.2 uF 25 V X7R")
            s.add("C", f"C{16 + 'ABC'.index(ph)}", "1u 25V", {"1": "V12", "2": "GND"}, spec="driver supply bypass 1 uF 25 V X7R")
            s.add("R", f"R{rn}", "10k", {"1": f"PWM_{ph}H", "2": "GND"}, spec="pull-down keeps the driver off while the MCU is in reset"); rn += 1
            s.add("R", f"R{rn}", "10k", {"1": f"PWM_{ph}L", "2": "GND"}, spec="pull-down keeps the driver off while the MCU is in reset"); rn += 1
            s.add("R", f"R{rn}", "100k", {"1": f"HO_{ph}", "2": f"PH_{ph}"}, spec="gate-source pull-down, high side"); rn += 1
            s.add("R", f"R{rn}", "100k", {"1": f"LO_{ph}", "2": f"SN_{ph}"}, spec="gate-source pull-down, low side"); rn += 1
            for j in (1, 2):
                s.add("R", f"R{rn}", "4R7", {"1": f"HO_{ph}", "2": f"GH{ph}{j}"}, spec="gate resistor 4.7 ohm"); rn += 1
                s.add("NMOS_PWR2", f"Q{qn}", "HS FET", {"G": f"GH{ph}{j}", "D": "VBUS", "S": f"PH_{ph}"}, mfr="Infineon", mpn="BSC030N08NS5", tag="[recall]", spec=fet_spec); qn += 1
            for j in (1, 2):
                s.add("R", f"R{rn}", "4R7", {"1": f"LO_{ph}", "2": f"GL{ph}{j}"}, spec="gate resistor 4.7 ohm"); rn += 1
                s.add("NMOS_PWR2", f"Q{qn}", "LS FET", {"G": f"GL{ph}{j}", "D": f"PH_{ph}", "S": f"SN_{ph}"}, mfr="Infineon", mpn="BSC030N08NS5", tag="[recall]", spec=fet_spec); qn += 1
    if not avg:
        # ------------------------------------------------------------------ current sensing
        s.section("3  Current sense: 3 low-side shunts (2 mohm x 2), amplifiers, ADC filters, bus and rail dividers")
        for k, ph in enumerate("ABC"):
            s.add("R_PWR", f"RS{2 * k + 1}", "2m 2W", {"1": f"SN_{ph}", "2": "GND"}, spec="current shunt 2 mohm 2 W 1 %, 2512, low TCR, Kelvin pads")
            s.add("R_PWR", f"RS{2 * k + 2}", "2m 2W", {"1": f"SN_{ph}", "2": "GND"}, spec="current shunt 2 mohm 2 W 1 %, 2512, low TCR, Kelvin pads (parallel with the other, 1 mohm)")
            s.add("CURRENT_SENSE_AMP", f"U{4 + k}", "CSA x20", {"INP": "GND", "INN": f"SN_{ph}", "OUT": f"ISNS_{ph}", "VCC": "V3V3", "GND": "GND"},
                  params={"GAIN": 20.0, "BW": 300e3}, mfr="Texas Instruments", mpn="INA240A1", tag="[recall]",
                  spec="bidirectional current-sense amplifier, gain 20 V/V, bandwidth >= 300 kHz, 3.3 V supply, reference at Vcc/2, common-mode range includes ground")
            s.add("R", f"R{rn}", "47R", {"1": f"ISNS_{ph}", "2": f"I{ph}"}, spec="ADC anti-alias resistor"); rn += 1
            s.add("C", f"C{19 + k}", "1n", {"1": f"I{ph}", "2": "GND"})
    s.add("R", f"R{rn}", "100k", {"1": "VBUS", "2": "VBUS_S"}, spec="bus divider top, 1 %"); rn += 1
    s.add("R", f"R{rn}", "10k", {"1": "VBUS_S", "2": "GND"}, spec="bus divider bottom, 1 %"); rn += 1
    s.add("C", "C22", "100n", {"1": "VBUS_S", "2": "GND"})
    s.add("R", f"R{rn}", "30k", {"1": "V12", "2": "V12_S"}, spec="12 V divider top, 1 %"); rn += 1
    s.add("R", f"R{rn}", "10k", {"1": "V12_S", "2": "GND"}, spec="12 V divider bottom, 1 %"); rn += 1
    s.add("C", "C23", "100n", {"1": "V12_S", "2": "GND"})
    s.add("R", f"R{rn}", "10k", {"1": "V3V3", "2": "NTC_S"}, spec="NTC pull-up 1 %"); rn += 1
    s.add("NTC", "RT1", "10k NTC", {"1": "NTC_S", "2": "GND"}, mfr="Murata", mpn="NCP18XH103F03RB", tag="[recall]", spec="NTC 10k 0603, B 3380, on the FET field")
    s.add("C", "C24", "100n", {"1": "NTC_S", "2": "GND"})
    # ------------------------------------------------------------------ supplies
    s.section("4  Supplies: 12 V buck for gate drive and logic, 3.3 V buck for the MCU")
    s.add("BUCK_IC", "U7", "12V buck", {"VIN": "VBUS", "EN": "EN12", "BST": "BST12", "SW": "SW12", "FB": "FB12", "GND": "GND"},
          params={"VREF": 0.8, "DIV": 15.0, "ILIM": 0.9, "TSS": 1e-3}, mfr="Texas Instruments", mpn="LMR36006", tag="[recall]",
          spec="synchronous buck, input 60 V class (>= 42 V), 0.6 A or more, adjustable, 400 kHz class, enable pin with divider")
    s.add("R", f"R{rn}", "100k", {"1": "VBUS", "2": "EN12"}, spec="enable divider top: turn-on at 21 V on VBUS"); rn += 1
    s.add("R", f"R{rn}", "6k04", {"1": "EN12", "2": "GND"}, spec="enable divider bottom"); rn += 1
    s.add("R", f"R{rn}", "133k", {"1": "V12", "2": "EN12"}, spec="enable hysteresis: feeds V12 back to EN, turn-off at about 13 V on VBUS. Needed so the buck does not chatter while the precharge resistor feeds the bus (found in sim S1)"); rn += 1
    s.add("C", "C25", "100n 25V", {"1": "BST12", "2": "SW12"})
    s.add("L", "L1", "33u", {"1": "SW12", "2": "V12"}, spec="inductor 33 uH, saturation >= 1.2 A, DCR <= 300 mohm")
    s.add("R", f"R{rn}", "100k", {"1": "V12", "2": "FB12"}, spec="feedback top 1 %"); rn += 1
    s.add("R", f"R{rn}", "7k15", {"1": "FB12", "2": "GND"}, spec="feedback bottom 1 % (gain 1 + 100k/7.15k = 14.99 = DIV)"); rn += 1
    s.add("C", "C26", "22u 25V", {"1": "V12", "2": "GND"}, spec="output capacitor 22 uF 25 V X7R, 12 uF at 12 V")
    s.add("C", "C27", "10u 25V", {"1": "V12", "2": "GND"}, spec="output capacitor 10 uF 25 V X7R")
    s.add("BUCK_IC", "U8", "3V3 buck", {"VIN": "V12", "EN": "V12", "BST": "BST33", "SW": "SW33", "FB": "FB33", "GND": "GND"},
          params={"VREF": 0.8, "DIV": 4.125, "ILIM": 0.6, "TSS": 1e-3, "KD": 1e-6}, mfr="Texas Instruments", mpn="LMR36006", tag="[recall]",
          spec="synchronous buck, input 36 V class, 0.5 A or more, adjustable, enable tied to input")
    s.add("C", "C28", "100n 25V", {"1": "BST33", "2": "SW33"})
    s.add("L", "L2", "10u", {"1": "SW33", "2": "V3V3"}, spec="inductor 10 uH, saturation >= 0.8 A")
    s.add("R", f"R{rn}", "31k6", {"1": "V3V3", "2": "FB33"}, spec="feedback top 1 % (gain 1 + 31.6k/10.0k = 4.16, close to DIV 4.125 within the 0.8 V tolerance)"); rn += 1
    s.add("R", f"R{rn}", "10k", {"1": "FB33", "2": "GND"}, spec="feedback bottom 1 %"); rn += 1
    s.add("C", "C29", "22u 10V", {"1": "V3V3", "2": "GND"}, spec="output capacitor 22 uF 10 V X5R/X7R")
    s.add("C", "C30", "10u 10V", {"1": "V3V3", "2": "GND"}, spec="output capacitor 10 uF 10 V")
    # ------------------------------------------------------------------ MCU and interfaces
    s.section("5  Motor-control MCU, encoder, command link (RS-485), SWD")
    mcu = {n: n for n in ("PWM_AH", "PWM_AL", "PWM_BH", "PWM_BL", "PWM_CH", "PWM_CL", "FAULT_N", "SWDIO", "SWCLK", "NRST", "BMS_ALERT",
                          "ENC_MISO", "ENC_A", "ENC_B", "ENC_I", "CMD_TX", "CMD_RX", "CMD_DE")}
    mcu.update({"ADC_IA": "IA", "ADC_IB": "IB", "ADC_IC": "IC", "ADC_VBUS": "VBUS_S", "ADC_NTC": "NTC_S", "ADC_V12": "V12_S",
                "ENC_CS": "ENC_CS_M", "ENC_SCK": "ENC_SCK_M", "ENC_MOSI": "ENC_MOSI_M", "V3V3": "V3V3", "GND": "GND"})
    nc = ()
    if avg:
        nc = tuple(k for k in mcu if k.startswith("PWM_") or k in ("ADC_IA", "ADC_IB", "ADC_IC"))
        for k in nc:
            mcu.pop(k)
    s.add("MCU_ESC", "U9", "motor MCU", mcu, nc=nc, mfr="STMicroelectronics", mpn="STM32G431CB", tag="[recall]",
          spec="Cortex-M4 at 150 MHz or more with FPU, advanced timer with 3 complementary PWM pairs and break input, 12-bit ADCs, SPI, UART, internal comparators (class of STM32G431/G474)")
    for k in range(4):
        s.add("C", f"C{31 + k}", "100n", {"1": "V3V3", "2": "GND"}, spec="MCU supply decoupling")
    s.add("C", "C35", "4u7 10V", {"1": "V3V3", "2": "GND"})
    s.add("R", f"R{rn}", "10k", {"1": "V3V3", "2": "NRST"}, spec="reset pull-up"); rn += 1
    s.add("CONN5", "J4", "SWD", {"1": "V3V3", "2": "SWDIO", "3": "SWCLK", "4": "NRST", "5": "GND"}, spec="SWD header, 1.27 mm Cortex debug class or 5-pin 2.54 mm")
    for sig in ("SCK", "MOSI", "CS"):
        s.add("R", f"R{rn}", "33R", {"1": f"ENC_{sig}_M", "2": f"ENC_{sig}"}, spec="series damping 33 ohm"); rn += 1
    s.add("CONN9", "J3", "ENCODER", {"1": "V3V3", "2": "GND", "3": "ENC_CS", "4": "ENC_SCK", "5": "ENC_MISO", "6": "ENC_MOSI", "7": "ENC_A", "8": "ENC_B", "9": "ENC_I"},
          spec="encoder cable: 3.3 V, ground, SPI (CS, SCK, MISO, MOSI), incremental A, B and index; 9 pins")
    s.add("RS485", "U10", "RS-485", {"RO": "CMD_RX", "RE_N": "CMD_DE", "DE": "CMD_DE", "DI": "CMD_TX", "A": "CMD_A", "B": "CMD_B", "VCC": "V3V3", "GND": "GND"},
          mfr="Texas Instruments", mpn="SN65HVD72", tag="[recall]", spec="3.3 V half-duplex RS-485 transceiver, 1 Mbit/s or more, +-12 V common mode, bus ESD +-8 kV or more")
    s.add("R", f"R{rn}", "120R", {"1": "CMD_A", "2": "CMD_B"}, spec="line termination, fit on the last node only", dnp=False); rn += 1
    s.add("R", f"R{rn}", "1k", {"1": "V3V3", "2": "CMD_A"}, spec="fail-safe bias, A high when the line is idle (fit on one node only)"); rn += 1
    s.add("R", f"R{rn}", "1k", {"1": "CMD_B", "2": "GND"}, spec="fail-safe bias, B low when the line is idle"); rn += 1
    s.add("D_TVS15", "D5", "TVS 15V", {"K": "CMD_A", "A": "GND"}, spec="TVS 15 V stand-off, 400 W class, SMF or SOD-123FL")
    s.add("D_TVS15", "D6", "TVS 15V", {"K": "CMD_B", "A": "GND"}, spec="TVS 15 V stand-off, 400 W class, SMF or SOD-123FL")
    s.add("CONN6", "J5", "COMMAND", {"1": "CMD_A", "2": "CMD_B", "3": "FAULT_N", "4": "BMS_ALERT", "5": "GND", "6": "GND"},
          spec="command link: RS-485 A, B, fault output (open drain, low = fault), BMS alert input, ground")
    s.add("R", f"R{rn}", "10k", {"1": "V3V3", "2": "BMS_ALERT"}, spec="alert pull-up"); rn += 1
    s.add("R", f"R{rn}", "10k", {"1": "V3V3", "2": "FAULT_N"}, spec="fault pull-up"); rn += 1
    for n in ("VBUS", "PH_A", "GND", "V12", "V3V3"):
        s.add("TESTPOINT", f"TP{['VBUS', 'PH_A', 'GND', 'V12', 'V3V3'].index(n) + 1}", n, {"1": n})
    return c, s.sections
