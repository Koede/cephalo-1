"""ESC board of Cephalo-0, design2 (one per rotor, two in total, on the deck top).  FOC drive of one 14 pole-pair BLDC, 50 A peak phase current, 8S bus.

Changes against design/boards/esc (each is a line in cephalo0-power2.md):
  * MCU is the STM32G431CB block with real LQFP48 pin numbers from pinmap_v2.json (was a 27-pin class block).
  * Command link is CAN FD (transceiver U10 on FDCAN1 PA12/PA11), not RS-485; connector J5 pins 1, 2 are CAN_H, CAN_L.
  * FAULT_N is an INPUT with a 10 k pull-DOWN (was a 10 k pull-up: a dead flight board read as RUN).  It goes to PA4 (GPIO) and to an AND gate.
  * Over-current window comparator (+-60 A, ratiometric to V3V3) on the three current-sense outputs; its open-drain output OC_N goes to PB10 and to the AND gate.
  * TIM1 break (PA6) is the net BRK_N = AND(FAULT_N, OC_N): a low from either forces all six gate signals low in hardware.
  * Winding NTC input NTC_W on PB14 (ADC1_IN5), 10 k pull-up to V3V3, 2-pin motor-harness connector J6.
  * BOOT0 (PB8) pulled low; analog supply V3V3A through a ferrite bead; encoder A, B, index with series R and RC filter.
design2 v3 (stage 7, 2026-12-06):
  * HOLD-UP for the logic supply (S9: the hard BMS trip at hover made the bus collapse in about 3 ms and reset both MCUs).  VBUS -> 4.7 ohm -> Schottky diode -> VHU; the 12 V logic buck U7 takes its input and its
    enable divider from VHU, not from VBUS.  VHU carries two 100 uF 50 V cans (body3: beside the ESC housing, wired to the pads of J7) and a 1 uF ceramic.  While the bus holds, VHU follows it (minus the drop);
    when the bus collapses the diode blocks and the cans carry the logic until VHU reaches the buck dropout (about 13.8 V).
  * Mechanical angle (park): the encoder SPI already reads the absolute 14-bit angle of the AS5047P class chip and the index input exists; no new pin.  The CAN frame grows by 4 bytes (see hw_interface_changes_avionics.json).
  * Box 58.5 x 49.9 x 14.6 mm (board 55.5 x 46.9 mm), see make_pcb.py.
  * CRYSTAL: the stage 6 board had no crystal (PF0 and PF1 open).  v3 adds Y1 8 MHz with two 10 pF load capacitors (C50, C51) on PF0 / PF1, as the firmware assumes (firmware/hw_interface_changes.json CLK1).
  * Park (body3): the box is 16.4 mm high, not 14.6, because the stage 6 height check ignored the bottom side (see make_pcb.py and cephalo0-power2.md, section v3).
Unchanged: bus bank 4 x 100 uF + 8 x 22 uF, bus TVS, 12 x 80 V MOSFET, 3 half-bridge drivers with bootstrap, 3 low-side shunts 2 x 2 mohm, INA240 class amplifiers,
12 V buck (gate drive and logic) and 3.3 V buck (see S3x sag test for the ride-through).
Nets: VBUS/GND, PH_A/B/C, SN_A/B/C (low-side source above the shunt), V12, V3V3, V3V3A, ISNS_A/B/C (amplifier outputs), IA/IB/IC (filtered, at the ADC), BRK_N, OC_N, FAULT_N.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
DESIGN2 = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, DESIGN2)
sys.path.insert(0, os.path.dirname(HERE))
from lib.circuit import Circuit
import lib.avparts  # noqa: F401  (registers the real-pin MCU blocks and the design2 class blocks)
from _builder import Sheet
from mcunets import mcu_nets

OUTLINE_MM = (55.5, 46.9)      # v3: board outline inside the body3 box 58.5 x 49.9 x 14.6 mm minus 1.5 mm walls (body3 changes_for_others.md item 5); body2 box 48.5 x 41 inside; v1 reserved 40 x 34

# over-current window: shunt 2 x 2 mohm in parallel = 1.0 mohm, amplifier gain 20 V/V -> 0.02 V/A around V3V3/2
I_TRIP = 60.0                 # A, [assumed] 20 percent above the 50 A peak phase current of the motor [repo body_spec.json]
V_PER_A = 20.0 * 1.0e-3
TH_HI = 0.5 + I_TRIP * V_PER_A / 3.3          # as a fraction of V3V3 (ratiometric, so the trip current does not move with the supply)
TH_LO = 0.5 - I_TRIP * V_PER_A / 3.3


def build(avg=False, lite=False):
    """avg: averaged inverter instead of the 12 FETs (simulation variant, no MCU: the logic load is SIM_ILOAD).  lite (implies avg): bus bank, TVS and inverter only."""
    avg = avg or lite
    c = Circuit("esc", "Cephalo-0 ESC v2 (FOC, 50 A phase peak, 12 x 80 V MOSFET, CAN FD)", rev="B",
                comment="One per rotor. design2. Candidate parts [recall]; no datasheet read in this session.")
    c.power("VBUS", "V12", "V3V3", "PH_A", "PH_B", "PH_C", "VHU")
    if not avg:
        c.power("V3V3A")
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
    rn = 1
    va = "V3V3" if avg else "V3V3A"          # simulation variant: no ferrite filter on the analog supply (a 0.1 ohm x 1 uF network made the ngspice step control fail in S1; it only filters ADC noise)
    # ------------------------------------------------------------------ power stage, one block per phase
    if avg:
        s.section("2  Averaged inverter (simulation variant only; replaces the 12 MOSFETs, drivers and shunts)")
        s.add("INV3_AVG", "U1", "avg inverter", {"VBUS": "VBUS", "GND": "GND", "A": "PH_A", "B": "PH_B", "C": "PH_C", "DA": "DUTY_A", "DB": "DUTY_B", "DC": "DUTY_C", "EN": "EN_PWR"},
              params={"RON": 3.0e-3, "FSW": 20e3, "ESW": 25e-6, "VREF": 30.0, "IREF": 30.0})
        if lite:
            return c, s.sections
    else:
        s.section("2  Power stage: 12 MOSFETs, 3 half-bridge drivers, bootstrap")
        qn = 1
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
        # ------------------------------------------------------------------ current sensing and over-current window
        s.section("3  Current sense (3 shunts 2 x 2 mohm), over-current window comparator, break logic")
        for k, ph in enumerate("ABC"):
            s.add("R_PWR", f"RS{2 * k + 1}", "2m 2W", {"1": f"SN_{ph}", "2": "GND"}, spec="current shunt 2 mohm 2 W 1 %, 2512, low TCR, Kelvin pads")
            s.add("R_PWR", f"RS{2 * k + 2}", "2m 2W", {"1": f"SN_{ph}", "2": "GND"}, spec="current shunt 2 mohm 2 W 1 %, 2512, low TCR, Kelvin pads (parallel with the other, 1 mohm)")
            s.add("CURRENT_SENSE_AMP", f"U{4 + k}", "CSA x20", {"INP": "GND", "INN": f"SN_{ph}", "OUT": f"ISNS_{ph}", "VCC": "V3V3", "GND": "GND"},
                  params={"GAIN": 20.0, "BW": 300e3}, mfr="Texas Instruments", mpn="INA240A1", tag="[recall]",
                  spec="bidirectional current-sense amplifier, gain 20 V/V, bandwidth >= 300 kHz, 3.3 V supply, reference at Vcc/2, common-mode range includes ground")
            s.add("R", f"R{rn}", "47R", {"1": f"ISNS_{ph}", "2": f"I{ph}"}, spec="ADC anti-alias resistor"); rn += 1
            s.add("C", f"C{19 + k}", "1n", {"1": f"I{ph}", "2": "GND"})
        # window comparator: three dual open-drain comparators, thresholds from dividers on V3V3 (ratiometric with the amplifier reference)
        for k, ph in enumerate("ABC"):
            s.add("COMP2", f"U{11 + k}", f"OC window {ph}", {"INP1": "TH_HI", "INN1": f"ISNS_{ph}", "OUT1": "OC_N", "INP2": f"ISNS_{ph}", "INN2": "TH_LO", "OUT2": "OC_N",
                                                          "VCC": "V3V3", "GND": "GND"}, mfr="", mpn="", tag="", params={"TPD": 100e-9},
                  spec="dual comparator, open-drain outputs, 3.3 V, rail-to-rail input, propagation delay <= 150 ns, one half trips above TH_HI, the other below TH_LO "
                       "(class of a fast dual comparator, no part chosen)")
        s.add("R", f"R{rn}", "1k5", {"1": "V3V3", "2": "TH_HI"}, spec="trip threshold high: TH_HI = 0.864 x V3V3 -> +60 A [calc]"); rn += 1
        s.add("R", f"R{rn}", "9k53", {"1": "TH_HI", "2": "GND"}, spec="trip threshold high divider bottom 1 %"); rn += 1
        s.add("R", f"R{rn}", "9k53", {"1": "V3V3", "2": "TH_LO"}, spec="trip threshold low: TH_LO = 0.136 x V3V3 -> -60 A [calc]"); rn += 1
        s.add("R", f"R{rn}", "1k5", {"1": "TH_LO", "2": "GND"}, spec="trip threshold low divider bottom 1 %"); rn += 1
        s.add("C", "C36", "100n", {"1": "TH_HI", "2": "GND"})
        s.add("C", "C37", "100n", {"1": "TH_LO", "2": "GND"})
        s.add("R", f"R{rn}", "10k", {"1": "V3V3", "2": "OC_N"}, spec="OC_N pull-up (wired AND of the six comparator halves); low = a phase current beyond +-60 A on a low-side sample"); rn += 1
        s.add("GATE_AND", "U14", "AND", {"A": "FAULT_N", "B": "OC_N", "Y": "BRK_N", "VCC": "V3V3", "GND": "GND"}, mfr="", mpn="", tag="",
              spec="single 2-input AND gate, 3.3 V, 5 ns class (class of 74LVC1G08); BRK_N is the TIM1 break input, active low")
        s.add("C", "C38", "100n", {"1": "V3V3", "2": "GND"}, spec="AND gate bypass")
        s.add("R", f"R{rn}", "10k", {"1": "FAULT_N", "2": "GND"}, spec="FAULT_N pull-DOWN 10 k: a dead or unpowered flight board reads as FAULT (hw_interface.json kill chain). The ESC never drives FAULT_N"); rn += 1
        s.add("R", f"R{rn}", "100k", {"1": "BRK_N", "2": "GND"}, spec="BRK_N pull-down: break active if the AND gate is unpowered"); rn += 1
    else:
        s.add("R", f"R{rn}", "10k", {"1": "FAULT_N", "2": "GND"}, spec="FAULT_N pull-DOWN 10 k (simulation variant: the flight board is a source on this net)"); rn += 1
    # ------------------------------------------------------------------ dividers and NTCs
    s.section("3b  Bus, 12 V, board NTC and winding NTC dividers")
    s.add("R", f"R{rn}", "100k", {"1": "VBUS", "2": "VBUS_S"}, spec="bus divider top, 1 %"); rn += 1
    s.add("R", f"R{rn}", "10k", {"1": "VBUS_S", "2": "GND"}, spec="bus divider bottom, 1 %"); rn += 1
    s.add("C", "C22", "100n", {"1": "VBUS_S", "2": "GND"})
    s.add("R", f"R{rn}", "30k", {"1": "V12", "2": "V12_S"}, spec="12 V divider top, 1 %"); rn += 1
    s.add("R", f"R{rn}", "10k", {"1": "V12_S", "2": "GND"}, spec="12 V divider bottom, 1 %"); rn += 1
    s.add("C", "C23", "100n", {"1": "V12_S", "2": "GND"})
    s.add("R", f"R{rn}", "10k", {"1": va, "2": "NTC_S"}, spec="board NTC pull-up 1 %"); rn += 1
    s.add("NTC", "RT1", "10k NTC", {"1": "NTC_S", "2": "GND"}, mfr="Murata", mpn="NCP18XH103F03RB", tag="[recall]", spec="NTC 10k 0603, B 3380, on the FET field")
    s.add("C", "C24", "100n", {"1": "NTC_S", "2": "GND"})
    s.add("R", f"R{rn}", "10k", {"1": va, "2": "NTC_W"}, spec="winding NTC pull-up 1 % (10 k NTC in the motor winding, wire in the motor harness) [assumed 10 k class]"); rn += 1
    s.add("C", "C39", "100n", {"1": "NTC_W", "2": "GND"}, spec="filter on the NTC_W input")
    s.add("R", f"R{rn}", "1k", {"1": "NTC_W", "2": "NTC_WJ"}, spec="series resistor 1 k in the harness lead (ESD, open-lead protection)"); rn += 1
    s.add("CONN2", "J6", "MOTOR NTC", {"1": "NTC_WJ", "2": "GND"}, spec="two small pads or JST-SH: winding NTC, ground")
    # ------------------------------------------------------------------ supplies
    s.section("4  Supplies: 12 V buck for gate drive and logic, 3.3 V buck for the MCU")
    s.add("R_PWR", f"R{rn}", "4R7 2W", {"1": "VBUS", "2": "VHU_R"}, spec="hold-up charge resistor 4.7 ohm, pulse-rated 2512 (2 W class): limits the charge of the 200 uF to 6.4 A at a 30 V step, 1 ms time constant, 90 mJ in the resistor per step [calc]; a 0603 is not pulse-rated for this [recall]"); rn += 1
    s.add("D_SCHOTTKY_HU", "D7", "hold-up diode", {"K": "VHU", "A": "VHU_R"}, spec="Schottky diode 60 V, 1 A, SMA or SOD-123F class, reverse leakage under 1 mA at 100 C: blocks the hold-up capacitors from the collapsing bus")
    for k in range(2):
        s.add("CP", f"C{47 + k}", "100u 50V", {"+": "VHU", "-": "GND"}, params={"C": 100e-6, "ESR": 0.3, "ESL": 10e-9}, footprint="Capacitor_THT:CP_Radial_D8.0mm_P3.50mm",
              spec="OFF-BOARD aluminium electrolytic 100 uF 50 V radial 8 x 12 mm, 105 C, in the ESC housing bay beside the board (body3 changes_for_others.md item 4), wired to the pads of J7; ESR about 0.3 ohm at 20 C [assumed]; 43.3 V bus peak (S4) is 87 % of the rating")
    s.add("CMLCC", "C49", "1u 50V X7R", {"1": "VHU", "2": "GND"}, params={"C": 0.7e-6, "ESR": 5e-3, "ESL": 1.5e-9}, spec="1 uF 50 V ceramic at the buck input")
    s.add("CONN2", "J7", "HOLD-UP CAP", {"1": "VHU", "2": "GND"}, spec="two solder pads for the two off-board hold-up cans (VHU, GND), 22 AWG leads 30 mm")
    s.add("BUCK_IC", "U7", "12V buck", {"VIN": "VHU", "EN": "EN12", "BST": "BST12", "SW": "SW12", "FB": "FB12", "GND": "GND"},
          params={"VREF": 0.8, "DIV": 15.0, "ILIM": 0.9, "TSS": 1e-3}, mfr="Texas Instruments", mpn="LMR36006", tag="[recall]",
          spec="synchronous buck, input 60 V class (>= 42 V), 0.6 A or more, adjustable, 400 kHz class, enable pin with divider")
    s.add("R", f"R{rn}", "100k", {"1": "VHU", "2": "EN12"}, spec="enable divider top, from VHU (v3): turn-on at 21 V on VHU, i.e. about 22 V on the bus (diode and resistor drop)"); rn += 1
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
    if not avg:
        s.add("FB", "FB1", "0R1", {"1": "V3V3", "2": "V3V3A"}, spec="ferrite bead 600 ohm at 100 MHz, 1 A: analog supply of the MCU and the NTC dividers")
        s.add("C", "C40", "1u 10V", {"1": "V3V3A", "2": "GND"}, spec="analog supply decoupling")
        s.add("C", "C41", "100n", {"1": "V3V3A", "2": "GND"}, spec="analog supply decoupling at VDDA")
    if avg:
        s.section("5  Simulation stand-in for the logic load")
        s.add("SIM_ILOAD", "XL1", "MCU etc. 45 mA", {"V": "V3V3", "GND": "GND"}, params={"IDD": 45e-3},
              spec="SIMULATION ONLY: the 45 mA that the MCU, CAN transceiver, comparators and amplifiers draw (the v1 stub value, kept). Not a part")
        return c, s.sections
    # ------------------------------------------------------------------ MCU and interfaces
    s.section("5  Motor-control MCU STM32G431CB, encoder, CAN FD link, SWD")
    nets, nc = mcu_nets("MCU_ESC2", "ESC", {"VDD": "V3V3", "VSS": "GND", "VDDA": "V3V3A", "VSSA": "GND", "VREF+": "V3V3A", "VBAT": "V3V3"},
                        extra={"PB8": "BOOT0", "PF0": "XIN", "PF1": "XOUT"})
    # connector-side nets of the encoder lines differ from the MCU-side nets (series resistors)
    s.add("MCU_ESC2", "U9", "STM32G431CBT6", nets, nc=nc, mfr="STMicroelectronics", mpn="STM32G431CBT6", tag="[recall] (symbol and pin numbers from the KiCad library)",
          spec="Cortex-M4F 170 MHz, 128 KB flash, advanced timer TIM1 with 3 complementary pairs and break input, 2 ADC, 1 FDCAN, LQFP48 7x7 [kicad-lib description]")
    for k in range(3):
        s.add("C", f"C{31 + k}", "100n", {"1": "V3V3", "2": "GND"}, spec="MCU supply decoupling, one at each VDD pin")
    s.add("C", "C34", "4u7 10V", {"1": "V3V3", "2": "GND"})
    s.add("C", "C35", "100n", {"1": "V3V3", "2": "GND"}, spec="MCU supply decoupling")
    s.add("R", f"R{rn}", "10k", {"1": "V3V3", "2": "NRST"}, spec="reset pull-up"); rn += 1
    s.add("C", "C42", "100n", {"1": "NRST", "2": "GND"}, spec="reset filter")
    s.add("XTAL", "Y1", "8 MHz", {"1": "XIN", "2": "XOUT"}, spec="v3: 8 MHz crystal on PF0 / PF1 (HSE), 3.2 x 2.5 mm, load capacitance 8 pF class [assumed]; the stage 6 board had NO crystal (PF0, PF1 open): the firmware assumes an 8 MHz HSE for the 170 MHz PLL and the FDCAN clock (firmware/hw_interface_changes.json CLK1); the internal 16 MHz RC is too inaccurate for 1 and 4 Mbit/s CAN FD [recall]")
    s.add("C", "C50", "10p", {"1": "XIN", "2": "GND"}, spec="crystal load capacitor: 2 x (8 pF load - about 3 pF stray) = 10 pF each [assumed values, check against the crystal chosen]")
    s.add("C", "C51", "10p", {"1": "XOUT", "2": "GND"}, spec="crystal load capacitor")
    s.add("R", f"R{rn}", "10k", {"1": "BOOT0", "2": "GND"}, spec="BOOT0 (PB8) pulled low: boots from flash (hw_interface.json boot_modes ESC: CAN FD and SWD flash)"); rn += 1
    s.add("CONN5", "J4", "SWD", {"1": "V3V3", "2": "SWDIO", "3": "SWCLK", "4": "NRST", "5": "GND"}, spec="SWD header, 1.27 mm Cortex debug class or 5-pin 2.54 mm")
    for sig in ("SCK", "MOSI", "CS"):
        s.add("R", f"R{rn}", "33R", {"1": f"ENC_{sig}", "2": f"ENC_{sig}_J"}, spec="series damping 33 ohm"); rn += 1
    s.add("R", f"R{rn}", "33R", {"1": "ENC_MISO_J", "2": "ENC_MISO"}, spec="series damping 33 ohm"); rn += 1
    for sig in ("A", "B", "I"):
        s.add("R", f"R{rn}", "330R", {"1": f"ENC_{sig}_J", "2": f"ENC_{sig}"}, spec=f"encoder {sig} input series resistor 330 ohm"); rn += 1
        s.add("C", f"C{43 + 'ABI'.index(sig)}", "100p", {"1": f"ENC_{sig}", "2": "GND"}, spec="RC filter 330 ohm x 100 pF = 33 ns, input of the timer encoder mode")
    s.add("CONN9", "J3", "ENCODER", {"1": "V3V3", "2": "GND", "3": "ENC_CS_J", "4": "ENC_SCK_J", "5": "ENC_MISO_J", "6": "ENC_MOSI_J", "7": "ENC_A_J", "8": "ENC_B_J", "9": "ENC_I_J"},
          spec="encoder cable: 3.3 V, ground, SPI (CS, SCK, MISO, MOSI), incremental A, B and index (14-bit magnetic angle chip, AS5047P class [web: parts_candidates.md]); 9 pins")
    s.add("CAN_XCVR", "U10", "CAN FD", {"TXD": "CMD_TX", "RXD": "CMD_RX", "STB": "GND", "VCC": "V3V3", "VIO": "V3V3", "GND": "GND", "CANH": "CAN_H", "CANL": "CAN_L"},
          mfr="Texas Instruments or NXP", mpn="TCAN1042 or TJA1051T/3", tag="[recall]",
          spec="CAN FD transceiver, 3.3 V logic, 5 Mbit/s data rate, +-12 V bus common mode, bus ESD +-8 kV or more; STB tied low (always on) as hw_interface.json says")
    s.add("C", "C46", "100n", {"1": "V3V3", "2": "GND"}, spec="CAN transceiver bypass")
    s.add("R", f"R{rn}", "120R", {"1": "CAN_H", "2": "CAN_L"}, spec="bus termination 120 ohm, ESC board is one end of its bus (hw_interface.json: 120 ohm at both ends [assumed])"); rn += 1
    s.add("D_TVS15", "D5", "TVS 15V", {"K": "CAN_H", "A": "GND"}, spec="TVS 15 V stand-off, 400 W class, SMF or SOD-123FL")
    s.add("D_TVS15", "D6", "TVS 15V", {"K": "CAN_L", "A": "GND"}, spec="TVS 15 V stand-off, 400 W class, SMF or SOD-123FL")
    s.add("CONN6", "J5", "COMMAND", {"1": "CAN_H", "2": "CAN_L", "3": "FAULT_N", "4": "BMS_ALERT", "5": "GND", "6": "GND"},
          spec="command link: CAN_H, CAN_L, FAULT_N (input to the ESC, push-pull from the flight board, high = run), BMS alert input, ground")
    s.add("R", f"R{rn}", "10k", {"1": "V3V3", "2": "BMS_ALERT"}, spec="alert pull-up"); rn += 1
    for n in ("VBUS", "PH_A", "GND", "V12", "V3V3"):
        s.add("TESTPOINT", f"TP{['VBUS', 'PH_A', 'GND', 'V12', 'V3V3'].index(n) + 1}", n, {"1": n})
    return c, s.sections
