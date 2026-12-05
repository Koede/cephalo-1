"""Worked example circuit: Cephalo-0 rotor drive board (one 3-phase BLDC drive, 6S pack, 30 A class).

Single source of truth.  `build()` returns the Circuit.  From it, examples/run_example.py writes the KiCad schematic, the SPICE
netlist and the BOM, and runs the consistency check.  `testbench_lines()` gives the SPICE testbench (pack, MCU timer, motor).
Generic parts only: no manufacturer part number is claimed (see parts_candidates.md for candidates)."""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from lib.circuit import Circuit

# motor and mechanics, [assumed] from cephalo3-rotor-study.md / coax_bands_out.txt (3.82 kg, 1378 rpm, 1.42 N m per rotor)
MOTOR = dict(R=0.03, L=60e-6, KE=0.064, P=7, J=0.02, B=2e-3, TC=0.02, SHAPE=0)
W_HOVER = 1378 * 2 * 3.14159265 / 60           # rad/s [repo: coax_bands_out.txt, rotor A at 3.82 kg, kappa 0.7]
KQ = 1.42 / W_HOVER ** 2                       # N m per (rad/s)^2, propeller torque law Q = KQ*w^2 [calc]


def build() -> Circuit:
    c = Circuit("rotor_drive", "Cephalo-0 rotor drive: 6S pack, switch + precharge, 3-phase stage, current sense",
                rev="A", comment="One board per rotor (A and B). Generic parts; values are first estimates.")
    c.power("+12V")
    # ---- power input, fuse, pre-charge, high-side pack switch -------------------------------------------------
    c.section(12.7, 12.7, 250.0, 76.2, "1  Pack input, fuse, precharge, switch, bulk capacitors")
    c.add("CONN2", "J1", "BATT 6S", pins={"1": "VBAT_IN", "2": "GND"}, pos=(30.48, 55.88),
          spec="pack connector, 2 pole, >= 40 A continuous (XT60 class)")
    c.add("FUSE", "F1", "40A", pins={"1": "VBAT_IN", "2": "VBAT_F"}, pos=(55.88, 38.1), rot=90, params={"IR": 40.0, "I2T": 600.0},
          spec="fuse >= 32 V DC, 40 A, fast acting")
    c.add("R_PWR", "R1", "10R 2W", pins={"1": "VBAT_F", "2": "VBUS"}, pos=(81.28, 33.02), rot=90,
          spec="precharge resistor 10 ohm, pulse rated >= 20 J, 2 W")
    c.add("PMOS_POWER", "Q1", "PMOS 40V", pins={"G": "Q1G", "S": "VBAT_F", "D": "VBUS"}, pos=(106.68, 55.88),
          spec="P-MOSFET, Vds >= 40 V, Rds(on) <= 10 mohm at Vgs -10 V, 40 A")
    c.add("R", "R2", "100k", pins={"1": "VBAT_F", "2": "Q1G"}, pos=(121.92, 38.1))
    c.add("D_ZENER12", "D1", "12V", pins={"K": "VBAT_F", "A": "Q1G"}, pos=(137.16, 38.1), rot=90, spec="zener 12 V, gate clamp for Q1")
    c.add("R", "R3", "10k", pins={"1": "Q1G", "2": "Q2D"}, pos=(137.16, 63.5))
    c.add("NMOS_SS", "Q2", "NMOS SS", pins={"G": "EN_PWR", "D": "Q2D", "S": "GND"}, pos=(160.02, 71.12), spec="small N-MOSFET, 60 V")
    c.add("R", "R4", "100k", pins={"1": "EN_PWR", "2": "GND"}, pos=(175.26, 71.12))
    # ---- bulk capacitors -------------------------------------------------------------------------------------
    c.add("CP", "C1", "100uF 35V", pins={"+": "VBUS", "-": "GND"}, pos=(154.94, 38.1), params={"C": 100e-6, "ESR": 25e-3, "ESL": 8e-9},
          spec="aluminium polymer or electrolytic, 35 V, >= 100 uF, ESR <= 30 mohm, ripple current >= 4 A")
    c.add("CP", "C2", "100uF 35V", pins={"+": "VBUS", "-": "GND"}, pos=(170.18, 38.1), params={"C": 100e-6, "ESR": 25e-3, "ESL": 8e-9},
          spec="aluminium polymer or electrolytic, 35 V, >= 100 uF, ESR <= 30 mohm, ripple current >= 4 A")
    c.add("CP", "C3", "100uF 35V", pins={"+": "VBUS", "-": "GND"}, pos=(185.42, 38.1), params={"C": 100e-6, "ESR": 25e-3, "ESL": 8e-9},
          spec="aluminium polymer or electrolytic, 35 V, >= 100 uF, ESR <= 30 mohm, ripple current >= 4 A")
    # ---- power stage ------------------------------------------------------------------------------------------
    c.section(12.7, 96.52, 335.0, 102.0, "2  Three-phase stage: 6 MOSFETs, 3 half-bridge gate drivers with bootstrap")
    for k, ph in enumerate("ABC"):
        x0 = 45.72 + 91.44 * k
        c.add("HB_GATE_DRIVER", f"U{k+1}", "HB driver", pins={"HIN": f"HIN_{ph}", "LIN": f"LIN_{ph}", "VB": f"VB_{ph}", "HO": f"HO_{ph}",
              "VS": f"PH_{ph}", "LO": f"LO_{ph}", "VCC": "+12V", "GND": "GND"}, pos=(x0, 144.78), params={"TDEAD": 100e-9})
        c.add("R", f"R{5 + 2*k}", "4R7", pins={"1": f"HO_{ph}", "2": f"GH_{ph}"}, pos=(x0 + 30.48, 129.54), rot=90)
        c.add("R", f"R{6 + 2*k}", "4R7", pins={"1": f"LO_{ph}", "2": f"GL_{ph}"}, pos=(x0 + 30.48, 160.02), rot=90)
        c.add("NMOS_POWER", f"Q{3 + 2*k}", "NMOS 60V", pins={"G": f"GH_{ph}", "D": "VBUS", "S": f"PH_{ph}"}, pos=(x0 + 55.88, 124.46),
              spec="N-MOSFET, Vds >= 60 V, Rds(on) <= 3 mohm at Vgs 10 V, Qg <= 80 nC, 60 A")
        c.add("NMOS_POWER", f"Q{4 + 2*k}", "NMOS 60V", pins={"G": f"GL_{ph}", "D": f"PH_{ph}", "S": "SRC_LS"}, pos=(x0 + 55.88, 175.26),
              spec="N-MOSFET, Vds >= 60 V, Rds(on) <= 3 mohm at Vgs 10 V, Qg <= 80 nC, 60 A")
        c.add("D_FAST", f"D{2 + k}", "bootstrap", pins={"A": "+12V", "K": f"VB_{ph}"}, pos=(x0 - 22.86, 119.38), rot=0,
              spec="fast diode >= 40 V, 1 A, trr < 50 ns")
        c.add("C", f"C{7 + k}", "1u 25V", pins={"1": f"VB_{ph}", "2": f"PH_{ph}"}, pos=(x0 + 20.32, 111.76))
    c.add("C", "C4", "4u7 50V", pins={"1": "VBUS", "2": "GND"}, pos=(200.66, 38.1))
    c.add("C", "C5", "4u7 50V", pins={"1": "VBUS", "2": "GND"}, pos=(215.9, 38.1))
    c.add("C", "C6", "4u7 50V", pins={"1": "VBUS", "2": "GND"}, pos=(231.14, 38.1))
    # ---- sensing --------------------------------------------------------------------------------------------
    c.section(12.7, 205.0, 335.0, 78.0, "3  Current sense, bus and phase voltage dividers, 3.3 V supply, connectors")
    c.add("R_PWR", "RSH1", "1m 3W", pins={"1": "SRC_LS", "2": "GND"}, pos=(38.1, 330.2), rot=0,
          spec="current-sense shunt 1 mohm, 3 W, 1 % or better, 4-terminal")
    c.add("CURRENT_SENSE_AMP", "U4", "CSA x20", pins={"INP": "SRC_LS", "INN": "GND", "OUT": "ISENSE", "VCC": "+3V3", "GND": "GND"},
          pos=(78.74, 330.2), params={"GAIN": 20.0, "BW": 300e3})
    c.add("R", "R11", "100k", pins={"1": "VBUS", "2": "VSENSE"}, pos=(119.38, 320.04))
    c.add("R", "R12", "13k", pins={"1": "VSENSE", "2": "GND"}, pos=(119.38, 345.44))
    c.add("C", "C10", "100n", pins={"1": "VSENSE", "2": "GND"}, pos=(132.08, 345.44))
    for k, ph in enumerate("ABC"):
        c.add("R", f"R{13 + 2*k}", "75k", pins={"1": f"PH_{ph}", "2": f"BEMF_{ph}"}, pos=(157.48 + 15.24 * k, 320.04))
        c.add("R", f"R{14 + 2*k}", "10k", pins={"1": f"BEMF_{ph}", "2": "GND"}, pos=(157.48 + 15.24 * k, 345.44))
    c.add("LDO", "U5", "LDO 3V3", pins={"VIN": "+12V", "GND": "GND", "VOUT": "+3V3"}, pos=(223.52, 330.2))
    c.add("C", "C11", "1u 25V", pins={"1": "+12V", "2": "GND"}, pos=(203.2, 345.44))
    c.add("C", "C12", "10u 10V", pins={"1": "+3V3", "2": "GND"}, pos=(246.38, 345.44))
    c.add("CONN3", "J2", "MOTOR", pins={"1": "PH_A", "2": "PH_B", "3": "PH_C"}, pos=(330.2, 160.02), spec="3-phase motor connector, >= 30 A per pin")
    c.add("CONN12", "J3", "CONTROL", pins={"1": "HIN_A", "2": "LIN_A", "3": "HIN_B", "4": "LIN_B", "5": "HIN_C", "6": "LIN_C",
          "7": "EN_PWR", "8": "ISENSE", "9": "VSENSE", "10": "+3V3", "11": "GND", "12": "GND"}, pos=(284.48, 330.2))
    c.add("CONN4", "J5", "BEMF", pins={"1": "BEMF_A", "2": "BEMF_B", "3": "BEMF_C", "4": "GND"}, pos=(284.48, 365.76))
    c.add("CONN2", "J4", "+12V IN", pins={"1": "+12V", "2": "GND"}, pos=(330.2, 119.38), spec="12 V gate-drive and logic supply input, >= 1 A")
    for p in c.parts.values():            # pull section 3 up under section 2
        if p.pos[1] >= 300:
            p.pos = (p.pos[0], round(p.pos[1] - 115.0, 2))
    return c


TB_LIBS = ("battery.lib", "drivers.lib", "motors.lib")


def testbench_lines(duty_ext=True, pack=dict(NS=6, NP=1, CAPAH=3.0, SOC0=0.9, R0=0.012, R1=0.008, C1=1500.0, IMAXC=15.0), motor=MOTOR,
                    fsw=20e3, tdmcu=0.0, vdd=3.3, include_motor=True):
    L = ["* ---- testbench: pack, 12 V supply, MCU timer, motor, load ----",
         f"XPACK VBAT_IN 0 soc LIPACK " + " ".join(f"{k}={v}" for k, v in pack.items()),
         f"V12 {Circuit.spice_node('+12V')} 0 DC 12",
         f"Vdd vdd 0 DC {vdd}"]
    # the MCU timer drives the control header nets
    L += [f"XTIM da db dc ea eb ec HIN_A LIN_A HIN_B LIN_B HIN_C LIN_C vdd 0 MCU_TIM3 FSW={fsw} TDMCU={tdmcu}",
          "Vda da 0 DC 0 external", "Vdb db 0 DC 0 external", "Vdc dc 0 DC 0 external",
          "Vea ea 0 DC 0 external", "Veb eb 0 DC 0 external", "Vec ec 0 DC 0 external",
          "Ven EN_PWR 0 DC 0 external"]
    if include_motor:
        mp = " ".join(f"{k}={v}" for k, v in motor.items())
        L += ["Vpa PH_A pa 0", "Vpb PH_B pb 0", "Vpc PH_C pc 0",    # current probes in the motor leads
              f"XM pa pb pc w th BLDC {mp}", "Iload w 0 DC 0 external"]
    return L
