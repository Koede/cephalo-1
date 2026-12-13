"""Sensor board of Cephalo-0: a round board, 22 mm diameter, at the top of the 24 mm mast bore (mast spec: see requirements.md, sensor placement).

STM32G031K8U6 (UFQFPN32), IMU 2 (SPI1), optical flow sensor (SPI2), time-of-flight range sensor (I2C1), RS-485 link down the mast to the flight board,
3.3 V LDO from the 5 V that comes up the mast, SWD pads.  Class parts only: see the BOM.  MCU pin numbers are real (KiCad symbol library).
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
AV = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, AV)
from lib.circuit import Circuit
from lib import avparts           # registers the avionics part types
from _builder import Sheet

OUTLINE = dict(shape="round", diameter_mm=22.0)


def build():
    pm = json.load(open(os.path.join(AV, "pinmap.json")))["mcus"]["SENSOR"]
    c = Circuit("sensor", "Cephalo-0 sensor board: IMU 2, optical flow, time of flight, RS-485 link", rev="A",
                comment="Class parts; the part numbers in the BOM are [recall], none verified. MCU pin numbers from the KiCad library.")
    c.power("SB_5V", "5V_F", "3V3", "3V3S")
    s = Sheet(c)
    cnt = {"R": 0, "C": 0}

    def R(val, a, b, spec=""):
        cnt["R"] += 1
        s.add("R", f"R{cnt['R']}", val, {"1": a, "2": b}, spec=spec, footprint="Resistor_SMD:R_0402_1005Metric")

    def C(val, a, b, spec=""):
        cnt["C"] += 1
        big = val.startswith(("10u", "4u7"))
        s.add("C", f"C{cnt['C']}", val, {"1": a, "2": b}, spec=spec,
              footprint="Capacitor_SMD:C_0603_1608Metric" if big else "Capacitor_SMD:C_0402_1005Metric")

    s.section("1  Link connector from the flight board, 5 V protection, 3.3 V LDO")
    s.add("CONN4", "J1", "TO FLIGHT", {"1": "LINK_A", "2": "LINK_B", "3": "SB_5V", "4": "GND"}, footprint="Connector_PinHeader_1.27mm:PinHeader_1x04_P1.27mm_Vertical", spec="four wire pads for 28 AWG wires down the mast bore: twisted pair A and B, 5 V, ground")
    s.add("FB", "FB1", "BLM18", {"1": "SB_5V", "2": "5V_F"}, params={"SPICE_VALUE": 0.1}, footprint="Inductor_SMD:L_0402_1005Metric", spec="ferrite bead 600 ohm at 100 MHz, 1 A")
    s.add("D_TVS5", "D1", "SMF5.0A", {"K": "5V_F", "A": "GND"}, mpn="SMF5.0A", tag="[recall; KiCad library has the symbol]", spec="TVS 5 V working, SOD-123F")
    C("10u 10V", "5V_F", "GND", "MLCC 10 uF 10 V")
    C("100n", "5V_F", "GND", "")
    s.add("LDO", "U1", "LDO 3V3", {"VIN": "5V_F", "GND": "GND", "VOUT": "3V3"}, params={"VSET": 3.3, "DROP": 0.3, "ILIM": 0.3},
          spec="LDO 3.3 V, 300 mA or more, 5 V input, dropout under 0.3 V, SOT-23-5 or SC-70")
    C("10u 6.3V", "3V3", "GND", "LDO output capacitor, MLCC 10 uF")
    R("4R7", "3V3", "3V3S", "RC filter of the sensor rail: 4.7 ohm with 10 uF = 3.4 kHz corner")
    C("10u 6.3V", "3V3S", "GND", "MLCC 10 uF")
    C("100n", "3V3S", "GND", "")
    s.add("TESTPOINT", "TP1", "3V3", {"1": "3V3"})
    s.add("TESTPOINT", "TP2", "GND", {"1": "GND"})

    s.section("2  Sensor MCU STM32G031K8U6 (UFQFPN32), reset, SWD")
    nets = {sg["signal"]: sg["net"] for sg in pm["signals"]}
    from lib.partdefs import PARTS
    pdef = PARTS["MCU_SENSOR"]
    ncl = []
    for key in pdef.pins:
        if key in nets:
            continue
        if key.startswith("VDD"):
            nets[key] = "3V3"
        elif key.startswith("VSS"):
            nets[key] = "GND"
        elif key.startswith("P"):
            ncl.append(key)
        else:
            raise RuntimeError(f"unhandled MCU pin {key}")
    s.add("MCU_SENSOR", "U2", "STM32G031K8U6", nets, nc=tuple(ncl), mfr="STMicroelectronics", mpn="STM32G031K8U6", tag="[recall] (symbol and pin numbers from the KiCad library)",
          spec="Cortex-M0+ 64 MHz, 64 KB flash, 8 KB RAM, UFQFPN32 5 x 5 mm [kicad-lib description]")
    C("100n", "3V3", "GND", "decoupling at VDD")
    C("4u7", "3V3", "GND", "")
    R("10k", "NRST", "3V3", "reset pull-up")
    C("100n", "NRST", "GND", "reset capacitor")
    s.add("CONN5", "J2", "SWD", {"1": "3V3", "2": "SWDIO", "3": "SWCLK", "4": "NRST", "5": "GND"}, footprint="Connector_PinHeader_1.27mm:PinHeader_1x05_P1.27mm_Vertical", spec="five test pads at 1.27 mm for a pogo-pin programmer, no connector fitted in flight")

    s.section("3  IMU 2 (SPI1), time of flight (I2C1), optical flow (SPI2)")
    s.add("IMU6", "U3", "IMU2", {"VDD": "3V3S", "VDDIO": "3V3S", "GND": "GND", "SCK": "IMU2_SCK", "SDI": "IMU2_MOSI", "SDO": "IMU2_MISO", "CS": "IMU2_CS", "INT1": "IMU2_INT"},
          nc=("INT2",), mfr="TDK InvenSense or ST", mpn="ICM-42688-P", tag="[recall] alternative LSM6DSO [recall]",
          spec="6-axis IMU, same class as IMU 1, SPI at 10 MHz, 3.3 V, LGA 2.5 x 3 mm")
    C("100n", "3V3S", "GND", "IMU decoupling")
    C("100n", "3V3S", "GND", "IMU VDDIO decoupling")
    R("10k", "IMU2_CS", "3V3", "chip-select pull-up while the MCU boots")
    s.add("TOF", "U4", "ToF", {"VDD": "3V3", "GND": "GND", "SCL": "TOF_SCL", "SDA": "TOF_SDA", "GPIO1": "TOF_INT", "XSHUT": "TOF_XSHUT"},
          mfr="STMicroelectronics", mpn="VL53L1X", tag="[recall]", spec="time-of-flight ranging, 4 m class, I2C 400 kHz, 2.8 V supply or 3.3 V with its own regulator inside [recall]")
    R("2k2", "TOF_SCL", "3V3", "I2C pull-up")
    R("2k2", "TOF_SDA", "3V3", "I2C pull-up")
    R("10k", "TOF_INT", "3V3", "open-drain interrupt pull-up")
    R("100k", "TOF_XSHUT", "GND", "sensor held in reset until the MCU drives XSHUT")
    C("100n", "3V3", "GND", "ToF decoupling")
    s.add("FLOW", "U5", "flow", {"VDD": "3V3S", "VDDIO": "3V3S", "GND": "GND", "SCK": "FLOW_SCK", "MOSI": "FLOW_MOSI", "MISO": "FLOW_MISO", "NCS": "FLOW_CS",
                                  "MOTION": "FLOW_MOTION", "NRESET": "FLOW_RST"},
          mfr="PixArt", mpn="PMW3901MB-TXQT", tag="[recall]", spec="optical flow sensor, SPI, 3.3 V, motion interrupt, with lens, looks down")
    R("10k", "FLOW_CS", "3V3", "chip-select pull-up")
    C("100n", "3V3S", "GND", "flow decoupling")
    C("1u", "3V3S", "GND", "flow decoupling")

    s.section("4  RS-485 link to the flight board")
    s.add("RS485", "U6", "RS-485", {"RO": "LINK_RX", "RE_N": "LINK_DE", "DE": "LINK_DE", "DI": "LINK_TX", "A": "LINK_A", "B": "LINK_B", "VCC": "3V3", "GND": "GND"},
          mfr="Maxim or TI", mpn="MAX3485", tag="[recall] alternative THVD1500 [recall]", spec="3.3 V half-duplex RS-485 transceiver, 1 Mbit/s, fail-safe receiver, 15 kV ESD")
    C("100n", "3V3", "GND", "")
    R("120R", "LINK_A", "LINK_B", "bus termination at the far end (the flight board has the other)")
    s.add("ESD4", "U7", "ESD LINK", {"IO1": "LINK_A", "IO2": "LINK_B", "GND": "GND"}, nc=("IO3", "IO4"), mfr="Texas Instruments", mpn="TPD4E05U06", tag="[recall]",
          spec="4-line ESD array, 2 lines used")
    s.add("TESTPOINT", "TP3", "LINK_TX", {"1": "LINK_TX"})
    s.add("TESTPOINT", "TP4", "LINK_RX", {"1": "LINK_RX"})
    return c, s.sections
