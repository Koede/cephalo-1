"""Flight board of Cephalo-0 (fixed body, 50 x 50 x 8 mm reserved at z 84 to 92).

STM32G474VET6 flight MCU, IMU 1 and barometer, two CAN FD links to the ESCs, three RS-485 links (ring A, ring B, sensor board up the mast), steering servo bus,
radio and compute UARTs, load switches for the compute board, the camera and the sensor board, BMS and power-board connectors, park-lock sense, rotor index inputs,
and the hardware kill chain (external watchdog, e-stop, arm switch, latch, push-pull FAULT_N drivers to both ESCs (10 k pull-down on the ESC side), delayed BMS DFETOFF).
Class parts only: see the BOM.  The pin numbers of the MCU are real (KiCad symbol library); the other ICs are block symbols.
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

OUTLINE_MM = (50.0, 50.0)


def build():
    pm = json.load(open(os.path.join(AV, "pinmap.json")))["mcus"]["FC"]
    c = Circuit("flight", "Cephalo-0 flight board: MCU, IMU, buses, kill chain", rev="A",
                comment="Class parts; the part numbers in the BOM are [recall], none verified. MCU pin numbers from the KiCad library.")
    c.power("V5_IN", "V5F", "V3V3_IN", "3V3D", "3V3A", "3V3S", "COMP_5V", "CAM_5V", "SB_5V", "VBUS_RAW")
    s = Sheet(c)
    cnt = {"R": 0, "C": 2}

    def R(val, a, b, spec=""):
        cnt["R"] += 1
        s.add("R", f"R{cnt['R']}", val, {"1": a, "2": b}, spec=spec)

    def C(val, a, b, spec=""):
        cnt["C"] += 1
        s.add("C", f"C{cnt['C']}", val, {"1": a, "2": b}, spec=spec)

    # ------------------------------------------------------------------ 1 power input
    s.section("1  Power input from the power board (J1), reverse and over-voltage protection, filtered rails")
    s.add("CONN14", "J1", "POWER IN", {"1": "V5_IN", "2": "V3V3_IN", "3": "GND", "4": "EN_S1", "5": "EN_S2", "6": "EN_SOL", "7": "EN_LOCKB",
                                       "8": "FLT_S1", "9": "FLT_S2", "10": "FLT_LOCKB", "11": "ADC_IIN_RAW", "12": "V12_S_RAW", "13": "V5_S_RAW", "14": "GND"},
          spec="to the power board J6, same pin order; 1.27 mm board-to-board or 14 wires")
    s.add("FUSE", "F1", "2.5A", {"1": "V5_IN", "2": "V5_FUSED"}, params={"IR": 2.5, "I2T": 8.0, "RF": 40e-3}, spec="resettable fuse or fast fuse 2.5 A, 6 V, 0402 to 1206 [assumed]")
    s.add("PMOS_REV", "Q1", "reverse FET", {"G": "GND", "S": "V5F", "D": "V5_FUSED"}, spec="P-MOSFET 20 V, Rds(on) under 60 mohm at 4.5 V, SOT-23: reverse-polarity block, gate to ground")
    s.add("D_TVS5", "D1", "SMF5.0A", {"K": "V5F", "A": "GND"}, mfr="", mpn="SMF5.0A", tag="[recall; KiCad library has the symbol]", spec="TVS 5 V working, 6.4 V breakdown, 200 W SOD-123F")
    s.add("CP", "C1", "220u 6.3V", {"+": "V5F", "-": "GND"}, params={"C": 220e-6, "ESR": 25e-3, "ESL": 4e-9}, footprint="Capacitor_Tantalum_SMD:CP_EIA-7343-31_Kemet-D",
          spec="polymer tantalum 6.3 V, 220 uF, case D 7.3 x 4.3 x 2.8 mm [recall]: hold-up for the 5 V rail, see sim S-A1 (the 6.3 x 5.8 mm aluminium can was 3 mm too tall for the 8 mm slot)")
    for k in range(2):
        C("10u 10V", "V5F", "GND", "MLCC 10 uF 10 V X5R 0805")
    s.add("FB", "FB1", "BLM18", {"1": "V3V3_IN", "2": "3V3D"}, params={"SPICE_VALUE": 0.1}, spec="ferrite bead 600 ohm at 100 MHz, 1 A: digital 3.3 V")
    R("12R", "V3V3_IN", "3V3A", "analog 3.3 V and ADC reference: 12 ohm with 47 uF = 280 Hz corner, 31 dB at the 10 kHz PWM frequency (a ferrite bead gives nothing at 10 kHz, sim S-A5)")
    s.add("CP", "C2", "47u 6.3V", {"+": "3V3D", "-": "GND"}, params={"C": 47e-6, "ESR": 40e-3, "ESL": 4e-9}, footprint="Capacitor_SMD:C_1210_3225Metric",
          spec="47 uF 6.3 V X5R 1210 or polymer: holds the kill chain and the MCU for a few ms after a 3.3 V dip")
    C("10u 6.3V", "3V3D", "GND", "MLCC 10 uF")
    C("47u 6.3V", "3V3A", "GND", "MLCC 47 uF X5R 0805 (22 uF effective at 3.3 V bias [assumed derating])")
    R("4R7", "3V3A", "3V3S", "second RC stage of the sensor rail (IMU 1 and barometer): 4.7 ohm with 10 uF = 3.4 kHz corner; with the 12 ohm and 47 uF stage 41 dB at 10 kHz (sim S-A5)")
    C("10u 6.3V", "3V3S", "GND", "MLCC 10 uF")
    C("100n", "3V3S", "GND", "")
    s.add("TESTPOINT", "TP1", "V5F", {"1": "V5F"})
    s.add("TESTPOINT", "TP2", "3V3D", {"1": "3V3D"})
    s.add("TESTPOINT", "TP3", "3V3A", {"1": "3V3A"})
    s.add("TESTPOINT", "TP4", "GND", {"1": "GND"})

    # ------------------------------------------------------------------ 2 MCU
    s.section("2  Flight MCU STM32G474VET6 (LQFP100), crystal, reset, boot, SWD")
    nets = {}
    ncl = []
    for sg in pm["signals"]:
        nets[sg["signal"]] = sg["net"]
    for pn in pm["free_pins"]:
        ncl.append(pn)
    # physical pin keys of the part: signal names, unused pad names, supply names
    from lib.partdefs import PARTS
    pdef = PARTS["MCU_FC"]
    for key in pdef.pins:
        if key in nets:
            continue
        if key.startswith("VDD@") or key == "VBAT":
            nets[key] = "3V3D"
        elif key.startswith("VSS"):
            nets[key] = "GND"
        elif key == "VDDA":
            nets[key] = "3V3A"
        elif key == "VREF+":
            nets[key] = "3V3A"
        elif key == "PF0":
            nets[key] = "HSE_IN"
        elif key == "PF1":
            nets[key] = "HSE_OUT"
        elif key == "PB8":
            nets[key] = "BOOT0"
        elif key == "PB3":
            nets[key] = "SWO"
        elif key.startswith("P"):
            ncl.append(key)
        else:
            raise RuntimeError(f"unhandled MCU pin {key}")
    # signal pins whose net is shared with other parts are fine; unused pads are no-connect (listed)
    ncl = [k for k in ncl if k in pdef.pins and k not in nets]
    s.add("MCU_FC", "U1", "STM32G474VET6", nets, nc=tuple(ncl), mfr="STMicroelectronics", mpn="STM32G474VET6", tag="[recall] (symbol and pin numbers from the KiCad library, package LQFP100 14 x 14)",
          spec="Cortex-M4F 170 MHz, FPU, 512 KB flash, 128 KB RAM, 3 FDCAN, 5 UART, 3 SPI, 4 I2C, 5 ADC, LQFP100 [kicad-lib description]")
    for k in range(5):
        C("100n", "3V3D", "GND", "decoupling at a VDD pin")
    C("4u7", "3V3D", "GND", "MLCC 4.7 uF")
    C("1u", "3V3A", "GND", "VDDA")
    C("10n", "3V3A", "GND", "VDDA")
    s.add("XTAL", "Y1", "8MHz", {"1": "HSE_IN", "2": "HSE_OUT"}, spec="crystal 8 MHz 10 pF load 3225")
    C("12p", "HSE_IN", "GND", "load capacitor")
    C("12p", "HSE_OUT", "GND", "load capacitor")
    R("10k", "BOOT0", "GND", "BOOT0 low")
    s.add("CONN2", "JP1", "BOOT", {"1": "BOOT0", "2": "3V3D"}, spec="jumper: closes BOOT0 to 3.3 V for the ROM bootloader")
    C("100n", "NRST", "GND", "reset filter")
    s.add("CONN6", "J16", "SWD", {"1": "3V3D", "2": "SWDIO", "3": "SWCLK", "4": "SWO", "5": "NRST", "6": "GND"}, spec="SWD and SWO header, 1.27 mm")
    s.add("TESTPOINT", "TP5", "SWO", {"1": "SWO"})
    # LEDs and buzzer
    for nm, net in (("ST", "LED_ST"), ("ARM", "LED_ARM"), ("ERR", "LED_ERR")):
        R("1k", net, f"LED_{nm}_A", "LED resistor")
        s.add("LED", f"D{2 + ['ST', 'ARM', 'ERR'].index(nm)}", nm, {"K": "GND", "A": f"LED_{nm}_A"}, spec="LED 0603")
    R("100R", "BUZZER", "BUZ_P", "buzzer series resistor")
    s.add("BUZZ", "BZ1", "piezo", {"+": "BUZ_P", "-": "GND"})

    # ------------------------------------------------------------------ 3 sensors
    s.section("3  IMU 1 (SPI1, soft mounted), barometer (I2C1), temperature")
    s.add("IMU6", "U2", "IMU1", {"VDD": "3V3S", "VDDIO": "3V3S", "GND": "GND", "SCK": "IMU1_SCK", "SDI": "IMU1_MOSI", "SDO": "IMU1_MISO", "CS": "IMU1_CS", "INT1": "IMU1_INT"},
          nc=("INT2",), mfr="TDK InvenSense or ST", mpn="ICM-42688-P", tag="[recall] alternative LSM6DSO [recall]",
          spec="6-axis IMU, gyro +-2000 dps noise under 0.004 rad/s rms at 500 Hz, accel +-16 g, SPI at 10 MHz, DRDY, 3.3 V, LGA 2.5 x 3 mm")
    C("100n", "3V3S", "GND", "IMU decoupling")
    C("100n", "3V3S", "GND", "IMU decoupling")
    R("100k", "IMU1_CS", "3V3D", "CS pull-up: IMU idle while the MCU is in reset")
    s.add("BARO", "U3", "baro", {"VDD": "3V3S", "VDDIO": "3V3S", "GND": "GND", "SCL": "BARO_SCL", "SDA": "BARO_SDA", "ADDR": "GND", "CSB": "3V3S"},
          mfr="Bosch or Infineon", mpn="BMP388", tag="[recall]", spec="barometer 300 to 1100 hPa, 0.1 m resolution, I2C 400 kHz, 3.3 V, LGA 2 x 2.5 mm")
    C("100n", "3V3S", "GND", "baro decoupling")
    R("4k7", "BARO_SCL", "3V3S", "I2C pull-up")
    R("4k7", "BARO_SDA", "3V3S", "I2C pull-up")
    R("10k", "3V3A", "NTC_FC", "NTC divider top")
    s.add("NTC", "RT1", "10k NTC", {"1": "NTC_FC", "2": "GND"}, spec="NTC 10 k B 3380 0603, beside the 3.3 V filters")
    C("100n", "NTC_FC", "GND", "")

    # ------------------------------------------------------------------ 4 analog front ends
    s.section("4  Analog inputs: power-board current and rails, pack voltage, BMS temperature (1 k + 100 nF into the ADC)")
    for raw, net in (("ADC_IIN_RAW", "ADC_IIN"), ("V12_S_RAW", "V12_S"), ("V5_S_RAW", "V5_S"), ("TEMP_FET_RAW", "TEMP_FET")):
        R("1k", raw, net, "ADC source resistor, with the 100 nF a 1.6 kHz low-pass")
        C("100n", net, "GND", "ADC input capacitor: charge reservoir for the sampling capacitor")
    R("47k", "VBUS_RAW", "VBUS_S", "pack voltage divider top 1 %: 0.0909 ratio, 33.6 V gives 3.05 V; 47 k + 4.7 k (not 100 k + 10 k) so that the 4.3 k source resistance keeps the ADC charge error under 0.5 LSB, sim S-A2")
    R("4k7", "VBUS_S", "GND", "pack voltage divider bottom 1 %")
    C("100n", "VBUS_S", "GND", "")

    # ------------------------------------------------------------------ 5 buses to ESCs
    s.section("5  CAN FD links to ESC A and ESC B (FDCAN1, FDCAN2)")
    for k, ab in ((1, "A"), (2, "B")):
        s.add("CAN_XCVR", f"U{3 + k}", f"CAN {ab}", {"TXD": f"ESC{ab}_TXD", "RXD": f"ESC{ab}_RXD", "STB": "GND", "VCC": "3V3D", "VIO": "3V3D", "GND": "GND",
                                                       "CANH": f"ESC{ab}_CANH", "CANL": f"ESC{ab}_CANL"},
              mfr="Texas Instruments or NXP", mpn="TCAN1042", tag="[recall] alternative TJA1051T/3 [recall]",
              spec="CAN FD transceiver 3.3 V logic and supply, 5 Mbit/s data, standby tied low, bus ESD 8 kV")
        C("100n", "3V3D", "GND", "")
        R("120R", f"ESC{ab}_CANH", f"ESC{ab}_CANL", "bus termination at the flight end")
    s.add("CONN6", "J4", "ESC A", {"1": "ESCA_CANH", "2": "ESCA_CANL", "3": "ESCA_FAULT_N", "4": "BMS_ALERT", "5": "GND", "6": "GND"}, spec="to ESC A J5: CAN_H, CAN_L, FAULT_N (push-pull from here, high = run), BMS_ALERT, GND, GND")
    s.add("CONN6", "J5", "ESC B", {"1": "ESCB_CANH", "2": "ESCB_CANL", "3": "ESCB_FAULT_N", "4": "BMS_ALERT", "5": "GND", "6": "GND"}, spec="to ESC B J5")
    s.add("ESD4", "U6", "ESD CAN", {"IO1": "ESCA_CANH", "IO2": "ESCA_CANL", "IO3": "ESCB_CANH", "IO4": "ESCB_CANL", "GND": "GND"}, mfr="Texas Instruments", mpn="TPD4E05U06", tag="[recall]",
          spec="4-line ESD array, 5 V, low capacitance under 1 pF per line")

    s.section("6  RS-485 links: ring A, ring B, sensor board (USART2, USART3, UART5), hardware driver enable")
    for nm, pre, conn in (("RINGA", "RINGA", "J6"), ("RINGB", "RINGB", "J7"), ("SENS", "SENS", "J9")):
        idx = {"RINGA": 7, "RINGB": 8, "SENS": 9}[nm]
        s.add("RS485", f"U{idx}", f"RS-485 {nm}", {"RO": f"{pre}_RX", "RE_N": f"{pre}_DE", "DE": f"{pre}_DE", "DI": f"{pre}_TX", "A": f"{pre}_A", "B": f"{pre}_B", "VCC": "3V3D", "GND": "GND"},
              mfr="Maxim or TI", mpn="MAX3485", tag="[recall; KiCad library has the symbol] alternative THVD1500 [recall]",
              spec="3.3 V half-duplex RS-485 transceiver, 1 Mbit/s or more, +-12 V common mode, 15 kV ESD, fail-safe receiver")
        C("100n", "3V3D", "GND", "")
        R("120R", f"{pre}_A", f"{pre}_B", "bus termination at the master end")
        R("390R", f"{pre}_A", "3V3D", "fail-safe bias: with two 120 ohm terminations gives about 236 mV idle")
        R("390R", f"{pre}_B", "GND", "fail-safe bias")
    s.add("CONN3", "J6", "RING A", {"1": "RINGA_A", "2": "RINGA_B", "3": "GND"}, spec="twisted pair to the brush carrier A data rings")
    s.add("CONN3", "J7", "RING B", {"1": "RINGB_A", "2": "RINGB_B", "3": "GND"}, spec="twisted pair to the brush carrier B data rings")
    s.add("CONN4", "J9", "SENSOR BOARD", {"1": "SENS_A", "2": "SENS_B", "3": "SB_5V", "4": "GND"}, spec="four wires up the mast bore: twisted pair, 5 V, ground")
    s.add("ESD4", "U10", "ESD RS485", {"IO1": "RINGA_A", "IO2": "RINGA_B", "IO3": "RINGB_A", "IO4": "RINGB_B", "GND": "GND"}, mfr="Texas Instruments", mpn="TPD4E05U06", tag="[recall]")
    s.add("ESD4", "U11", "ESD SENS", {"IO1": "SENS_A", "IO2": "SENS_B", "IO3": "STEER_BUS", "IO4": "BMS_SDA", "GND": "GND"}, mfr="Texas Instruments", mpn="TPD4E05U06", tag="[recall]")

    s.section("7  Steering servo bus (LPUART1, tri-state buffer as on the rotor board), radio, compute, camera")
    s.add("UART_HD", "U12", "servo bus", {"BUS": "STEER_BUS_I", "VCC": "3V3D", "GND": "GND", "TXD": "STEER_TX", "RXD": "STEER_RX", "TXEN": "STEER_DIR"},
          mfr="Nexperia or TI", mpn="74LVC2G125", tag="[recall]", spec="dual tri-state buffer 3.3 V: one transmit buffer, one receive buffer, as on the rotor board")
    R("33R", "STEER_BUS_I", "STEER_BUS", "series damping")
    R("10k", "STEER_BUS", "3V3D", "bus idle pull-up")
    s.add("CONN3", "J8", "STEERING SERVOS", {"1": "STEER_BUS", "2": "GND", "3": "GND"}, spec="servo data and ground to the two STS3215-class servos; power comes from the power board J2 and J3")
    s.add("CONN4", "J10", "RADIO", {"1": "V5F", "2": "GND", "3": "RADIO_TXC", "4": "RADIO_RXC"}, spec="2.4 GHz receiver, UART CRSF class: 5 V, GND, TX (from MCU), RX (to MCU)")
    R("100R", "RADIO_TX", "RADIO_TXC", "series")
    R("100R", "RADIO_RX", "RADIO_RXC", "series")
    s.add("LOADSW", "U13", "compute 5 V", {"VIN": "V5F", "EN": "COMP_EN", "VOUT": "COMP_5V", "GND": "GND"}, mfr="Texas Instruments", mpn="TPS22810", tag="[recall; KiCad library has the symbol]",
          spec="load switch 5 V 2 A with slew control and output discharge")
    R("100k", "COMP_EN", "GND", "default off")
    R("10k", "COMP_5V", "COMP_PG", "rail-present divider top (5 V to 3.4 V)")
    R("22k", "COMP_PG", "GND", "rail-present divider bottom")
    C("22u 10V", "COMP_5V", "GND", "")
    s.add("LOADSW", "U14", "camera 5 V", {"VIN": "V5F", "EN": "CAM_EN", "VOUT": "CAM_5V", "GND": "GND"}, mfr="Texas Instruments", mpn="TPS22810", tag="[recall]")
    R("100k", "CAM_EN", "GND", "default off")
    R("10k", "CAM_5V", "CAM_PG", "")
    R("22k", "CAM_PG", "GND", "")
    C("10u 10V", "CAM_5V", "GND", "")
    s.add("LOADSW", "U15", "sensor board 5 V", {"VIN": "V5F", "EN": "SB_PWR_EN", "VOUT": "SB_5V", "GND": "GND"}, mfr="Texas Instruments", mpn="TPS22810", tag="[recall]")
    R("100k", "SB_PWR_EN", "GND", "default off")
    C("10u 10V", "SB_5V", "GND", "")
    s.add("CONN8", "J11", "COMPUTE", {"1": "COMP_5V", "2": "COMP_5V", "3": "GND", "4": "GND", "5": "COMP_TXC", "6": "COMP_RXC", "7": "COMP_HB", "8": "GND"},
          spec="to the radio-and-compute board: 5 V x2, GND x2, UART TX, UART RX, heartbeat")
    R("100R", "COMP_TX", "COMP_TXC", "series")
    R("100R", "COMP_RX", "COMP_RXC", "series")
    s.add("CONN3", "J12", "CAMERA POWER", {"1": "CAM_5V", "2": "GND", "3": "GND"}, spec="camera supply; the CSI lanes go from the compute board to the camera directly")

    s.section("8  Park locks, rotor index pulses, e-stop and arm inputs")
    s.add("CONN8", "J13", "PARK", {"1": "PARK_A_IN_C", "2": "PARK_A_OUT_C", "3": "PARK_B_IN_C", "4": "PARK_B_OUT_C", "5": "LOCKB_PWM", "6": "GND", "7": "GND", "8": "GND"},
          spec="four contacts to ground (pin in, pin out for lock A and lock B), PWM to the lock B servo")
    for nm in ("PARK_A_IN", "PARK_A_OUT", "PARK_B_IN", "PARK_B_OUT"):
        R("10k", f"{nm}_C", "3V3D", "contact pull-up: low = contact closed")
        R("1k", f"{nm}_C", nm, "series and filter")
        C("100n", nm, "GND", "debounce about 1 ms")
    s.add("CONN4", "J14", "ROTOR INDEX", {"1": "IDX_A_C", "2": "IDX_B_C", "3": "GND", "4": "GND"}, spec="encoder index pulse of ESC A and ESC B, 3.3 V logic")
    R("1k", "IDX_A_C", "ROT_IDX_A", "series")
    R("1k", "IDX_B_C", "ROT_IDX_B", "series")
    C("100p", "ROT_IDX_A", "GND", "")
    C("100p", "ROT_IDX_B", "GND", "")
    s.add("CONN4", "J15", "ESTOP ARM", {"1": "ESTOP_C", "2": "3V3_SW", "3": "ARMSW_C", "4": "GND"},
          spec="e-stop loop (normally closed contact from pin 2 to pin 1) and arm switch (closed contact from pin 2 to pin 3); open or broken wire reads as not ok")
    R("1k", "3V3D", "3V3_SW", "series protection of the switch supply")
    R("10k", "ESTOP_C", "GND", "pull-down: open loop reads low")
    R("10k", "ARMSW_C", "GND", "pull-down")
    R("1k", "ESTOP_C", "ESTOP_OK", "filter")
    C("10n", "ESTOP_OK", "GND", "")
    R("1k", "ARMSW_C", "ARMSW_OK", "filter")
    C("10n", "ARMSW_OK", "GND", "")
    s.add("ESD4", "U16", "ESD IO", {"IO1": "ESTOP_C", "IO2": "ARMSW_C", "IO3": "IDX_A_C", "IO4": "IDX_B_C", "GND": "GND"}, mfr="Texas Instruments", mpn="TPD4E05U06", tag="[recall]")
    s.add("ESD4", "U17", "ESD PARK", {"IO1": "PARK_A_IN_C", "IO2": "PARK_A_OUT_C", "IO3": "PARK_B_IN_C", "IO4": "PARK_B_OUT_C", "GND": "GND"}, mfr="Texas Instruments", mpn="TPD4E05U06", tag="[recall]")

    s.section("9  Power-board and BMS connectors, ring-feed enables")
    s.add("CONN6", "J2", "POWER 2", {"1": "EN_RING_A", "2": "EN_RING_B", "3": "FLT_RING_A", "4": "FLT_RING_B", "5": "VBUS_RAW", "6": "GND"},
          spec="to the ring-feed switches of the power board (a request, not in the power design yet) and the pack voltage sense wire")
    R("100k", "EN_RING_A", "GND", "ring feed off by default")
    R("100k", "EN_RING_B", "GND", "")
    R("10k", "FLT_RING_A", "3V3D", "")
    R("10k", "FLT_RING_B", "3V3D", "")
    s.add("CONN8", "J3", "BMS", {"1": "BMS_SCL", "2": "BMS_SDA", "3": "BMS_ALERT", "4": "DFETOFF", "5": "TEMP_FET_RAW", "6": "NC_V3V3B", "7": "GND", "8": "GND"},
          nc=(), spec="to the BMS J3, same pin order; pin 6 (BMS 3.3 V) is not used")
    s.add("TESTPOINT", "TP6", "NC_V3V3B", {"1": "NC_V3V3B"})

    s.section("10  Hardware kill chain: watchdog, latch, arm gate, FAULT_N drivers to both ESCs, delayed BMS DFETOFF")
    s.add("WDOG", "U18", "watchdog", {"WDI": "WD_KICK", "SET0": "GND", "SET1": "3V3D", "WDO_N": "WDO_N", "VCC": "3V3D", "GND": "GND"}, params={"TWD": 10e-3},
          mfr="Maxim", mpn="MAX6369", tag="[recall; KiCad library has a MAX6369 symbol]", spec="watchdog timer 10 ms class, open-drain active-low output, 3.3 V")
    R("10k", "WDO_N", "3V3D", "WDO_N pull-up")
    R("10k", "WD_ARM_N", "3V3D", "pull-up: watchdog disarmed while the MCU is in reset")
    R("10k", "WD_KICK", "GND", "pull-down")
    R("10k", "KILL_REQ", "GND", "pull-down: no request in reset")
    R("10k", "MOTOR_EN", "GND", "pull-down: motors not enabled in reset")
    s.add("GATE_NOR", "U19", "WD fail", {"A": "WDO_N", "B": "WD_ARM_N", "Y": "WD_FAIL", "VCC": "3V3D", "GND": "GND"}, mfr="Nexperia/TI", mpn="74LVC1G02", tag="[recall]", spec="NOR 3.3 V")
    s.add("GATE_OR", "U20", "kill set", {"A": "WD_FAIL", "B": "KILL_REQ", "Y": "KSET", "VCC": "3V3D", "GND": "GND"}, mfr="Nexperia/TI", mpn="74LVC1G32", tag="[recall]")
    s.add("GATE_OR", "U21", "latch or", {"A": "KSET", "B": "KLATCH", "Y": "KLATCH_IN", "VCC": "3V3D", "GND": "GND"}, mfr="Nexperia/TI", mpn="74LVC1G32", tag="[recall]")
    s.add("GATE_AND", "U22", "latch and POR", {"A": "KLATCH_IN", "B": "POR_OK", "Y": "KLATCH", "VCC": "3V3D", "GND": "GND"}, mfr="Nexperia/TI", mpn="74LVC1G08", tag="[recall]",
          spec="AND 3.3 V; the loop through U21 and U22 is a set-only latch, cleared by the power-on reset POR_OK")
    R("100k", "3V3D", "POR_OK", "power-on reset: 100 k with 100 nF, about 10 ms")
    C("100n", "POR_OK", "GND", "")
    s.add("GATE_AND", "U23", "estop and arm", {"A": "ESTOP_OK", "B": "ARMSW_OK", "Y": "EA_OK", "VCC": "3V3D", "GND": "GND"}, mfr="Nexperia/TI", mpn="74LVC1G08", tag="[recall]")
    s.add("GATE_NAND", "U24", "enable nand", {"A": "EA_OK", "B": "MOTOR_EN", "Y": "NEN", "VCC": "3V3D", "GND": "GND"}, mfr="Nexperia/TI", mpn="74LVC1G00", tag="[recall]")
    s.add("GATE_NOR", "U25", "motor ok", {"A": "NEN", "B": "KLATCH", "Y": "KILL_STATE", "VCC": "3V3D", "GND": "GND"}, mfr="Nexperia/TI", mpn="74LVC1G02", tag="[recall]",
          spec="KILL_STATE high = FAULT_N released = motors may run")
    s.add("GATE_AND", "U26", "FAULT_N A", {"A": "KILL_STATE", "B": "KILL_STATE", "Y": "ESCA_FAULT_N", "VCC": "3V3D", "GND": "GND"}, mfr="Nexperia/TI", mpn="74LVC1G08", tag="[recall]",
          spec="push-pull buffer: drives the ESC A FAULT_N line high when KILL_STATE is high; the ESC board holds the line low with a 10 k pull-down, so a dead flight board = fault")
    s.add("GATE_AND", "U27", "FAULT_N B", {"A": "KILL_STATE", "B": "KILL_STATE", "Y": "ESCB_FAULT_N", "VCC": "3V3D", "GND": "GND"}, mfr="Nexperia/TI", mpn="74LVC1G08", tag="[recall]")
    R("100k", "KLATCH", "KDLY", "stage 2 delay: 100 k with 220 nF, gate threshold at 0.69 tau = 15 ms")
    C("220n", "KDLY", "GND", "")
    s.add("GATE_AND", "U28", "DFETOFF drive", {"A": "KDLY", "B": "KDLY", "Y": "DFET_DRV", "VCC": "3V3D", "GND": "GND"}, mfr="Nexperia/TI", mpn="74LVC1G08", tag="[recall]",
          spec="used as a buffer; the latch must have been set for about 15 ms before DFETOFF rises")
    R("1k", "DFET_DRV", "DFETOFF", "series")
    R("100k", "DFETOFF", "GND", "pull-down: pack stays closed when this board is unpowered")
    return c, s.sections
