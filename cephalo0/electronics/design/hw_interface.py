"""Writes hw_interface_power.json: every control and sense signal between the MCUs and the power boards of Cephalo-0.  Run: python3 hw_interface.py  (about 1 s)

This is the INTERFACE FILE for the avionics and firmware engineer.  The net names are the ones in boards/*/circuit.py (checked by tests/test_interface.py).
Scaling is computed here from the circuit values (shunt, gain, dividers, ADC) so a change in a circuit shows up in the JSON.
Tags: [calc] computed here, [repo file] from the other engineers, [assumed] chosen here, [recall] class of part, not read from a datasheet, [sim] value used in the closed-loop sims.
"""
import json
import math
import os

from common import *

ADC_BITS, ADC_VREF = 12, 3.3
LSB_V = ADC_VREF / (1 << ADC_BITS)
SHUNT_ESC, GAIN_ESC = 1.0e-3, 20.0          # 2 x 2 mohm in parallel, INA240-class A1 variant [recall: gain 20 V/V]
FS_A = ADC_VREF / 2 / (SHUNT_ESC * GAIN_ESC)
SZ = json.load(open(os.path.join(HERE, "sizing.json")))


def adc_div(name, board, net, rtop, rbot, what, unit, fs_note=""):
    ratio = rbot / (rtop + rbot)
    return dict(name=name, board=board, net=net, kind="adc", divider=dict(rtop_ohm=rtop, rbot_ohm=rbot, ratio=ratio), unit=unit, volts_per_lsb=LSB_V, unit_per_lsb=LSB_V / ratio,
                full_scale=ADC_VREF / ratio, formula=f"{unit} = code * {LSB_V / ratio:.6g}", what=what, note=fs_note, prov="[calc] from the schematic divider, 12-bit, 3.3 V reference")


def csa(name, board, net, shunt, gain, what):
    vpa = shunt * gain
    return dict(name=name, board=board, net=net, kind="adc", unit="A", volts_per_amp=vpa, zero_code=(1 << ADC_BITS) // 2, amps_per_lsb=LSB_V / vpa, full_scale_A=ADC_VREF / 2 / vpa,
                formula=f"I[A] = (code - {(1 << ADC_BITS) // 2}) * {LSB_V / vpa:.6g}", what=what,
                sample="inside the PWM period, when the low-side FETs are on (centre of the low-side on time); one conversion per phase, 2 of 3 phases are used by the FOC loop, the third is a check (Ia + Ib + Ic = 0)",
                prov="[calc] shunt and gain from the schematic; amplifier output reference at Vcc/2 [recall of the part class]")


esc_signals = [
    # name, direction, type, net on the board, detail
    dict(name="PWM_AH", dir="mcu_out", type="timer", net="PWM_AH", detail="high side phase A, active high, 20 kHz centre-aligned, to the gate driver HIN (TTL), pulled down 10 k while the MCU is in reset"),
    dict(name="PWM_AL", dir="mcu_out", type="timer", net="PWM_AL", detail="low side phase A, complementary, firmware dead time >= 150 ns [assumed] on top of the driver's own dead time"),
    dict(name="PWM_BH", dir="mcu_out", type="timer", net="PWM_BH", detail="as phase A"),
    dict(name="PWM_BL", dir="mcu_out", type="timer", net="PWM_BL", detail="as phase A"),
    dict(name="PWM_CH", dir="mcu_out", type="timer", net="PWM_CH", detail="as phase A"),
    dict(name="PWM_CL", dir="mcu_out", type="timer", net="PWM_CL", detail="as phase A"),
    dict(name="FAULT_N", dir="mcu_out", type="gpio_open_drain", net="FAULT_N", detail="low = ESC fault (over-current break, bus under- or over-voltage, over-temperature); 10 k pull-up on the board; also read back by the MCU"),
    dict(name="BMS_ALERT", dir="mcu_in", type="gpio", net="BMS_ALERT", detail="from the BMS ALERT pin through the command connector; in the model HIGH = BMS discharge switch is open or not yet closed, LOW = closed (3.3 V * (1 - en) through 100 ohm, 10 k pull-up on the ESC). The polarity of a real monitor IC is not known: the firmware must use VBUS against the pack voltage as the primary check and this pin as a second one"),
    dict(name="CMD_TX", dir="mcu_out", type="uart", net="CMD_TX", detail="UART to the RS-485 transceiver DI, 1 Mbit/s 8N1 [assumed]"),
    dict(name="CMD_RX", dir="mcu_in", type="uart", net="CMD_RX", detail="UART from the RS-485 transceiver RO"),
    dict(name="CMD_DE", dir="mcu_out", type="gpio", net="CMD_DE", detail="driver enable and receiver enable tied together on the board; high = transmit; the firmware must release it within 1 bit time after the last stop bit"),
    dict(name="ENC_CS", dir="mcu_out", type="spi_cs", net="ENC_CS_M", detail="to the encoder connector J3 pin 3 through 33 ohm"),
    dict(name="ENC_SCK", dir="mcu_out", type="spi", net="ENC_SCK_M", detail="to J3 pin 4 through 33 ohm; SPI mode and clock set by the encoder part (not chosen here)"),
    dict(name="ENC_MOSI", dir="mcu_out", type="spi", net="ENC_MOSI_M", detail="to J3 pin 6 through 33 ohm"),
    dict(name="ENC_MISO", dir="mcu_in", type="spi", net="ENC_MISO", detail="from J3 pin 5"),
    dict(name="ENC_A", dir="mcu_in", type="timer_capture", net="ENC_A", detail="incremental channel A (quadrature), timer in encoder mode"),
    dict(name="ENC_B", dir="mcu_in", type="timer_capture", net="ENC_B", detail="incremental channel B"),
    dict(name="ENC_I", dir="mcu_in", type="gpio_exti", net="ENC_I", detail="index pulse once per electrical turn or per mechanical turn, as the encoder part provides"),
    dict(name="SWDIO", dir="bidir", type="debug", net="SWDIO", detail="SWD, J4"),
    dict(name="SWCLK", dir="mcu_out", type="debug", net="SWCLK", detail="SWD, J4"),
    dict(name="NRST", dir="bidir", type="reset", net="NRST", detail="reset, 10 k pull-up, J4 pin 4"),
]

esc_adc = [
    csa("ADC_IA", "esc", "IA", SHUNT_ESC, GAIN_ESC, "phase A current (positive = into the motor)"),
    csa("ADC_IB", "esc", "IB", SHUNT_ESC, GAIN_ESC, "phase B current"),
    csa("ADC_IC", "esc", "IC", SHUNT_ESC, GAIN_ESC, "phase C current"),
    adc_div("ADC_VBUS", "esc", "VBUS_S", 100e3, 10e3, "bus voltage at the ESC", "V", "firmware thresholds below"),
    adc_div("ADC_V12", "esc", "V12_S", 30e3, 10e3, "local 12 V gate-drive rail", "V", "alarm below 9.5 V (driver UVLO class [assumed]), above 14 V"),
    dict(name="ADC_NTC", board="esc", net="NTC_S", kind="adc", unit="degC", circuit="3.3 V - 10 k 1 % - NTC_S - 10 k NTC (B 3380 [recall]) - GND, 100 nF",
         formula="R_ntc = 10k * code / (4096 - code); T[K] = 1 / (1/298.15 + ln(R_ntc/10k)/3380)", what="FET field temperature", prov="[calc] circuit; B constant [recall]"),
]

rotor_signals = [
    dict(name="RS485_DI", dir="mcu_out", type="uart", net="RS485_DI", detail="UART TX to the ring-side RS-485 transceiver, 1 Mbit/s [assumed]"),
    dict(name="RS485_RO", dir="mcu_in", type="uart", net="RS485_RO", detail="UART RX"),
    dict(name="RS485_DE", dir="mcu_out", type="gpio", net="RS485_DE", detail="driver and receiver enable, high = transmit"),
    dict(name="BUSA_TX", dir="mcu_out", type="uart", net="BUSA_TX", detail="servo bus A (arm A) TX into the tri-state buffer; 1 k series; half-duplex TTL, 1 Mbit/s [assumed, Feetech bus class, [recall]]"),
    dict(name="BUSA_RX", dir="mcu_in", type="uart", net="BUSA_RX", detail="servo bus A RX"),
    dict(name="BUSA_DIR", dir="mcu_out", type="gpio", net="BUSA_DIR", detail="high = MCU drives the bus, low = servo drives"),
    dict(name="BUSB_TX", dir="mcu_out", type="uart", net="BUSB_TX", detail="servo bus B (arm B)"),
    dict(name="BUSB_RX", dir="mcu_in", type="uart", net="BUSB_RX", detail="servo bus B RX"),
    dict(name="BUSB_DIR", dir="mcu_out", type="gpio", net="BUSB_DIR", detail="servo bus B direction"),
    dict(name="EN_12A", dir="mcu_out", type="gpio", net="EN_12A", detail="enable of the 12 V eFuse of arm A (100 k pull-down: off at reset); limit 5.0 A"),
    dict(name="EN_12B", dir="mcu_out", type="gpio", net="EN_12B", detail="12 V arm B"),
    dict(name="EN_6A", dir="mcu_out", type="gpio", net="EN_6A", detail="6 V eFuse arm A (SCS0009 class servo), limit 1.5 A"),
    dict(name="EN_6B", dir="mcu_out", type="gpio", net="EN_6B", detail="6 V arm B"),
    dict(name="FLT_12A", dir="mcu_in", type="gpio", net="FLT_12A", detail="eFuse fault, high = latched open (the model drives 3.3 V on trip; the real part may be open-drain active low, see unproven list)"),
    dict(name="FLT_12B", dir="mcu_in", type="gpio", net="FLT_12B", detail="as above"),
    dict(name="FLT_6A", dir="mcu_in", type="gpio", net="FLT_6A", detail="as above"),
    dict(name="FLT_6B", dir="mcu_in", type="gpio", net="FLT_6B", detail="as above"),
] + [dict(name=f"LOCK{k}", dir="mcu_in", type="gpio", net=f"LOCK{k}", detail=f"lock contact {k}: low = locked (contact to ground), 10 k pull-up, 1 k + 100 nF filter (about 1 ms)") for k in range(1, 7)] + [
    dict(name="SWDIO", dir="bidir", type="debug", net="SWDIO", detail="SWD, J4"),
    dict(name="SWCLK", dir="mcu_out", type="debug", net="SWCLK", detail="SWD, J4"),
    dict(name="NRST", dir="bidir", type="reset", net="NRST", detail="reset"),
]
rotor_adc = [
    adc_div("ADC_VIN", "rotor", "VIN_S", 100e3, 10e3, "rotor board input voltage after the hot-swap switch (ring + bank)", "V", "ring dropout is seen here as a falling voltage"),
    adc_div("ADC_V12", "rotor", "V12_S", 30e3, 10e3, "12 V servo rail", "V"),
    dict(name="ADC_I12", board="rotor", net="ADC_I12", kind="adc", unit="A", volts_per_amp=5e-3 * 20.0, amps_per_lsb=LSB_V / (5e-3 * 20.0), zero_code=2048, full_scale_A=ADC_VREF / 2 / (5e-3 * 20.0),
         formula=f"I12[A] = (code - 2048) * {LSB_V / (5e-3 * 20.0):.6g}", what="12 V rail current (5 mohm shunt, gain 20), full scale 16.5 A", prov="[calc]; amplifier [recall]"),
    dict(name="ADC_NTC", board="rotor", net="NTC_S", kind="adc", unit="degC", formula="as the ESC", what="rotor board temperature (near the 12 V buck inductor)", prov="[calc]"),
]

power_signals = [
    dict(name="EN_S1", dir="avionics_out", type="gpio", pin="J6.4", net="EN_S1", detail="steering servo 1 supply (12 V eFuse, 3.0 A), 100 k pull-down: off by default"),
    dict(name="EN_S2", dir="avionics_out", type="gpio", pin="J6.5", net="EN_S2", detail="steering servo 2 supply (12 V eFuse, 3.0 A)"),
    dict(name="EN_SOL", dir="avionics_out", type="gpio", pin="J6.6", net="EN_SOL", detail="park solenoid: 100 ohm into a logic-level FET, pulse only (flyback diode on the board); pulse length set by the solenoid part (not chosen); keep duty low"),
    dict(name="EN_LOCKB", dir="avionics_out", type="gpio", pin="J6.7", net="EN_LOCKB", detail="park servo B supply (5 V eFuse, 1.5 A)"),
    dict(name="FLT_S1", dir="avionics_in", type="gpio", pin="J6.8", net="FLT_S1", detail="eFuse fault, 10 k pull-up to 3.3 V"),
    dict(name="FLT_S2", dir="avionics_in", type="gpio", pin="J6.9", net="FLT_S2", detail="eFuse fault"),
    dict(name="FLT_LOCKB", dir="avionics_in", type="gpio", pin="J6.10", net="FLT_LOCKB", detail="eFuse fault"),
    dict(name="ADC_IIN", dir="avionics_in", type="adc", pin="J6.11", net="ADC_IIN", detail="input current of the power board, 5 mohm shunt, gain 20 -> 0.1 V/A, reference Vcc/2; code = 2048 at zero; 16.5 A full scale", amps_per_lsb=LSB_V / 0.1),
    dict(name="V12_S", dir="avionics_in", type="adc", pin="J6.12", net="V12_S", detail="12 V rail through 30 k / 10 k (ratio 0.25)", unit_per_lsb=LSB_V / 0.25),
    dict(name="V5_S", dir="avionics_in", type="adc", pin="J6.13", net="V5_S", detail="5 V rail through 10 k / 10 k (ratio 0.5)", unit_per_lsb=LSB_V / 0.5),
    dict(name="V5", dir="power_out", type="supply", pin="J6.1", net="V5", detail="5 V to the avionics board (compute, camera, sensors), buck rated 3 A class"),
    dict(name="V3V3", dir="power_out", type="supply", pin="J6.2", net="V3V3", detail="3.3 V from the LDO, 500 mA class; do not use for the compute module"),
    dict(name="GND", dir="power_out", type="ground", pin="J6.3 and J6.14", net="GND", detail="two ground pins"),
]
bms_signals = [
    dict(name="SCL", dir="bidir", type="i2c", pin="J3.1", net="SCL", detail="I2C clock, 4k7 pull-up to 3.3 V on the BMS board; address and registers belong to the real monitor IC (not read here)"),
    dict(name="SDA", dir="bidir", type="i2c", pin="J3.2", net="SDA", detail="I2C data, 4k7 pull-up"),
    dict(name="ALERT", dir="mcu_in", type="gpio", pin="J3.3", net="ALERT", detail="model: HIGH = discharge switch open or not yet closed, LOW = closed (3.3 V * (1 - en) through 100 ohm). The polarity of a real monitor IC is not known. Firmware: check the bus voltage against the cell stack before enabling the bridge; use this pin as a second check."),
    dict(name="DFETOFF", dir="mcu_out", type="gpio", pin="J3.4", net="DFETOFF", detail="host forces the discharge switch off (logic high = off), non-latching; use it to open the bus on command (not during regeneration at speed: see the sim S4 and S9)"),
    dict(name="TEMP_FET", dir="mcu_in", type="adc", pin="J3.5", net="TEMP_FET", detail="FET field NTC, 10 k pull-up to the BMS 3.3 V, same law as the ESC NTC"),
    dict(name="V3V3B", dir="power_out", type="supply", pin="J3.6", net="V3V3B", detail="BMS internal 3.3 V regulator output, 1 uF; may power the pull-ups; not rated as a supply for other loads"),
    dict(name="GND", dir="power_out", type="ground", pin="J3.7 and J3.8", net="CELL0", detail="pack minus (system ground)"),
]

OUT = {
    "meta": {
        "file": "hw_interface_power.json",
        "purpose": "INTERFACE FILE. Every control and sense signal between the MCUs (ESC, rotor, avionics) and the power boards of Cephalo-0, with scaling and rates. Written by hw_interface.py.",
        "tags": "[calc] computed here from the schematic values; [repo file] from other engineers; [assumed] chosen here; [recall] a class of part, not read from a datasheet; [sim] value used in the closed-loop sims",
        "net_names_source": "boards/<board>/circuit.py (tests/test_interface.py checks that each net named here exists on the board)",
        "mcu_pins": "NOT assigned. The MCU symbol pins are named after the function. The firmware engineer maps them to real pins of the chosen part (STM32G4 class for the ESC, G0 class for the rotor board, [recall]).",
    },
    "rates": {
        "pwm_Hz": 20000, "pwm_mode": "centre-aligned, ADC trigger at the centre of the low-side on time",
        "current_loop_Hz_real": 20000, "current_loop_Hz_in_sim": 10000, "current_loop_bandwidth_Hz": 400, "speed_loop_Hz": FLIGHT["loop_rates"]["esc_speed_loop_Hz"],
        "speed_loop_bandwidth_Hz": 6.0, "esc_telemetry_Hz": FLIGHT["loop_rates"]["esc_telemetry_Hz"], "control_Hz_flight_controller": FLIGHT["loop_rates"]["control_Hz"],
        "bms_poll_Hz": 20, "rotor_board_status_Hz": 50, "servo_command_Hz_slide": FLIGHT["loop_rates"]["slide_command_Hz"],
        "prov": "[repo flight/flight_params.json loop_rates] for the flight rates; PWM and loop numbers [assumed] and used in the sims (the sims run the current loop at 10 kHz, 100 us steps, for speed; at 5 kHz the loop was unstable above about 160 rad/s, see sims/out/s3_spoolup_dt200us_unstable.json)",
    },
    "esc": {
        "count": 2, "which": "ESC B drives rotor B (OM 198.3 rad/s hover), ESC A drives rotor A (173.1 rad/s hover)", "board": "boards/esc",
        "mcu_class": "Cortex-M4F, 150 MHz or more, advanced timer with 3 complementary pairs and break input, 12-bit ADC, SPI, UART [recall: STM32G431 class]",
        "signals": esc_signals, "adc": esc_adc,
        "power_pins": {"J1": "BUS IN 1 = VBUS, 2 = GND (10 AWG)", "J2": "MOTOR 1..3 = PH_A, PH_B, PH_C (10 AWG)", "J3": "ENCODER: 1 3V3, 2 GND, 3 CS, 4 SCK, 5 MISO, 6 MOSI, 7 A, 8 B, 9 I",
                       "J4": "SWD: 1 3V3, 2 SWDIO, 3 SWCLK, 4 NRST, 5 GND", "J5": "COMMAND: 1 RS-485 A, 2 RS-485 B, 3 FAULT_N, 4 BMS_ALERT, 5 GND, 6 GND"},
        "encoder_requirement": f"The sims use an angle of 14 bit per ELECTRICAL turn (0.022 deg electrical), latency of one PWM period at most, read in the PWM interrupt. "
                               f"A common 14 bit per MECHANICAL turn absolute encoder gives {16384 / P_POLES:.0f} counts per electrical turn ({360 * P_POLES / 16384:.2f} deg electrical): "
                               "that is 14 times coarser than what was simulated. The torque loss from the quantisation is small (cos of half a step), but the speed estimate and the torque ripple at 2 kHz and the "
                               "FOC at 1650 to 1900 rpm were NOT simulated at that resolution. [calc; not simulated]",
        "firmware_limits_used_in_sim": {
            "current_limit_A_peak_phase": 45.0, "current_limit_note": "ESC is 50 A peak; 45 A leaves 10 percent for ripple and measurement error [assumed]",
            "bus_undervoltage_derate": "linear current limit 1.0 -> 0.3 between 27 V and 24 V bus", "bus_overvoltage_brake_stop_V": 35.0, "bus_overvoltage_coast_V": 38.0,
            "coast_release_V": 35.5, "modulation_max": 0.96, "break_overcurrent_A": 60.0, "break_overcurrent_note": "hardware break (MCU comparator or timer break input) at 1.65 V + 60 A * 0.02 V/A = 2.85 V on IA..IC; [assumed] threshold",
            "prov": "[sim] FocFirmware in sims/plant.py",
        },
        "start_sequence": [
            "1. Pack connected: the BMS closes PDSG (precharge) 1 ms after its own power-up, then the main discharge switch when the bus is within 1.5 V of the cell stack.",
            "2. The ESC 12 V buck turns on at about 21 V on VBUS and turns off below about 13 V (hysteresis through the 133 k resistor). The MCU boots with PWM pins low (10 k pull-downs).",
            "3. Firmware waits until VBUS >= 26.4 V (cell stack minus 1.5 V at least) AND BMS_ALERT says the switch is closed. Enabling the bridge during precharge loads the bus through the 23.5 ohm resistors and the main switch never closes (found in sim S2).",
            "4. Firmware aligns nothing (sensored FOC), enables PWM, starts the speed loop at the commanded speed.",
        ],
        "prov": "[calc] and [sim]; see cephalo0-power.md",
    },
    "rotor": {
        "count": 2, "board": "boards/rotor",
        "mcu_class": "Cortex-M0+ or M4, 3 UARTs, 12-bit ADC with 4 or more channels, 20 or more GPIO, 3.3 V [recall: STM32G031 class]",
        "signals": rotor_signals, "adc": rotor_adc,
        "ring_connector_J1": {"1,2,3": "VRING (three V+ rings in parallel)", "4,5,6": "GND (three rings in parallel)", "7": "RS-485 A", "8": "RS-485 B"},
        "arm_connectors": {"J2": "ARM A: 1 = 12 V, 2 = 6 V, 3 = GND, 4 = servo data (arm 0 on rotor A, arm 1 on rotor B)",
                           "J3": "ARM B: same pin order (arm 2 on rotor A, arm 3 on rotor B)"},
        "servo_ids": {x["id"]: dict(bus=x["bus"], servo_id=x["bus_id"], model=x["model"], supply_V=x["supply_V"], stall_A=x["stall_current_A"]) for x in ARMS["actuators"]},
        "serialisation_rule": SZ["rotor_board"]["serialisation_rule"],
        "serialisation_reason": "ring rating is 2 A per ring (3 rings = 6 A); all six servos stalled draw 6.5 A at 29.6 V in, 2.44 A per ring at the 26.4 V cut-off, which is above 2 A. One big stall: 0.73 A per ring. [calc]",
        "prov": "[calc], [repo arms/actuators.json]",
    },
    "power_board": {"count": 1, "board": "boards/power", "connector_J6": "AVIONICS, 14 pins", "signals": power_signals,
                    "loads": SZ["fixed_rails"], "prov": "[calc], [repo arms/actuators.json] for the servo currents"},
    "bms": {"count": 1, "board": "boards/bms", "connector_J3": "HOST, 8 pins", "signals": bms_signals,
            "thresholds_set_by_firmware_or_otp": {"cell_undervoltage_V": 2.8, "flight_cutoff_V_per_cell": 3.3, "cell_overvoltage_V": 4.3, "discharge_overcurrent_A": 110, "discharge_overcurrent_delay_ms": 50,
                                                  "short_circuit_A": 300, "short_circuit_delay_us": 50, "charge_overcurrent_A": 70, "precharge_close_window_V": 1.5},
            "prov": "[assumed] design values in the CELL_MON model; a real monitor IC has its own register map and delay steps (not read here)"},
    "bus_pins": {
        "rs485_command": {"nodes": "avionics (master) - rotor board A - rotor board B via the slip rings; ESC A and ESC B on the deck", "baud": 1_000_000, "termination": "120 ohm at both ends; fail-safe bias 1k/1k on one node",
                          "prov": "[assumed]; sim S7 tests the signal through a ring model at 1 Mbit/s"},
        "servo_ttl": {"baud": 1_000_000, "servos_per_bus": 3, "levels": "3.3 V CMOS, half-duplex, single wire", "prov": "[assumed], Feetech bus class [recall]; sim S7 tests"},
        "i2c_bms": {"clock_Hz": 100000, "prov": "[assumed]"},
    },
    "power_domain_summary": {"pack_V": [BUS_CUT, BUS_NOM, BUS_FULL], "bus_tvs_V": 36, "esc_peak_phase_A": 50, "rotor_ring_rating_A_per_ring": 2.0, "rotor_v_plus_rings": 3,
                             "prov": "[repo body_spec.json] pack, [assumed] ring rating from the stage 1 README"},
}

if __name__ == "__main__":
    path = os.path.join(HERE, "hw_interface_power.json")
    jdump(OUT, path)
    n_sig = sum(len(OUT[b]["signals"]) for b in ("esc", "rotor", "power_board", "bms"))
    n_adc = len(OUT["esc"]["adc"]) + len(OUT["rotor"]["adc"])
    print(f"wrote {path}: {n_sig} digital and bus signals, {n_adc} ADC channels")
