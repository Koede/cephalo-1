"""Writes hw_interface.json = INTERFACE FILE for the firmware engineer.  Run: python3 hw_interface.py   (after pinalloc.py)

Contents: per MCU the final signal names, direction, board net, pin, pin number, peripheral instance and function; the buses with addresses and frame layouts; rates; scaling of every
analog channel; boot modes; and the coverage check against the 67 signals and 10 ADC channels of ../hw_interface_power.json.
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
POWER = os.path.join(os.path.dirname(HERE), "hw_interface_power.json")

# ---- how every signal of hw_interface_power.json is served: (our MCU, our signal) or a text reason ------------------------------------------------
# keys: section.name
COVER = {}
for n in ("PWM_AH", "PWM_AL", "PWM_BH", "PWM_BL", "PWM_CH", "PWM_CL", "BMS_ALERT", "ENC_CS", "ENC_SCK", "ENC_MOSI", "ENC_MISO", "ENC_A", "ENC_B", "ENC_I", "SWDIO", "SWCLK", "NRST"):
    COVER[f"esc.{n}"] = ("ESC", n)
COVER["esc.FAULT_N"] = ("ESC", "FAULT_N")
COVER["esc.CMD_TX"] = ("ESC", "CAN_TX")      # replaced: RS-485 UART becomes CAN FD (decision D1, needs an ESC board change)
COVER["esc.CMD_RX"] = ("ESC", "CAN_RX")
COVER["esc.CMD_DE"] = "dropped: CAN FD has no driver-enable line; the transceiver standby pin is tied low on the ESC board"
for n in ("ADC_IA", "ADC_IB", "ADC_IC", "ADC_VBUS", "ADC_V12", "ADC_NTC"):
    COVER[f"esc.adc.{n}"] = ("ESC", n)
for n in ("RS485_DI", "RS485_RO", "RS485_DE"):
    COVER[f"rotor.{n}"] = ("ROTOR", {"RS485_DI": "RS485_TX", "RS485_RO": "RS485_RX", "RS485_DE": "RS485_DE"}[n])
for n in ("BUSA_TX", "BUSA_RX", "BUSA_DIR", "BUSB_TX", "BUSB_RX", "BUSB_DIR", "EN_12A", "EN_12B", "EN_6A", "EN_6B", "FLT_12A", "FLT_12B", "FLT_6A", "FLT_6B",
          "LOCK1", "LOCK2", "LOCK3", "LOCK4", "LOCK5", "LOCK6", "SWDIO", "SWCLK", "NRST"):
    COVER[f"rotor.{n}"] = ("ROTOR", n)
for n in ("ADC_VIN", "ADC_V12", "ADC_I12", "ADC_NTC"):
    COVER[f"rotor.adc.{n}"] = ("ROTOR", n)
for n in ("EN_S1", "EN_S2", "EN_SOL", "EN_LOCKB", "FLT_S1", "FLT_S2", "FLT_LOCKB"):
    COVER[f"power_board.{n}"] = ("FC", n)
COVER["power_board.ADC_IIN"] = ("FC", "ADC_IIN")
COVER["power_board.V12_S"] = ("FC", "ADC_V12S")
COVER["power_board.V5_S"] = ("FC", "ADC_V5S")
COVER["power_board.V5"] = "supply: flight board input J1 pin 1 (reverse and over-voltage protected)"
COVER["power_board.V3V3"] = "supply: flight board input J1 pin 2 (ferrite filtered to 3V3D and 3V3A)"
COVER["power_board.GND"] = "ground: J1 pins 3 and 14"
COVER["bms.SCL"] = ("FC", "BMS_SCL")
COVER["bms.SDA"] = ("FC", "BMS_SDA")
COVER["bms.ALERT"] = ("FC", "BMS_ALERT")
COVER["bms.DFETOFF"] = "hardware: driven by the kill chain on the flight board (U-KILL stage 2), not by an MCU pin; the MCU can request it through KILL_REQ"
COVER["bms.TEMP_FET"] = ("FC", "ADC_BMS_TEMP")
COVER["bms.V3V3B"] = "not connected: BMS internal regulator, not rated for other loads [repo hw_interface_power.json]"
COVER["bms.GND"] = "ground: BMS connector J3.7 and J3.8"

NEW = {
    "esc_can_frames": {
        "bus": "FDCAN, 11-bit identifiers, nominal 1 Mbit/s, data phase 4 Mbit/s, one bus per ESC, 120 ohm at both ends [assumed]",
        "node_ids": {"flight": 0x01, "esc_A": 0x10, "esc_B": 0x11},
        "frames": [
            {"id": "0x100 + node", "name": "CMD", "from": "flight", "rate_Hz": 500, "len": 8,
             "fields": "u8 mode (0 coast, 1 speed, 2 brake, 3 park creep, 4 arm), u8 seq, i16 omega_cmd [0.01 rad/s], i16 torque_limit [0.001 N m], u16 flags (bit0 arm)"},
            {"id": "0x180 + node", "name": "TELEM", "from": "esc", "rate_Hz": 500, "len": 16,
             "fields": "f32 omega [rad/s], u16 angle [14-bit raw], i16 iq [0.01 A], u16 vbus [0.01 V], i16 ibus [0.01 A], u8 temp [degC + 40], u8 state, u8 seq_echo, u8 fault_bits"},
            {"id": "0x080", "name": "BROADCAST_STOP", "from": "flight", "rate_Hz": 0, "len": 1, "fields": "u8 0xA5 = coast now (sent on every CAN bus; software twin of the hardware kill)"},
        ],
        "watchdog": "ESC: no CMD for 20 ms -> coast. Flight: no TELEM for 20 ms -> collective to zero [repo controller_spec.md section 4]",
        "prov": "[assumed] layout chosen here; the ESC firmware engineer may change field order but must keep the rates and the two watchdogs"
    },
    "ring_rs485_frames": {
        "bus": "UART 1 Mbit/s 8N1, RS-485, half-duplex master (flight) and one slave (rotor board) per ring set",
        "addresses": {"rotor_A": 0x21, "rotor_B": 0x22, "sensor_board": 0x31},
        "frame": "0x7E, addr, cmd, len(u8), payload(len), CRC-16/CCITT-FALSE over addr..payload (2 bytes, little-endian); slave answers within 200 us of the end of the request; retry once after 400 us, then flag the link",
        "rates": "status poll 50 Hz per rotor; servo move commands on demand; the flight board never sends two big-servo moves to one rotor at once (serialisation rule)",
        "commands": ["0x01 STATUS", "0x02 SERVO_MOVE(bus, id, position u16, speed u16)", "0x03 SERVO_READ(bus, id, address, count)", "0x04 EFUSE_ENABLE(mask)",
                     "0x05 LOCK_STATE", "0x06 SHED_LOAD", "0x07 RELAY(bus, raw Feetech packet) for commissioning"],
        "prov": "[assumed]; sim S7 of the power design shows 2 bit errors for a 2 us open of the data rings, so CRC and one retry are required [repo cephalo0-power.md]"
    },
    "steering_servo_bus": {
        "bus": "LPUART1, 1 Mbit/s, single-wire half-duplex through the tri-state buffer (TX, RX, DIR as on the rotor board)",
        "servo_ids": {"slide_x_pitch": 1, "slide_y_roll": 2},
        "protocol": "Feetech serial packet: 0xFF 0xFF ID LEN INSTR PARAMS CHECKSUM (checksum = ~sum(ID..PARAMS) & 0xFF); SYNC_WRITE of two goal positions every 10 ms (24 bytes, 0.24 ms); position read-back of one servo per tick",
        "scaling": "4096 counts per turn: crank angle per count 0.0879 deg; slide = 40 mm x sin(theta) [repo body_spec.json steering]",
        "prov": "packet format [recall]; ids [assumed]; rates [repo flight_params.json]"
    },
    "sensor_board_link": {
        "bus": "UART5, RS-485 at 1 Mbit/s, same frame as the ring links, address 0x31",
        "stream": "sensor board sends one packet per 1 ms: gyro2 (3 x f32), accel2 (3 x f32), flow vx vy (rotation-compensated, 50 Hz latched), flow quality, range (30 Hz latched, tilt-corrected), validity bits, sensor time stamp u32 [us]",
        "prov": "[assumed]; fields follow controller_spec.md section 1"
    },
    "i2c_devices": {
        "BARO (I2C1, 400 kHz)": "address 0x76 or 0x77 [recall: BMP388 / DPS310 class]",
        "BMS (I2C2, 100 kHz)": "address belongs to the real monitor IC; BQ76952 class answers at 0x08 [recall]",
        "TOF on the sensor board (I2C1, 400 kHz)": "0x29 [recall: VL53L1X class]"
    },
    "spi_devices": {
        "IMU1 (SPI1)": "mode 3, up to 10 MHz used, burst read of accel, gyro and temperature (14 bytes) on every data-ready edge [recall: ICM-42688-P class]",
        "IMU2 (sensor board SPI1)": "same part",
        "FLOW (sensor board SPI2)": "mode 3, 2 MHz [recall: PMW3901 class]",
        "ENCODER (ESC SPI3)": "mode 1, 14-bit angle frame 16 bit [recall: AS5047P class]"
    },
    "analog_scaling_flight": {
        "ADC_IIN": "I[A] = (code - 2048) x 0.008056640625 (power board J6.11, 0.1 V/A, zero at Vcc/2); VDDA must equal the power board V3V3 so the zero tracks (ratiometric)",
        "ADC_V12S": "V = code x 0.00322265625", "ADC_V5S": "V = code x 0.001611328125",
        "ADC_VBUS": "V = code x 0.0088623046875 (100 k / 10 k divider, 12-bit, 3.3 V reference)",
        "ADC_BMS_TEMP": "R_ntc = 10k x code / (4096 - code); T[K] = 1 / (1/298.15 + ln(R_ntc/10k)/3380) [B constant recall]",
        "ADC_NTC_FC": "same law",
        "reference": "VDDA = 3V3A, filtered from the power-board 3.3 V; ADC oversampling 16x at 1 kHz [assumed]"
    },
    "boot_modes": {
        "FC": "BOOT0 pulled low by 10 k; jumper JP1 pulls it high for the ROM bootloader on UART1 (compute link) or SWD; PB8 is BOOT0 and is not used",
        "ESC": "BOOT0 (PB8) pulled low; CAN FD and SWD flash; PB8 is not used",
        "ROTOR": "BOOT0 is on PA14 with SWCLK: pulled low by the SWD header; reflash only at standstill with the rings powered",
        "SENSOR": "same as the rotor",
        "all": "[recall] boot pin behaviour of G0 and G4 follows the option bytes nBOOT0 and nSWBOOT0; confirm in the reference manual"
    },
    "loop_rates": {
        "esc_current_loop_Hz": 20000, "esc_current_loop_min_Hz": 10000, "esc_speed_loop_Hz": 2000, "esc_telemetry_Hz": 500, "imu_read_Hz": 2000, "attitude_filter_Hz": 1000,
        "control_Hz": 500, "slide_servo_Hz": 100, "slide_servo_target_Hz": 500, "flow_Hz": 50, "range_Hz": 30, "bms_poll_Hz": 20, "ring_status_Hz": 50, "host_Hz": 10, "watchdog_kick_Hz": 1000
    },
    "kill_and_arm": {
        "stage1": "hardware, no firmware: FAULT_N of both ESCs driven low by the flight board (ESC TIM1 break, active low, holds all six gate signals low, 10 k pull-downs hold them if the ESC MCU is in reset); the line is push-pull from the flight board with a 10 k pull-down on the ESC board, so a dead or unpowered flight board also reads as FAULT_N low",
        "stage2": "BMS DFETOFF high if stage 1 lasted more than 20 ms [assumed]",
        "sources": ["external watchdog timeout (WD_KICK stops)", "e-stop loop open (ESTOP_OK low)", "KILL_REQ high from firmware", "arm switch open (ARMSW_OK low)"],
        "arm_gate": "FAULT_N driven high only when ESTOP_OK and ARMSW_OK and watchdog healthy and MOTOR_EN high",
        "esc_rule": "ESC firmware treats FAULT_N low as break held; it must not start the bridge until FAULT_N is high and an arm command has arrived on CAN"
    },
}


def main():
    pm = json.load(open(os.path.join(HERE, "pinmap.json")))
    pw = json.load(open(POWER))
    cov = []
    miss = []
    keys = []
    for sec in ("esc", "rotor"):
        for s in pw[sec]["signals"]:
            keys.append((f"{sec}.{s['name']}", s))
        for a in pw[sec]["adc"]:
            keys.append((f"{sec}.adc.{a['name']}", a))
    for s in pw["power_board"]["signals"]:
        keys.append((f"power_board.{s['name']}", s))
    for s in pw["bms"]["signals"]:
        keys.append((f"bms.{s['name']}", s))
    for key, s in keys:
        c = COVER.get(key)
        if c is None:
            miss.append(key)
            continue
        if isinstance(c, tuple):
            sigs = {x["signal"]: x for x in pm["mcus"][c[0]]["signals"]}
            if c[1] not in sigs:
                miss.append(key + " -> " + str(c))
                continue
            x = sigs[c[1]]
            cov.append({"power_signal": key, "mcu": c[0], "signal": c[1], "pin": x["pin"], "function": x["function"]})
        else:
            cov.append({"power_signal": key, "mcu": None, "served_by": c})
    out = {
        "meta": {
            "file": "hw_interface.json",
            "purpose": "INTERFACE FILE for the firmware engineer: final signal names, directions, nets, pins, peripherals, rates, scaling, bus addresses and boot modes of the flight, ESC, rotor and sensor MCUs of Cephalo-0. Written by hw_interface.py from pinmap.json.",
            "tags": "[kicad-lib] pin-to-function data from the KiCad 7 symbol library (not a datasheet); [recall] unverified memory; [assumed] chosen here; [repo] from another engineer's file. Alternate-function numbers (AF0..AF15) are NOT in this file: read them from the datasheet.",
            "power_interface": "../hw_interface_power.json (67 signals and 10 ADC channels, see coverage below)",
            "changes_for_other_boards": [
                "ESC board: replace the RS-485 transceiver (U10) by a CAN FD transceiver; MCU pins CMD_TX/CMD_RX become FDCAN1_TX/FDCAN1_RX; delete CMD_DE; connector J5 pins 1 and 2 become CAN_H and CAN_L; FAULT_N (J5.3) goes to the MCU twice, to a GPIO (input only: the ESC must NOT drive the line) and to the TIM1 break pin (active low); the 10 k pull-UP on FAULT_N becomes a 10 k pull-DOWN; ESC faults reach the flight board by CAN telemetry, not on this line",
                "ESC MCU: pin map in this file (G431CB); the old stub symbol MCU_ESC has 27 named pins in a different order",
                "rotor board: MCU STM32G071KB (same UFQFPN32 package) instead of STM32G031K8, because the G031K8 has USART2_TX and LPUART1_TX on one pin; USART3 serves servo bus B; the board has no spare GPIO",
                "power board: add two ring-feed switches (eFuse class) from VBUS to the ring brush carriers A and B with EN_RING_A, EN_RING_B, FLT_RING_A, FLT_RING_B on a second 6-pin connector; today J6 has no pin for them"
            ],
        },
        "mcus": pm["mcus"],
        "coverage_of_hw_interface_power": {"total": len(keys), "covered": len(cov), "missing": miss, "rows": cov},
    }
    out.update(NEW)
    json.dump(out, open(os.path.join(HERE, "hw_interface.json"), "w"), indent=1)
    print(f"coverage {len(cov)} of {len(keys)}; missing {miss}")


if __name__ == "__main__":
    main()
