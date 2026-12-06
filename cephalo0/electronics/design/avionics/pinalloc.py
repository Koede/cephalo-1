"""Pin allocation for the four MCUs of Cephalo-0: flight (FC), ESC (one design, two boards), rotor board (one design, two boards), sensor board.

Run:  python3 pinalloc.py     -> pinmap.json
Then: python3 pinmap_check.py -> independent verification of pinmap.json

How it works.  Each signal names the peripheral functions it may use (for example "USART2_TX").  The candidate pins of a function come from the KiCad 7 symbol
library on this machine (mcu_db.py, tag [kicad-lib]).  A backtracking search with the most-constrained signal first gives every signal its own pin.
Instances (which USART, which timer) are chosen by hand below, because they are design decisions (DMA, rates, which pins stay free).
The alternate-function NUMBER (AF0 to AF15) is not in the KiCad library and is not in pinmap.json: take it from the datasheet table when writing the init code.
"""
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import mcu_db

MCUS = {
    "FC": dict(lib="G4", part="STM32G474VETx", role="flight computer (fixed body)", boards=["flight"],
               why="Cortex-M4F 170 MHz with single-precision FPU, 512 KB flash, 128 KB RAM, 3 FDCAN, 6 UART, 3 SPI, 4 I2C, 5 ADC, 86 GPIO in LQFP100 [kicad-lib description and function lists]"),
    "ESC": dict(lib="G4", part="STM32G431CBTx", role="ESC motor controller (one per rotor)", boards=["esc_A", "esc_B"],
                why="Cortex-M4F 170 MHz, advanced timer TIM1 with 3 complementary pairs and break inputs, 2 ADC, 1 FDCAN, 128 KB flash, 32 KB RAM, LQFP48 [kicad-lib]"),
    "ROTOR": dict(lib="G0", part="STM32G071KBUx", role="rotor-board MCU (one per rotor)", boards=["rotor_A", "rotor_B"],
                  why="Cortex-M0+ 64 MHz, 128 KB flash, 36 KB RAM, USART1 to USART4 and LPUART1, same UFQFPN32 5 x 5 mm package as the G031K8 now on the rotor board, so the board footprint does not change [kicad-lib]",
                  rejected=[dict(part="STM32G031K8Ux", lib="G0")]),
    "SENSOR": dict(lib="G0", part="STM32G031K8Ux", role="sensor-board MCU (mast end)", boards=["sensor"],
                   why="same part as the rotor board: one firmware toolchain, one spare type; 2 SPI, 1 I2C, 1 UART needed [kicad-lib]"),
}

# reserved pin names per library family (cannot be used for signals)
RESERVED = {
    "G4": {"PA13": "SWDIO", "PA14": "SWCLK", "PG10": "NRST", "PB8": "BOOT0 (G4 default): must be low at reset",
           "PF0": "HSE crystal in", "PF1": "HSE crystal out", "PC14": "LSE (weak drive)", "PC15": "LSE (weak drive)", "PC13": "weak drive pin, not used"},
    "G0": {"PA13": "SWDIO", "PA14": "SWCLK and BOOT0 (G0 default)", "PF2": "NRST"},
}

GPIO = "GPIO"


def S(name, net, dirn, kind, funcs, **meta):
    d = dict(name=name, net=net, dir=dirn, kind=kind, funcs=funcs if isinstance(funcs, list) else [funcs])
    d.update(meta)
    return d


def uart(prefix, inst, net_prefix, dirn_note="", de=True, rate="", pair=None, **meta):
    out = [S(f"{prefix}_TX", f"{net_prefix}_TX", "out", "uart", f"{inst}_TX", rate=rate, **meta),
           S(f"{prefix}_RX", f"{net_prefix}_RX", "in", "uart", f"{inst}_RX", rate=rate, **meta)]
    if de:
        out.append(S(f"{prefix}_DE", f"{net_prefix}_DE", "out", "uart_de", [f"{inst}_DE", GPIO], rate=rate, **meta))
    return out


def gpio(name, net, dirn, **meta):
    return S(name, net, dirn, meta.pop("kind", "gpio"), GPIO, **meta)


def adc(name, net, insts, **meta):
    return S(name, net, "in", "adc", [f"{i}_IN{k}" for i in insts for k in range(1, 20)], **meta)


def tim(name, net, dirn, kind, inst, **meta):
    return S(name, net, dirn, kind, [f"{inst}_CH{k}" for k in range(1, 5)], **meta)


def spec():
    fc = []
    fc += [S("IMU1_SCK", "IMU1_SCK", "out", "spi", "SPI1_SCK", rate="up to 10 MHz"), S("IMU1_MISO", "IMU1_MISO", "in", "spi", "SPI1_MISO"),
           S("IMU1_MOSI", "IMU1_MOSI", "out", "spi", "SPI1_MOSI"), gpio("IMU1_CS", "IMU1_CS", "out", note="chip select, software"),
           tim("IMU1_INT", "IMU1_INT", "in", "tim_capture", "TIM2", note="data-ready, input capture on the 32-bit timer: time stamp of every sample", rate="2 kHz")]
    fc += [S("BARO_SCL", "BARO_SCL", "bidir", "i2c", "I2C1_SCL", rate="400 kHz"), S("BARO_SDA", "BARO_SDA", "bidir", "i2c", "I2C1_SDA")]
    fc += [S("BMS_SCL", "BMS_SCL", "bidir", "i2c", "I2C2_SCL", rate="100 kHz"), S("BMS_SDA", "BMS_SDA", "bidir", "i2c", "I2C2_SDA"),
           gpio("BMS_ALERT", "BMS_ALERT", "in", kind="gpio_exti", note="BMS J3.3; HIGH = discharge switch open or not yet closed [repo hw_interface_power.json]")]
    fc += [S("ESCA_CAN_TX", "ESCA_TXD", "out", "can", "FDCAN1_TX", rate="1 Mbit/s nominal, 4 Mbit/s data"), S("ESCA_CAN_RX", "ESCA_RXD", "in", "can", "FDCAN1_RX"),
           S("ESCB_CAN_TX", "ESCB_TXD", "out", "can", "FDCAN2_TX", rate="1 Mbit/s nominal, 4 Mbit/s data"), S("ESCB_CAN_RX", "ESCB_RXD", "in", "can", "FDCAN2_RX"),
           gpio("ESCA_FLT_RD", "ESCA_FAULT_N", "in", note="read-back of ESC A FAULT_N"), gpio("ESCB_FLT_RD", "ESCB_FAULT_N", "in", note="read-back of ESC B FAULT_N")]
    fc += [gpio("WD_KICK", "WD_KICK", "out", note="toggle at 1 kHz from the control tick"), gpio("WD_ARM", "WD_ARM_N", "out", note="active low: low arms the external watchdog after boot; 10 k pull-up keeps it disarmed in reset"),
           gpio("KILL_REQ", "KILL_REQ", "out", note="firmware kill request (high = kill)"), gpio("MOTOR_EN_REQ", "MOTOR_EN", "out", note="firmware part of the arming gate"),
           gpio("KILL_RD", "KILL_STATE", "in", note="state of the hardware kill chain (high = FAULT_N released, motors enabled)"),
           gpio("ESTOP_RD", "ESTOP_OK", "in", note="e-stop loop closed"), gpio("ARMSW_RD", "ARMSW_OK", "in", note="arm switch closed")]
    fc += uart("RINGA", "USART2", "RINGA", rate="1 Mbit/s", note="RS-485 to rotor board A through the ring set A")
    fc += uart("RINGB", "USART3", "RINGB", rate="1 Mbit/s", note="RS-485 to rotor board B through the ring set B")
    fc += [gpio("EN_RING_A", "EN_RING_A", "out", note="ring-feed switch A (request to the power board)"), gpio("EN_RING_B", "EN_RING_B", "out"),
           gpio("FLT_RING_A", "FLT_RING_A", "in"), gpio("FLT_RING_B", "FLT_RING_B", "in")]
    fc += [S("STEER_TX", "STEER_TX", "out", "uart", "LPUART1_TX", rate="1 Mbit/s"), S("STEER_RX", "STEER_RX", "in", "uart", "LPUART1_RX"),
           S("STEER_DIR", "STEER_DIR", "out", "uart_de", ["LPUART1_DE", GPIO], note="tri-state buffer enable, as on the rotor board"),
           gpio("EN_S1", "EN_S1", "out", note="power board J6.4"), gpio("EN_S2", "EN_S2", "out", note="power board J6.5"),
           gpio("FLT_S1", "FLT_S1", "in", note="power board J6.8"), gpio("FLT_S2", "FLT_S2", "in", note="power board J6.9")]
    fc += [gpio("EN_SOL", "EN_SOL", "out", note="power board J6.6, pulse only"), gpio("EN_LOCKB", "EN_LOCKB", "out", note="power board J6.7"),
           gpio("FLT_LOCKB", "FLT_LOCKB", "in", note="power board J6.10"),
           tim("LOCKB_PWM", "LOCKB_PWM", "out", "tim_pwm", "TIM3", note="50 Hz servo signal for park lock B"),
           gpio("PARK_A_IN", "PARK_A_IN", "in"), gpio("PARK_A_OUT", "PARK_A_OUT", "in"), gpio("PARK_B_IN", "PARK_B_IN", "in"), gpio("PARK_B_OUT", "PARK_B_OUT", "in")]
    fc += [tim("ROT_IDX_A", "ROT_IDX_A", "in", "tim_capture", "TIM5", note="index pulse of rotor A encoder, one per turn"),
           tim("ROT_IDX_B", "ROT_IDX_B", "in", "tim_capture", "TIM5", note="index pulse of rotor B encoder")]
    fc += [S("RADIO_TX", "RADIO_TX", "out", "uart", "UART4_TX", rate="416.7 kbaud [recall CRSF]"), S("RADIO_RX", "RADIO_RX", "in", "uart", "UART4_RX")]
    fc += [S("COMP_TX", "COMP_TX", "out", "uart", "USART1_TX", rate="921.6 kbaud"), S("COMP_RX", "COMP_RX", "in", "uart", "USART1_RX"),
           gpio("COMP_EN", "COMP_EN", "out", note="5 V load switch of the compute board"), gpio("CAM_EN", "CAM_EN", "out", note="5 V load switch of the camera"),
           gpio("COMP_PG", "COMP_PG", "in", note="high = compute 5 V rail present (divider on the switched output)"), gpio("CAM_PG", "CAM_PG", "in", note="high = camera 5 V rail present"), gpio("COMP_HB", "COMP_HB", "in", note="heartbeat from the compute board")]
    fc += uart("SENS", "UART5", "SENS", rate="1 Mbit/s", de=True, note="RS-485 to the sensor board up the mast")
    fc += [adc("ADC_IIN", "ADC_IIN", ["ADC1"], scale="power board J6.11: 0.1 V/A, zero at Vcc/2"), adc("ADC_V12S", "V12_S", ["ADC1"], scale="ratio 0.25"),
           adc("ADC_V5S", "V5_S", ["ADC1"], scale="ratio 0.5"), adc("ADC_VBUS", "VBUS_S", ["ADC1", "ADC2"], scale="47k/4k7 ratio 0.0909"),
           adc("ADC_BMS_TEMP", "TEMP_FET", ["ADC2"], scale="NTC 10k to the BMS 3.3 V"), adc("ADC_NTC_FC", "NTC_FC", ["ADC2"], scale="NTC 10k to 3V3")]
    fc += [gpio("LED_STATUS", "LED_ST", "out"), gpio("LED_ARM", "LED_ARM", "out"), gpio("LED_ERR", "LED_ERR", "out"),
           tim("BUZZER", "BUZZER", "out", "tim_pwm", "TIM4", note="piezo, 2 to 4 kHz")]
    fc += [gpio("SB_PWR_EN", "SB_PWR_EN", "out", note="load switch of the sensor-board 5 V")]
    fc += [S("SWDIO", "SWDIO", "bidir", "debug", "SYS_JTMS-SWDIO", fixed="PA13"), S("SWCLK", "SWCLK", "in", "debug", "SYS_JTCK-SWCLK", fixed="PA14"),
           S("NRST", "NRST", "bidir", "reset", "NRST", fixed="PG10")]

    esc = []
    esc += [S("PWM_AH", "PWM_AH", "out", "tim_pwm", "TIM1_CH1", rate="20 kHz centre aligned"), S("PWM_AL", "PWM_AL", "out", "tim_pwm", "TIM1_CH1N"),
            S("PWM_BH", "PWM_BH", "out", "tim_pwm", "TIM1_CH2"), S("PWM_BL", "PWM_BL", "out", "tim_pwm", "TIM1_CH2N"),
            S("PWM_CH", "PWM_CH", "out", "tim_pwm", "TIM1_CH3"), S("PWM_CL", "PWM_CL", "out", "tim_pwm", "TIM1_CH3N")]
    esc += [gpio("FAULT_N", "FAULT_N", "in", note="read-back of the line the flight board drives (push-pull, high = run); the ESC board pull-down holds it low when the flight board is dead; same net as FAULT_BRK"),
            S("FAULT_BRK", "FAULT_N", "in", "tim_break", "TIM1_BKIN", note="TIM1 break input on the same net as FAULT_N: forces all six gate signals low in hardware"),
            gpio("BMS_ALERT", "BMS_ALERT", "in")]
    esc += [S("CAN_TX", "CMD_TX", "out", "can", "FDCAN1_TX", rate="1 Mbit/s nominal, 4 Mbit/s data"), S("CAN_RX", "CMD_RX", "in", "can", "FDCAN1_RX")]
    esc += [S("ENC_SCK", "ENC_SCK", "out", "spi", "SPI3_SCK"), S("ENC_MISO", "ENC_MISO", "in", "spi", "SPI3_MISO"), S("ENC_MOSI", "ENC_MOSI", "out", "spi", "SPI3_MOSI"),
            gpio("ENC_CS", "ENC_CS", "out"),
            S("ENC_A", "ENC_A", "in", "tim_encoder", "TIM4_CH1", note="timer in encoder mode"), S("ENC_B", "ENC_B", "in", "tim_encoder", "TIM4_CH2"),
            gpio("ENC_I", "ENC_I", "in", kind="gpio_exti")]
    esc += [adc("ADC_IA", "IA", ["ADC1"], scale="0.02 V/A, zero 2048"), adc("ADC_IB", "IB", ["ADC2"], scale="0.02 V/A, zero 2048"),
            adc("ADC_IC", "IC", ["ADC1"], scale="0.02 V/A, zero 2048"), adc("ADC_VBUS", "VBUS_S", ["ADC2"], scale="ratio 0.0909"),
            adc("ADC_V12", "V12_S", ["ADC2"], scale="ratio 0.25"), adc("ADC_NTC", "NTC_S", ["ADC1", "ADC2"], scale="NTC 10k")]
    esc += [S("SWDIO", "SWDIO", "bidir", "debug", "SYS_JTMS-SWDIO", fixed="PA13"), S("SWCLK", "SWCLK", "in", "debug", "SYS_JTCK-SWCLK", fixed="PA14"),
            S("NRST", "NRST", "bidir", "reset", "NRST", fixed="PG10")]

    rot = []
    rot += uart("RS485", "USART1", "RS485", rate="1 Mbit/s", note="ring-side RS-485")
    rot += [S("BUSA_TX", "BUSA_TX", "out", "uart", "USART2_TX", rate="1 Mbit/s"), S("BUSA_RX", "BUSA_RX", "in", "uart", "USART2_RX"), gpio("BUSA_DIR", "BUSA_DIR", "out"),
            S("BUSB_TX", "BUSB_TX", "out", "uart", "USART3_TX", rate="1 Mbit/s"), S("BUSB_RX", "BUSB_RX", "in", "uart", "USART3_RX"), gpio("BUSB_DIR", "BUSB_DIR", "out")]
    rot += [gpio(n, n, "out") for n in ("EN_12A", "EN_12B", "EN_6A", "EN_6B")]
    rot += [gpio(n, n, "in") for n in ("FLT_12A", "FLT_12B", "FLT_6A", "FLT_6B")]
    rot += [adc("ADC_I12", "ADC_I12", ["ADC1"], scale="0.1 V/A zero Vcc/2"), adc("ADC_VIN", "VIN_S", ["ADC1"], scale="ratio 0.0909"),
            adc("ADC_V12", "V12_S", ["ADC1"], scale="ratio 0.25"), adc("ADC_NTC", "NTC_S", ["ADC1"], scale="NTC 10k")]
    rot += [gpio(f"LOCK{k}", f"LOCK{k}", "in") for k in range(1, 7)]
    rot += [S("SWDIO", "SWDIO", "bidir", "debug", "SYS_JTMS-SWDIO", fixed="PA13"), S("SWCLK", "SWCLK", "in", "debug", "SYS_JTCK-SWCLK", fixed="PA14"),
            S("NRST", "NRST", "bidir", "reset", "NRST", fixed="PF2")]

    sen = []
    sen += [S("IMU2_SCK", "IMU2_SCK", "out", "spi", "SPI1_SCK"), S("IMU2_MISO", "IMU2_MISO", "in", "spi", "SPI1_MISO"), S("IMU2_MOSI", "IMU2_MOSI", "out", "spi", "SPI1_MOSI"),
            gpio("IMU2_CS", "IMU2_CS", "out"), gpio("IMU2_INT", "IMU2_INT", "in", kind="gpio_exti")]
    sen += [S("FLOW_SCK", "FLOW_SCK", "out", "spi", "SPI2_SCK"), S("FLOW_MISO", "FLOW_MISO", "in", "spi", "SPI2_MISO"), S("FLOW_MOSI", "FLOW_MOSI", "out", "spi", "SPI2_MOSI"),
            gpio("FLOW_CS", "FLOW_CS", "out"), gpio("FLOW_MOTION", "FLOW_MOTION", "in", kind="gpio_exti"), gpio("FLOW_RST", "FLOW_RST", "out")]
    sen += [S("TOF_SCL", "TOF_SCL", "bidir", "i2c", "I2C1_SCL", rate="400 kHz"), S("TOF_SDA", "TOF_SDA", "bidir", "i2c", "I2C1_SDA"),
            gpio("TOF_INT", "TOF_INT", "in", kind="gpio_exti"), gpio("TOF_XSHUT", "TOF_XSHUT", "out")]
    sen += uart("LINK", "USART1", "LINK", rate="1 Mbit/s", note="RS-485 to the flight board")
    sen += [S("SWDIO", "SWDIO", "bidir", "debug", "SYS_JTMS-SWDIO", fixed="PA13"), S("SWCLK", "SWCLK", "in", "debug", "SYS_JTCK-SWCLK", fixed="PA14"),
            S("NRST", "NRST", "bidir", "reset", "NRST", fixed="PF2")]
    return {"FC": fc, "ESC": esc, "ROTOR": rot, "SENSOR": sen}


def func_aliases(f):
    """SWD functions in the KiCad library are named SYS_JTMS-SWDIO and SYS_JTCK-SWCLK."""
    return f


def allocate(mcu_key, sigs, override=None):
    m = dict(MCUS[mcu_key])
    if override:
        m.update(override)
    db = mcu_db.mcu(m["lib"], m["part"])
    pins = mcu_db.by_name(db)
    gpio_pins = {n: r for n, r in pins.items() if re.fullmatch(r"P[A-H]\d+", n)}
    reserved = dict(RESERVED[m["lib"]])
    if mcu_key == "FC":
        reserved["PB3"] = "SWO (trace) kept free on the flight board"
    free = {n: r for n, r in gpio_pins.items() if n not in reserved}
    assign = {}
    used = set()

    def cands(sg):
        if "fixed" in sg:
            return [sg["fixed"]] if sg["name"] != "NRST" else [sg["fixed"]]
        out = []
        for f in sg["funcs"]:
            if f == GPIO:
                continue
            for n, r in free.items():
                if f in r["funcs"] and n not in out:
                    out.append(n)
        if GPIO in sg["funcs"]:
            # plain GPIO: the pins with the fewest alternate functions first, so the rich pins stay free for peripherals
            rest = sorted((n for n in free if n not in out), key=lambda n: (len(free[n]["funcs"]), n))
            out += rest
        return out

    order = sorted(sigs, key=lambda sg: (len(cands(sg)) if GPIO not in sg["funcs"] else 10 ** 6, sg["name"]))
    # exti index uniqueness
    def exti_ok(sg, pn, assign):
        if sg.get("kind") not in ("gpio_exti",) and not (sg.get("kind") == "tim_capture"):
            return True
        idx = int(re.sub(r"\D", "", pn))
        for other, op in assign.items():
            osg = by[other]
            if osg.get("kind") in ("gpio_exti",) and int(re.sub(r"\D", "", op)) == idx:
                return False
        return True

    by = {sg["name"]: sg for sg in sigs}
    sol = {}

    def tim_func(sg, pn):
        for f in sg["funcs"]:
            if re.fullmatch(r"TIM\d+_CH\dN?", f) and f in pins[pn]["funcs"]:
                return f
        return None

    def tim_ok(sg, pn):
        f = tim_func(sg, pn)
        if f is None:
            return True
        return all(tim_func(by[o], op) != f for o, op in sol.items())

    def bt(i):
        if i == len(order):
            return True
        sg = order[i]
        for pn in cands(sg):
            if "fixed" not in sg and pn in used:
                continue
            if "fixed" in sg:
                sol[sg["name"]] = pn
                if bt(i + 1):
                    return True
                del sol[sg["name"]]
                return False
            if not exti_ok(sg, pn, sol):
                continue
            if not tim_ok(sg, pn):
                continue
            sol[sg["name"]] = pn
            used.add(pn)
            if bt(i + 1):
                return True
            used.discard(pn)
            del sol[sg["name"]]
        return False

    ok = bt(0)
    if not ok:
        raise RuntimeError(f"{mcu_key}: no allocation found")
    out = []
    for sg in sigs:
        pn = sol[sg["name"]]
        rec = pins.get(pn) or {}
        func = None
        for f in sg["funcs"]:
            if f != GPIO and f in rec.get("funcs", []):
                func = f
                break
        if sg["name"] == "NRST":
            func = "NRST"
        if func is None:
            func = "GPIO"
        periph = re.match(r"([A-Z]+\d*[A-Z]*\d*)_", func).group(1) if func not in ("GPIO", "NRST") and "_" in func else func
        if func.startswith("SYS_"):
            periph = "SYS"
        r = dict(signal=sg["name"], net=sg["net"], dir=sg["dir"], kind=sg["kind"], pin=pn, pin_number=rec.get("number"), function=func, peripheral=periph)
        for k in ("rate", "note", "scale"):
            if k in sg:
                r[k] = sg[k]
        out.append(r)
    return dict(part=m["part"], library=m["lib"], package=db["footprint"], description=db["description"], role=m["role"], boards=m["boards"],
                why=m["why"], reserved=reserved, signals=out, gpio_total=len(gpio_pins), gpio_used=len([s for s in out if s["pin"] in gpio_pins]),
                free_pins=sorted(n for n in free if n not in {s["pin"] for s in out}))


DMA_PLAN = {
    "FC": [("SPI1_RX", "IMU1 read, highest priority"), ("SPI1_TX", "IMU1 write"), ("USART1_RX", "compute link"), ("USART1_TX", "compute link"),
           ("USART2_RX", "ring A"), ("USART2_TX", "ring A"), ("USART3_RX", "ring B"), ("USART3_TX", "ring B"), ("UART4_RX", "radio"),
           ("UART5_RX", "sensor board"), ("UART5_TX", "sensor board"), ("LPUART1_RX", "steering servo bus"), ("LPUART1_TX", "steering servo bus"),
           ("ADC1", "slow monitors, scan"), ("I2C2_RX", "BMS"), ("I2C2_TX", "BMS")],
    "ESC": [("ADC1", "phase currents, triggered by TIM1 TRGO"), ("ADC2", "phase currents and bus, simultaneous mode"), ("SPI3_RX", "encoder"), ("SPI3_TX", "encoder")],
    "ROTOR": [("USART1_RX", "ring RS-485"), ("USART1_TX", "ring RS-485"), ("USART2_RX", "servo bus A"), ("USART2_TX", "servo bus A"),
              ("USART3_RX", "servo bus B"), ("USART3_TX", "servo bus B"), ("ADC1", "monitors")],
    "SENSOR": [("SPI1_RX", "IMU2 (writes by polling)"), ("SPI2_RX", "flow (writes by polling)"), ("USART1_RX", "link"), ("USART1_TX", "link")],
}
DMA_CHANNELS = {"FC": 16, "ESC": 16, "ROTOR": 7, "SENSOR": 5}     # [recall] G4: DMA1 + DMA2 with 8 channels each; G031: DMA1 with 5 channels; G071: 7 channels

TIMER_PLAN = {
    "FC": {"TIM2": "32-bit time stamp, capture of IMU1_INT", "TIM5": "32-bit, capture of ROT_IDX_A and ROT_IDX_B", "TIM3": "LOCKB_PWM 50 Hz",
           "TIM4": "BUZZER", "TIM6": "1 kHz control tick (no pins)", "TIM7": "spare (no pins)"},
    "ESC": {"TIM1": "PWM 20 kHz and break", "TIM4": "encoder interface", "TIM6": "speed loop 2 kHz (no pins)", "TIM7": "spare"},
    "ROTOR": {"TIM14": "servo serialisation tick (no pins)", "TIM16": "spare"},
    "SENSOR": {"TIM14": "sample tick (no pins)", "TIM16": "spare"},
}


def main():
    sp = spec()
    res = {"meta": {"file": "pinmap.json",
                    "tags": "pin-to-function data is [kicad-lib] (KiCad 7 symbol library, generated from ST data, not a datasheet); instance choices are decisions of this design; AF numbers are not included",
                    "how": "pinalloc.py (search) then pinmap_check.py (independent check)"},
           "mcus": {}}
    for k, sigs in sp.items():
        r = allocate(k, sigs)
        rej = []
        for o in MCUS[k].get("rejected", []):
            try:
                allocate(k, sigs, override=o)
                rej.append(dict(part=o["part"], result="feasible"))
            except RuntimeError:
                # name the signals whose only candidate pin is shared
                m0 = dict(MCUS[k]); m0.update(o)
                pins0 = mcu_db.by_name(mcu_db.mcu(m0["lib"], m0["part"]))
                only = {}
                for sg in sigs:
                    if GPIO in sg["funcs"] or "fixed" in sg:
                        continue
                    c = tuple(n for n, rr in pins0.items() if any(f in rr["funcs"] for f in sg["funcs"]) and n not in RESERVED[m0["lib"]])
                    if len(c) == 1:
                        only.setdefault(c[0], []).append(sg["name"] + "=" + "/".join(sg["funcs"]))
                clash = {p: v for p, v in only.items() if len(v) > 1}
                rej.append(dict(part=o["part"], result="no allocation", clash_on_single_pin=clash))
        r["rejected_options"] = rej
        r["dma"] = [dict(request=a, use=b) for a, b in DMA_PLAN[k]]
        r["dma_channels_available"] = DMA_CHANNELS[k]
        r["timers"] = TIMER_PLAN[k]
        res["mcus"][k] = r
    json.dump(res, open(os.path.join(HERE, "pinmap.json"), "w"), indent=1)
    for k, r in res["mcus"].items():
        print(k, r["part"], r["package"], "signals", len(r["signals"]), "gpio used", r["gpio_used"], "of", r["gpio_total"])


if __name__ == "__main__":
    main()
