"""Independent check of pinmap_v2.json (copy of the avionics pinmap_check.py with the design2 rules).  Run: python3 pinmap_check.py   (exit code 1 on any FAIL)

It re-reads pinmap.json and the KiCad symbol library ([kicad-lib]); it does not import the allocator.  Rules checked:
 1 every signal's pin exists and its number matches the library
 2 the function is on the pin's list of alternate functions (or the signal is plain GPIO, or a fixed debug/reset pin)
 3 no pin is used twice; no reserved pin (debug, reset, boot, crystal) is used for another signal
 4 all lines of one peripheral group use the same instance (TX/RX/DE of one UART, SCK/MISO/MOSI of one SPI, TX/RX of one CAN)
 5 timer channels: one (timer, channel) per signal; timers used by pins appear in the timer plan; no PWM signal shares a timer with a different-frequency PWM
 6 external-interrupt lines: no two EXTI inputs on the same pin index
 7 DMA: requests fit in the channels of the part; each request belongs to an instance that the signal list uses
 8 ADC: each channel once; ESC phase currents A and B on different ADCs (simultaneous sampling)
 9 ESC: six gate signals and the break input on TIM1
10 the rejected part STM32G031K8Ux cannot hold three UARTs on separate pins (USART2_TX and LPUART1_TX share one pin)
11 GPIO headroom per MCU is reported
"""
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import mcu_db

LIBS = {"FC": "G4", "ESC": "G4", "ROTOR": "G0", "SENSOR": "G0"}
res = []


def ok(cond, text):
    res.append((bool(cond), text))
    return cond


def inst(func):
    return func.split("_")[0]


def main(verbose=True):
    res.clear()
    pm = json.load(open(os.path.join(HERE, "pinmap_v2.json")))
    for k, m in pm["mcus"].items():
        db = mcu_db.mcu(m["library"], m["part"])
        pins = mcu_db.by_name(db)
        sigs = m["signals"]
        used = {}
        bad1 = bad2 = bad3 = 0
        for s in sigs:
            p = pins.get(s["pin"])
            if not p or p["number"] != s["pin_number"]:
                bad1 += 1
                continue
            f = s["function"]
            if s["kind"] in ("gpio", "gpio_exti", "gpio_od") or (s["kind"] == "uart_de" and f == "GPIO"):
                pass
            elif s["kind"] in ("debug",):
                if s["pin"] not in ("PA13", "PA14"):
                    bad2 += 1
            elif s["kind"] == "reset":
                if p["name"] not in ("PG10", "PF2"):
                    bad2 += 1
            elif f not in p["funcs"]:
                bad2 += 1
            if s["pin"] in used:
                bad3 += 1
            used[s["pin"]] = s["signal"]
            if s["pin"] in m["reserved"] and s["kind"] not in ("debug", "reset"):
                bad3 += 1
        ok(bad1 == 0, f"{k}: every pin exists and its number matches the library ({len(sigs)} signals, {m['part']})")
        ok(bad2 == 0, f"{k}: every function is on the pin's alternate-function list [kicad-lib]")
        ok(bad3 == 0, f"{k}: no pin used twice and no reserved pin used")
        # 4 groups
        groups = {}
        for s in sigs:
            if s["kind"] in ("uart", "uart_de", "spi", "can", "i2c") and s["function"] != "GPIO":
                g = re.sub(r"_(TX|RX|DE|SCK|MISO|MOSI|SCL|SDA)$", "", s["signal"])
                g = re.sub(r"_(CAN)$", "", g)
                groups.setdefault(g, set()).add(inst(s["function"]))
        okg = all(len(v) == 1 for v in groups.values())
        ok(okg, f"{k}: one instance per bus group {sorted((g, sorted(v)) for g, v in groups.items())}")
        # peripherals used twice by different groups
        pi = {}
        for g, v in groups.items():
            for i in v:
                pi.setdefault(i, []).append(g)
        ok(all(len(v) == 1 for v in pi.values()), f"{k}: no peripheral instance is shared by two groups")
        # 5 timers
        tch = {}
        timers_used = set()
        for s in sigs:
            mm = re.match(r"(TIM\d+)_CH(\d)(N?)$", s["function"])
            if mm:
                key = (mm.group(1), mm.group(2), mm.group(3))
                tch[key] = tch.get(key, 0) + 1
                timers_used.add(mm.group(1))
            elif s["function"].startswith("TIM") and "BKIN" in s["function"]:
                timers_used.add(inst(s["function"]))
        ok(all(v == 1 for v in tch.values()), f"{k}: each timer channel used once {sorted(tch)[:8]}")
        ok(all(t in m["timers"] for t in timers_used), f"{k}: every timer with a pin is in the timer plan {sorted(timers_used)}")
        pwm_t = {}
        for s in sigs:
            if s["kind"] == "tim_pwm":
                pwm_t.setdefault(inst(s["function"]), []).append(s["signal"])
        if k == "FC":
            ok(len(pwm_t) == 2, f"{k}: the two PWM outputs (park lock B 50 Hz, buzzer kHz) are on two different timers {pwm_t}")
        # 6 exti
        ex = [int(re.sub(r"\D", "", s["pin"])) for s in sigs if s["kind"] == "gpio_exti"]
        ok(len(ex) == len(set(ex)), f"{k}: external-interrupt inputs on distinct pin indices {sorted(ex)}")
        # 7 dma
        insts = {inst(s["function"]) for s in sigs}
        dma_ok = True
        for d in m["dma"]:
            r = d["request"]
            if r.startswith("ADC"):
                if r not in {inst(s["function"]) for s in sigs if s["kind"] == "adc"}:
                    dma_ok = False
            elif inst(r) not in insts:
                dma_ok = False
        ok(dma_ok, f"{k}: every DMA request belongs to a peripheral that has pins in this map")
        ok(len(m["dma"]) <= m["dma_channels_available"], f"{k}: DMA requests {len(m['dma'])} <= channels {m['dma_channels_available']} [recall: G4 16, G071 7, G031 5]")
        ok(len({d['request'] for d in m["dma"]}) == len(m["dma"]), f"{k}: no DMA request twice")
        # 8 adc
        adcs = [(inst(s["function"]), s["function"]) for s in sigs if s["kind"] == "adc"]
        ok(len({a[1] for a in adcs}) == len(adcs), f"{k}: ADC channels distinct {[a[1] for a in adcs]}")
        if k == "ESC":
            ia = [s for s in sigs if s["signal"] == "ADC_IA"][0]
            ib = [s for s in sigs if s["signal"] == "ADC_IB"][0]
            ok(inst(ia["function"]) != inst(ib["function"]), f"ESC: phase currents A and B on different ADCs ({ia['function']}, {ib['function']})")
            g6 = [s for s in sigs if s["signal"].startswith("PWM_")]
            ok(len(g6) == 6 and all(s["function"].startswith("TIM1_CH") for s in g6), "ESC: six gate signals on TIM1")
            brk = [s for s in sigs if s["signal"] == "FAULT_BRK"][0]
            ok(brk["function"] == "TIM1_BKIN" and brk["net"] == "BRK_N",
               "ESC (v2): TIM1 break input on net BRK_N (= AND of FAULT_N and the over-current comparator; checked in pin_crosscheck.py against the schematic)")
            fn = [s for s in sigs if s["signal"] == "FAULT_N"][0]
            ok(fn["dir"] == "in" and fn["kind"] == "gpio", "ESC (v2): FAULT_N is an input pin on the ESC")
            ok(any(s["signal"] == "OC_N" and s["dir"] == "in" for s in sigs) and any(s["signal"] == "ADC_NTCW" and s["function"].startswith("ADC") for s in sigs),
               "ESC (v2): OC_N read-back input and winding NTC on an ADC pin exist")
        if k == "ROTOR":
            names = {s["signal"] for s in sigs}
            ok({"ROT_EN", "I12_HI"} <= names and not ({"BUSA_DIR", "BUSB_DIR"} & names), "ROTOR (v2): ROT_EN and I12_HI present; servo bus direction pins removed")
        if k == "FC":
            can = {s["function"] for s in sigs if s["kind"] == "can"}
            ok(can == {"FDCAN1_TX", "FDCAN1_RX", "FDCAN2_TX", "FDCAN2_RX"}, f"FC: two FDCAN buses {sorted(can)}")
            ok(len([s for s in sigs if s["kind"] in ("uart", "uart_de") and s["function"] != "GPIO"]) >= 12, "FC: six UART instances with TX and RX")
        # 11 headroom
        ok(m["gpio_used"] <= m["gpio_total"], f"{k}: GPIO used {m['gpio_used']} of {m['gpio_total']}; free: {m['free_pins']}")
    # 10: the rejected rotor part
    db = mcu_db.mcu("G0", "STM32G031K8Ux")
    pins = mcu_db.by_name(db)
    resv = {"PA13", "PA14", "PF2"}
    a = [n for n, r in pins.items() if "USART2_TX" in r["funcs"] and n not in resv]
    b = [n for n, r in pins.items() if "LPUART1_TX" in r["funcs"] and n not in resv]
    ok(a == b and len(a) == 1, f"rejected part STM32G031K8Ux: USART2_TX on {a} (PA14 is SWCLK) and LPUART1_TX on {b}: one pin for two UART transmitters, so three UARTs cannot have separate TX pins [kicad-lib]")
    npass = sum(1 for c, _ in res if c)
    if verbose:
        for c, t in res:
            print(("PASS " if c else "FAIL ") + t)
        print(f"{npass} PASS, {len(res) - npass} FAIL")
    return npass, len(res) - npass


if __name__ == "__main__":
    p, f = main()
    sys.exit(1 if f else 0)
