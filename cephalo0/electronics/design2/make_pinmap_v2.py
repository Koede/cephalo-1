"""Makes pinmap_v2.json from the avionics pinmap (baseline/pinmap_avionics_v1.json) with the design2 changes.  Run: python3 make_pinmap_v2.py
Changes (each is also in hw_interface_changes_avionics.json):
  ESC   FAULT_BRK stays on PA6 (TIM1_BKIN) but its net is now BRK_N = AND(FAULT_N, OC_OK), not FAULT_N itself.
        + OC_N     PB10  read-back of the window comparator (low = over-current seen)   [new]
        + ADC_NTCW PB14  ADC1_IN5, motor winding NTC                                    [new]
  ROTOR BUSA_DIR / BUSB_DIR (PC14, PC15) removed: the servo bus is open-drain on TX with a pull-up, no direction pin (the firmware HAL already has no DIR for the buses).
        + ROT_EN  PC14  out  rotor enable: MCU decides when the 12 V servo buck runs (default off by pull-down)   [new]
        + I12_HI  PC15  in   hardware flag: 12 V servo rail current above the one-big-servo level                [new]
  FC    + UV_WARN_N PB15 in  under-voltage warning from the power board (low = pack loaded voltage below 27 V)    [new]
design2 v3 (stage 7, 2026-12-06, body3 park and pose-sense):
  FC    - EN_SOL (PF2), PARK_A_IN (PE9), PARK_A_OUT (PF10) removed: body3 has no A solenoid and no A pole pin on the fixed body; power board J6.6 is now GND; the three pads are free.
        PARK_B_IN / PARK_B_OUT stay (suggested reuse: Hall on the bracket and a magnet in the B pin, not drawn in body3); LOCKB_PWM / EN_LOCKB / FLT_LOCKB stay for the B pin servo.
  ROTOR LOCK1..LOCK6 are now bolt-in Hall inputs (body3 pose_sense.json), active low with a 100 k pull-up on the board; I12_HI threshold 9.0 A (budget 8.5 A, was 5.8 A); bus pull-up 1 k.
Pin numbers are read from the KiCad symbol library through mcu_db (not typed).
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import mcu_db


def pn(m, name):
    db = mcu_db.mcu(m["library"], m["part"])
    return mcu_db.by_name(db)[name]["number"]


def sig(m, signal, net, d, kind, pin, function, note=""):
    s = dict(signal=signal, net=net, dir=d, kind=kind, pin=pin, pin_number=pn(m, pin), function=function, peripheral=function.split("_")[0] if function != "GPIO" else "GPIO")
    if note:
        s["note"] = note
    return s


def main():
    pm = json.load(open(os.path.join(HERE, "baseline", "pinmap_avionics_v1.json")))
    pm["meta"] = {"file": "pinmap_v2.json", "tags": "pin-to-function data is [kicad-lib] (KiCad 7 symbol library, not a datasheet); instance choices are decisions of this design; changes against the avionics pinmap are marked 'v2' in the notes",
                  "how": "make_pinmap_v2.py (this file) then pinmap_check.py (independent check) then pin_crosscheck.py (firmware and schematics)"}
    # ---- ESC
    e = pm["mcus"]["ESC"]
    for s in e["signals"]:
        if s["signal"] == "FAULT_BRK":
            s["net"] = "BRK_N"
            s["note"] = "v2: TIM1 break input. Net BRK_N = AND(FAULT_N, OC_OK): low when the flight board drives FAULT_N low, when FAULT_N is pulled low by the dead flight board, or when the over-current window comparator trips. Forces all six gate signals low in hardware"
        if s["signal"] == "FAULT_N":
            s["note"] = "v2: read-back of the line the flight board drives (push-pull, high = run); ESC board 10 k pull-down only, so a dead flight board reads as FAULT; INPUT only on the ESC"
        if s["signal"] == "ADC_NTC":
            s["note"] = "board NTC on the FET field (v1 name kept)"
    e["signals"].append(sig(e, "OC_N", "OC_N", "in", "gpio", "PB10", "GPIO", "v2: read-back of the over-current window comparator (low = a phase current beyond +-60 A was seen on a low-side sample); the break already acted in hardware"))
    e["signals"].append(sig(e, "ADC_NTCW", "NTC_W", "in", "adc", "PB14", "ADC1_IN5", "v2: motor winding NTC (10 k class, divider to V3V3 on the ESC board, wire in the motor harness)"))
    e["gpio_used"] += 2
    e["free_pins"] = [p for p in e["free_pins"] if p not in ("PB10", "PB14")]
    # ---- ROTOR
    r = pm["mcus"]["ROTOR"]
    r["signals"] = [s for s in r["signals"] if s["signal"] not in ("BUSA_DIR", "BUSB_DIR")]
    for s in r["signals"]:
        if s["signal"] in ("BUSA_TX", "BUSB_TX"):
            s["note"] = "v2: servo bus, TX through an open-drain buffer onto the single-wire bus (1 k pull-up, s7b), RX reads the bus and hears its own bytes (echo); no direction pin"
        if s["signal"].startswith("LOCK") and s["signal"][4:].isdigit():
            s["note"] = "v3: bolt-in Hall switch input (body3 pose_sense.json): open drain, low = bolt in the jaw; 100 k pull-up, 1 k series, 10 nF at the pin on the rotor board; open wire reads high = not in"
    r["signals"].append(sig(r, "ROT_EN", "ROT_EN", "out", "gpio", "PC14", "GPIO", "v2: rotor enable: high = the 12 V servo buck may run (AND with the ring under-voltage comparator); 100 k pull-down, default off"))
    r["signals"].append(sig(r, "I12_HI", "I12_HI", "in", "gpio_exti", "PC15", "GPIO", "v2/v3: hardware flag from a comparator on the 12 V rail current amplifier: high = rail current above 9.0 A (v3: the 8.5 A torque-limited budget plus 0.5 A; v2 5.8 A, one big servo)"))
    # ---- FC
    f = pm["mcus"]["FC"]
    f["signals"].append(sig(f, "UV_WARN_N", "UV_WARN_N", "in", "gpio_exti", "PB15", "GPIO", "v2: power board J8: low = loaded pack voltage below the 27 V warning; falls about 5 V before the BMS trip"))
    f["gpio_used"] += 1
    f["free_pins"] = [p for p in f["free_pins"] if p != "PB15"]
    # ---- v3: park changes from body3
    gone = [s for s in f["signals"] if s["signal"] in ("EN_SOL", "PARK_A_IN", "PARK_A_OUT")]
    f["signals"] = [s for s in f["signals"] if s["signal"] not in ("EN_SOL", "PARK_A_IN", "PARK_A_OUT")]
    f["gpio_used"] -= len(gone)
    f["free_pins"] = sorted(set(f["free_pins"]) | {g["pin"] for g in gone})
    for s in f["signals"]:
        if s["signal"] in ("PARK_B_IN", "PARK_B_OUT"):
            s["note"] = "v3: pin-in / pin-out of the B park pin: Hall switch on the bracket and a magnet in the pin (body3 suggestion, not drawn there), active low, pull-up on the flight board [assumed]; the bus servo position is the other source"
        if s["signal"] in ("EN_LOCKB", "FLT_LOCKB", "LOCKB_PWM"):
            s["note"] = "v3: park pin B servo (SCS0009 class on the steering bus, or a PWM micro servo): 5 V from power board J5 through the eFuse U7 (1.5 A)"
    json.dump(pm, open(os.path.join(HERE, "pinmap_v2.json"), "w"), indent=1)
    print("pinmap_v2.json written; ESC free", e["free_pins"], "ROTOR signals", len(r["signals"]), "FC free", f["free_pins"])


if __name__ == "__main__":
    main()
