"""Net lists for the real-pin MCU blocks, read from pinmap_v2.json (so the schematic and the pin plan cannot drift apart).
mcu_nets(key, mcu_key, supply) -> (nets dict for Circuit.add, tuple of pads left open)
 supply: dict with the nets for the supply pins, e.g. {"VDD": "V3V3", "VSS": "GND", "VDDA": "V3V3A", ...}; any pin name starting with such a key is mapped.
 extra: {pin name: net} overrides (for pads that are not in the pin plan but are wired, for example PB8 BOOT0).
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
DESIGN2 = os.path.dirname(HERE)
if DESIGN2 not in sys.path:
    sys.path.insert(0, DESIGN2)


def pinmap():
    return json.load(open(os.path.join(DESIGN2, "pinmap_v2.json")))


def mcu_nets(key, mcu_key, supply, extra=None, drop=()):
    from lib.partdefs import PARTS
    pm = pinmap()["mcus"][mcu_key]
    nets = {s["signal"]: s["net"] for s in pm["signals"] if s["signal"] not in drop}
    pdef = PARTS[key]
    nc = []
    for pin in pdef.pins:
        if pin in nets:
            continue
        if extra and pin in extra:
            nets[pin] = extra[pin]
            continue
        base = pin.split("@")[0]
        if base in supply:
            nets[pin] = supply[base]
        elif base.startswith("P"):
            nc.append(pin)
        else:
            raise RuntimeError(f"unhandled MCU pin {pin} of {key}")
    for d in drop:                      # signals dropped from the part (simulation variants): their pins are open
        if d in pdef.pins:
            nc.append(d)
    return nets, tuple(nc)
