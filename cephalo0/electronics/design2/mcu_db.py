"""Pin and alternate-function database read from the KiCad 7 symbol libraries installed on this machine (/usr/share/kicad/symbols).

Source tag: [kicad-lib] = the KiCad symbol library (generated from ST data by the KiCad library team).  It is NOT an ST datasheet.  It says which
functions a pin CAN carry (names like USART2_TX).  It does not give the alternate-function number (AF0..AF15), and it does not give DMA or
timer-channel limits.  The check in pinmap_check.py uses it for 'can this pin carry this function' and uses own tables (marked [recall]) for the rest.
"""
import os
import re
from functools import lru_cache

SYMDIR = "/usr/share/kicad/symbols"
LIBS = {"G4": "MCU_ST_STM32G4", "G0": "MCU_ST_STM32G0"}


def _blocks(text):
    """name -> (extends or None, body text) for each top-level symbol."""
    out = {}
    for m in re.finditer(r'\n  \(symbol "([^"]+)"( \(extends "([^"]+)"\))?', text):
        out[m.group(1)] = (m.start(), m.group(3))
    names = sorted(out.items(), key=lambda kv: kv[1][0])
    bodies = {}
    for i, (nm, (st, ext)) in enumerate(names):
        en = names[i + 1][1][0] if i + 1 < len(names) else len(text)
        bodies[nm] = (ext, text[st:en])
    return bodies


@lru_cache(maxsize=None)
def _load(lib):
    with open(os.path.join(SYMDIR, LIBS[lib] + ".kicad_sym")) as f:
        return _blocks(f.read())


PIN_RE = re.compile(r'\(pin (\w+) \w+ \(at [^)]*\) \(length [^)]*\)(?: hide)?\s*\(name "([^"]+)"[^\n]*\n\s*\(number "([^"]+)"[^\n]*\n((?:\s*\(alternate "[^"]+" \w+ \w+\)\n)*)')


@lru_cache(maxsize=None)
def mcu(lib, name):
    """returns dict: part, package, description, pins{number: {name, type, funcs[]}}"""
    bodies = _load(lib)
    ext, body = bodies[name]
    props = dict(re.findall(r'\(property "([^"]+)" "([^"]*)"', body))
    base = body
    if ext:
        base = bodies[ext][1]
        props.update({k: v for k, v in re.findall(r'\(property "([^"]+)" "([^"]*)"', base) if k not in props})
        props.update(dict(re.findall(r'\(property "([^"]+)" "([^"]*)"', body)))
    pins = {}
    for m in PIN_RE.finditer(base):
        et, nm, num, alts = m.groups()
        funcs = re.findall(r'\(alternate "([^"]+)"', alts)
        pins[num] = {"name": nm, "etype": et, "funcs": funcs}
    return {"part": name, "footprint": props.get("Footprint", ""), "description": props.get("ki_description", ""), "pins": pins}


def by_name(db):
    """pin name (PA0, VDD ...) -> record with number"""
    out = {}
    for num, p in db["pins"].items():
        nm = p["name"]
        alias = ""
        if "/" in nm:                      # remapped pads such as PA9/NC or PA11/PA9 (G0 SYSCFG pin remap): the first name is the pad
            nm, alias = nm.split("/", 1)
        out.setdefault(nm, dict(p, number=num, alias=alias))
    return out


def peripherals(db):
    c = {}
    for p in db["pins"].values():
        for f in p["funcs"]:
            m = re.match(r"((?:LP)?U?S?ART\d|UART\d|LPUART\d|FDCAN\d|SPI\d|I2C\d|TIM\d+|ADC\d|COMP\d|OPAMP\d|DAC\d|USB|SAI\d|QUADSPI|I2S\d)", f)
            if m:
                c.setdefault(m.group(1), set()).add(f)
    return c


if __name__ == "__main__":
    for lib, nm in [("G4", "STM32G474RETx"), ("G4", "STM32G431CBTx"), ("G0", "STM32G031K8Ux"), ("G0", "STM32G071KBUx"), ("G4", "STM32G431KBUx")]:
        db = mcu(lib, nm)
        per = peripherals(db)
        print(nm, db["footprint"], len(db["pins"]), "pins;", db["description"])
        print("   UART:", sorted(k for k in per if "ART" in k), " FDCAN:", sorted(k for k in per if "FDCAN" in k),
              " SPI:", sorted(k for k in per if k.startswith("SPI")), " I2C:", sorted(k for k in per if k.startswith("I2C")))
        print("   TIM:", sorted(k for k in per if k.startswith("TIM")), " ADC:", sorted(k for k in per if k.startswith("ADC")))
