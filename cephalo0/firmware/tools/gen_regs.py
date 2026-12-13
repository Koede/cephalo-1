#!/usr/bin/env python3
"""Generate the STM32 register-map headers (targets/stm32/regs/*.h), the interrupt lists (irq_*.h) and the alternate-function table (af_gen.h) from ST's public files.
Nothing is typed by hand and nothing is taken from memory: every macro in the output is copied from one of these files, and the comment on it names the file and the original name.
  vendor/stm32g474xx.h stm32g431xx.h stm32g071xx.h stm32g031xx.h   ST CMSIS device headers (github.com/STMicroelectronics/cmsis_device_g4, _g0)      -> register offsets, field positions and widths, base addresses, IRQ numbers
  vendor/hal_g4_fdcan.c                                              ST HAL driver for FDCAN (github.com/STMicroelectronics/stm32g4xx_hal_driver)   -> message RAM element layout and sizes
  vendor/pins_g*.xml, af_g*.xml                                     ST open pin data (github.com/STMicroelectronics/STM32_open_pin_data)           -> which pin carries which signal, and the AF number
Fetch them with tools/fetch_vendor.sh (SHA256SUMS lists what was used).  Usage:  gen_regs.py [--vendor DIR] [--check]
--check regenerates in memory and compares with the committed files (exit 1 on a difference); it also checks every pin function of hw_interface.json against the pin data.
A register or field that is not in the vendor files is NOT emitted (the driver cannot use it): the list of such items is in the HAL notes of cephalo0-firmware.md."""
import argparse, hashlib, json, os, re, sys
import xml.etree.ElementTree as ET
HERE = os.path.dirname(os.path.abspath(__file__)); FW = os.path.abspath(os.path.join(HERE, ".."))
REPO = os.path.abspath(os.path.join(FW, ".."))
DEVS = ["G474", "G431", "G071", "G031"]
FAM = {"G474": "G4", "G431": "G4", "G071": "G0", "G031": "G0"}
ROLE_DEV = {"FC": "G474", "ESC": "G431", "RO": "G071", "SB": "G031"}
HDR = {d: f"stm32{d.lower()}xx.h" for d in DEVS}
# group -> (struct types, field prefix, register allow-list or None = all, instance regex)
GROUPS = {
  "usart": (["USART_TypeDef"], "USART", None, r"^(USART\d|UART\d|LPUART\d)$"),
  "fdcan": (["FDCAN_GlobalTypeDef", "FDCAN_Config_TypeDef"], "FDCAN", None, r"^(FDCAN\d|FDCAN_CONFIG)$"),
  "spi":   (["SPI_TypeDef"], "SPI", None, r"^SPI\d$"),
  "i2c":   (["I2C_TypeDef"], "I2C", None, r"^I2C\d$"),
  "adc":   (["ADC_TypeDef", "ADC_Common_TypeDef"], "ADC", None, r"^(ADC\d|ADC\d*_COMMON|ADC)$"),
  "tim":   (["TIM_TypeDef"], "TIM", None, r"^TIM(1|2|3|4|5|6|14)$"),
  "gpio":  (["GPIO_TypeDef"], "GPIO", None, r"^GPIO[A-G]$"),
  "rcc":   (["RCC_TypeDef"], "RCC", ["CR", "ICSCR", "CFGR", "PLLCFGR", "CCIPR", "CCIPR2", "AHB1ENR", "AHB2ENR", "AHBENR", "IOPENR", "APB1ENR1", "APB1ENR2", "APB2ENR", "APBENR1", "APBENR2", "CSR", "CRRCR"], r"^RCC$"),
  "sys":   (["FLASH_TypeDef", "IWDG_TypeDef", "PWR_TypeDef"], None, None, r"^(FLASH|IWDG|PWR)$"),
}
SYS_PREFIX = {"FLASH_TypeDef": "FLASH", "IWDG_TypeDef": "IWDG", "PWR_TypeDef": "PWR"}
PWR_REGS = ["CR1", "CR2", "CR3", "SR1", "SR2", "CR5"]

def sha(path): return hashlib.sha256(open(path, "rb").read()).hexdigest()

def parse_header(path):
    txt = open(path, encoding="utf-8", errors="replace").read()
    defs = {}
    for m in re.finditer(r"^#define\s+(\w+)\s+(.*?)\s*(?:/\*!?<?\s*(.*?)\s*\*/)?\s*$", txt, re.M):
        defs.setdefault(m.group(1), (m.group(2).strip(), (m.group(3) or "").strip()))
    structs = {}
    for m in re.finditer(r"typedef struct\s*\{(.*?)\}\s*(\w+);", txt, re.S):
        mem, off = [], 0
        for line in m.group(1).split("\n"):
            line = re.sub(r"/\*.*?\*/", "", line).strip()
            mm = re.match(r"(?:__IO|__IM|__OM|__IOM|volatile|const|\s)*(uint8_t|uint16_t|uint32_t)\s+(\w+)(?:\[(\w+)\])?\s*;", line)
            if not mm: continue
            sz = {"uint8_t": 1, "uint16_t": 2, "uint32_t": 4}[mm.group(1)]; cnt = int(mm.group(3), 0) if mm.group(3) else 1
            off = (off + sz - 1) // sz * sz
            if not mm.group(2).startswith("RESERVED"): mem.append((mm.group(2), off, sz, cnt))
            off += sz * cnt
        structs[m.group(2)] = (mem, off)
    inst = {}
    for m in re.finditer(r"^#define\s+(\w+)\s+\(\(\s*(\w+)\s*\*\s*\)\s*(\w+)\s*\)", txt, re.M):
        inst[m.group(1)] = (m.group(2), m.group(3))
    irq = []
    em = re.search(r"typedef enum\s*\{(.*?)\}\s*IRQn_Type;", txt, re.S)
    for m in re.finditer(r"^\s*(\w+)_IRQn\s*=\s*(-?\d+)", em.group(1), re.M): irq.append((m.group(1), int(m.group(2))))
    return dict(defs=defs, structs=structs, inst=inst, irq=irq, sha=sha(path), name=os.path.basename(path))

_cache = {}
def ev(h, name):
    """value of a #define as an int (resolves other defines)"""
    if name in _cache.get(id(h), {}): return _cache[id(h)][name]
    expr = h["defs"][name][0]
    expr = re.sub(r"\(uint32_t\)|\(uint16_t\)|\(uint8_t\)", "", expr)
    expr = re.sub(r"\b(0x[0-9A-Fa-f]+|\d+)(UL|U|L)\b", r"\1", expr)
    def rep(m):
        t = m.group(0)
        return str(ev(h, t)) if t in h["defs"] else t
    expr = re.sub(r"\b[A-Za-z_]\w*\b", lambda m: rep(m) if not m.group(0).startswith("0x") else m.group(0), expr)
    v = int(eval(expr, {"__builtins__": {}}, {}))
    _cache.setdefault(id(h), {})[name] = v
    return v

def group_items(h, g):
    """-> (instances {name: base}, regs {reg: (offset, types)}, fields {(reg, field): (pos, wid, desc)})"""
    types, prefix, allow, inst_re = GROUPS[g]
    regs, fields, insts = {}, {}, {}
    for t in types:
        if t not in h["structs"]: continue
        pref = SYS_PREFIX.get(t, prefix)
        for (n, off, sz, cnt) in h["structs"][t][0]:
            if g == "rcc" and n not in allow: continue
            if t == "PWR_TypeDef" and n not in PWR_REGS: continue
            regs[(pref, n)] = (off, sz, cnt)
    for name, (t, base) in h["inst"].items():
        if t in types and re.match(inst_re, name): insts[name] = ev(h, base)
    for (pref, n) in regs:
        pat = re.compile(r"^%s_%s_(\w+?)_Pos$" % (re.escape(pref), re.escape(n)))
        for dn in h["defs"]:
            m = pat.match(dn)
            if not m: continue
            f = m.group(1); pos = ev(h, dn)
            msk = h["defs"].get(f"{pref}_{n}_{f}_Msk")
            if not msk: continue
            val = ev(h, f"{pref}_{n}_{f}_Msk"); wid = val                      # the mask itself (a few fields are split in two parts, e.g. OC1M and MMS: bit 16 / 25 belongs to the field)
            desc = h["defs"].get(f"{pref}_{n}_{f}", ("", ""))[1]
            fields[(pref, n, f)] = (pos, wid, desc)
    return insts, regs, fields

def cond(devs):
    s = set(devs)
    if s == set(DEVS): return None
    if s == {"G474", "G431"}: return "CX_FAM_G4"
    if s == {"G071", "G031"}: return "CX_FAM_G0"
    return " || ".join(f"defined(CX_DEV_{d})" for d in DEVS if d in s) if len(s) > 1 and False else " || ".join(f"defined(CX_DEV_{d})" for d in DEVS if d in s)

def emit_group(g, hs):
    per = {d: group_items(hs[d], g) for d in DEVS}
    out = []
    items = {}                                                    # key -> {value: [devs]} ; value = (text)
    order = []
    def add(key, text, devs_val):
        if key not in items: items[key] = {}; order.append(key)
        items[key].setdefault(text, []).append(devs_val)
    for d in DEVS:
        insts, regs, fields = per[d]
        for n, base in sorted(insts.items(), key=lambda kv: kv[1]):
            add(("0inst", n), f"#define CX_{n}_BASE 0x{base:08X}u  /* CMSIS {n}_BASE */", d)
        for (pref, n), (off, sz, cnt) in sorted(regs.items(), key=lambda kv: (kv[1][0], kv[0])):
            tail = f" (array of {cnt}, {sz * 8}-bit entries)" if cnt > 1 else ("" if sz == 4 else f" ({sz * 8}-bit)")
            add(("1reg", pref, n), f"#define {pref}_{n}_OFF 0x{off:02X}u  /* CMSIS {pref}_TypeDef.{n}{tail} */", d)
        for (pref, n, f), (pos, wid, desc) in sorted(fields.items(), key=lambda kv: (per[d][1][(kv[0][0], kv[0][1])][0], kv[1][0], kv[0])):
            ds = f"{desc}; " if desc else ""
            add(("2fld", pref, n, f), f"#define {pref}_{n}_{f}_Pos {pos}u\n#define {pref}_{n}_{f}_Msk 0x{wid:08X}u  /* {ds}CMSIS {pref}_{n}_{f} */", d)
    # emit: keep order of first appearance (device order), group by condition
    for key in order:
        variants = items[key]
        for text, devs in variants.items():
            c = cond(devs) if len(variants) > 1 or set(devs) != set(DEVS) else None
            if c is None: out.append(text)
            else: out.append(f"#if {c}\n{text}\n#endif")
    return out

def emit_irq(d, h):
    pos = [(n, i) for n, i in h["irq"] if i >= 0]
    ln = " \\\n  ".join(f"X({n}, {i})" for n, i in pos)
    mx = max(i for _, i in pos)
    return ("/* GENERATED by tools/gen_regs.py from %s IRQn_Type [web: ST CMSIS device header, sha256 %s].  Do not edit.\n"
            "   Vector table slot = 16 + IRQ number.  X(name, number): the handler is <name>_IRQHandler. */\n#pragma once\n#define CX_IRQ_COUNT %du\n#define CX_IRQ_LIST(X) \\\n  %s\n") % (h["name"], h["sha"][:16], mx + 1, ln)

def fdcan_hal_consts(path):
    """numeric values of the message RAM layout and element masks of ST's HAL (comments stripped, expressions evaluated here, so nothing is copied by eye)"""
    txt = open(path, encoding="utf-8", errors="replace").read()
    txt = re.sub(r"/\*.*?\*/", "", txt, flags=re.S)
    defs = {m.group(1): m.group(2).strip() for m in re.finditer(r"^#define\s+((?:SRAMCAN_|FDCAN_ELEMENT_MASK_)\w+)\s+(.+)$", txt, re.M)}
    def val(n):
        e = re.sub(r"\(uint32_t\)", "", defs[n]); e = re.sub(r"\b(0x[0-9A-Fa-f]+|\d+)U\b", r"\1", e)
        e = re.sub(r"\b(SRAMCAN_\w+)\b", lambda m: str(val(m.group(1))), e)
        return int(eval(e, {"__builtins__": {}}, {}))
    out = ["/* message RAM layout of one FDCAN instance and the element word masks: evaluated from ST's HAL driver (hal_g4_fdcan.c, sha256 %s); no other public file lists them.  Element sizes in bytes, FIFOs counted in elements. */" % sha(path)[:16]]
    for n in defs: out.append(f"#define CX_{n} 0x{val(n):X}u  /* HAL {n} */")
    return out

def pin_data(dev):
    ns = {"n": "http://dummy.com"}
    af = {}
    root = ET.parse(os.path.join(VENDOR, f"af_{dev.lower()}.xml")).getroot()
    for p in root.iter():
        if p.tag.endswith("GPIO_Pin") and p.get("Name"):
            pin = p.get("Name").split(" ")[0].split("-")[0]       # "PA12 [PA10]" -> PA12 (G0: the pad can be remapped by SYSCFG, see the notes)
            for s in p:
                if s.tag.endswith("PinSignal"):
                    v = [x.text for x in s.iter() if x.tag.endswith("PossibleValue")]
                    m = re.match(r"GPIO_AF(\d+)_", v[0]) if v else None
                    if m: af[(pin, s.get("Name"))] = (int(m.group(1)), v[0])
    sig = {}
    root = ET.parse(os.path.join(VENDOR, f"pins_{dev.lower()}.xml")).getroot()
    for p in root.findall("n:Pin", ns): sig[p.get("Name").split(" ")[0].split("-")[0]] = {s.get("Name") for s in p.findall("n:Signal", ns)}
    return af, sig

def pins_of_role(role):
    t = open(os.path.join(FW, "include", "cx", "pins_gen.h")).read()
    m = re.search(r"CX_PINS_%s\[[^\]]*\] = \{(.*?)\n\};" % role, t, re.S)
    return re.findall(r"\{ '(.)', (\d+), (\w+), \"([^\"]*)\", \"([^\"]*)\" \}", m.group(1))

def emit_af():
    out = ["/* GENERATED by tools/gen_regs.py.  Alternate-function number of every pin of hw_interface.json, from ST's open pin data [web: STM32_open_pin_data, files in vendor/SHA256SUMS].",
           "   0xFF = no alternate function (plain GPIO, analog input, reset default such as SWD, or NRST).  Index = logical pin id of pins_gen.h (include that first).  Do not edit. */",
           "#pragma once", "#include <stdint.h>", "#define CX_AF_NONE 0xFFu"]
    problems = []
    for role, dev in ROLE_DEV.items():
        af, sig = pin_data(dev); rows = pins_of_role(role); vals = []; cm = []
        for port, pin, kind, name, fn in rows:
            pn = f"P{port}{pin}"
            if fn in ("GPIO", "NRST") or fn.startswith("ADC") or fn.startswith("SYS_"):
                if pn not in sig: problems.append(f"{role} {name}: pin {pn} does not exist on {dev}")
                elif fn.startswith("ADC") and fn not in sig[pn]: problems.append(f"{role} {name}: {pn} has no {fn} on {dev}")
                vals.append("CX_AF_NONE"); cm.append(f"{name} {pn} {fn}"); continue
            if fn not in sig.get(pn, set()): problems.append(f"{role} {name}: {pn} does not carry {fn} on {dev}")
            a = af.get((pn, fn))
            if a is None: problems.append(f"{role} {name}: no AF number for {pn} {fn}"); vals.append("CX_AF_NONE"); cm.append(f"{name} {pn} {fn} ??"); continue
            vals.append(str(a[0])); cm.append(f"{name} {pn} {fn} = {a[1]}")
        out.append(f"/* {role}: {dev} */")
        out.append(f"static const uint8_t CX_AF_{role}[] = {{ " + ", ".join(vals) + " };")
        out.append("/* " + "; ".join(cm) + " */")
    return out, problems


def grab_macro(txt, name):
    """the text of a (multi-line) #define, from the 'define' line up to the last line without a trailing backslash"""
    m = re.search(r"^#define\s+%s\b.*$" % re.escape(name), txt, re.M)
    if not m: raise SystemExit("macro %s not found in the vendor file" % name)
    lines = [m.group(0)]; pos = m.end()
    while lines[-1].rstrip().endswith("\\"):
        nl = txt.index("\n", pos + 1) if txt.find("\n", pos + 1) >= 0 else len(txt)
        lines.append(txt[pos + 1:nl]); pos = nl
    return "\n".join(lines)

def emit_st_ref(vendor, h474):
    """tests/st_ref_gen.h: ST's own dead-time macro and flash-latency / PLL limits, copied from the vendor files, for the host tests to compare against hw_calc.c and the register model"""
    tim = open(os.path.join(vendor, "ll_g4_tim.h"), encoding="utf-8", errors="replace").read()
    u4 = open(os.path.join(vendor, "ll_g4_utils.c"), encoding="utf-8", errors="replace").read()
    u0 = open(os.path.join(vendor, "ll_g0_utils.c"), encoding="utf-8", errors="replace").read()
    out = ["/* GENERATED by tools/gen_regs.py (tools/gen_regs.py --check verifies it).  ST reference values for the host tests, copied from public ST files [web]:",
           f"   ll_g4_tim.h sha256 {sha(os.path.join(vendor, 'll_g4_tim.h'))[:16]}   ll_g4_utils.c sha256 {sha(os.path.join(vendor, 'll_g4_utils.c'))[:16]}   ll_g0_utils.c sha256 {sha(os.path.join(vendor, 'll_g0_utils.c'))[:16]}",
           "   Used only by tests/test_hw.c and tests/regmodel.c; not part of any firmware image.  Do not edit. */", "#pragma once", "#include <stdint.h>"]
    for n in ["LL_TIM_CLOCKDIVISION_DIV1", "LL_TIM_CLOCKDIVISION_DIV2", "LL_TIM_CLOCKDIVISION_DIV4"]:
        m = re.search(r"^#define\s+%s\s+(\w+)" % n, tim, re.M); v = m.group(1)
        out.append(f"#define {n} {str(ev(h474, v)) + 'U' if v in h474['defs'] else v}  /* ll_g4_tim.h: {n} = {v} */")
    for n in ["DT_DELAY_1", "DT_DELAY_2", "DT_DELAY_3", "DT_DELAY_4", "DT_RANGE_1", "DT_RANGE_2", "DT_RANGE_3", "DT_RANGE_4"]: out.append(grab_macro(tim, n))
    out.append(grab_macro(tim, "TIM_CALC_DTS")); out.append(grab_macro(tim, "__LL_TIM_CALC_DEADTIME"))
    for pre, txt, names in (("ST_G4_", u4, ["UTILS_PLLVCO_INPUT_MIN", "UTILS_PLLVCO_INPUT_MAX", "UTILS_PLLVCO_OUTPUT_MIN", "UTILS_PLLVCO_OUTPUT_MAX", "UTILS_SCALE1_LATENCY1_BOOST_FREQ", "UTILS_SCALE1_LATENCY2_BOOST_FREQ", "UTILS_SCALE1_LATENCY3_BOOST_FREQ", "UTILS_SCALE1_LATENCY4_BOOST_FREQ", "UTILS_SCALE1_LATENCY5_BOOST_FREQ", "UTILS_SCALE1_LATENCY1_FREQ", "UTILS_SCALE1_LATENCY2_FREQ", "UTILS_SCALE1_LATENCY3_FREQ", "UTILS_SCALE1_LATENCY4_FREQ", "UTILS_SCALE1_LATENCY5_FREQ"]),
                            ("ST_G0_", u0, ["UTILS_PLLVCO_INPUT_MIN", "UTILS_PLLVCO_INPUT_MAX", "UTILS_PLLVCO_OUTPUT_MIN", "UTILS_PLLVCO_OUTPUT_MAX", "UTILS_SCALE1_LATENCY1_FREQ", "UTILS_SCALE1_LATENCY2_FREQ", "UTILS_SCALE1_LATENCY3_FREQ"])):
        for n in names:
            m = re.search(r"^#define\s+%s\s+(\d+U)" % n, txt, re.M)
            out.append(f"#define {pre}{n[6:]} {m.group(1)}  /* {'ll_g4_utils.c' if pre == 'ST_G4_' else 'll_g0_utils.c'}: {n} */")
    return "\n".join(out) + "\n"

def build(vendor):
    global VENDOR; VENDOR = vendor
    hs = {d: parse_header(os.path.join(vendor, HDR[d])) for d in DEVS}
    files = {}
    srcs = "\n".join(f"   {hs[d]['name']} sha256 {hs[d]['sha'][:16]}" for d in DEVS)
    for g in GROUPS:
        body = emit_group(g, hs)
        if g == "fdcan": body += fdcan_hal_consts(os.path.join(vendor, "hal_g4_fdcan.c")) + [f"#define CX_SRAMCAN_BASE 0x{ev(hs['G474'], 'SRAMCAN_BASE'):08X}u  /* stm32g474xx.h: SRAMCAN_BASE; the G431 header has the same value (checked by the generator) */"]
        if g == "fdcan": assert ev(hs["G431"], "SRAMCAN_BASE") == ev(hs["G474"], "SRAMCAN_BASE")
        head = (f"/* GENERATED by tools/gen_regs.py.  Register map of {g.upper()} for STM32G474, G431, G071, G031.  Do not edit by hand.\n"
                f"   Source of every line: ST CMSIS device header (public, github.com/STMicroelectronics/cmsis_device_g4 and _g0) [web], named in the comment on the line:\n{srcs}\n"
                f"   Name_Pos = position of the lowest bit, Name_Msk = mask of the field, Name_OFF = register offset, CX_<inst>_BASE = base address.  A line inside #if exists on those devices only.\n"
                f"   Fields are listed only if they are in the vendor header; fields the vendor header lacks are not guessed.  UNTESTED ON SILICON. */\n#pragma once\n#include \"../hw_dev.h\"\n")
        files[f"regs/{g}.h"] = head + "\n".join(body) + "\n"
    for d in DEVS: files[f"regs/irq_{d.lower()}.h"] = emit_irq(d, hs[d])
    files["regs/irq_dev.h"] = ("/* GENERATED by tools/gen_regs.py.  IRQN_<name> constants of the selected device (the lists come from the CMSIS device headers [web]).  Do not edit. */\n#pragma once\n#include \"../hw_dev.h\"\n"
        + "".join(("#if" if i == 0 else "#elif") + f" defined(CX_DEV_{d})\n#include \"irq_{d.lower()}.h\"\n" for i, d in enumerate(DEVS)) + "#endif\n#define CX_X(n, i) IRQN_##n = i,\nenum { CX_IRQ_LIST(CX_X) };\n#undef CX_X\n")
    files["../../tests/st_ref_gen.h"] = emit_st_ref(vendor, hs["G474"])
    af, problems = emit_af(); files["regs/af_gen.h"] = "\n".join(af) + "\n"
    return files, problems

if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--vendor", default=os.path.join(FW, "vendor")); ap.add_argument("--check", action="store_true")
    a = ap.parse_args()
    files, problems = build(a.vendor)
    for p in problems: print("PIN PROBLEM:", p)
    base = os.path.join(FW, "targets", "stm32")
    if a.check:
        bad = 0
        for n, t in files.items():
            p = os.path.normpath(os.path.join(base, n))
            if not os.path.exists(p) or open(p).read() != t: print("DIFFERS:", n); bad += 1
        print("gen_regs --check:", "OK, %d files identical, %d pin functions checked, %d problems" % (len(files), sum(len(pins_of_role(r)) for r in ROLE_DEV), len(problems)) if not bad and not problems else "FAIL")
        sys.exit(1 if bad or problems else 0)
    os.makedirs(os.path.join(base, "regs"), exist_ok=True)
    for n, t in files.items(): open(os.path.normpath(os.path.join(base, n)), "w").write(t)
    print("wrote", len(files), "files;", len(problems), "pin problems")
