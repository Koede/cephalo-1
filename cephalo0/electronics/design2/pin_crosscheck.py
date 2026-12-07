"""Pin-by-pin cross-check: firmware pin usage against the design2 pin plan and the design2 schematics.  python3 pin_crosscheck.py   (about 1 s; exit code 1 on any FAIL)

Sources (all read from the repo, nothing typed in here):
  FW    firmware/include/cx/pins_gen.h        the pin tables CX_PINS_FC / _ESC / _RO / _SB (generated from the avionics hw_interface.json)
  HAL   firmware/targets/stm32/hal_stm32.c    which CXP_* pins the register-level HAL touches, the UART DE table (0xFF = no DE pin)
  AV1   electronics/design/avionics/pinmap.json   the stage 3/4 pin plan (v1)
  PM2   design2/pinmap_v2.json                the design2 pin plan
  SCH   design2/boards/{esc,rotor,power,bms}/*_circuit.json   the nets of the schematics that the generator wrote
Checks per MCU: (1) FW table equals AV1 (the firmware was generated from the old plan); (2) each FW pin against PM2: same pad and function, or listed in CHANGES with a reason;
(3) each PM2 signal against the SCH nets of the MCU part: the pad carries the net the plan says; (4) structural checks of the safety nets (FAULT_N, BRK_N, OC_N, ROT_EN ...);
(5) HAL use of the changed pins.  Results: pin_crosscheck.json and a printed table.  FAIL = firmware and board disagree and nothing documents it; CHANGE = a documented difference (firmware work item).
"""
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
FW_H = os.path.join(REPO, "cephalo0", "firmware", "include", "cx", "pins_gen.h")
HAL_C = os.path.join(REPO, "cephalo0", "firmware", "targets", "stm32", "hal_stm32.c")
AV1 = os.path.join(REPO, "cephalo0", "electronics", "design", "avionics", "pinmap.json")
PM2 = os.path.join(HERE, "pinmap_v2.json")
TAB = {"FC": "FC", "ESC": "ESC", "RO": "ROTOR", "SB": "SENSOR"}
MCU_PART = {"ESC": ("esc", "U9"), "ROTOR": ("rotor", "U12")}

# documented differences: (mcu, signal) -> reason.  A pad or signal that differs and is NOT here is a FAIL.
CHANGES = {
    ("ESC", "FAULT_N"): "v2: FAULT_N is an INPUT with only a 10 k pull-down (v1 pulled it up: a dead flight board read as RUN); firmware must read LOW = fault",
    ("ESC", "FAULT_BRK"): "v2: PA6 TIM1_BKIN is driven by BRK_N = AND(FAULT_N, OC_N) (external 74-class AND gate); the signal keeps its name, its net is BRK_N",
    ("ESC", "OC_N"): "v2 new: over-current window comparator output (open drain, low = over-current), read by firmware as a flag; also an input of the BRK_N AND gate",
    ("ESC", "ADC_NTCW"): "v2 new: winding NTC on an ADC pin (firmware adds a channel)",
    ("ROTOR", "BUSA_DIR"): "v2 removed: the servo bus is single wire open drain, no direction pin; the HAL already has no DE pin for these buses (UDE = 0xFF)",
    ("ROTOR", "BUSB_DIR"): "v2 removed: as BUSA_DIR",
    ("ROTOR", "ROT_EN"): "v2 new: rotor-enable GPIO (no 9th slip ring); must be raised by firmware before the 12 V and 6 V enables",
    ("ROTOR", "I12_HI"): "v2 new: one-big-servo current flag (12 V rail current above 9.0 A in v3 (was 5.8 A in v2), GPIO input",
    ("FC", "EN_SOL"): "v3 removed: body3 parks A with two seam servos on rotor B, there is no A solenoid; power board J6.6 is GND; the flight board pad PF2 is free",
    ("FC", "PARK_A_IN"): "v3 removed: no A pole pin on the fixed body (body3 changes_for_others.md item 3); the seam pins report by servo position feedback on rotor B bus",
    ("FC", "PARK_A_OUT"): "v3 removed: as PARK_A_IN",
    ("FC", "UV_WARN_N"): "v2 new: under-voltage warning from the power board J8.5 (low = warning), GPIO input",
}


def parse_fw():
    txt = open(FW_H).read()
    out = {}
    for tag, mcu in TAB.items():
        m = re.search(r"CX_PINS_%s\[[A-Z_]+\] = \{(.*?)\n\};" % tag, txt, re.S)
        rows = re.findall(r"\{ '([A-Z])', (\d+), (CXK_\w+), \"(\w+)\", \"([\w\-]+)\" \}", m.group(1))
        out[mcu] = {n: dict(pad=f"P{p}{k}", kind=kind, func=f) for p, k, kind, n, f in rows}
    return out


def parse_hal():
    txt = open(HAL_C).read()
    used = {}
    for tag, mcu in TAB.items():
        used[mcu] = sorted(set(re.findall(r"CXP_%s_([A-Z0-9_]+)" % tag, txt)) - {"COUNT"})
    ude = {}
    for mcu_tag, mcu in (("FC", "FC"), ("ROTOR", "ROTOR")):
        pass
    m = re.search(r"#elif defined\(CX_ROLE_ROTOR\)|CXP_RO_RS485_TX, CXP_RO_BUSA_TX, CXP_RO_BUSB_TX \};\s*static const uint8_t UDE\[\] = \{([^}]*)\}", txt, re.S)
    ro_ude = re.search(r"UTX\[\] = \{ CXP_RO_RS485_TX, CXP_RO_BUSA_TX, CXP_RO_BUSB_TX \};\s*static const uint8_t UDE\[\] = \{([^}]*)\}", txt)
    ude["ROTOR"] = [x.strip() for x in ro_ude.group(1).split(",")] if ro_ude else None
    return used, ude


def sch_nets(board, ref):
    d = json.load(open(os.path.join(HERE, "boards", board, f"{board}_circuit.json")))
    return d["parts"], d["parts"][ref]["nets"]


def main():
    fw = parse_fw()
    hal_used, hal_ude = parse_hal()
    av1 = json.load(open(AV1))["mcus"]
    pm2 = json.load(open(PM2))["mcus"]
    rows, fails, changes = [], [], []

    def add(mcu, sig, check, status, detail):
        rows.append(dict(mcu=mcu, signal=sig, check=check, status=status, detail=detail))
        if status == "FAIL":
            fails.append(rows[-1])
        if status == "CHANGE":
            changes.append(rows[-1])

    for mcu in ("FC", "ESC", "ROTOR", "SENSOR"):
        a1 = {s["signal"]: s for s in av1[mcu]["signals"]}
        p2 = {s["signal"]: s for s in pm2[mcu]["signals"]}
        f = fw[mcu]
        # (1) firmware table against the v1 plan
        for n, r in f.items():
            if n in ("SWDIO", "SWCLK", "NRST"):
                continue
            if n not in a1:
                add(mcu, n, "FW vs AV1", "FAIL", "firmware pin not in the stage 3/4 plan")
            elif a1[n]["pin"] != r["pad"] or a1[n]["function"] != r["func"]:
                add(mcu, n, "FW vs AV1", "FAIL", f"firmware {r['pad']} {r['func']} against plan {a1[n]['pin']} {a1[n]['function']}")
        # (2) firmware against the design2 plan
        for n, r in f.items():
            if n in ("SWDIO", "SWCLK", "NRST"):
                continue
            if n in p2:
                s = p2[n]
                if s["pin"] == r["pad"] and s["function"] == r["func"]:
                    add(mcu, n, "FW vs PM2", "OK", f"{r['pad']} {r['func']}")
                elif (mcu, n) in CHANGES:
                    add(mcu, n, "FW vs PM2", "CHANGE", f"firmware {r['pad']} {r['func']} -> v2 {s['pin']} {s['function']}: {CHANGES[(mcu, n)]}")
                else:
                    add(mcu, n, "FW vs PM2", "FAIL", f"firmware {r['pad']} {r['func']} against v2 {s['pin']} {s['function']}, no documented change")
            elif (mcu, n) in CHANGES:
                add(mcu, n, "FW vs PM2", "CHANGE", f"in the firmware table, not in v2: {CHANGES[(mcu, n)]}")
            else:
                add(mcu, n, "FW vs PM2", "FAIL", "firmware pin missing in the design2 plan and not documented")
        for n, s in p2.items():
            if n not in f:
                st = "CHANGE" if (mcu, n) in CHANGES else "FAIL"
                add(mcu, n, "PM2 vs FW", st, f"v2 pin {s['pin']} {s['function']} is not in the firmware table: " + CHANGES.get((mcu, n), "undocumented"))
        # (3) the schematic nets of the MCU part
        if mcu in MCU_PART:
            board, ref = MCU_PART[mcu]
            parts, nets = sch_nets(board, ref)
            for n, s in p2.items():
                net = nets.get(n)
                if net is None:
                    add(mcu, n, "PM2 vs SCH", "FAIL", f"signal {n} is not a pin of {ref}")
                elif net != s["net"]:
                    add(mcu, n, "PM2 vs SCH", "FAIL", f"plan net {s['net']} against schematic net {net}")
                else:
                    users = [r for r, p in parts.items() if r != ref and net in p["nets"].values()]
                    add(mcu, n, "PM2 vs SCH", "OK" if users else "FAIL", f"{s['pin']} -> net {net} -> {', '.join(users[:6]) if users else 'NO OTHER PART ON THE NET'}")
    # (4) structural checks on the safety nets of the ESC and the rotor board
    eparts, enets = sch_nets("esc", "U9")

    def on_net(parts, net):
        return {r: [pin for pin, nn in p["nets"].items() if nn == net] for r, p in parts.items() if net in p["nets"].values()}
    fn = on_net(eparts, "FAULT_N")
    pull = [r for r, p in eparts.items() if p["type"] == "R" and set(p["nets"].values()) == {"FAULT_N", "GND"}]
    pullup = [r for r, p in eparts.items() if p["type"] == "R" and set(p["nets"].values()) & {"FAULT_N"} and set(p["nets"].values()) & {"V3V3", "V3V3A", "V12", "V5"}]
    drivers = [r for r, p in eparts.items() if p["type"].startswith("GATE") and p["nets"].get("Y") == "FAULT_N"]
    add("ESC", "FAULT_N", "structure", "OK" if pull and not pullup and not drivers else "FAIL",
        f"pull-down resistor(s) {pull}, pull-up resistors {pullup} (must be none), push-pull drivers on the ESC {drivers} (must be none), parts on the net {sorted(fn)}")
    and_g = [r for r, p in eparts.items() if p["type"] == "GATE_AND" and p["nets"].get("Y") == "BRK_N"]
    ok = bool(and_g) and {eparts[and_g[0]]["nets"].get("A"), eparts[and_g[0]]["nets"].get("B")} == {"FAULT_N", "OC_N"}
    add("ESC", "BRK_N", "structure", "OK" if ok else "FAIL", f"BRK_N driven by {and_g}: inputs {[eparts[g]['nets'].get('A') for g in and_g]} {[eparts[g]['nets'].get('B') for g in and_g]} (must be FAULT_N and OC_N)")
    bk = [pin for pin, n in enets.items() if n == "BRK_N"]
    add("ESC", "TIM1_BKIN", "structure", "OK" if bk == ["FAULT_BRK"] and pm2["ESC"]["signals"] and [s for s in pm2["ESC"]["signals"] if s["signal"] == "FAULT_BRK"][0]["function"] == "TIM1_BKIN" else "FAIL",
        f"MCU pins on BRK_N: {bk}; function {[s['function'] for s in pm2['ESC']['signals'] if s['signal'] == 'FAULT_BRK']}")
    adc = [s for s in pm2["ESC"]["signals"] if s["signal"] == "ADC_NTCW"]
    add("ESC", "ADC_NTCW", "structure", "OK" if adc and "ADC" in adc[0]["function"] else "FAIL", f"{adc[0]['pin']} {adc[0]['function']}" if adc else "missing")
    can = [r for r, p in eparts.items() if p["type"].startswith("CAN") or "CAN" in p["type"]]
    add("ESC", "CAN FD", "structure", "OK" if can and enets.get("CAN_TX") == "CMD_TX" and enets.get("CAN_RX") == "CMD_RX" else "FAIL", f"transceiver part(s) {can}; CAN_TX net {enets.get('CAN_TX')}, CAN_RX net {enets.get('CAN_RX')}")
    rparts, rnets = sch_nets("rotor", "U12")
    de = [r for r, p in rparts.items() if "RS485" in p["type"] and p["nets"].get("DE") == "RS485_DE"]
    add("ROTOR", "RS485_DE", "structure", "OK" if de else "FAIL", f"RS-485 transceiver {de} DE and RE tied to RS485_DE")
    rot = on_net(rparts, "ROT_EN")
    add("ROTOR", "ROT_EN", "structure", "OK" if len(rot) >= 3 else "FAIL", f"parts on ROT_EN: {sorted(rot)} (MCU, NOR, pull-down expected)")
    pparts, _ = sch_nets("power", [r for r, p in json.load(open(os.path.join(HERE, "boards", "power", "power_circuit.json")))["parts"].items()][0])
    j8 = [p for r, p in pparts.items() if r == "J8"][0]["nets"]
    fcsig = {s["signal"] for s in pm2["FC"]["signals"]}
    for pin, net in j8.items():
        if net == "GND":
            continue
        add("FC", net, "power board J8 vs FC plan", "OK" if net in fcsig else "FAIL", f"J8.{pin} {net}: FC plan has it: {net in fcsig}")
    # (5) HAL use
    for mcu in ("ESC", "ROTOR", "FC"):
        for n in hal_used[mcu]:
            if n not in fw[mcu]:
                add(mcu, n, "HAL vs FW", "FAIL", "HAL uses a CXP name that the table does not have")
    if hal_ude.get("ROTOR"):
        add("ROTOR", "BUS DE table", "HAL", "OK" if hal_ude["ROTOR"][1:] == ["0xFF", "0xFF"] else "FAIL", f"UDE = {hal_ude['ROTOR']}: servo buses without a DE pin, as the v2 board (no BUSx_DIR)")
    for n in ("BUSA_DIR", "BUSB_DIR"):
        add("ROTOR", n, "HAL use of a removed pin", "OK" if n not in hal_used["ROTOR"] else "FAIL", "not referenced by hal_stm32.c" if n not in hal_used["ROTOR"] else "hal_stm32.c still uses it")
    n_ok = sum(r["status"] == "OK" for r in rows)
    res = dict(n_checks=len(rows), n_ok=n_ok, n_change=len(changes), n_fail=len(fails), rows=rows, firmware_work_items=[dict(mcu=c["mcu"], signal=c["signal"], detail=c["detail"]) for c in changes])
    json.dump(res, open(os.path.join(HERE, "pin_crosscheck.json"), "w"), indent=1)
    print(f"pin_crosscheck: {len(rows)} checks, {n_ok} OK, {len(changes)} CHANGE (documented firmware work items), {len(fails)} FAIL")
    for r in rows:
        if r["status"] != "OK":
            print(f"  {r['status']:6s} {r['mcu']:6s} {r['signal']:12s} [{r['check']}] {r['detail']}")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
