"""Cycle and CPU-load estimate of the three kernels on a Cortex-M4F at 170 MHz.  python3 cycle_estimate.py   (needs out/bench.elf, out/bench.dis from build_fw.sh)

Instructions per call: EXACT for QEMU's model, measured with -icount shift=0 on the mps2-an386 board (Cortex-M4, 25 MHz SysTick = 40 instructions per tick), calibrated with a loop of known length.
Cycles per call: ESTIMATE = instructions x CPI, where CPI is computed from the disassembly of the kernel (all instructions of the function and of the library functions it calls, weighted by the
cycle table below).  The table is the Cortex-M4 timing from memory of the Technical Reference Manual [recall], NOT read from the document:
  data processing 1, single load or store 2, multiple load or store 1 + N, taken branch 3 (not taken 1), call and return 3, integer divide 8,
  VMUL VADD VSUB VCMP VCVT VMOV 1, VMLA VFMA VFMS VNMUL-class fused 3, VLDR VSTR 2, VDIV 14, VSQRT 14.
Low estimate: loads and stores at 1 cycle (consecutive pipelined accesses), fused multiply-add at 1.  High estimate: table above plus 20 percent for flash wait states and the branch
refill that the static weights cannot see.  The truth is between low and high only if the table is right; no hardware was run.
CPU load = cycles x rate / 170 MHz.  Rates from requirements.md.  Interrupt entry (about 12 cycles), DMA set-up and the SPI/CAN drivers are NOT in these numbers: a fixed allowance of 600 cycles per 1 kHz tick
and 250 cycles per 20 kHz ESC tick [assumed] is added in the totals and shown separately.
"""
import json
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
F_CPU = 170e6

CYC = {   # mnemonic prefix -> (table cycles, low cycles)
    "vmul": (1, 1), "vadd": (1, 1), "vsub": (1, 1), "vcmp": (1, 1), "vcmpe": (1, 1), "vcvt": (1, 1), "vmov": (1, 1), "vmrs": (1, 1), "vmsr": (1, 1), "vabs": (1, 1), "vneg": (1, 1),
    "vmla": (3, 1), "vmls": (3, 1), "vfma": (3, 1), "vfms": (3, 1), "vfnma": (3, 1), "vfnms": (3, 1), "vnmul": (1, 1), "vnmla": (3, 1), "vnmls": (3, 1),
    "vldr": (2, 1), "vstr": (2, 1), "vldm": (3, 3), "vstm": (3, 3), "vpush": (4, 4), "vpop": (4, 4),
    "vdiv": (14, 14), "vsqrt": (14, 14),
    "ldr": (2, 1), "str": (2, 1), "ldm": (3, 3), "stm": (3, 3), "push": (3, 3), "pop": (3, 3), "ldrb": (2, 1), "strb": (2, 1), "ldrh": (2, 1), "strh": (2, 1),
    "b": (3, 2), "bl": (3, 3), "bx": (3, 3), "blx": (3, 3), "cbz": (2, 1), "cbnz": (2, 1), "sdiv": (8, 2), "udiv": (8, 2), "tbb": (4, 4), "tbh": (4, 4),
}
BR = ("beq", "bne", "bcs", "bcc", "bmi", "bpl", "bvs", "bvc", "bhi", "bls", "bge", "blt", "bgt", "ble", "bhs", "blo")


def cyc(m):
    base = re.split(r"[.]", m)[0]
    if base in BR:
        return (2, 1)    # conditional: average of taken and not taken [assumed 50 percent taken]
    if base in CYC:
        return CYC[base]
    if m.startswith("b."):
        return (2, 1)
    for k in sorted(CYC, key=len, reverse=True):
        if base.startswith(k) and k.startswith("v"):
            return CYC[k]
    return (1, 1)


def parse_dis(path):
    funcs, cur = {}, None
    for ln in open(path):
        m = re.match(r"^[0-9a-f]{8} <(.+)>:$", ln.strip("\n"))
        if m:
            cur = m.group(1)
            funcs[cur] = []
            continue
        if cur and "\t" in ln:
            parts = ln.split("\t")
            if len(parts) >= 3 and parts[2].strip() and not parts[2].strip().startswith("."):
                funcs[cur].append(parts[2].strip().split()[0])
    return funcs


def cpi(funcs, names):
    n = t = lo = 0
    for fn, ins in funcs.items():
        if any(fn.startswith(x) for x in names):
            for m in ins:
                a, b = cyc(m)
                n += 1
                t += a
                lo += b
    return n, t / max(n, 1), lo / max(n, 1)


def main():
    if not os.path.exists(os.path.join(OUT, "bench.dis")):
        subprocess.check_call([os.path.join(HERE, "build_fw.sh")])
    r = subprocess.run(["qemu-system-arm", "-M", "mps2-an386", "-cpu", "cortex-m4", "-nographic", "-icount", "shift=0,align=off,sleep=off", "-semihosting-config", "enable=on,target=native",
                        "-kernel", os.path.join(OUT, "bench.elf"), "-serial", "mon:stdio"], capture_output=True, text=True, timeout=200)
    insn = {}
    for ln in r.stdout.splitlines():
        m = re.match(r"BENCH (\S+) insn_per_call_x100 (\d+)", ln)
        if m:
            insn[m.group(1)] = int(m.group(2)) / 100.0
    funcs = parse_dis(os.path.join(OUT, "bench.dis"))
    groups = {
        "controller_fly": ["cephalo::ctrl_update"],
        "foc_step": ["cephalo::foc_step"],
        "gyro_chain_run_3axis": ["cephalo::gyro_chain_run", "cephalo::biquad_run"],
        "gyro_chain_set_rotor_hz": ["cephalo::gyro_chain_set_rotor_hz", "cephalo::biquad_notch", "sinf", "cosf", "__kernel_sinf", "__kernel_cosf", "__ieee754_rem_pio2f"],
        "madgwick_update": ["cephalo::madgwick_update"],
        "complementary_update": ["cephalo::complementary_update"],
    }
    rep = {"calibration_insn_per_iteration_expected_2": insn.get("calibration_2_insn_loop"), "kernels": {}}
    for k, names in groups.items():
        n_static, cpi_hi, cpi_lo = cpi(funcs, names)
        i = insn[k]
        hi = i * cpi_hi * 1.2
        lo = i * cpi_lo
        mid = i * cpi_hi
        rep["kernels"][k] = dict(instructions_per_call=i, static_instructions=n_static, cpi_table=round(cpi_hi, 3), cpi_low=round(cpi_lo, 3), cycles_low=round(lo), cycles_table=round(mid), cycles_high=round(hi),
                                 microseconds_at_170MHz_table=round(mid / F_CPU * 1e6, 2))
    K = rep["kernels"]
    # loads
    def load(cycles, hz):
        return cycles * hz / F_CPU
    ALLOW_1K, ALLOW_20K = 600, 250
    flight = {}
    for tag in ("cycles_low", "cycles_table", "cycles_high"):
        c1k = K["gyro_chain_run_3axis"][tag] + K["madgwick_update"][tag] + ALLOW_1K
        c500 = K["controller_fly"][tag] + K["gyro_chain_set_rotor_hz"][tag]
        flight[tag] = dict(load_1kHz_gyro_chain_madgwick_percent=round(100 * load(c1k, 1000), 3), load_500Hz_controller_and_notch_update_percent=round(100 * load(c500, 500), 3),
                           total_percent=round(100 * (load(c1k, 1000) + load(c500, 500)), 3))
    esc = {}
    for tag in ("cycles_low", "cycles_table", "cycles_high"):
        esc[tag] = {f"foc_{hz // 1000}kHz_percent": round(100 * load(K["foc_step"][tag] + ALLOW_20K, hz), 3) for hz in (10000, 20000)}
    rep["flight_mcu_load_percent_at_170MHz"] = flight
    rep["esc_mcu_load_percent_at_170MHz"] = esc
    rep["allowances_cycles"] = dict(per_1kHz_tick=ALLOW_1K, per_20kHz_tick=ALLOW_20K, note="[assumed] interrupt entry and exit, DMA, SPI and CAN drivers")
    rep["provenance"] = {"instructions": "[sim] QEMU icount, exact for QEMU", "cycles": "[calc] from the table in this file, [recall] of the Cortex-M4 TRM, not verified, no hardware"}
    json.dump(rep, open(os.path.join(OUT, "bench_report.json"), "w"), indent=1)
    print(json.dumps(rep, indent=1))


if __name__ == "__main__":
    main()
