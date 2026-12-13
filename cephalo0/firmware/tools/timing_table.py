#!/usr/bin/env python3
"""Task timing table: instruction counts measured on QEMU (tests/icount_main.c) times an assumed CPI, divided by an assumed clock, against the scheduler period.
usage: python3 tools/timing_table.py        (needs build/qemu-m4 and build/qemu-m0 built, see README; takes about 20 s)
Fidelity: INSTRUCTION counts of the compiled code against the memory-backed host HAL.  CPI, clock and flash wait states are not measured here: CPI 2.0 [assumed], clocks [recall].
Real register access, DMA, interrupt entry and VFP/flash stalls are not in the numbers; a DWT cycle counter run on the board replaces this table."""
import subprocess, re, os
root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CPI = 2.0
ROLES = [("Flight STM32G474 (M4F)", "build/qemu-m4/qicount_flight.elf", 170e6, {"att_update": None, "ctrl_update": None, "ring_parser_feed": None, "fsm_feed": None,
          "flight_task_ctrl": 2000, "flight_task_fsm": 10000, "flight_task_att": 1000, "flight_task_imu": 500, "flight_task_comm": 250}),
         ("ESC STM32G431 (M4F)", "build/qemu-m4/qicount_esc.elf", 170e6, {"esc_task_fast": 100, "esc_task_speed": 500, "esc_task_comm": 100, "esc_task_telem": 2000, "esc_task_slow": 1000}),
         ("Rotor STM32G071 (M0+, soft float)", "build/qemu-m0/qicount_rotor.elf", 64e6, {"rotor_task_fast": 100, "rotor_task_slow": 1000, "rotor_task_ring": 50, "rotor_task_wd": 10000}),
         ("Sensor board STM32G031 (M0+, soft float)", "build/qemu-m0/qicount_sensor.elf", 64e6, {"sb_task_link": 100, "sb_task_imu": 1000, "sb_task_flow": 20000, "sb_task_range": 33333})]
out = []
for name, elf, clk, per in ROLES:
    txt = subprocess.run(["qemu-system-arm", "-M", "mps2-an386", "-cpu", "cortex-m4", "-nographic", "-icount", "shift=0", "-semihosting-config", "enable=on,target=native", "-kernel", os.path.join(root, elf)],
                         capture_output=True, text=True, timeout=120).stdout
    out.append("\n%s, clock %.0f MHz [recall], CPI %.1f [assumed]\n" % (name, clk / 1e6, CPI))
    out.append("| task | period us | instructions per call [sim] | time per call us | load % |\n|---|---|---|---|---|\n")
    tot = 0.0
    for m in re.finditer(r"ICOUNT (\S+)(?: (.*?))? (\d+) instructions per call", txt):
        task, rest, n = m.group(1), m.group(2) or "", int(m.group(3)); us = n * CPI / clk * 1e6; p = per.get(task, "not periodic")
        if isinstance(p, int): load = us / p * 100.0; tot += load; out.append("| %s %s | %d | %d | %.2f | %.2f |\n" % (task, rest, p, n, us, load))
        else: out.append("| %s %s | - | %d | %.2f | - |\n" % (task, rest, n, us))
    out.append("| total of the periodic tasks listed | | | | %.1f |\n" % tot)
print("".join(out))
