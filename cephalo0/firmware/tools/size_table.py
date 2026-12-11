#!/usr/bin/env python3
"""Image size and fit table for the four cross images (flight, ESC, rotor, sensor board).  usage: python3 tools/size_table.py   (after building build/m4f and build/m0plus)
Flash and RAM limits are from memory of the STM32G4/G0 families [recall], not from a datasheet; they are also the LENGTHs in targets/stm32/*.ld.
The RAM column is .data + .bss without the 4 KB stack reserve; the stack reserve is checked against tools/stack_report.py."""
import subprocess, os
root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
rows = [("Flight", "STM32G474VET6", "build/m4f/cx_flight.elf", 512 * 1024, 96 * 1024), ("ESC", "STM32G431CB", "build/m4f/cx_esc.elf", 128 * 1024, 32 * 1024),
        ("Rotor", "STM32G071KB", "build/m0plus/cx_rotor.elf", 128 * 1024, 36 * 1024),
        ("Sensor", "STM32G031K8", "build/m0plus/cx_sensor.elf", 64 * 1024, 8 * 1024)]      # G031K8: 64 KB flash, 8 KB RAM (part number K8 = 64 KB; the linker script has the same LENGTHs)
print("| role | chip | flash used B | flash limit B [recall] | flash % | RAM data+bss B | RAM limit B [recall] | RAM % | stack reserve B |\n|---|---|---|---|---|---|---|---|---|")
for role, chip, elf, fl, ram in rows:
    o = subprocess.check_output(["arm-none-eabi-size", "-A", os.path.join(root, elf)], text=True).splitlines(); sec = {l.split()[0]: int(l.split()[1]) for l in o if l.strip() and l.split()[0].startswith((".", "_")) and len(l.split()) >= 2 and l.split()[1].isdigit()}
    flash = sec.get(".isr_vector", 0) + sec.get(".text", 0) + sec.get(".rodata", 0) + sec.get(".data", 0); r = sec.get(".data", 0) + sec.get(".bss", 0)
    print("| %s | %s | %d | %d | %.1f | %d | %d | %.1f | %d |" % (role, chip, flash, fl, 100.0 * flash / fl, r, ram, 100.0 * r / ram, sec.get("._stack_check", 0)))
