#!/usr/bin/env python3
"""Worst-case stack depth per task from GCC's -fcallgraph-info=su output (.ci files, VCG) of the target images.
usage: tools/stack_report.py BUILD_DIR IMAGE ROOT [ROOT ...]     e.g.  tools/stack_report.py build/m4f cx_flight flight_task_ctrl flight_task_fsm
The path is  main -> <role>_step -> cx_sched_run -> task  (the tasks are called through function pointers, which a static call graph cannot follow, so the frames are added by hand).
Interrupt entry costs 104 bytes on a Cortex-M4F with the FPU (26 words) and 32 bytes on a Cortex-M0+ [recall, ARM architecture manuals].  Dynamic allocas and recursion are reported if found."""
import sys, re, os, glob
build, image = sys.argv[1], sys.argv[2]; roots = sys.argv[3:]
frame = {}; dyn = {}; edges = {}
for ci in glob.glob(os.path.join(build, "CMakeFiles", image + ".dir", "**", "*.ci"), recursive=True):
    txt = open(ci).read()
    for m in re.finditer(r'node: \{ title: "([^"]+)" label: "([^"]*)"', txt):
        t, lab = m.group(1), m.group(2); mm = re.search(r"(\d+) bytes \((\w+)\)", lab); dd = re.search(r"(\d+) dynamic objects", lab)
        if mm: frame[t] = max(frame.get(t, 0), int(mm.group(1)))
        if dd and int(dd.group(1)): dyn[t] = int(dd.group(1))
    for m in re.finditer(r'edge: \{ sourcename: "([^"]+)" targetname: "([^"]+)"', txt): edges.setdefault(m.group(1), set()).add(m.group(2))
memo = {}; stack = []
def depth(f):
    if f in memo: return memo[f]
    if f in stack: return (0, [f + " (recursion)"])
    stack.append(f); best = (0, [])
    for g in edges.get(f, ()):
        d = depth(g)
        if d[0] > best[0] or not best[1]: best = d
    stack.pop(); r = (frame.get(f, 0) + best[0], [f + "(%d)" % frame.get(f, 0)] + best[1]); memo[f] = r; return r
step = {"cx_flight": "flight_step", "cx_esc": "esc_step", "cx_rotor": "rotor_step", "cx_sensor": "sb_step"}[image]
base = frame.get("main", 0) + frame.get(step, 0) + frame.get("cx_sched_run", 0)
print("image %s: main %d + %s %d + cx_sched_run %d = %d bytes below the tasks" % (image, frame.get("main", 0), step, frame.get(step, 0), frame.get("cx_sched_run", 0), base))
worst = 0
for r in roots:
    d, path = depth(r); tot = base + d; worst = max(worst, tot)
    print("  %-22s %5d bytes  (%d own path + base)   %s" % (r, tot, d, " > ".join(path[:6])))
irq = 104 if "m4f" in build else 32
print("  worst task path %d bytes; with an interrupt on top (+%d entry frame) %d bytes" % (worst, irq, worst + irq))
if dyn: print("  dynamic stack objects in:", ", ".join(sorted(dyn)))
