#!/usr/bin/env python3
"""Build the firmware shared libraries for the co-simulation from the frozen snapshot in snap/firmware (src + include) plus csrc/cosim_api.c.
One library per role: build/libcs_flight.so, libcs_esc.so, libcs_rotor.so, libcs_sboard.so.  Flags: -O2 -ffp-contract=off (no FMA fusion), the firmware's own warning set.
Optional: python3 build.py --defs CX_SCS0009_RES=0 --tag repoRes   builds with another define into build/libcs_<role>_<tag>.so"""
import os, subprocess, sys, glob
HERE = os.path.dirname(os.path.abspath(__file__))
def build(defs=(), tag="", patch=None):
    FW = os.path.join(os.path.dirname(HERE), "firmware")      # stage 7: the live firmware/ folder (stage 6 built from the frozen copy snap/firmware)
    root = FW
    if patch:                                   # copy of the snapshot with a diff applied (the original firmware/ is never touched, and neither is snap/firmware)
        import shutil, tempfile
        root = os.path.join(HERE, "build", "src_" + tag); shutil.rmtree(root, ignore_errors=True); shutil.copytree(FW, root, ignore=shutil.ignore_patterns("build", "vendor", "tests", "figures", "python", "tools", "targets"))
        r = subprocess.run(["patch", "-p1", "-d", root, "-i", os.path.abspath(patch)], capture_output=True, text=True); print(r.stdout, r.stderr)
        if r.returncode: sys.exit(1)
    src = [f for f in sorted(glob.glob(os.path.join(root, "src/*.c"))) if not f.endswith("cx_api.c")]
    for role in ("flight", "esc", "rotor", "sboard"):
        out = os.path.join(HERE, "build", "libcs_%s%s.so" % (role, ("_" + tag) if tag else ""))
        cmd = ["gcc", "-std=c11", "-O2", "-ffp-contract=off", "-fPIC", "-shared", "-Wall", "-Wextra", "-Wno-unused-parameter", "-DCX_HOST_BUILD=1", "-DCX_ROLE_%s=1" % role.upper(),
               "-I", os.path.join(root, "include")] + ["-D" + d for d in defs] + src + [os.path.join(HERE, "csrc/cosim_api.c"), "-lm", "-o", out]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode: print(r.stderr); sys.exit(1)
        print("built", out)
if __name__ == "__main__":
    a = sys.argv[1:]; defs = []; tag = ""; patch = None
    while a:
        k = a.pop(0)
        if k == "--defs": defs = a.pop(0).split(",")
        elif k == "--tag": tag = a.pop(0)
        elif k == "--patch": patch = a.pop(0)
    build(defs, tag, patch)
