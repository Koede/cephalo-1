"""D4 diagnostic: what the shipping firmware does at CMD_TAKEOFF on the ground.   python3 scen/d4_takeoff.py [fw_tag]     (about 2 min)
COMMAND SCRIPT: world on the launch cup, CMD_ARM 1.5 s, CMD_PROP 2.0 s, deploy to PROP_READY, +1 s CMD_TAKEOFF, then 5 s.  Prints the firmware log lines, the sensor-board range and flow validity, and the state
history.  No pass criteria (diagnostic): the result is the disagreement D4 of the report.  fw_tag '' = the frozen snapshot, p1 = matrix change in PROP_SPOOL only, p2 = patch P2."""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from flight_common import *
tag = sys.argv[1] if len(sys.argv) > 1 else ""
w = make_world(seed=1, fw_tag=tag)
w.run(1.5); w.operator("CMD_ARM"); w.run(0.5); w.operator("CMD_PROP")
run_phase(w, Scn("d4", "d4", []), "deploy", lambda w: w.fstate() in (fw.SI["PROP_READY"], fw.SI["HOLD_FAULT"], fw.SI["KILLED"]), 60.0)
w.run(1.0); t0 = w.t_us * 1e-6; w.operator("CMD_TAKEOFF"); hist = []; last = None
def watch(w):
    global last
    if w.k % 20: return
    s = hz(w)
    if s != last: hist.append((round(w.t_us * 1e-6 - t0, 3), s)); last = s
w.run(5.0, on_step=watch)
print("fw_tag", repr(tag), "state history after CMD_TAKEOFF (s):", hist)
names = {1: "BOOT", 2: "STATE", 3: "FAULT", 4: "REJECT", 5: "SELFTEST", 6: "CMD", 7: "ARMSEQ", 8: "VERSION", 9: "CAL", 10: "TRIM", 11: "STEER", 12: "BRAKE_HOLD", 13: "ESC_SPEED"}
for t, c, a in w.fl.log():
    if t < (t0 - 0.2) * 1000: continue
    if c == 3: print(t, "FAULT", fw.FAULTS[a >> 8], "in state", fw.STATES[a & 255])
    elif c == 2: print(t, "STATE", fw.STATES[a >> 8], "->", fw.STATES[a & 255])
    else: print(t, names.get(c, c), a)
tr = w.truth(); print("belly mm", (tr["pos"][2] - 0.15) * 1e3, "rpm", [round(x * 9.549) for x in (tr["wA"], tr["wB"])], "pack V", round(w.pack.v_term, 2))
