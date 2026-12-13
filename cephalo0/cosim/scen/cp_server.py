"""Checkpoint server: builds a world to a named stage once, then waits for experiment scripts on a FIFO.  Each experiment runs in a forked child (copy-on-write copy of the whole
simulation: MuJoCo state, the firmware memory blocks, bus models), so it is deterministic and cheap to repeat.   python3 scen/cp_server.py <stage> [fw_tag]
    stages: armed (ARM done, in BALL), deployed (deploy finished, PROP_READY + 1 s), fly (first PROP_FLY tick after the spool), hover (climbed to 0.9 m belly height, in PROP_FLY)
    send:   python3 scen/cp_run.py <stage> <script.py> [log]       the script sees: w (the World), S (a Scn named after the script), and np, fw, math, PL"""
import os, sys, signal, traceback
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from flight_common import *
stage = sys.argv[1]; tag = sys.argv[2] if len(sys.argv) > 2 else ""
S0 = Scn("cp_" + stage, "checkpoint", [])
w = make_world(seed=1, fw_tag=tag)
if stage == "armed":
    w.run(1.5); w.operator("CMD_ARM"); w.run(0.5)
elif stage == "deployed":
    w.run(1.5); w.operator("CMD_ARM"); w.run(0.5); w.operator("CMD_PROP")
    run_phase(w, S0, "deploy", lambda w: w.fstate() in (fw.SI["PROP_READY"], fw.SI["HOLD_FAULT"], fw.SI["KILLED"]), 60.0); w.run(1.0)
elif stage == "fly":      # stage 7: the take-off up to the first PROP_FLY tick (end of the spool, ball in the cup): the child scripts record the lift themselves
    w.run(1.5); w.operator("CMD_ARM"); w.run(0.5); w.operator("CMD_PROP")
    run_phase(w, S0, "deploy", lambda w: w.fstate() in (fw.SI["PROP_READY"], fw.SI["HOLD_FAULT"], fw.SI["KILLED"]), 60.0); w.run(1.0); w.operator("CMD_TAKEOFF")
    run_phase(w, S0, "spool", lambda w: w.fstate() in (fw.SI["PROP_FLY"], fw.SI["HOLD_FAULT"], fw.SI["KILLED"], fw.SI["SPINDOWN"]), 40.0)
elif stage == "hover":
    ok = climb_to_hover(w, S0); print("climb", ok, flush=True)
print("checkpoint ready:", stage, "t =", w.t_us * 1e-6, "state", hz(w), flush=True)
fifo = os.path.join(TR, f"cp_{stage}{('_' + tag) if tag else ''}.fifo")
if os.path.exists(fifo): os.remove(fifo)
os.mkfifo(fifo); signal.signal(signal.SIGCHLD, signal.SIG_IGN)
while True:
    with open(fifo) as f: lines = [l.strip() for l in f if l.strip()]
    for line in lines:
        if line == "quit": os.remove(fifo); sys.exit(0)
        script, log = line.split(" ", 1)
        if os.fork() == 0:
            out = open(log, "w", buffering=1); os.dup2(out.fileno(), 1); os.dup2(out.fileno(), 2)
            try:
                nm = os.path.splitext(os.path.basename(script))[0]
                g = dict(w=w, S=Scn(nm, nm, []), np=np, fw=fw, math=math, PL=world.PL, world=world, hz=hz, run_phase=run_phase, os=os, sys=sys, STAGE=stage)
                exec(compile(open(script).read(), script, "exec"), g)
            except Exception: traceback.print_exc()
            print("CHILD DONE", flush=True); os._exit(0)
