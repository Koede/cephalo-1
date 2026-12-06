"""Stage 6 aero sensitivity: closed-loop take-off from the launch cup and a hold, one aero perturbation per process.
python3 run_sens.py CASE [CTRL_JSON]     CASE as in aero_tables.CASES.   Each case: take-off (30 s), then the last 8 s of that run are the hover statistics (as H1).
Results: out/sens/<case>/S4_takeoff_cup.json.   The controller is the study's chosen controller (flight2/controller.py defaults + CTRL_JSON overrides).
The controller's feed-forward hover speed is NOT changed with the aero case: a wrong aero model has to be absorbed by the height loop, as it would be on the real robot."""
import os, sys, json, subprocess
PHYS = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, PHYS)
import aero_tables as AT
case = sys.argv[1]; ctrl = json.loads(sys.argv[2]) if len(sys.argv) > 2 else {}
cfg = dict(aero=AT.CASES[case], ctrl=ctrl)
if len(sys.argv) > 3: cfg.update(json.loads(sys.argv[3]))      # e.g. {"esc_limit": 3.9}: torque limit commanded to the ESCs (N m, default 3.6; the ESC peak is 3.9)
TAG = os.environ.get("SENS_TAG", "")                       # e.g. _cmd: a second set of results next to out/sens (controller option runs)
env = dict(os.environ, CX_OUTDIR=f"sens{TAG}/{case}", CX_TAG="", CX_CFG=json.dumps(cfg), PAD="cup", SNAP_HOV="snap_hover.pkl", TAG="_cup")
os.makedirs(os.path.join(PHYS, "out", f"sens{TAG}", case), exist_ok=True); os.makedirs(os.path.join(PHYS, "traces", f"sens{TAG}", case), exist_ok=True)
sys.exit(subprocess.call([sys.executable, "s4_hover.py", "takeoff"], cwd=PHYS, env=env, stdout=open(os.path.join(PHYS, "logs", f"sens{TAG}_{case}.log"), "w"), stderr=subprocess.STDOUT))
