"""C6  reproducibility and speed.     python3 scen/c6_repro.py      (about 2 min)

COMMAND SCRIPT (written before the run, 2026-12-06): World(seed s, aero off, 5.26 kg, floor mu 0.6): power on, CMD_ARM at 1.5 s, CMD_LEGS at 2.0 s, 8 s of stand-up (servo buses, ring, CAN, sensor link, ESC firmware
all active), trace sampled every 2 ms (4000 samples x 18 columns + the extras of the arm), hash = SHA-256 of the float32 trace.
  run A: seed 1, process 1       run B: seed 1, process 2 (separate python process, started at the same time)       run C: seed 1 again in process 1       run D: seed 2
CRITERIA (fixed before the run)
  C6-1  A, B and C have the same trace hash (same seed, same process and a different process)
  C6-2  D differs from A (the seed has an effect: sensor noise, ADC offsets)
  C6-3  the firmware message streams are identical too: the number of CAN frames, ring bytes and servo-bus packets of A, B and C are equal
  C6-4  speed: report sim-s per wall-s (ball mode, no aero, 4 cores shared) -- information
"""
import sys, os, json, subprocess, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
import numpy as np
CR = [("C6-1", "same seed, same hash (same and other process)", 0), ("C6-2", "other seed, other hash", 0), ("C6-3", "same message counts", 0), ("C6-4", "speed (info)", 1)]

def one(seed):
    from cs import world, fw
    w = world.World(aero=False, extra_mass_kg=0.25, seed=seed, record_every_us=2000); w.add_arm_extras()
    t0 = time.time(); w.run(1.5); w.operator("CMD_ARM"); w.run(0.5); w.operator("CMD_LEGS"); w.run(8.0); wall = time.time() - t0
    return dict(seed=seed, hash=w.trace_hash(), can=[c.stats["frames"] for c in w.can], ring=[l.stats["bytes"] for l in w.ring], sbus={str(k): b.stats["pkts"] for k, b in w.sbus.items()}, state=fw.STATES[w.fstate()], wall=wall, sim=w.t_us * 1e-6, n=len(w.rec))

def main():
    S = Scn("C6_repro", "same seed same trace hash; speed", CR)
    if len(sys.argv) > 2 and sys.argv[1] == "--one": print(json.dumps(one(int(sys.argv[2])))); return
    me = os.path.abspath(__file__)
    pB = subprocess.Popen([sys.executable, me, "--one", "1"], stdout=subprocess.PIPE, text=True)
    A = one(1); C = one(1); B = json.loads(pB.communicate()[0].strip().splitlines()[-1]); D = one(2)
    S.data = dict(A=A, B=B, C=C, D=D)
    S.check("C6-1", A["hash"], A["hash"] == B["hash"] == C["hash"], f"A {A['hash']} B {B['hash']} C {C['hash']}")
    S.check("C6-2", D["hash"], D["hash"] != A["hash"], f"D {D['hash']}")
    S.check("C6-3", str(A["can"]), A["can"] == B["can"] == C["can"] and A["ring"] == B["ring"] == C["ring"] and A["sbus"] == B["sbus"] == C["sbus"], f"CAN {A['can']} ring {A['ring']}")
    sp = [x["sim"] / x["wall"] for x in (A, C, D)]
    S.check("C6-4", sp[0], True, f"sim-s per wall-s: {[round(s, 3) for s in sp]} (two to three jobs on 4 shared cores), final state {A['state']}")
    S.write()
if __name__ == "__main__": main()
