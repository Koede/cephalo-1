"""circuit half of X1: replays recorded duty words into the circuit-level PowerTrain (ngspice).  Run with python -P (no script dir on the path) because electronics/design/sims/plant.py imports its own `common`.
usage: python3 -P scen/x1_replay.py in.npz out.npz start count      replays windows start .. start+count of the recording (100 us each).  A ngspice failure ends the replay; what was computed is saved with the message."""
import sys, os, time
sys.dont_write_bytecode = True
import numpy as np
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); SIMS = os.path.join(os.path.dirname(HERE), "electronics", "design", "sims")
sys.path.insert(0, SIMS)
import plant as EP
d = np.load(sys.argv[1]); R0, R1 = d["r0"], d["r1"]; OFF = float(os.environ.get('X1_OFF_DEG', '0')) * np.pi / 180.0 / 14.0; SGN = float(os.environ.get('X1_SIGN', '1')); s0 = int(sys.argv[3]); nw = min(len(R0), len(R1), s0 + int(sys.argv[4])) - s0
pt = EP.PowerTrain(n_esc=2, bms=True, soc0=0.9, lite=True, tmax=20e-6)
for _ in range(2000):                           # 0.2 s of power-up with the bridges off (the BMS precharge closes the main switch within 150 ms, electronics/design/sims/s1_powerup.py)
    pt.advance(100e-6, dict(w=[0.0, 0.0], th=[0.0, 0.0], duty=[(0.5, 0.5, 0.5)] * 2, en=[0, 0], dfetoff=0))
prev = [tuple(R0[s0, 5:8] / 4250.0), tuple(R1[s0, 5:8] / 4250.0)]; K = 4250.0; te = []; vb = []; ia = []; vb2 = []; w0 = time.time(); msg = ""
for jj in range(nw):
    j = s0 + jj
    th = [SGN * R0[j, 2] + OFF, SGN * R1[j, 2] + OFF]; wm = [R0[j, 3], R1[j, 3]]; new = [tuple(R0[j, 5:8] / K), tuple(R1[j, 5:8] / K)]; en = [R0[j, 8], R1[j, 8]]
    try:
        pt.advance(50e-6, dict(w=wm, th=th, duty=prev, en=en, dfetoff=0))
        o = pt.advance(50e-6, dict(w=wm, th=[th[k] + wm[k] * 50e-6 for k in (0, 1)], duty=new, en=en, dfetoff=0)); prev = new
    except RuntimeError as e:
        msg = str(e)[-1500:]; print("ngspice FAILED at window", jj, "(", jj * 100e-6, "s into the segment ) after", round(time.time() - w0, 1), "s wall:", msg[-300:], flush=True); break
    te.append(o["v(te1)"]); vb.append(o["v(vb1)"]); vb2.append(o["v(vb2)"]); ia.append(o["i(v.xm1.vsa)"])
    if jj % 250 == 249: print("window", jj + 1, "wall", round(time.time() - w0, 1), flush=True)
wall = time.time() - w0
try: pt.close()
except Exception: pass
np.savez_compressed(sys.argv[2], te=np.array(te), vb=np.array(vb), vb2=np.array(vb2), ia=np.array(ia), wall=wall, nw=len(te), start=s0, failed=bool(msg), msg=msg)
print("replayed", len(te), "of", nw, "windows in", round(wall, 1), "s")
