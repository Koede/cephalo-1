"""Stage 7 diagnosis of D6: the lateral accelerometer level of the plant in hover (rms 8 m/s2, max 114 in the co-simulation).
Restores the hover snapshot of the delivered controller set (traces/ctl/cmdnom/snap_hover.pkl), flies it with the stub controller (flight2) for T s, steps the plant at 0.5 ms (the IMU clock),
records the RAW MuJoCo accelerometer (no noise, no bias, no added vibration) and the sensor-model output, and prints rms, max and the spectrum peaks.
Usage: python3 diag/diag_imu.py [T=2.0] [aero_every=5]"""
import sys, os, math, pickle
import numpy as np
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
from scen_common import *
sys.path.insert(0, os.path.join(HERE, "flight2"))
import autopilot as AP
T = float(sys.argv[1]) if len(sys.argv) > 1 else 2.0
ae = int(sys.argv[2]) if len(sys.argv) > 2 else 5
AO = eval(sys.argv[3]) if len(sys.argv) > 3 else {}
TAG = sys.argv[4] if len(sys.argv) > 4 else ""
snap, st = pickle.load(open(os.path.join(TRACE_ROOT, "ctl", "cmdnom", "snap_hover.pkl"), "rb"))
p = PL.RobotPlant(xml=os.path.join(PHYS, "mjcf", "cephalo0_phys_cup.xml"), aero=True, mu=0.6, aero_every=ae, aero_opts=AO); p.reset(1, mu=0.6); p.restore(snap, seed=1)
ap = AP.Autopilot(cmd=dict(pos=(0.0, 0.0), z=1.0, psi=0.0, land=False)); ap.s.__dict__.update(st["s"])
R = Run(p, "diag", rec_every=1.0); R.esc_cmd = {g: dict(mode=1, omega_cmd=0.0, torque_limit=3.6, arm=True) for g in "AB"}
raw = []; mod = []; tt = []; wa = []; wb = []; lat = []; gy = []
n = int(round(T / 0.0005)); cmd = {}
for i in range(n):
    if i % 4 == 0: cmd = ap.tick(R)
    c = dict(cmd); c["esc"] = {g: dict(v) for g, v in R.esc_cmd.items()}
    R.sens = p.step(0.0005, c)
    raw.append(np.array(p.d.sensordata[p.s_acc:p.s_acc + 3])); mod.append(np.array(R.sens["imu"]["accel"])); tt.append(p.t)
    gy.append(np.array(p.d.sensordata[p.s_gyro:p.s_gyro + 3])); wa.append(R.sens["truth"]["wA"]); wb.append(R.sens["truth"]["wB"])
raw = np.array(raw); mod = np.array(mod); tt = np.array(tt)
print(f"hover rotor speeds A {np.mean(wa)*30/math.pi:.0f} rpm B {np.mean(wb)*30/math.pi:.0f} rpm, z {R.sens['truth']['pos'][2]:.3f}")
for nm, a in (("raw MuJoCo accelerometer", raw), ("sensor model output (raw + noise + vibration model)", mod)):
    print(f"{nm}: mean {a.mean(0).round(3)}, std {a.std(0).round(3)}, max|x| {np.abs(a[:,0]-a[:,0].mean()).max():.1f} max|y| {np.abs(a[:,1]-a[:,1].mean()).max():.1f} max|z-dev| {np.abs(a[:,2]-a[:,2].mean()).max():.1f}")
for ax, nm in ((0, "x"), (1, "y"), (2, "z")):
    s = raw[:, ax] - raw[:, ax].mean(); F = np.abs(np.fft.rfft(s * np.hanning(len(s)))) / len(s) * 4; f = np.fft.rfftfreq(len(s), 0.0005)
    idx = np.argsort(F)[::-1][:8]
    print("raw spectrum peaks", nm, [(round(float(f[j]), 1), round(float(F[j]), 2)) for j in idx])
fa = np.mean(wa) / (2 * math.pi); fb = np.mean(wb) / (2 * math.pi)
print(f"rotor frequencies: A {fa:.1f} Hz B {fb:.1f} Hz, 2 blades each: blade passing A {2*fa:.1f} B {2*fb:.1f}, A+B {fa+fb:.1f} {abs(fa-fb):.1f}")
gy = np.array(gy)
alpha = np.gradient(gy, 0.0005, axis=0)
LEVER = 0.1105
for ax, nm in ((0, "x"), (1, "y")):
    a_rot = (alpha[:, 1 - ax] * (1 if ax == 0 else -1)) * LEVER
    print("gyro rms", nm, np.std(gy[:, ax]).round(4), "rad/s; angular accel rms", np.std(alpha[:, ax]).round(1), "rad/s2")
    # a_lat_x = +alpha_y * L , a_lat_y = -alpha_x * L  (a = alpha x r, r = (0,0,L))
ax_pred = alpha[:, 1] * LEVER; ay_pred = -alpha[:, 0] * LEVER
for nm, pr, rw in (("x", ax_pred, raw[:, 0]), ("y", ay_pred, raw[:, 1])):
    c = np.corrcoef(pr - pr.mean(), rw - rw.mean())[0, 1]; print(f"lateral {nm}: raw accel std {np.std(rw):.2f}, predicted from angular acceleration x lever 0.1105 m: std {np.std(pr):.2f}, correlation {c:.3f}")
np.savez(os.path.join(HERE, "diag", f"diag_imu_ae{ae}{TAG}.npz"), t=tt, gy=gy, raw=raw, mod=mod, wA=np.array(wa), wB=np.array(wb))
