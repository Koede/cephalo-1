# experiment: the sensor board IMU accelerometer shows only its z component (no lateral noise): does the hover hold?  (harness-side change in the forked child only)
import math, numpy as np
orig = w.sb.imu_set
w.sb.imu_set = lambda a, g, t: orig(np.array([0.0, 0.0, a[2]]), g, t)
t0 = w.t_us * 1e-6; tmax = [0.0]; zmin = [9.0]; zmax = [0.0]
def cb(w):
    tr = w.truth(); R = tr["R"]; tilt = math.degrees(math.acos(max(-1, min(1, R[2, 2])))); z = tr["pos"][2] - 0.15
    tmax[0] = max(tmax[0], tilt); zmin[0] = min(zmin[0], z); zmax[0] = max(zmax[0], z)
    if w.k % 2500 == 0:
        d = w.fl.ctrl_dbg(); print(f"{w.t_us*1e-6-t0:5.1f} {hz(w)} z {z:6.3f} tilt {tilt:5.1f} x {tr['pos'][0]:6.2f} y {tr['pos'][1]:6.2f} vx {tr['v_world'][0]:5.2f} vy {tr['v_world'][1]:5.2f} cin.rng {d[11]:5.3f} z_est {d[6]:5.3f} v_est {d[2]:5.2f} {d[3]:5.2f}", flush=True)
w.run(12.0, on_step=cb)
print("tilt max", tmax[0], "z range", zmin[0], zmax[0])
