import math
print("t  truth_belly  tilt  plant_range  cin.rng  ok  imu_acc(z)  sb_n_tof sb_n_tof_bad", flush=True)
t0 = w.t_us * 1e-6
def cb(w):
    if w.k % 500 == 0:
        tr = w.truth(); R = tr["R"]; tilt = math.degrees(math.acos(max(-1, min(1, R[2, 2])))); d = w.fl.ctrl_dbg(); sb = w.sb.telemetry()
        print(f"{w.t_us*1e-6-t0:5.2f} {tr['pos'][2]-0.15:6.3f} {tilt:5.1f} {w.sens['range']['m']:6.3f} {d[11]:6.3f} {int(d[12])} {w.sens['imu']['accel'][2]:6.2f} {int(sb[7])} {int(sb[8])}", flush=True)
w.run(4.0, on_step=cb)
