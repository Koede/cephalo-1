import math, numpy as np
t0 = w.t_us * 1e-6
print("t  plant_range  cin.rng  ratio | accel x y z (plant IMU)", flush=True)
A = []
def cb(w):
    a = w.sens["imu"]["accel"]; A.append(np.array(a))
    if w.k % 500 == 0:
        d = w.fl.ctrl_dbg(); pr = w.sens["range"]["m"]
        print(f"{w.t_us*1e-6-t0:5.2f} {pr:6.3f} {d[11]:6.3f} {d[11]/max(pr,1e-6):5.2f} | {a[0]:7.2f} {a[1]:7.2f} {a[2]:7.2f}   (fw view acc: {d[16]:7.2f} {d[17]:7.2f} {d[18]:7.2f})", flush=True)
w.run(2.0, on_step=cb)
A = np.array(A); print("accel std x y z", A.std(axis=0), "mean", A.mean(axis=0), "max |x|", np.abs(A[:, 0]).max(), "max |y|", np.abs(A[:, 1]).max())
