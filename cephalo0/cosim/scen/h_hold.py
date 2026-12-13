# child script of the hover checkpoint (stage 7): hold the hover for T s and print a table + summary.  Variables set from the environment of the CHILD are not available (forked), so edit the
# EXPERIMENT dictionary through the file h_exp.json, which is read here:  {"name": ..., "T": 12, "k_true": null, "window": null, "clean_acc": false, "range_noise": null, ...}
import json, os, math, numpy as np
ex = EX if "EX" in globals() else json.load(open("/home/user/cephalo-1/cephalo0/cosim/scen/h_exp.json"))
T = ex.get("T", 12.0); R_BALL = 0.15
if ex.get("k_true"): w.flow_k_true = ex["k_true"]; w.flow_k_fw = ex["k_true"]; w.sb.lib.cx_sb_cfg_set(w.sb.p, 0, ex["k_true"])
if ex.get("k_fw"): w.flow_k_fw = ex["k_fw"]; w.sb.lib.cx_sb_cfg_set(w.sb.p, 0, ex["k_fw"])
if ex.get("window"): w.sb.lib.cx_sb_cfg_set(w.sb.p, 1, ex["window"])
if ex.get("clean_acc"):
    orig = w.sb.imu_set; w.sb.imu_set = lambda a, g, t: orig(np.array([0.0, 0.0, a[2]]), g, t)
if ex.get("clean_gyro"):
    pass
if ex.get("flow_delay_n") is not None:
    w.p.sopt["flow_delay_n"] = ex["flow_delay_n"]; nb = ex["flow_delay_n"] + 1; w.p.flow_buf = [w.p.flow_buf[-1]] * nb
if ex.get("flow_noise") is not None: w.p.sopt["flow_noise"] = ex["flow_noise"]
if ex.get("accel_noise") is not None: w.p.sopt["accel_noise"] = ex["accel_noise"]
if ex.get("gyro_noise") is not None: w.p.sopt["gyro_noise"] = ex["gyro_noise"]
if ex.get("flow_scale") is not None: w.p.sopt["flow_scale"] = ex["flow_scale"]
if ex.get("row") is not None: w.fl.lib.cx_set_param(w.fl.p, 2, float(ex["row"]))
if ex.get("kgyro_scale") is not None: w.fl.lib.cx_set_param(w.fl.p, 9, float(ex["kgyro_scale"]))
if ex.get("steer_us"): w.fl.lib.cx_set_param(w.fl.p, 10, float(ex["steer_us"]))
if ex.get("aero_every"): w.p.aero_every = ex["aero_every"]
t0 = w.t_us * 1e-6; rec = []
ox, oy = w.truth()["pos"][0], w.truth()["pos"][1]
def cb(w):
    if w.k % 250 == 0:      # 50 ms
        tr = w.truth(); R = tr["R"]; tilt = math.degrees(math.acos(max(-1, min(1, R[2, 2])))); d = w.fl.ctrl_dbg()
        rec.append((w.t_us * 1e-6 - t0, tr["pos"][0] - ox, tr["pos"][1] - oy, tr["pos"][2] - R_BALL, tilt, tr["v_world"][0], tr["v_world"][1], d[2], d[3], d[13], d[14], d[11], d[6], tr["R"][0, 2], tr["R"][1, 2]))
    if w.k % 2500 == 0 and ex.get("verbose", True):
        a = rec[-1]; print(f"{a[0]:5.1f} {hz(w)} x {a[1]:6.2f} y {a[2]:6.2f} z {a[3]:5.2f} tilt {a[4]:5.1f} v {a[5]:5.2f} {a[6]:5.2f} est v {a[7]:5.2f} {a[8]:5.2f} flow {a[9]:5.2f} {a[10]:5.2f} rng {a[11]:5.3f} fault {w.fl.info()[0]:.0f}", flush=True)
w.run(T, on_step=cb)
A = np.array(rec); name = ex.get("name", "exp")
rms = float(np.sqrt(np.mean(A[:, 1] ** 2 + A[:, 2] ** 2))); r2 = A[:, 0] > 2.0
print(f"RESULT {name}: pos rms {rms:.3f} m, max excursion {np.max(np.hypot(A[:,1],A[:,2])):.2f} m, tilt max {A[:,4].max():.1f} deg (after 2 s {A[r2,4].max():.1f}), z {A[:,3].min():.2f}..{A[:,3].max():.2f}, v rms {np.sqrt(np.mean(A[:,5]**2+A[:,6]**2)):.3f} m/s, state {hz(w)}, fault {w.fl.info()[0]:.0f}", flush=True)
np.savez(f"/home/user/cephalo-1/cephalo0/cosim/traces/H_{name}.npz", a=A)
