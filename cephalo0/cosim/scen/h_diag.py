def cbk(w):
    if w.k % 1250 == 0:
        tr = w.truth(); R = tr["R"]; yaw = math.degrees(math.atan2(R[1,0], R[0,0])); d = w.fl.ctrl_dbg(); wb = tr["w_body"]
        print(f"{w.t_us*1e-6:6.2f} yaw {yaw:7.1f} wz_true {wb[2]:6.3f} gyro_z {d[21]:6.3f} psi_ctrl {math.degrees(d[26]):7.1f} ir {d[27]:6.3f} nz {d[28]:6.3f} omA {w.fl.telemetry()[3]:6.1f} omB {w.fl.telemetry()[4]:6.1f}", flush=True)
w.run(3.0, on_step=cbk)
