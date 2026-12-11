# run inside the 'deployed' checkpoint server child: take-off and print the controller internals against the plant truth
import math
w.operator("CMD_TAKEOFF"); t0 = w.t_us * 1e-6
print("t_rel state mode | truth z vz x y vx vy tilt | est z vz th0 th1 v0 v1 pos0 pos1 | rng ok flow0 flow1 ok | accz iz sc zcmd near | dx dy rpmA rpmB", flush=True)
def row(w):
    tr = w.truth(); ft = w.fl.telemetry(); d = w.fl.ctrl_dbg(); R = tr["R"]; tilt = math.degrees(math.acos(max(-1, min(1, R[2, 2]))))
    vb = tr["v_world"]
    print(f"{w.t_us*1e-6 - t0:6.2f} {hz(w):9s} {int(ft[2])} | {tr['pos'][2]-0.15:6.3f} {vb[2]:6.2f} {tr['pos'][0]:6.2f} {tr['pos'][1]:6.2f} {vb[0]:5.2f} {vb[1]:5.2f} {tilt:5.1f} | {ft[17]:6.3f} {ft[18]:6.2f} {d[0]:6.3f} {d[1]:6.3f} {d[2]:5.2f} {d[3]:5.2f} {d[4]:5.2f} {d[5]:5.2f} | {d[11]:5.3f} {int(d[12])} {d[13]:5.2f} {d[14]:5.2f} {int(d[15])} | {d[18]:6.2f} {d[8]:5.2f} {d[9]:5.3f} {d[10]:5.3f} {int(d[22])} | {ft[5]*1e3:6.1f} {ft[6]*1e3:6.1f} {tr['wA']*9.549:6.0f} {tr['wB']*9.549:6.0f}", flush=True)
n = [0]
def cb(w):
    if w.k % 2500 == 0: row(w)       # every 0.5 s
w.run(22.0, on_step=cb)
