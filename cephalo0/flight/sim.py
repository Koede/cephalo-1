"""Closed-loop simulation of Cephalo-0 in propeller mode: rigid-body + blade-element aerodynamics (rigid.py, aero.py), motors and ESC speed
loops, moving-mass actuator, noisy delayed sensors, and controller.py (the firmware reference) in the loop at 500 Hz.
python3 sim.py [scenario ...]   (all scenarios: about 4 minutes).  Writes sim_results.json and sim_<scenario>.npz.
Scenarios: hover, impulse, draught, takeoff, climb, yaw, landing; sweeps: sweep_wind, sweep_cg, sweep_noise.
"""
import sys, os, json, math, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import rigid, controller as C, aero
G = 9.81
R_BALL = 0.150

class Plant:
    def __init__(self, V, seed=1, noise=1.0, delay_scale=1.0, cg_off=(0.0, 0.0), slider_tau=0.05, slider_rate=0.25, floor=True,
                 gyro_bias=(0.006, -0.008, 0.004), ge_kmin=None, mu=0.6, cup=0.0, tq_min=-3.0):
        self.mu = mu; self.cup = cup; self.V = V; self.rng = np.random.default_rng(seed); self.noise = noise
        self.cg_off = cg_off; self.floor = floor
        self.m_s = C.M_SLIDE
        self.d = np.zeros(2); self.slider_tau = slider_tau; self.slider_rate = slider_rate
        self.gyro_bias = np.array(gyro_bias)
        # sensors (assumed): see flight_params.json
        self.sig_gyro = 0.004 * noise; self.sig_flow = 0.03 * noise; self.sig_rng = 0.004 * noise; self.sig_acc = 0.15 * noise
        self.flow_scale = 1.03
        self.n_flow, self.n_rng = max(1, int(round(0.040 * delay_scale / 0.020))), max(1, int(round(0.030 * delay_scale / 0.0333)))   # delays in samples: flow 40 ms at 50 Hz, range 30 ms at 30 Hz
        self.flow_buf = [(0.0, 0.0)] * (self.n_flow + 1); self.rng_buf = [0.0] * (self.n_rng + 1)
        # ESC speed loops
        self.kp, self.ki = 2.5, 80.0
        self.tq_max, self.tq_min = 3.6, tq_min      # braking is dissipative (phase short), limited to the rated torque [assumed]
        self.int = np.zeros(2); self.tq = np.zeros(2); self.tau_cur = 0.003
        self.tkR = 0; self.om_f = None
        if ge_kmin is not None: V.kmin = ge_kmin

    def esc(self, om, cmd, dt):
        for i in range(2):
            e = cmd[i] - om[i]
            u = self.kp * e + self.int[i]
            us = min(max(u, self.tq_min), self.tq_max)
            if us == u or e * u < 0:
                self.int[i] += self.ki * e * dt
            self.tq[i] += (us - self.tq[i]) * (1 - math.exp(-dt / self.tau_cur))
        return self.tq.copy()

    def hook(self, V, x, o):
        psi, th, ph = x[3:6]; R = rigid.rot_zyx(psi, th, ph)
        gb = R.T @ np.array([0, 0, -G])
        F = np.zeros(3); M = np.zeros(3)
        # moving mass: gravity moment of the displaced pack
        r = np.array([self.d[0], self.d[1], 0.0])
        M += self.m_s * np.cross(r, gb)
        # CG offset (build error): constant moment, thrust acts on the mast axis
        Tz = o["F"][2]
        M += np.array([-self.cg_off[1] * Tz, self.cg_off[0] * Tz, 0.0])
        if self.floor and self.cup > 0:
            # launch cup: a spherical dish, radius R + cup; the ball centre must stay within 'cup' of the dish centre of curvature.
            # The contact force passes through the ball centre, so it makes no moment about the centre; only about the CG.
            p = x[0:3]; vb = x[6:9]; wb = x[9:12]
            rc = np.array([0, 0, -V.z_cg]); c_w = p + R @ rc
            c_dish = np.array([0, 0, R_BALL + self.cup])
            dvec = c_w - c_dish; dn = np.linalg.norm(dvec)
            if dn > self.cup and dvec[2] < 0:
                v_c = R @ (vb + np.cross(wb, rc))
                nvec = -dvec / dn
                pen = dn - self.cup
                Nn = max(2.0e4 * pen + 80.0 * (v_c @ (dvec / dn)), 0.0)          # spring plus damping on the outward velocity
                Fw = Nn * nvec
                Fb = R.T @ Fw
                F += Fb; M += np.cross(rc, Fb)
        elif self.floor:
            p = x[0:3]; vb = x[6:9]; wb = x[9:12]
            zc = -V.z_cg                                   # ball centre above the CG, body frame
            rc = np.array([0, 0, zc])
            c_w = p + R @ rc
            pen = R_BALL - c_w[2]
            if pen > 0:
                v_c = R @ (vb + np.cross(wb, rc))          # ball centre velocity, world
                w_w = R @ wb
                v_pt = v_c + np.cross(w_w, np.array([0, 0, -R_BALL]))
                N = 2.0e4 * pen + 120.0 * (-v_c[2])                   # spring 2e4 N/m, damper 120 N s/m both ways: restitution about 0.55 [assumed]
                N = max(N, 0.0)
                vt = np.array([v_pt[0], v_pt[1], 0.0]); sp = np.linalg.norm(vt)
                Ft = -self.mu * N * np.tanh(sp / 0.02) * (vt / sp if sp > 1e-9 else 0 * vt)
                Fw = np.array([Ft[0], Ft[1], N])
                q_b = rc + R.T @ np.array([0, 0, -R_BALL])  # contact point, body frame
                Fb = R.T @ Fw
                F += Fb; M += np.cross(q_b, Fb)
        return F, M

def run(name, T, cmd_fn, init="hover", wind_fn=None, kicks=(), plant_kw=None, ctrl_kw=None, V=None, verbose=True, z0=1.0, log_every=5):
    V = V or rigid.Vehicle()
    P = Plant(V, **(plant_kw or {}))
    ctl = C.State()
    if ctrl_kw:
        for k, v in ctrl_kw.items(): C.GAINS[k] = v
    dt = C.DT
    x = V.hover_state(z0)
    if init == "floor":
        x = np.zeros(14); x[2] = R_BALL + V.z_cg
        ctl.mode = C.MODE_SPOOL
    else:
        ctl.mode = C.MODE_FLY; ctl.z = z0 - (R_BALL + V.z_cg); ctl.z_cmd = ctl.z; ctl.sc = 1.0
        ctl.iz = 0.0
        x[2] = z0
    # prefill the sensor delay lines with the true initial values
    c0 = x[0:3] + rigid.rot_zyx(*x[3:6]) @ np.array([0, 0, -V.z_cg]); b0 = c0[2] - R_BALL
    P.flow_buf = [(0.0, 0.0)] * (P.n_flow + 1); P.rng_buf = [b0] * (P.n_rng + 1)
    tA, tB = V.hover_torques()
    tq = np.array([tA, tB]) if init != "floor" else np.zeros(2)
    P.tq = tq.copy(); P.int = tq.copy() if init != "floor" else np.zeros(2)
    om_cmd = np.array([V.OmA0, V.OmB0]) if init != "floor" else np.zeros(2)
    rows = []
    nst = int(T / dt)
    kick_i = 0
    kicks = sorted(kicks, key=lambda k: k[0])
    t0 = time.time()
    flow_hold = (0.0, 0.0); rng_hold = 0.0; flow_valid = False; rng_valid = False
    acc = 0.0
    for k in range(nst):
        t = k * dt
        while kick_i < len(kicks) and t >= kicks[kick_i][0]:
            kicks[kick_i][1](x, ctl, P); kick_i += 1
        cmd = cmd_fn(t)
        wind = wind_fn(t) if wind_fn else (0, 0, 0)
        # sensors
        psi, th, ph = x[3:6]; R = rigid.rot_zyx(psi, th, ph)
        vw = R @ x[6:9]
        c_w = x[0:3] + R @ np.array([0, 0, -V.z_cg])
        belly = (c_w[2] - R_BALL) / max(math.cos(th) * math.cos(ph), 0.5) if True else 0
        if k % 10 == 0:                              # flow 50 Hz
            vyaw = np.array([math.cos(psi) * vw[0] + math.sin(psi) * vw[1], -math.sin(psi) * vw[0] + math.cos(psi) * vw[1]])
            P.flow_buf.append(tuple(P.flow_scale * vyaw + P.rng.normal(0, P.sig_flow, 2))); P.flow_buf.pop(0)
            flow_hold = P.flow_buf[0]; flow_valid = belly > 0.10 and belly < 4.0
            ctl.flow_new = True
        if k % 17 == 0:                              # range 30 Hz
            P.rng_buf.append(belly + P.rng.normal(0, P.sig_rng)); P.rng_buf.pop(0)
            rng_hold = max(P.rng_buf[0], 0.0); rng_valid = True
        gyro = x[9:12] + P.gyro_bias + P.rng.normal(0, P.sig_gyro, 3)
        # specific force from last accel
        if k == 0: spec = np.array([0, 0, G])
        om = x[12:14].copy()
        om_meas = om * (1 + P.rng.normal(0, 0.003 * P.noise, 2))
        omA_c, omB_c, dx, dy, diag = C.update(ctl, tuple(gyro), flow_hold, flow_valid, rng_hold, rng_valid, tuple(spec + P.rng.normal(0, P.sig_acc, 3)), cmd)
        # actuators
        dcmd = np.array([dx, dy])
        dd = np.clip((dcmd - P.d) / P.slider_tau, -P.slider_rate, P.slider_rate) * dt
        P.d = np.clip(P.d + dd, -C.D_MAX, C.D_MAX)
        if P.om_f is None: P.om_f = om_meas.copy()
        P.om_f += (om_meas - P.om_f) * (1.0 - math.exp(-dt / 0.010))          # speed measurement filter, 10 ms [assumed]
        tq = P.esc(P.om_f, (omA_c, omB_c), dt)
        # plant
        xd, o = V.accel(x, tq[0], tq[1], wind_w=wind, steer=P.hook)
        gb = R.T @ np.array([0, 0, -G])
        spec = (xd[6:9] - gb + np.cross(x[9:12], x[6:9]))     # specific force per mass (body)
        x = x + dt * xd
        if k % log_every == 0:
            rows.append([t, *x[0:3], *x[3:6], *x[6:9], *x[9:12], x[12], x[13], P.d[0], P.d[1], tq[0], tq[1], omA_c, omB_c, belly,
                         ctl.th[0], ctl.th[1], ctl.v[0], ctl.v[1], ctl.z, ctl.vz, ctl.mode, o["TA"], o["TB"], *vw])
        if abs(x[4]) > 1.2 or abs(x[5]) > 1.2 or not np.all(np.isfinite(x)):
            if verbose: print(f"  [{name}] LOST at t={t:.2f}s: tilt {math.degrees(x[4]):.0f}/{math.degrees(x[5]):.0f} deg")
            break
    cols = ["t", "x", "y", "z", "psi", "theta", "phi", "u", "v", "w", "p", "q", "r", "OmA", "OmB", "dx", "dy", "tauA", "tauB", "OmA_cmd", "OmB_cmd", "belly",
            "th_hat", "ph_hat", "vx_hat", "vy_hat", "z_hat", "vz_hat", "mode", "TA", "TB", "vwx", "vwy", "vwz"]
    arr = np.array(rows)
    np.savez_compressed(os.path.join(HERE, f"sim_{name}.npz"), cols=cols, data=arr.astype(np.float32))
    if verbose: print(f"  [{name}] {T:.0f} s simulated in {time.time()-t0:.0f} s wall")
    return dict(cols=cols, data=arr, V=V, P=P)

def col(r, n): return r["data"][:, r["cols"].index(n)]

def stats(r, t0=0.0, t1=1e9):
    t = col(r, "t"); m = (t >= t0) & (t <= t1)
    d = {}
    if not np.any(m):                                  # lost before the window opened
        for n in ("x", "y", "theta", "phi", "psi", "belly", "dx", "dy", "vwx", "vwy"):
            d[n] = dict(rms=float("nan"), max=float("nan"), mean=float("nan"), last=float("nan"))
        d["lost"] = True
        return d
    for n in ("x", "y", "theta", "phi", "psi", "belly", "dx", "dy", "vwx", "vwy"):
        a = col(r, n)[m]
        d[n] = dict(rms=float(np.sqrt(np.mean(a ** 2))), max=float(np.max(np.abs(a))), mean=float(np.mean(a)), last=float(a[-1]))
    d["lost"] = bool(t[-1] < t1 - 0.1 and t1 < 1e8) if len(t) else True
    return d

if __name__ == "__main__":
    which = sys.argv[1:] or ["hover", "impulse", "draught", "climb", "yaw", "takeoff", "landing"]
    out = {}
    hover_cmd = lambda t: dict(pos=(0.0, 0.0), z=0.8, psi=0.0)
    if "hover" in which:
        r = run("hover", 20.0, hover_cmd, plant_kw=dict(cg_off=(0.0015, -0.0010)))
        out["hover"] = stats(r, 5.0)
        print("   hover hold 5..20 s: xy rms %.3f/%.3f m, tilt max %.2f/%.2f deg, slider max %.1f/%.1f mm, belly err rms %.1f mm" % (
            out["hover"]["x"]["rms"], out["hover"]["y"]["rms"], math.degrees(out["hover"]["theta"]["max"]), math.degrees(out["hover"]["phi"]["max"]),
            out["hover"]["dx"]["max"] * 1e3, out["hover"]["dy"]["max"] * 1e3, 1e3 * np.sqrt(np.mean((col(r, "belly")[col(r, "t") > 5] - 0.8) ** 2))))
    if "impulse" in which:
        def kick(x, ctl, P): x[10] += 0.6; x[9] -= 0.4; x[6] += 0.15      # angular rates (rad/s) and a velocity step: a tap
        r = run("impulse", 15.0, hover_cmd, kicks=[(4.0, kick)], plant_kw=dict(cg_off=(0.0015, -0.0010)))
        out["impulse"] = stats(r, 4.0)
        t = col(r, "t"); th = col(r, "theta"); 
        rec = t[(t > 4.0) & (np.abs(th) < math.radians(0.5)) & (np.abs(col(r, "x")) < 0.1)]
        print("   impulse at 4 s (q +0.6 rad/s, p -0.4, u +0.15 m/s): peak tilt %.1f deg, peak xy excursion %.2f m, final xy %.3f/%.3f m" % (
            math.degrees(max(out["impulse"]["theta"]["max"], out["impulse"]["phi"]["max"])), max(out["impulse"]["x"]["max"], out["impulse"]["y"]["max"]), out["impulse"]["x"]["last"], out["impulse"]["y"]["last"]))
    if "draught" in which:
        for u in (0.3, 1.0, 1.5, 2.0):
            wf = lambda t, u=u: (u, 0.0, 0.0) if t > 4.0 else (0, 0, 0)
            r = run(f"draught_{u}", 20.0, hover_cmd, wind_fn=wf, plant_kw=dict(cg_off=(0.0015, -0.0010)))
            s = stats(r, 8.0)
            out[f"draught_{u}"] = s
            print(f"   steady draught {u:.1f} m/s from 4 s: xy rms {s['x']['rms']:.3f}/{s['y']['rms']:.3f} m, tilt max {math.degrees(s['theta']['max']):.1f} deg, slider mean {s['dx']['mean']*1e3:+.1f}/{s['dy']['mean']*1e3:+.1f} mm max {s['dx']['max']*1e3:.1f}, lost {s['lost']}")
    if "climb" in which:
        def cc(t):
            z = 0.8 if t < 3 else (1.8 if t < 12 else 0.5)
            return dict(pos=(0.0, 0.0), z=z, psi=0.0)
        r = run("climb", 24.0, cc, plant_kw=dict(cg_off=(0.0015, -0.0010)))
        out["climb"] = stats(r, 0.0)
        out["climb"]["belly_final"] = float(col(r, "belly")[-1])
        print("   climb 0.8 -> 1.8 m at 0.25 m/s and descent to 0.5 m: xy max %.3f/%.3f m, tilt max %.2f deg, final belly %.3f m" % (out["climb"]["x"]["max"], out["climb"]["y"]["max"], math.degrees(out["climb"]["theta"]["max"]), out["climb"]["belly_final"]))
    if "yaw" in which:
        def yc(t): return dict(pos=(0.0, 0.0), z=0.8, psi=0.0 if t < 3 else math.radians(90))
        def kr(x, ctl, P): x[11] += 1.0
        r = run("yaw", 15.0, yc, kicks=[(8.0, kr)])
        psi = col(r, "psi"); t = col(r, "t")
        out["yaw"] = stats(r, 0.0)
        i90 = np.where((t > 3) & (np.abs(psi - math.pi / 2) < math.radians(5)))[0]
        print("   yaw: 90 deg step at 3 s reaches +-5 deg of target at %.2f s, overshoot %.1f deg; 1 rad/s yaw kick at 8 s: heading back within 5 deg at %.2f s" % (
            (t[i90[0]] - 3) if len(i90) else float("nan"), math.degrees(max(psi[(t > 3) & (t < 8)]) - math.pi / 2),
            (t[(t > 8) & (np.abs(psi - math.pi / 2) < math.radians(5)) & (t > 8.5)][0] - 8) if np.any((t > 8.5) & (np.abs(psi - math.pi / 2) < math.radians(5))) else float("nan")))
    if "takeoff" in which:
        def tc(t): return dict(pos=(0.0, 0.0), z=0.6, psi=0.0)
        for lab, kw in (("bare_floor_mu0.6", dict(mu=0.6)), ("slick_floor_mu0.05", dict(mu=0.05)), ("cup25_mu0.05", dict(mu=0.05, cup=0.025))):
            r = run("takeoff_" + lab, 26.0, tc, init="floor", plant_kw=dict(cg_off=(0.0015, -0.0010), **kw))
            t = col(r, "t"); b = col(r, "belly")
            tl = t[np.where(b > 0.03)[0][0]] if np.any(b > 0.03) else float("nan")
            lost = bool(t[-1] < 25.5)
            out["takeoff_" + lab] = dict(lost=lost, t_end=float(t[-1]), t_lift=float(tl), belly_final=float(b[-1]), xy_max=float(max(np.abs(col(r, "x")).max(), np.abs(col(r, "y")).max())),
                              tilt_max=float(math.degrees(max(np.abs(col(r, "theta")).max(), np.abs(col(r, "phi")).max()))), yaw_max=float(math.degrees(np.abs(col(r, "psi")).max())),
                              OmA_at_lift=(float(col(r, "OmA")[t >= tl][0] * 30 / math.pi) if tl == tl else None), peak_tauA=float(col(r, "tauA").max()), peak_tauB=float(col(r, "tauB").max()),
                              xy_final=float(math.hypot(col(r, "x")[-1], col(r, "y")[-1])))
            o_ = out["takeoff_" + lab]
            print("   belly take-off [%s]: %s lift-off at %.1f s, rpm A at lift %s, belly at end %.2f m, xy max %.2f m, tilt max %.1f deg, yaw max %.1f deg, peak motor torque %.2f/%.2f N m" % (
                lab, "LOST at %.1f s;" % o_["t_end"] if lost else "ok;", o_["t_lift"], ("%.0f" % o_["OmA_at_lift"]) if o_["OmA_at_lift"] else "-", b[-1], o_["xy_max"], o_["tilt_max"], o_["yaw_max"], o_["peak_tauA"], o_["peak_tauB"]))
    if "landing" in which:
        lc = lambda t: dict(pos=(0.0, 0.0), z=0.6, psi=0.0, land=(t > 10.0))
        for lab, kw in (("bare_floor_mu0.6", dict(mu=0.6)), ("slick_floor_mu0.05", dict(mu=0.05))):
            r = run("landing_" + lab, 26.0, lc, plant_kw=dict(cg_off=(0.0015, -0.0010), **kw), z0=0.6 + R_BALL + rigid.Vehicle().z_cg)
            t = col(r, "t"); b = col(r, "belly"); w = col(r, "w")
            lost = bool(t[-1] < 25.5)
            i_td = np.where(b < 0.01)[0]
            out["landing_" + lab] = dict(lost=lost, t_end=float(t[-1]), touch_speed=float(-w[i_td[0]] if len(i_td) else float("nan")), final_xy=float(math.hypot(col(r, "x")[-1], col(r, "y")[-1])),
                              OmA_end=float(col(r, "OmA")[-1] * 30 / math.pi),
                              tilt_while_spinning=float(math.degrees(np.max(np.hypot(col(r, "theta"), col(r, "phi"))[(t > 10) & (col(r, "OmA") * 30 / math.pi > 100)]))) if np.any((t > 10) & (col(r, "OmA") * 30 / math.pi > 100)) else 0.0,
                              xy_at_touch=float(math.hypot(col(r, "x")[i_td[0]], col(r, "y")[i_td[0]])) if len(i_td) else float("nan"), xy_max=float(max(np.abs(col(r, "x")).max(), np.abs(col(r, "y")).max())), tilt_max=float(math.degrees(max(np.abs(col(r, "theta")).max(), np.abs(col(r, "phi")).max()))))
            o_ = out["landing_" + lab]
            print("   landing [%s]: %s touch-down speed %.2f m/s, tilt while rotors above 100 rpm %.1f deg (blade clearance is lost at 7.6), position at touch-down %.2f m from the target, tilt max after rest %.1f deg, rotor A at end %.0f rpm" % (lab, "LOST at %.1f s;" % o_["t_end"] if lost else "ok;", o_["touch_speed"], o_["tilt_while_spinning"], o_["xy_at_touch"], o_["tilt_max"], o_["OmA_end"]))
    if "sweeps" in which:
        for cg in (0.0, 0.002, 0.0025, 0.003, 0.0045):
            r = run(f"sweep_cg_{cg}", 20.0, hover_cmd, plant_kw=dict(cg_off=(cg, -cg * 0.6)))
            s_ = stats(r, 8.0); out[f"sweep_cg_{cg}"] = s_
            print(f"   CG offset {cg*1e3:.1f} mm (and {-cg*0.6e3:.1f} on y): xy rms {s_['x']['rms']:.3f}/{s_['y']['rms']:.3f} m, tilt max {math.degrees(max(s_['theta']['max'], s_['phi']['max'])):.1f} deg, slider mean {s_['dx']['mean']*1e3:+.1f}/{s_['dy']['mean']*1e3:+.1f} mm, lost {s_['lost']}")
        for nz, dl in ((3.0, 1.0), (1.0, 2.0), (3.0, 2.0)):
            r = run(f"sweep_noise_{nz}_{dl}", 20.0, hover_cmd, plant_kw=dict(cg_off=(0.0015, -0.0010), noise=nz, delay_scale=dl))
            s_ = stats(r, 8.0); out[f"sweep_noise_{nz}_delay_{dl}"] = s_
            print(f"   sensor noise x{nz}, flow/range delay x{dl}: xy rms {s_['x']['rms']:.3f}/{s_['y']['rms']:.3f} m, tilt max {math.degrees(max(s_['theta']['max'], s_['phi']['max'])):.1f} deg, slider max {s_['dx']['max']*1e3:.1f} mm, lost {s_['lost']}")
        r = run("sweep_slider_slow", 20.0, hover_cmd, plant_kw=dict(cg_off=(0.0015, -0.0010), slider_tau=0.15, slider_rate=0.10))
        s_ = stats(r, 8.0); out["sweep_slider_slow"] = s_
        print(f"   slow slider (lag 0.15 s, 0.10 m/s): xy rms {s_['x']['rms']:.3f}/{s_['y']['rms']:.3f} m, tilt max {math.degrees(max(s_['theta']['max'], s_['phi']['max'])):.1f} deg, lost {s_['lost']}")
    json.dump(out, open(os.path.join(HERE, "sim_results_%s.json" % "_".join(which)[:40]), "w"), indent=1, default=float)
