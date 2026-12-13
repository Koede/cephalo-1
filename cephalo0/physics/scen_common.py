"""Common helpers for the scenario scripts: a recorder around RobotPlant, firmware-style moves (command, wait, check), pass/fail lines, plots."""
import os, sys, math, json, time
import numpy as np
import mujoco
PHYS = os.path.dirname(os.path.abspath(__file__))
if PHYS not in sys.path: sys.path.insert(0, PHYS)
import plant as PL
import fwtables as FW

import campaign_cfg as CCFG
OUT = os.path.join(PHYS, "out", CCFG.OUTDIR); TRACE = os.path.join(PHYS, "traces", CCFG.OUTDIR); FIG = os.path.join(PHYS, "figs"); TRACE_ROOT = os.path.join(PHYS, "traces")
_TAG = CCFG.TAG
for p in (OUT, TRACE, FIG): os.makedirs(p, exist_ok=True)


def _merge(a, b):
    for k, v in b.items():
        if isinstance(v, dict) and isinstance(a.get(k), dict): _merge(a[k], v)
        else: a[k] = v


class Run:
    def __init__(self, plant, name, rec_every=0.01, verbose=True):
        self.p = plant; self.name = name; self.rec_every = rec_every; self.verbose = verbose
        self.rec = {}; self.events = []; self._next = 0.0; self.t0 = plant.t; self.sens = plant.sensors(); self.checks = []
        self.wall0 = time.time(); self.esc_cmd = {}

    # ---- logging
    def ev(self, msg):
        s = f"t={self.p.t:7.3f}s  {msg}"; self.events.append(s)
        if self.verbose: print("  " + s, flush=True)

    def check(self, label, ok, detail=""):
        self.checks.append(dict(label=label, ok=bool(ok), detail=detail))
        print(("PASS  " if ok else "FAIL  ") + f"[{self.name}] {label}  {detail}", flush=True)
        return ok

    def record(self):
        p = self.p; d = p.d; s = self.sens; r = self.rec
        def add(k, v): r.setdefault(k, []).append(float(v))
        add("t", p.t)
        tr = s["truth"]; R = tr["R"]
        add("x", tr["pos"][0]); add("y", tr["pos"][1]); add("z", tr["pos"][2])
        add("tilt_deg", math.degrees(math.acos(max(-1, min(1, R[2, 2])))))
        add("roll_deg", math.degrees(math.atan2(R[2, 1], R[2, 2]))); add("pitch_deg", math.degrees(-math.asin(max(-1, min(1, R[2, 0])))))
        add("yaw_deg", math.degrees(math.atan2(R[1, 0], R[0, 0])))
        add("vx", tr["v_world"][0]); add("vy", tr["v_world"][1]); add("vz", tr["v_world"][2])
        add("wA", tr["wA"]); add("wB", tr["wB"])
        for g in "AB":
            add(f"tau{g}", p.last_tau[g]); add(f"iq{g}", p.esc[g].iq); add(f"ibus{g}", p.esc[g].i_bus); add(f"Tw{g}", p.esc[g].T_w)
            add(f"pin{g}", s["rotor"][g]["pin_pos_mm"])
        for k, arm in p.arms.items():
            for j, jid in arm["joints"].items(): add(f"a{k}_q{j}", math.degrees(d.qpos[p.m.jnt_qposadr[jid]]))
            add(f"a{k}_winch_deg", s["servo"][f"a{k}.winch"]["pos_deg"]); add(f"a{k}_crank_deg", s["servo"][f"a{k}.crank"]["pos_deg"])
            add(f"a{k}_winch_load", s["servo"][f"a{k}.winch"]["load_permille"]); add(f"a{k}_crank_load", s["servo"][f"a{k}.crank"]["load_permille"])
            add(f"a{k}_sel", p.sel_pos[k])
            for b, bd in arm["bolts"].items(): add(f"a{k}_bolt_{b}", s["lock"][f"a{k}.{b}"]["x_mm"])
            L = d.ten_length[arm["cord"]]; add(f"a{k}_cord_mm", L * 1e3)
            Fj = {j: float(np.linalg.norm(d.sensordata[a:a + 3])) for j, a in arm["F"].items()}
            for j, v in Fj.items(): add(f"a{k}_F{j}", v)
        # foot contact force per arm
        ff = {k: 0.0 for k in range(4)}; f6 = np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            for gg in (c.geom1, c.geom2):
                if gg in p.foot_geoms:
                    nm = mujoco.mj_id2name(p.m, mujoco.mjtObj.mjOBJ_GEOM, gg); k = int(nm.split("_")[0][1:])
                    mujoco.mj_contactForce(p.m, d, i, f6); ff[k] += f6[0]
        for k in range(4): add(f"a{k}_foot_F", ff[k])
        add("ncon", d.ncon)
        add("pack_I", s["power"]["pack_I"]); add("servo12_I", s["power"]["iservo_12V"]); add("servo6_I", s["power"]["iservo_6V"])
        if p.aero is not None and s["aero"]:
            for g in "AB":
                add(f"T{g}", s["aero"][g]["T"]); add(f"Mz{g}", s["aero"][g]["Mz"])
        for key, fn in getattr(self, "extra", {}).items(): add(key, fn(p, s))

    # ---- stepping
    def advance(self, T, cmd=None, chunk=0.002, until=None, check_every=0.02, tick=None):
        """run T seconds (or until `until(self)` is true, checked every check_every).  `cmd` is applied once at the start.
        self.esc_cmd (dict g -> kwargs of ESC.command) is re-sent every chunk (the CMD frame runs at 500 Hz).  tick(run) may return more commands every chunk."""
        n = int(round(T / chunk)); first = True; tcheck = self.p.t
        for i in range(n):
            c = {}
            if cmd is not None and first: c.update(cmd)
            if self.esc_cmd: c["esc"] = {g: dict(v) for g, v in self.esc_cmd.items()}
            if tick is not None:
                extra = tick(self)
                if extra: _merge(c, extra)
            first = False
            self.sens = self.p.step(chunk, c)
            if self.p.t >= self._next - 1e-9:
                self.record(); self._next = self.p.t + self.rec_every
            if until is not None and self.p.t - tcheck >= check_every - 1e-9:
                tcheck = self.p.t
                if until(self): return True
            if not np.isfinite(self.p.d.qpos).all(): self.ev("NaN in the state"); return False
        return False if until is not None else True

    def hold(self, T, cmd=None): return self.advance(T, cmd)

    def servo_move(self, name, goal_deg, speed=None, timeout=8.0, tol=0.6, **kw):
        """firmware move: set goal and wait until the measured position is within tol deg and the servo reports 'not moving'.  returns (ok, time)"""
        t0 = self.p.t
        v = dict(goal_deg=goal_deg);
        if speed is not None: v["speed_dps"] = speed
        v.update(kw)
        ok = self.advance(timeout, dict(servo={name: v}), until=lambda s: abs(s.sens["servo"][name]["pos_deg"] - goal_deg) < tol and not s.sens["servo"][name]["moving"])
        return ok, self.p.t - t0

    def selector(self, arm, goal_deg, timeout=2.0):
        t0 = self.p.t
        ok = self.advance(timeout, dict(selector={f"a{arm}": goal_deg}), until=lambda s: abs(s.p.sel_pos[arm] - goal_deg) < 0.5)
        self.advance(0.15)
        return ok, self.p.t - t0

    def save(self, tag=None):
        np.savez_compressed(os.path.join(TRACE, f"{tag or self.name}{_TAG}.npz"), **{k: np.array(v) for k, v in self.rec.items()})

    def arr(self, k): return np.array(self.rec[k])

    def window(self, k, t0, t1):
        t = self.arr("t"); m = (t >= t0) & (t <= t1); return self.arr(k)[m]


def write_json(name, obj):
    def conv(o):
        if isinstance(o, (np.floating, np.integer)): return o.item()
        if isinstance(o, np.ndarray): return o.tolist()
        if isinstance(o, set): return sorted(o)
        raise TypeError(type(o))
    b, e = os.path.splitext(name)
    json.dump(obj, open(os.path.join(OUT, b + _TAG + e), "w"), indent=1, default=conv)
