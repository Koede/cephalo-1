"""Shared pieces of C3 / C4: a world with the launch cup, the nominal climb to hover, and phase helpers."""
import os, sys, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
from cs import world, fw
import numpy as np

CUP = os.path.join(os.path.dirname(HERE), "physics", "mjcf", "cephalo0_phys_cup.xml")
R_BALL = 0.15; STAGE_MAX_DEG = math.degrees(0.86552)

def make_world(seed=1, **kw):
    w = world.World(aero=True, extra_mass_kg=0.25, xml=CUP, record_every_us=10000, seed=seed, **kw)
    w.add_arm_extras()
    for k in range(2): w.extra[f"cid{k}"] = (lambda w, k=k: w.can[k].stats["busy_us"] * 0.0)
    del w.extra["cid0"], w.extra["cid1"]
    w.extra["steerx"] = lambda w: w.sens["servo"]["steer.x"]["pos_deg"]; w.extra["steery"] = lambda w: w.sens["servo"]["steer.y"]["pos_deg"]
    w.extra["fault_active"] = lambda w: w.fl.info()[0]; w.extra["faultn"] = lambda w: w.kill.faultn
    w.extra["ibusA"] = lambda w: w.i_branch[0]; w.extra["ibusB"] = lambda w: w.i_branch[1]
    w.extra["pinA"] = lambda w: float(w.sens["rotor"]["A"]["pin_in"]); w.extra["pinB"] = lambda w: float(w.sens["rotor"]["B"]["pin_in"])
    w.extra["n_ctrl"] = lambda w: w.fl.telemetry()[12]
    return w

def hz(w): return fw.STATES[w.fstate()]

def run_phase(w, S, name, until, timeout, log=True):
    """run until the condition, return (ok, seconds).  Prints one line."""
    t0 = w.t_us * 1e-6
    ok = w.run(timeout, until=until)
    dt = w.t_us * 1e-6 - t0
    inf = w.fl.info()
    msg = f"[{w.t_us*1e-6:7.2f}] phase {name}: {'ok' if ok else 'TIMEOUT'} after {dt:.2f} s, state {hz(w)}, z {w.truth()['pos'][2]*1e3-150:.0f} mm, pack {w.pack.v_term:.2f} V {w.pack_i:.1f} A, seq fail {fw.SEQ_FAIL[int(inf[4])]}, wall {w.wall:.0f} s"
    print(msg, flush=True); S.notes.append(msg)
    S.data.setdefault("marks", {})[name] = dict(t=w.t_us * 1e-6, ok=bool(ok), dt=dt, state=hz(w))
    return ok, dt

def climb_to_hover(w, S):
    """the nominal command script up to hover: ARM, PROP, TAKEOFF (as the C3 text).  Returns True if hover height was reached."""
    w.run(1.5); w.operator("CMD_ARM"); w.run(0.5)
    w.operator("CMD_PROP"); t_prop = w.t_us * 1e-6
    ok, _ = run_phase(w, S, "deploy", lambda w: w.fstate() in (fw.SI["PROP_READY"], fw.SI["HOLD_FAULT"], fw.SI["KILLED"]), 60.0)
    if hz(w) != "PROP_READY": return False
    w.run(1.0); w.operator("CMD_TAKEOFF"); t_to = w.t_us * 1e-6
    S.data["t_takeoff_cmd"] = t_to
    ok, _ = run_phase(w, S, "spool", lambda w: w.fstate() in (fw.SI["PROP_FLY"], fw.SI["HOLD_FAULT"], fw.SI["KILLED"], fw.SI["SPINDOWN"]), 40.0)
    if hz(w) != "PROP_FLY": return False
    ok, _ = run_phase(w, S, "lift", lambda w: w.truth()["pos"][2] - R_BALL > 0.90 or w.fstate() not in (fw.SI["PROP_FLY"],), 25.0)
    return bool(ok) and hz(w) == "PROP_FLY"
