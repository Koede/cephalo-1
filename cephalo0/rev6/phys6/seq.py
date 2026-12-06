"""Firmware-style command sequences (what the flight firmware will do), used by the scenario scripts.  Every function only issues commands and reads sensors."""
import math
import numpy as np
import fwtables as FW
RPM = math.pi / 30.0


def swing_coordinated(R, k, swing_target, crank_speed=40.0, winch_extra_deg=0.0, timeout=14.0, tol=0.35, hold=0.5):
    """crank servo to the angle that gives `swing_target` (table), winch pays out in step from the measured crank angle (100 Hz tick), A and B leg hinge or A exit hinge.
    Returns (ok, time).  The last `hold` seconds keep the servos on."""
    g = R.p.group[k]; crank = f"a{k}.crank"; winch = f"a{k}.winch"
    goal = FW.crank_deg_for_swing(g, swing_target)
    lever_arm = FW.tables(g)["jp"]
    state = dict(t_reach=None)
    def tick(r):
        cr = r.sens["servo"][crank]["pos_deg"]; sw = FW.swing_for_crank_deg(g, cr)
        c = dict(servo={winch: dict(goal_deg=FW.winch_deg_for_swing(g, sw) + winch_extra_deg, speed_dps=240.0)})
        if state.get("first") is None: c["servo"][crank] = dict(goal_deg=goal, speed_dps=crank_speed, enable=True); c["servo"][winch]["enable"] = True; state["first"] = True
        return c
    def reached(r):
        ok = abs(r.sens["servo"][crank]["pos_deg"] - goal) < tol and not r.sens["servo"][crank]["moving"]
        if ok and state["t_reach"] is None: state["t_reach"] = r.p.t
        return ok and r.p.t - state["t_reach"] > hold
    t0 = R.p.t
    ok = R.advance(timeout, until=reached, tick=tick)
    return ok, R.p.t - t0


def spool(R, wA_rpm, wB_rpm, rate_rad_s2=100.0, timeout=20.0, tol_rpm=8.0, torque_limit=3.6):
    """flight firmware speed ramp for both ESCs (CMD frame at 500 Hz).  rate: set-point ramp, rad/s2.  Returns time to within tol of both targets."""
    tA, tB = wA_rpm * RPM, wB_rpm * RPM
    if not R.esc_cmd:
        R.esc_cmd = {g: dict(mode=1, omega_cmd=0.0, torque_limit=torque_limit, arm=True) for g in "AB"}
    for g in "AB": R.esc_cmd[g]["torque_limit"] = torque_limit
    t0 = R.p.t
    def tick(r):
        for g, tg in (("A", tA), ("B", tB)):
            c = r.esc_cmd[g]["omega_cmd"]; step = rate_rad_s2 * 0.002
            r.esc_cmd[g]["omega_cmd"] = c + max(-step, min(step, tg - c))
        return None
    def done(r):
        return all(abs(r.sens["rotor"][g]["omega"] - tg) < tol_rpm * RPM for g, tg in (("A", tA), ("B", tB)))
    ok = R.advance(timeout, until=done, tick=tick)
    return ok, R.p.t - t0


def esc_off(R):
    R.esc_cmd = {}


def park(R, creep=0.3, fast=1.0, release_deg=8.0, cut_deg=0.15, timeout=40.0):
    """firmware park sequence for both rotors (as the body2 T3 test): pins out, creep toward the index (encoder angle, 14 bit) at `fast` then `creep` rad/s, release the pin
    spring when within `release_deg` of the index, cut the torque `cut_deg` before the index.  The pin spring and the notch (or hole) do the rest.  Returns (ok, time)."""
    p = R.p; t0 = p.t
    p.pin_cmd = {"A": 1.0, "B": 1.0}
    state = {g: dict(released=False, cut=False) for g in "AB"}
    for g in "AB": R.esc_cmd[g] = dict(mode=3, omega_cmd=0.0, torque_limit=1.0, arm=True)
    sgn = {"A": 1.0, "B": -1.0}
    def tick(r):
        for g in "AB":
            ang = r.sens["rotor"][g]["angle_rad"]; e = (ang + math.pi) % (2 * math.pi) - math.pi          # rad, + means past the index
            ed = math.degrees(e); st = state[g]
            if st["cut"]: r.esc_cmd[g].update(mode=4, omega_cmd=0.0, torque_limit=0.0); continue
            v = -math.copysign(fast if abs(ed) > 25.0 else creep, e)                                    # rotor speed about +z toward the index
            r.esc_cmd[g].update(mode=3, omega_cmd=v * sgn[g], torque_limit=1.0)
            if abs(ed) < release_deg and not st["released"]:
                r.p.pin_cmd[g] = 0.0; st["released"] = True
            if st["released"] and abs(ed) < cut_deg: st["cut"] = True
        return None
    def done(r): return all(state[g]["cut"] for g in "AB") and r.sens["rotor"]["A"]["pin_in"] and r.sens["rotor"]["B"]["pin_in"]
    ok = R.advance(timeout, until=done, tick=tick)
    R.advance(0.3, tick=tick)
    return ok, p.t - t0


def swing_multi(R, ks, targets, crank_speed=40.0, timeout=30.0, tol=0.4, hold=0.3, slack_mm=0.2, extra_deg=None, tick_extra=None, delays=None):
    """several arms at once (leg mode): each crank servo goes to the table angle of its target swing at crank_speed (deg/s), each winch follows the measured crank angle every tick (the firmware table).
    targets: dict k -> swing (deg, <= 0).  extra_deg: dict k -> extra crank angle past the table end (over-centre, the same sign as the swing).  Returns (ok, time)."""
    p = R.p; first = dict(); goal = {}
    for k in ks:
        g = p.group[k]
        goal[k] = FW.crank_deg_for_swing(g, targets[k]) + (0.0 if not extra_deg else extra_deg.get(k, 0.0))
    st = dict(t_reach=None); tstart = p.t
    def tick(r):
        c = {"servo": {}}
        for k in ks:
            if delays and r.p.t - tstart < delays.get(k, 0.0): continue
            g = r.p.group[k]; cr = r.sens["servo"][f"a{k}.crank"]["pos_deg"]; sw = FW.swing_for_crank_deg(g, cr)
            w = dict(goal_deg=FW.winch_deg_for_swing(g, sw, slack_mm=slack_mm), speed_dps=240.0)
            if k not in first: first[k] = True; w["enable"] = True; c["servo"][f"a{k}.crank"] = dict(goal_deg=goal[k], speed_dps=crank_speed, enable=True)
            c["servo"][f"a{k}.winch"] = w
        if tick_extra: tick_extra(r, c)
        return c
    def reached(r):
        if delays and r.p.t - tstart < max(delays.values()) + 0.5: return False
        ok = all(abs(r.sens["servo"][f"a{k}.crank"]["pos_deg"] - goal[k]) < tol and not r.sens["servo"][f"a{k}.crank"]["moving"] for k in ks)
        if ok and st["t_reach"] is None: st["t_reach"] = r.p.t
        return ok and r.p.t - st["t_reach"] > hold
    t0 = p.t
    ok = R.advance(timeout, until=reached, tick=tick)
    return ok, p.t - t0
