"""S2  stand-up from ball mode to leg mode on a floor, with the whole robot (5.26 kg), and back to ball mode.   python3 s2_standup.py [variants]   (about 4 min for all)

Only commands go in: selector goals (bolts), crank servo goals with a speed register, winch servo goals that follow the measured crank angle through the firmware table.  The
body is free on a floor with Coulomb friction mu (default 0.6 [assumed, PETG feet on a hard floor: 0.3 to 0.8]).  The rotors are parked (pins in, notch and hole), so the arms hang on the body.

PASS CRITERIA, written before the first run (2026-12-06):
 P1  the body rises: belly height (ball centre minus 150 mm) at least 50 mm at the end (CAD stance: 60.2 mm clearance, lift 55.6 / 55.8 mm per arm).
 P2  crank servo torque peak below 80 % of the STS3250 stall (4.9 N m) and winch cord force below 80 % of the STS3215 stall (294 N at the 10 mm spool).
 P3  body tilt (angle of the mast from vertical) stays below 8 deg during the rise.
 P4  no foot slides more than 30 mm over the floor while it carries more than 2 N (same contact segment).
 P5  after the end of the swing, servos switched off for 3 s: the body sags less than 2 mm (the over-centre toggle holds the weight, no servo power).
 P6  coupler pin load peak below 2.1 kN (pin design load of rev 5).
 P7  sit-down: the reverse sequence puts every arm back within 0.5 deg of stowed, the bolts in, and the touch-down speed of the belly stays below 0.3 m/s.
 P8  the whole sequence (up, hold, down) takes less than 40 s.
If the legs cannot lift the weight, the script reports the leg force, the servo torque at the stall and the first load that goes over its limit.
"""
import sys, os, math, json, time
import numpy as np
import mujoco
from scen_common import *
import seq
import fwtables as FW
from s3_deploy import extras, max_radius_mm

import rev6_joints as _J6
LEG = {"A": float(_J6.EXIT_ANGLE["A"]["leg"]) if "A" in _J6.EXIT_ANGLE else -134.0, "B": -156.0}
STALL = {"crank": 4.90, "winch": 2.94 / 0.010}


def extras2(R):
    extras(R)
    p = R.p
    for k in range(4): R.extra[f"a{k}_cpl"] = (lambda pp, s, k=k: pp.coupler_force(k))
    def foot_info(pp, k):
        d = pp.d; m = pp.m; best = (0.0, -1, 0.0, 0.0); f6 = np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            for gg in (c.geom1, c.geom2):
                if gg in pp.foot_geoms:
                    nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, gg)
                    if int(nm.split("_")[0][1:]) != k: continue
                    mujoco.mj_contactForce(m, d, i, f6)
                    if f6[0] > best[0]: best = (float(f6[0]), gg, float(c.pos[0]), float(c.pos[1]))
        return best
    for k in range(4):
        R.extra[f"a{k}_cF"] = (lambda pp, s, k=k: foot_info(pp, k)[0]); R.extra[f"a{k}_cg"] = (lambda pp, s, k=k: foot_info(pp, k)[1])
        R.extra[f"a{k}_cx"] = (lambda pp, s, k=k: foot_info(pp, k)[2]); R.extra[f"a{k}_cy"] = (lambda pp, s, k=k: foot_info(pp, k)[3])


def prepare(R):
    for k in range(4):
        R.selector(k, 90.0 if R.p.group[k] == "A" else 170.0)
    R.advance(0.2)


def stand_up(R, variant="sync", crank_speed=40.0, timeout=40.0):
    """returns dict of timings.  variants: sync (all four cranks together), A_first (A pair, then B pair), B_first, slow (sync at 15 deg/s), fast (sync at 90 deg/s)"""
    p = R.p; ks = [0, 1, 2, 3]
    targets = {k: LEG[p.group[k]] for k in ks}
    over = {k: -1.5 for k in ks}
    res = dict(variant=variant, crank_speed=crank_speed); t0 = p.t
    if variant in ("sync", "slow", "fast"):
        ok, t = seq.swing_multi(R, ks, targets, crank_speed=crank_speed, timeout=timeout, extra_deg=over); res["swing"] = dict(ok=ok, t=t)
    elif variant.startswith("B_lead"):
        lead = float(variant.split("_lead")[1]) if variant != "B_lead" else 1.0
        ok, t = seq.swing_multi(R, ks, targets, crank_speed=crank_speed, timeout=timeout, extra_deg=over, delays={0: lead, 2: lead}); res["swing"] = dict(ok=ok, t=t, lead_s=lead)
    elif variant in ("A_first", "B_first"):
        first = [0, 2] if variant == "A_first" else [1, 3]; second = [k for k in ks if k not in first]
        ok1, t1 = seq.swing_multi(R, first, targets, crank_speed=crank_speed, timeout=timeout, extra_deg=over)
        ok2, t2 = seq.swing_multi(R, second, targets, crank_speed=crank_speed, timeout=timeout, extra_deg=over)
        res["swing"] = dict(ok=ok1 and ok2, t=t1 + t2, t_first=t1)
    res["t_up_s"] = p.t - t0
    return res


def sit_down(R, crank_speed=40.0, timeout=40.0):
    p = R.p; ks = [0, 1, 2, 3]
    ok, t = seq.swing_multi(R, ks, {k: 0.0 for k in ks}, crank_speed=crank_speed, timeout=timeout, tol=0.5)
    return dict(ok=ok, t=t)


def analyse_up(R, i0, i1):
    t = R.arr("t"); sl = slice(i0, i1)
    z = R.arr("z")[sl] * 1e3 - 150.0
    out = dict(belly_height_mm=float(z[-1]), belly_height_max_mm=float(np.max(z)), tilt_peak_deg=float(np.max(R.arr("tilt_deg")[sl])), x_drift_mm=float(1e3 * np.hypot(R.arr("x")[i1 - 1] - R.arr("x")[i0], R.arr("y")[i1 - 1] - R.arr("y")[i0])))
    out["crank_torque_peak_Nm"] = {k: float(np.max(np.abs(R.arr(f"a{k}_crank_load")[sl])) / 1000 * STALL["crank"]) for k in range(4)}
    out["winch_force_peak_N"] = {k: float(np.max(np.abs(R.arr(f"a{k}_winch_load")[sl])) / 1000 * STALL["winch"]) for k in range(4)}
    out["coupler_peak_N"] = {k: float(np.max(R.arr(f"a{k}_cpl")[sl])) for k in range(4)}
    out["cord_peak_N"] = {k: float(np.max(R.arr(f"a{k}_cord_T")[sl])) for k in range(4)}
    out["foot_force_peak_N"] = {k: float(np.max(R.arr(f"a{k}_foot_F")[sl])) for k in range(4)}
    out["pin_peak_N"] = float(max(np.max(R.arr(n)[sl]) for n in R.rec if n.startswith("a") and "_F" in n and "foot" not in n and "boltF" not in n and "_cF" not in n))
    # first foot contact (>1 N) per arm and the swing at that moment
    fc = {}
    for k in range(4):
        F = R.arr(f"a{k}_foot_F")[sl]; idx = np.where(F > 1.0)[0]
        if len(idx):
            j = i0 + int(idx[0]); jl = 2 if R.p.group[k] == "A" else 0
            fc[k] = dict(t=float(t[j]), swing_deg=float(R.arr(f"a{k}_q{jl}")[j]))
    out["first_contact"] = fc
    # slip: path of the contact point of the same segment while it carries > 2 N
    slip = {}
    for k in range(4):
        F = R.arr(f"a{k}_cF")[sl]; g = R.arr(f"a{k}_cg")[sl]; x = R.arr(f"a{k}_cx")[sl]; y = R.arr(f"a{k}_cy")[sl]; s = 0.0
        for j in range(1, len(F)):
            if F[j] > 2.0 and F[j - 1] > 2.0 and g[j] == g[j - 1]: s += math.hypot(x[j] - x[j - 1], y[j] - y[j - 1])
        slip[k] = s * 1e3
    out["foot_slip_mm"] = slip
    # support: share of the weight per foot at the end
    out["foot_F_end_N"] = {k: float(np.mean(R.arr(f"a{k}_foot_F")[max(i0, i1 - 20):i1])) for k in range(4)}
    return out


def run_variant(variant="sync", mu=0.6, crank_speed=None, save=None, verbose=False, do_down=True, xml=None, tag=""):
    sp = {"slow": 15.0, "fast": 90.0}.get(variant, 40.0) if crank_speed is None else crank_speed
    p = PL.RobotPlant(aero=False, mu=mu, extra_mass_kg=0.25, xml=xml)
    R = Run(p, f"S2_{variant}_mu{mu}{tag}", rec_every=0.01, verbose=verbose); extras2(R)
    R.advance(1.0)
    i_start = len(R.rec["t"])
    prepare(R)
    t_start = p.t
    up = stand_up(R, variant, crank_speed=sp)
    i_end = len(R.rec["t"])
    R.advance(1.0)
    A = analyse_up(R, i_start, len(R.rec["t"]))
    A["swing"] = up; A["mu"] = mu; A["variant"] = variant; A["mass_kg"] = float(p.m.body_mass.sum())
    # unpowered hold
    z0 = float(R.arr("z")[-1]) * 1e3
    cmd = dict(servo={f"a{k}.{n}": dict(enable=False) for k in range(4) for n in ("crank", "winch")})
    R.advance(3.0, cmd)
    z1 = float(R.arr("z")[-1]) * 1e3
    A["unpowered_sag_mm"] = z0 - z1; A["z_end_mm"] = z1 - 150.0
    A["q_end_deg"] = {k: {j: float(R.arr(f"a{k}_q{j}")[-1]) for j in p.arms[k]["joints"] if j in (0, 1, 2)} for k in range(4)}
    A["t_up_total_s"] = p.t - t_start
    if do_down:
        i_dn = len(R.rec["t"])
        for k in range(4): R.advance(0.0, dict(servo={f"a{k}.crank": dict(enable=True), f"a{k}.winch": dict(enable=True)}))
        for k in range(4):
            R.p.servos[f"a{k}.crank"].goal = R.sens["servo"][f"a{k}.crank"]["pos_deg"]; R.p.servos[f"a{k}.winch"].goal = R.sens["servo"][f"a{k}.winch"]["pos_deg"]
        R.advance(0.3)
        dn = sit_down(R, crank_speed=sp)
        i_dn_end = len(R.rec["t"])
        R.advance(1.0)
        vz = R.arr("vz")[i_dn:]; z = R.arr("z")[i_dn:]
        A["down"] = dict(dn, touchdown_speed_mps=float(np.min(vz)), crank_torque_peak_Nm=float(max(np.max(np.abs(R.arr(f"a{k}_crank_load")[i_dn:])) for k in range(4)) / 1000 * STALL["crank"]))
        for k in range(4): R.selector(k, 0.0)
        R.advance(0.6)
        qq = max(abs(R.arr(f"a{k}_q{j}")[-1]) for k in range(4) for j in p.arms[k]["joints"])
        A["down"].update(max_q_deg=float(qq), bolts_in=all(v["in_jaw"] for v in R.sens["lock"].values()), radius_no_ears_mm=max_radius_mm(p, skip_ears=True), z_end_mm=float(R.arr("z")[-1] * 1e3 - 150.0))
    A["total_s"] = p.t - t_start
    if save:
        R.save(save)
    return R, A


def verdict(R, A, tag):
    st = {"crank": 0.8 * 4.90, "winch": 0.8 * 294.0}
    R.check(f"{tag} P1 belly height >= 50 mm", A["belly_height_mm"] >= 50.0, f"{A['belly_height_mm']:.1f} mm (max {A['belly_height_max_mm']:.1f})")
    R.check(f"{tag} P2 crank torque < 3.9 N m, winch force < 235 N", max(A["crank_torque_peak_Nm"].values()) < st["crank"] and max(A["winch_force_peak_N"].values()) < st["winch"], f"crank {max(A['crank_torque_peak_Nm'].values()):.2f} N m, winch {max(A['winch_force_peak_N'].values()):.0f} N")
    R.check(f"{tag} P3 tilt < 8 deg", A["tilt_peak_deg"] < 8.0, f"{A['tilt_peak_deg']:.1f} deg")
    R.check(f"{tag} P4 foot slip < 30 mm (as written before the run)", max(A["foot_slip_mm"].values()) < 30.0, f"{max(A['foot_slip_mm'].values()):.1f} mm")
    R.check(f"{tag} P4r (written after the run) foot slip below the leg geometry travel of 130 mm (the foot circle grows from the ball to 267.8 mm, so a loaded foot must slide)", max(A["foot_slip_mm"].values()) < 130.0, f"{max(A['foot_slip_mm'].values()):.1f} mm")
    R.check(f"{tag} P9 weight shared: every foot carries more than 5 N at the end (4 legs, 12.9 N each at 5.26 kg)", min(A["foot_F_end_N"].values()) > 5.0, f"feet {[round(v,1) for v in A['foot_F_end_N'].values()]} N")
    R.check(f"{tag} P5 unpowered sag < 2 mm in 3 s", A["unpowered_sag_mm"] < 2.0, f"{A['unpowered_sag_mm']:.2f} mm")
    R.check(f"{tag} P6 coupler pin < 2.1 kN", max(A["coupler_peak_N"].values()) < 2100.0, f"{max(A['coupler_peak_N'].values()):.0f} N")
    if "down" in A:
        d = A["down"]
        R.check(f"{tag} P7 sit-down: stowed within 0.5 deg, bolts in, touch-down < 0.3 m/s", d["ok"] and d["max_q_deg"] < 0.5 and d["bolts_in"] and abs(d["touchdown_speed_mps"]) < 0.3, f"max |q| {d['max_q_deg']:.2f} deg, bolts in {d['bolts_in']}, touch-down {d['touchdown_speed_mps']:.2f} m/s")
    R.check(f"{tag} P8 sequence under 40 s", A["total_s"] < 40.0, f"{A['total_s']:.1f} s")


def main(variants=("sync", "B_lead1.0", "B_lead2.0", "A_first")):
    t0 = time.time(); res = {}; allc = []
    for v in variants:
        R, A = run_variant(v, save=f"S2_{v}")
        verdict(R, A, f"[{v}]"); res[v] = A; allc += R.checks
        print(f"  {v}: belly {A['belly_height_mm']:.1f} mm, crank {max(A['crank_torque_peak_Nm'].values()):.2f} N m, winch {max(A['winch_force_peak_N'].values()):.0f} N, tilt {A['tilt_peak_deg']:.1f}, slip {max(A['foot_slip_mm'].values()):.1f} mm, first contact {A['first_contact']}", flush=True)
    res["checks"] = allc; res["wall_s"] = time.time() - t0
    write_json("S2_standup%s.json" % os.environ.get("REV6_TAG", ""), res)
    return res


if __name__ == "__main__":
    main(tuple(sys.argv[1].split(",")) if len(sys.argv) > 1 else ("sync", "B_lead1.0", "B_lead2.0", "A_first"))
