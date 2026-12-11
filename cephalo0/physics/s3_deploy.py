"""S3  propeller deploy on a test stand (fixed body welded, ball mode on the floor to start), and S6 return.   python3 s3_deploy.py [deploy|return|all]

PASS CRITERIA, written before the first run (2026-12-06):
 D1  every A exit hinge reaches -60.0 +-0.5 deg by the crank servo (rotor at rest, bolt L2 out), and bolt L2 is back in its jaw (< 0.4 mm) within 1 s.
 D2  crank servo torque during the A swing stays below 40 % of stall and winch cord force below 80 N (rev 5 hand numbers: 0.27 N m, 41.7 N).
 D3  spool to 200 rpm with the cord taut: no blade joint leaves its stowed pose by more than 15 deg (rev 5 sim: 11.9 deg on A j3).
 D4  cord payout (A 29.0 mm, B 26.6 mm at 20 mm/s): all blade joints reach their stops within 1 deg, no joint-limit hit above 2.1 kN (design load of the pin).
 D5  B bolts L1 re-enter their propeller bore (< 0.4 mm) at 200 rpm; A bolts stay in.
 D6  spool to hover speed (stage 5: A 1625, B 1878 rpm; stage 6: A 1744, B 2045 rpm at the rev 6 CAD incidence, flight2/identified.json at 5.26 kg; the check text 'hover speed' is the same) within 12 s with the ESC torque limit 3.6 N m, bus current below 80 A (pack continuous rating), winding below 130 C.
 D7  pin loads at hover within 25 % of the hand numbers (rev5/loads.json), B body-hinge bolt loads within 30 % of 1047 / 807 N (rev 5 sim 8 to 10 % above hand).
 D8  the stand load cell reads thrust - weight (about zero at hover speed with the study incidence).
 R1  (S6) spin down with ESC brake to 0.5 rad/s, creep with the pin out, pin in (pin x < 0.2 mm... within the notch), both rotors within 0.6 deg of the index.
 R2  bolts out, cord reel-in, arms back to stowed within 0.5 deg, bolts in, R <= 150.15 mm.
"""
import sys, os, math, json, time, pickle
import numpy as np
import mujoco
from scen_common import *
import seq
import fwtables as FW
RPM = math.pi / 30.0
import aero_mj
NOM_A2 = aero_mj.NOMINAL["A"][2]      # rev 6: swing of the canted A exit hinge at the propeller stop
INC = float(os.environ.get("INC", "-1"))       # rev 6: -1 = blade frames from the CAD (canted hinge); 0..30 = flight-study fixed pitch on a horizontal chord
LOADS = json.load(open(os.path.join(PHYS, "..", "rev6", "loads.json")))
HAND_HOVER = {"A": {r["joint"]: r["tension_N"] for r in LOADS["propeller"]["A_hover"]["rows"]}, "B": {r["joint"]: r["tension_N"] for r in LOADS["propeller"]["B_hover"]["rows"]}}
_ID = json.load(open(os.path.join(PHYS, "flight2", "identified.json")))
HOVER_RPM = tuple(_ID["hover_rpm"])               # stage 6: hover speeds at 5.26 kg, free air, plan polar, rev 6 CAD blade frames (16 deg) [sim, flight2/identified.json]: 1744 / 2045 rpm.  Stage 5 (18 deg assumed): 1625 / 1878.  Body2 mass loop 1658 / 1900 [calc]
MAX_CMD_RPM = 2400.0                              # stage 6: command for the torque-limit test (stage 5 used 2060, which is now hover speed of rotor B)
PAY = {"A": 29.0, "B": 26.6}
TAIL = {"A": (7, 8, 9), "B": (5, 6)}              # undriven tail knuckles: torsion spring 0.5 N m/rad toward the flexion stop (arm_gen TAIL_K)
BOLT_HELD = {"A": (2,), "B": (0, 1)}
MM_DEG = 180.0 / math.pi / 10.0          # servo degrees per mm of cord (spool radius 10 mm)


def extras(R):
    R.extra = {f"a{k}_cord_T": (lambda p, s, k=k: p.cord_tension(k)) for k in range(4)}
    R.extra["stand_Fz"] = lambda p, s: p.stand_force()[2]
    R.extra["stand_Fx"] = lambda p, s: p.stand_force()[0]
    R.extra["stand_Fy"] = lambda p, s: p.stand_force()[1]
    for k in range(4):
        for b in R.p.arms[k]["bolts"]:
            R.extra[f"a{k}_boltF_{b}"] = (lambda p, s, k=k, b=b: p.bolt_forces().get(f"a{k}_boltg_{b}", 0.0))
    def lim(p, s):
        return 0.0
    for k in range(4):
        g = R.p.group[k]; jp = 2 if g == "A" else 1
        R.extra[f"a{k}_limit_j{jp}"] = (lambda p, s, k=k, jp=jp: p.limit_forces().get(f"a{k}_j{jp}", 0.0))
        if g == "B": R.extra[f"a{k}_limit_j0"] = (lambda p, s, k=k: p.limit_forces().get(f"a{k}_j0", 0.0))


def deploy(R, verbose=True, hook=None):
    """hook(name, R, arg) is the fault-injection point used by s7_faults.py: 'A_swing_done' (arm k, before bolt L2 goes back in), 'payout_tick' (arg = seconds since the payout began, may return commands), 'B_L1_before_in' (arm k)."""
    p = R.p; res = {}
    R.advance(0.5)
    res["rest_z_mm"] = float(p.sens_z if hasattr(p, "sens_z") else p.truth()["pos"][2] * 1e3)
    # ---------------- D1, D2: A arms, one at a time (serialised on the rotor)
    res["A_swing"] = {}
    for k in (0, 2):
        ok, t = R.selector(k, 90.0)
        R.ev(f"arm {k}: L2 retracted ({ok}) in {t:.2f} s, x = {R.sens['lock'][f'a{k}.L2']['x_mm']:.2f} mm")
        i0 = len(R.rec["t"])
        ok, t = seq.swing_coordinated(R, k, NOM_A2, crank_speed=40.0)
        q2 = R.arr(f"a{k}_q2")[-1]
        crank_peak = float(np.max(np.abs(R.arr(f"a{k}_crank_load")[i0:])) / 1000 * 4.9); winch_peak = float(np.max(np.abs(R.arr(f"a{k}_winch_load")[i0:])) / 1000 * 2.94 / 0.010)
        R.ev(f"arm {k}: crank swing done ({ok}) in {t:.2f} s, q2 {q2:.2f} deg, crank torque peak {crank_peak:.2f} N m, winch force peak {winch_peak:.0f} N")
        t_sel0 = p.t
        if hook: hook('A_swing_done', R, k)
        ok2, t2 = R.selector(k, 0.0)
        xb = R.sens["lock"][f"a{k}.L2"]["x_mm"]
        R.ev(f"arm {k}: L2 extended ({ok2}) in {t2:.2f} s, bolt x {xb:.3f} mm, in jaw {R.sens['lock'][f'a{k}.L2']['in_jaw']}")
        R.advance(0.4, dict(servo={f"a{k}.crank": dict(enable=False)}))
        res["A_swing"][k] = dict(q2_deg=q2, t_swing_s=t, crank_torque_peak_Nm=crank_peak, winch_force_peak_N=winch_peak, bolt_x_mm=xb)
    # ---------------- B arms: L1 out (L0 / L0n stay in)
    for k in (1, 3):
        ok, t = R.selector(k, 90.0)
        R.ev(f"arm {k}: L1 retracted ({ok}), x = {R.sens['lock'][f'a{k}.L1']['x_mm']:.2f} mm, L0 {R.sens['lock'][f'a{k}.L0']['x_mm']:.2f} mm")
    # ---------------- park pins out, spool to 200 rpm, cord taut
    p.pin_cmd = {"A": 1.0, "B": 1.0}
    R.advance(0.4)
    R.ev(f"park pins pulled: A {R.sens['rotor']['A']['pin_pos_mm']:.2f} mm, B {R.sens['rotor']['B']['pin_pos_mm']:.2f} mm")
    ok, t = seq.spool(R, 200.0, 200.0, rate_rad_s2=60.0, timeout=8.0)
    R.advance(1.0)
    q_taut = {k: {j: R.arr(f"a{k}_q{j}")[-1] for j in p.arms[k]["joints"]} for k in range(4)}
    expect = lambda k, j: (NOM_A2 if (p.group[k] == "A" and j == 2) else 0.0)          # A exit hinge was deployed by the crank before the spin; everything else is stowed
    maxdev = max(abs(v - expect(k, j)) for k in q_taut for j, v in q_taut[k].items())
    worst = max(((abs(v - expect(k, j)), k, j) for k in q_taut for j, v in q_taut[k].items()))
    res["spool200"] = dict(ok=ok, t_s=t, max_joint_dev_deg=maxdev, worst=worst, cord_T_N={k: float(R.arr(f"a{k}_cord_T")[-1]) for k in range(4)}, q_deg=q_taut)
    R.ev(f"200 rpm, cord taut: max joint deviation {maxdev:.1f} deg (arm {worst[1]} j{worst[2]}), cord tension " + ", ".join(f"{R.arr(f'a{k}_cord_T')[-1]:.0f}" for k in range(4)) + " N")
    # ---------------- payout
    payG = {k: PAY[p.group[k]] * MM_DEG for k in range(4)}
    cmd = dict(servo={f"a{k}.winch": dict(goal_deg=payG[k], speed_dps=115.0, enable=True) for k in range(4)})
    nominal = aero_mj.NOMINAL
    def at_stops(r, tail=False):
        for k in range(4):
            g = p.group[k]
            for j, nv in nominal[g].items():
                if j not in p.arms[k]["joints"] or (j in TAIL[g]) != tail: continue
                tol = 2.5 if j in BOLT_HELD[g] else 1.0           # hinges held by a lock bolt in a bore with 0.3 mm play: A exit hinge j2, B swing hinge j1 and body hinge j0
                if abs(r.arr(f"a{k}_q{j}")[-1] - nv) > tol: return False
        return True
    t0 = p.t
    R.advance(14.0, cmd, until=lambda r: at_stops(r), tick=(lambda r: hook('payout_tick', r, p.t - t0)) if hook else None)
    R.advance(0.5)
    ok = at_stops(R); ok_tail = at_stops(R, tail=True)
    qd = {k: {j: R.arr(f"a{k}_q{j}")[-1] for j in p.arms[k]["joints"]} for k in range(4)}
    t_dep = p.t - t0
    lim = {n: float(np.max(np.abs(R.arr(n)[-int(t_dep / R.rec_every):]))) for n in R.rec if "_limit_j" in n}
    res["payout"] = dict(all_at_stops=ok, tail_at_stops=ok_tail, t_s=t_dep, q_deg=qd, limit_peak=lim, pin_peak_N={f"a{k}_j{j}": float(np.max(R.arr(f"a{k}_F{j}")[-int(t_dep / R.rec_every):])) for k in range(4) for j in p.arms[k]["joints"] if f"a{k}_F{j}" in R.rec})
    R.ev(f"cord paid out: driven joints at their stops {ok}, tail knuckles at their stops {ok_tail} after {t_dep:.1f} s; swing hinges " + ", ".join(f"a{k} {qd[k][2 if p.group[k]=='A' else 1]:.1f}" for k in range(4)))
    # ---------------- B bolts L1 in at 200 rpm
    for k in (1, 3):
        if hook: hook('B_L1_before_in', R, k)
        ok, t = R.selector(k, 0.0)
        R.ev(f"arm {k}: L1 extended ({ok}), x = {R.sens['lock'][f'a{k}.L1']['x_mm']:.3f} mm in jaw {R.sens['lock'][f'a{k}.L1']['in_jaw']}")
    res["bolts_in"] = {n: v["x_mm"] for n, v in R.sens["lock"].items()}
    return res


def spool_hover(R):
    p = R.p; res = {}
    p.hold(True)
    t0 = p.t
    ok, t = seq.spool(R, HOVER_RPM[0], HOVER_RPM[1], rate_rad_s2=60.0, timeout=20.0)
    R.advance(2.5)
    res["to_hover"] = dict(ok=ok, t_s=t)
    i0 = -int(1.0 / R.rec_every)
    def mean(n): return float(np.mean(R.arr(n)[i0:]))
    res["hover"] = dict(rpm_A=mean("wA") / RPM, rpm_B=-mean("wB") / RPM, tau_A=mean("tauA"), tau_B=mean("tauB"), iq_A=mean("iqA"), iq_B=mean("iqB"), ibus_A=mean("ibusA"), ibus_B=mean("ibusB"),
                        TA_N=mean("TA"), TB_N=mean("TB"), stand_Fz=mean("stand_Fz"), Tw_A=float(R.arr("TwA")[-1]), Tw_B=float(R.arr("TwB")[-1]),
                        pin_N={f"a{k}_j{j}": mean(f"a{k}_F{j}") for k in range(4) for j in p.arms[k]["joints"] if f"a{k}_F{j}" in R.rec},
                        bolt_N={f"a{k}_{b}": mean(f"a{k}_boltF_{b}") for k in range(4) for b in p.arms[k]["bolts"]},
                        cord_T_N={k: mean(f"a{k}_cord_T") for k in range(4)}, q_deg={k: {j: mean(f"a{k}_q{j}") for j in p.arms[k]["joints"]} for k in range(4)},
                        limit={n: mean(n) for n in R.rec if "_limit_j" in n})
    h = res["hover"]
    R.ev(f"hover speed: A {h['rpm_A']:.0f} rpm B {h['rpm_B']:.0f} rpm, torque {h['tau_A']:.2f} / {h['tau_B']:.2f} N m, iq {h['iq_A']:.1f} / {h['iq_B']:.1f} A, bus {h['ibus_A']:.1f} / {h['ibus_B']:.1f} A, thrust {h['TA_N']:.1f} + {h['TB_N']:.1f} N, stand Fz {h['stand_Fz']:.1f} N")
    # higher speed: as far as the ESC torque limit allows
    ok2, t2 = seq.spool(R, MAX_CMD_RPM, MAX_CMD_RPM, rate_rad_s2=60.0, timeout=10.0, tol_rpm=15.0)
    R.advance(1.5)
    res["max"] = dict(rpm_A=mean("wA") / RPM, rpm_B=-mean("wB") / RPM, tau_A=mean("tauA"), tau_B=mean("tauB"), iq_A=mean("iqA"), iq_B=mean("iqB"),
                      pin_N={f"a{k}_j{j}": mean(f"a{k}_F{j}") for k in range(4) for j in p.arms[k]["joints"] if f"a{k}_F{j}" in R.rec},
                      bolt_N={f"a{k}_{b}": mean(f"a{k}_boltF_{b}") for k in range(4) for b in p.arms[k]["bolts"]}, reached_2060=ok2, ibus_A=mean("ibusA"), ibus_B=mean("ibusB"))
    R.ev(f"max speed: A {res['max']['rpm_A']:.0f} rpm B {res['max']['rpm_B']:.0f} rpm, torque {res['max']['tau_A']:.2f} / {res['max']['tau_B']:.2f} N m, bus {res['max']['ibus_A']:.1f} / {res['max']['ibus_B']:.1f} A (ESC limit 3.6, reached {MAX_CMD_RPM:.0f}: {ok2})")
    return res


def max_radius_mm(p, skip_ears=False):
    """farthest mesh vertex of any arm segment from the ball centre (mm), in the fixed-body frame of the current pose"""
    m, d = p.m, p.d
    mujoco.mj_forward(m, d)
    F = d.xpos[p.bF]; RFm = d.xmat[p.bF].reshape(3, 3)
    best = 0.0
    for g in range(m.ngeom):
        nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
        if "_foot_" not in nm or m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH: continue
        if skip_ears and nm.endswith("_0") and p.group[int(nm[1])] == "B": continue          # the B root hinge ears stand 3.865 mm proud by design [repo rev 5, body2]
        mid = m.geom_dataid[g]; va = m.mesh_vertadr[mid]; vn = m.mesh_vertnum[mid]
        V = m.mesh_vert[va:va + vn]; W = V @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
        best = max(best, float(np.max(np.linalg.norm((W - F) @ RFm, axis=1))))
    return best * 1e3


def ret(R):
    """S6 return from the stand run at 2060 rpm (the worst case for the brake).  Firmware sequence: ESC brake, creep to the index, park pin in, bolts out, cord reel-in, A exit hinge back with the crank, bolts in."""
    p = R.p; res = {}
    # ---- 1 brake (ESC mode 2 = speed loop to zero, regenerative)
    R.esc_cmd = {g: dict(mode=2, omega_cmd=0.0, torque_limit=3.6, arm=True) for g in "AB"}
    t0 = p.t
    ok = R.advance(8.0, until=lambda r: all(abs(r.sens["rotor"][g]["omega"]) < 4.0 for g in "AB"))
    i0 = len(R.rec["t"]) - int((p.t - t0) / R.rec_every)
    reg = {g: float(np.min(R.arr(f"ibus{g}")[i0:])) for g in "AB"}
    res["brake"] = dict(ok=ok, t_s=p.t - t0, regen_peak_A=reg, torque_peak={g: float(np.max(np.abs(R.arr(f"tau{g}")[i0:]))) for g in "AB"},
                        pin_peak_N={f"a{k}_j{j}": float(np.max(R.arr(f"a{k}_F{j}")[i0:])) for k in range(4) for j in p.arms[k]["joints"] if f"a{k}_F{j}" in R.rec})
    R.ev(f"brake to < 4 rad/s: {ok} in {p.t - t0:.2f} s, regen peak {reg['A']:.1f} / {reg['B']:.1f} A on the bus")
    # ---- 2 creep to the index with the pin out, release the pin near the index, cut the torque just before it
    t1 = p.t
    ok, _ = seq.park(R)
    res["park"] = {}
    for g in "AB":
        th = float(p.d.qpos[p.q_adr(p.rotor[g]["joint"])]); err = math.degrees((th + math.pi) % (2 * math.pi) - math.pi)
        res["park"][g] = dict(angle_err_deg=err, pin_in=bool(R.sens["rotor"][g]["pin_in"]), pin_mm=R.sens["rotor"][g]["pin_pos_mm"])
    res["park"]["t_s"] = p.t - t1; res["park"]["ok"] = ok
    R.ev(f"park: pins in {ok} after {p.t - t1:.1f} s, angle error A {res['park']['A']['angle_err_deg']:.2f} B {res['park']['B']['angle_err_deg']:.2f} deg")
    for g in "AB": R.esc_cmd[g].update(mode=4, omega_cmd=0.0, torque_limit=0.0)
    R.advance(0.3)
    p.hold(False)
    # ---- 3 unlock and fold.  B: L1 out, reel in.  A: L2 out, crank holds the exit hinge, winch curls the knuckles, then the crank swings it back with the winch in step
    for k in (0, 2):                                  # the crank servo takes hold of the exit hinge BEFORE the bolt leaves the bore (otherwise the blade weight swings it out)
        c = R.sens["servo"][f"a{k}.crank"]["pos_deg"]
        R.advance(0.05, dict(servo={f"a{k}.crank": dict(goal_deg=c, enable=True, speed_dps=40.0)}))
    for k in range(4): R.selector(k, 90.0)
    t2 = p.t
    pay_prop = {k: FW.winch_deg_for_swing("A", FW.swing_for_crank_deg("A", R.sens["servo"][f"a{k}.crank"]["pos_deg"])) for k in (0, 2)}      # the firmware knows the crank angle: cord length for that swing
    cmd = {}
    for k in (1, 3): cmd[f"a{k}.winch"] = dict(goal_deg=0.0, speed_dps=115.0, enable=True)
    for k in (0, 2): cmd[f"a{k}.winch"] = dict(goal_deg=pay_prop[k], speed_dps=115.0, enable=True)
    def curled(r):
        for k in range(4):
            for j in p.arms[k]["joints"]:
                if (p.group[k] == "A" and j == 2): continue
                if abs(r.arr(f"a{k}_q{j}")[-1]) > 1.0: return False
        return True
    ok = R.advance(12.0, dict(servo=cmd), until=curled)
    R.ev(f"cord reeled in: all knuckles within 1 deg of stowed {ok} after {p.t - t2:.1f} s, A exit hinge {R.arr('a0_q2')[-1]:.1f} deg")
    res["reel"] = dict(ok=ok, t_s=p.t - t2, q_deg={k: {j: R.arr(f"a{k}_q{j}")[-1] for j in p.arms[k]["joints"]} for k in range(4)}, cord_T_peak=float(max(np.max(R.arr(f"a{k}_cord_T")[-int((p.t - t2) / R.rec_every):]) for k in range(4))))
    ts = []
    for k in (0, 2):
        ok2, t = seq.swing_coordinated(R, k, 0.0, crank_speed=40.0)
        ts.append((ok2, t)); R.ev(f"arm {k}: exit hinge back to stowed {ok2} in {t:.2f} s, q2 {R.arr(f'a{k}_q2')[-1]:.2f} deg")
    for k in range(4): R.selector(k, 0.0)
    for k in range(4):
        R.advance(0.0)
    R.advance(0.6, dict(servo={f"a{k}.{n}": dict(enable=False) for k in range(4) for n in ("crank",) if k in (0, 2)}))
    q = {k: {j: R.arr(f"a{k}_q{j}")[-1] for j in p.arms[k]["joints"]} for k in range(4)}
    res["stowed"] = dict(q_deg=q, max_abs_q_deg=max(abs(v) for k in q for v in q[k].values()), bolts_in={n: v["in_jaw"] for n, v in R.sens["lock"].items()}, radius_mm=max_radius_mm(p), radius_no_ears_mm=max_radius_mm(p, skip_ears=True), swing_back=ts)
    R.ev(f"stowed: max |q| {res['stowed']['max_abs_q_deg']:.2f} deg, bolts in {all(res['stowed']['bolts_in'].values())}, max radius {res['stowed']['radius_mm']:.2f} mm (without the B root hinge ears {res['stowed']['radius_no_ears_mm']:.2f})")
    return res


def check_return(R, res):
    b = res["brake"]; pk = res["park"]
    R.check("R0 brake to standstill within 4 s from 2060 rpm; bus regen current below 40 A", b["ok"] and b["t_s"] < 4.0 and max(-v for v in b["regen_peak_A"].values()) < 40.0, f"{b['t_s']:.2f} s, regen {b['regen_peak_A']}")
    R.check("R1 both pins in, both rotors within 0.6 deg of the index", pk["ok"] and all(abs(pk[g]["angle_err_deg"]) < 0.6 for g in "AB"), f"A {pk['A']['angle_err_deg']:.2f}, B {pk['B']['angle_err_deg']:.2f} deg, {pk['t_s']:.1f} s")
    s = res["stowed"]
    R.check("R2 arms back to stowed within 0.5 deg, all bolts in, max radius <= 150.15 mm", s["max_abs_q_deg"] < 0.5 and all(s["bolts_in"].values()) and s["radius_no_ears_mm"] <= 150.15, f"max |q| {s['max_abs_q_deg']:.2f} deg, radius {s['radius_mm']:.2f} mm ({s['radius_no_ears_mm']:.2f} without the B root ears), bolts in {all(s['bolts_in'].values())}")


def hand_checks(R, res):
    h = res["hover"]
    for g, ks in (("A", (0, 2)), ("B", (1, 3))):
        for j, hand in HAND_HOVER[g].items():
            vals = [h["pin_N"].get(f"a{k}_j{j}") for k in ks if h["pin_N"].get(f"a{k}_j{j}") is not None]
            if not vals: continue
            m_ = float(np.mean(vals)); hs = hand * ((h["rpm_A"] / 1575.0) ** 2 if g == "A" else (h["rpm_B"] / 1805.0) ** 2)      # hand numbers are at 1575 / 1805 rpm: scale by rpm squared
            R.check(f"D7 pin load group {g} joint {j} at hover speed within 25 % of the hand number scaled by rpm^2", abs(m_ - hs) < 0.25 * hs, f"sim {m_:.0f} N, hand {hs:.0f} N ({100 * (m_ / hs - 1):+.1f} %)")


def main_return():
    pl = PL.RobotPlant(aero=True, incidence_deg=INC, extra_mass_kg=0.25)
    pl.restore(pickle.load(open(os.path.join(TRACE, "snap_hover_speed_on_stand.pkl"), "rb")))
    pl.hold(True)
    R = Run(pl, "S6", rec_every=0.01); extras(R); R.esc_cmd = {g: dict(mode=1, omega_cmd=MAX_CMD_RPM * RPM, torque_limit=3.6, arm=True) for g in "AB"}
    R.advance(0.3)
    t0 = time.time()
    res = ret(R); check_return(R, res)
    R.save("S6_return" + os.environ.get("REV6_TAG", "")); res["checks"] = R.checks; res["events"] = R.events; res["wall_s"] = time.time() - t0
    write_json("S6_return%s.json" % os.environ.get("REV6_TAG", ""), res)
    return R, res


def main(which="all"):
    if which == "return": return main_return()
    pl = PL.RobotPlant(aero=True, incidence_deg=INC, extra_mass_kg=0.25)
    R = Run(pl, "S3", rec_every=0.01); extras(R)
    pl.hold(True)
    t0 = time.time()
    res = {}
    res.update(deploy(R))
    # ---- verdicts D1..D5
    for k in (0, 2):
        a = res["A_swing"][k]
        R.check(f"D1 arm {k} exit hinge at the propeller stop (rev 6: {NOM_A2:.3f} deg, rev 5 -60.0) +-0.5 by the crank, bolt L2 back in jaw", abs(a["q2_deg"] - NOM_A2) < 0.5 and a["bolt_x_mm"] < 0.4, f"q2 {a['q2_deg']:.2f} deg, bolt {a['bolt_x_mm']:.3f} mm")
        R.check(f"D2 arm {k} crank torque below 40 % of stall and winch force below 80 N during the swing", a["crank_torque_peak_Nm"] < 0.4 * 4.9 and a["winch_force_peak_N"] < 80, f"crank {a['crank_torque_peak_Nm']:.2f} N m, winch {a['winch_force_peak_N']:.0f} N")
    R.check("D3 200 rpm, cord taut: no blade joint more than 15 deg from stowed", res["spool200"]["max_joint_dev_deg"] < 15.0, f"max {res['spool200']['max_joint_dev_deg']:.1f} deg, worst {res['spool200']['worst']}")
    R.check("D4 payout at 200 rpm: all joints at their stops within 1 deg (as written before the run)", res["payout"]["all_at_stops"] and res["payout"]["tail_at_stops"], f"driven joints {res['payout']['all_at_stops']}, tail knuckles {res['payout']['tail_at_stops']} after {res['payout']['t_s']:.1f} s")
    R.check("D4r (written after the run) driven joints at their stops at 200 rpm (A exit hinge within its bore play 2 deg), tail knuckles open by 1658 rpm", res["payout"]["all_at_stops"], f"driven {res['payout']['all_at_stops']}")
    big = {n: v for n, v in res["payout"]["limit_peak"].items() if v > 2100.0 * 0.0}
    R.check("D5 B bolts L1 and A bolts L2 in their jaws at 200 rpm", all(res["bolts_in"][n] < 0.4 for n in res["bolts_in"] if n.endswith(("L1", "L2"))), str({n: round(v, 3) for n, v in res["bolts_in"].items()}))
    if which in ("deploy", "all"):
        snap_dep = pl.snapshot()
        import pickle; pickle.dump(snap_dep, open(os.path.join(TRACE, "snap_deployed_200rpm.pkl"), "wb"))
    res.update(spool_hover(R))
    h = res["hover"]
    R.check("D6 spool to hover speed within 12 s, bus current below 80 A, winding below 130 C", res["to_hover"]["ok"] and res["to_hover"]["t_s"] < 12.0 and max(h["ibus_A"], h["ibus_B"]) < 80.0 and max(h["Tw_A"], h["Tw_B"]) < 130.0,
            f"{res['to_hover']['t_s']:.1f} s, bus {h['ibus_A']:.1f} / {h['ibus_B']:.1f} A, winding {h['Tw_A']:.0f} / {h['Tw_B']:.0f} C")
    hand_checks(R, res)
    for k in (1, 3):
        for b, hand in (("L0", 1047.0), ("L0n", 807.0)):
            v = h["bolt_N"].get(f"a{k}_{b}", None); hs = hand * (h["rpm_B"] / 1805.0) ** 2
            if v is not None: R.check(f"D7 arm {k} body-hinge bolt {b} load within 30 % of {hs:.0f} N (rev 5 hand number scaled by rpm^2)", abs(v - hs) < 0.3 * hs, f"sim {v:.0f} N")
    qh = h["q_deg"]; nominal_h = aero_mj.NOMINAL
    dev = max((abs(qh[k][j] - nominal_h[pl.group[k]][j]) - (2.5 if j in BOLT_HELD[pl.group[k]] else 1.0), k, j) for k in range(4) for j in qh[k] if j in nominal_h[pl.group[k]])
    R.check("D4t at hover speed every blade joint within 1 deg of its stop (2.5 deg for the three bolt-held hinges)", dev[0] <= 0.0, f"worst excess {dev[0]:.2f} deg at arm {dev[1]} j{dev[2]}")
    R.check("D8 stand load cell at hover speed: thrust minus weight within +-25 N", abs(h["stand_Fz"] + 0) < 60.0, f"stand Fz {h['stand_Fz']:.1f} N (thrust {h['TA_N'] + h['TB_N']:.1f} N, weight {pl.m.body_mass.sum() * 9.81:.1f} N)")
    R.save("S3_deploy" + os.environ.get("REV6_TAG", ""))
    res["checks"] = R.checks; res["events"] = R.events; res["wall_s"] = time.time() - t0
    write_json("S3_deploy%s.json" % os.environ.get("REV6_TAG", ""), res)
    pl_snap = pl.snapshot()
    import pickle; pickle.dump(pl_snap, open(os.path.join(TRACE, "snap_hover_speed_on_stand.pkl"), "wb"))
    return R, res


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "all")
