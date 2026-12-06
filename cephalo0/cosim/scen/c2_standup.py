"""C2  stand-up and sit-down by the firmware sequencer through the servo buses into the full-mass MuJoCo robot.     python3 scen/c2_standup.py     (about 2.5 min)

COMMAND SCRIPT (written before the run, 2026-12-06):  5.26 kg robot (extra 0.25 kg as physics S2), floor mu 0.6, aero off, the legs are driven only by the firmware sequencer STAND_UP / SIT_DOWN.
  t = 0.0 s   power on        t = 1.5 s  CMD_ARM        t = 2.0 s  CMD_LEGS (STAND_UP: selectors, four swings, leg-end lock check, servos off)
  when the FSM is in LEGS:  hold 3.0 s with the big servos off (the firmware turned them off)       then CMD_STOW (SIT_DOWN) until BALL
REFERENCE (physics S2, snapshot e7b4576, script driven, 4 arms together): lift 45.3 mm, feet 24.6 / 1.1 / 24.7 / 1.2 N, crank 3.70 N m, tilt 1.8 deg, slip 84 to 89 mm, sag 0.13 mm, sit-down leaves 0.88 deg, 24.3 s.
CRITERIA (fixed before the run)
  C2-1  the FSM reaches LEGS (sequencer DONE, no fault) within 40 s of CMD_LEGS
  C2-2  belly lift at least 50 mm  (inherited P1 of physics S2; S2 itself FAILS it at 45.3 mm)
  C2-3  lift within 3 mm of the physics S2 value 45.3 mm  (does the firmware path reproduce the script path)
  C2-4  the four feet carry at least 90 percent of the weight (46.4 N of 51.6 N) and each foot force is within 3 N of the S2 value (24.6 / 1.1 / 24.7 / 1.2)
  C2-5  crank servo torque peak below 80 percent of the stall (3.92 N m), and within 0.4 N m of 3.70
  C2-6  body tilt during the rise below 8 deg  (inherited P3)
  C2-7  no foot slides more than 30 mm while it carries more than 2 N  (inherited P4; S2 FAILS it)
  C2-8  sag below 2 mm in 3 s with the servos off  (inherited P5)
  C2-9  coupler pin load below 2.1 kN (inherited P6)
  C2-10 sit-down: the FSM reaches BALL within 40 s, every arm within 0.5 deg of stowed, stow lock bits set, belly speed below 0.3 m/s when it touches down
  C2-11 servo buses: zero bad checksum, every request answered, no sequencer retry / busy denial count above 0, no servo fault flag
"""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
from cs import world, fw
import numpy as np, math

CR = [("C2-1", "FSM reaches LEGS within 40 s, no fault", 0), ("C2-2", "belly lift >= 50 mm (S2 P1)", 0), ("C2-3", "lift within 3 mm of S2 45.3 mm", 0), ("C2-4", "feet carry >= 90 % of weight and each within 3 N of S2", 0),
      ("C2-5", "crank torque peak < 3.92 N m and within 0.4 of 3.70", 0), ("C2-6", "tilt during rise < 8 deg (S2 P3)", 0), ("C2-7", "foot slip < 30 mm (S2 P4)", 0), ("C2-8", "unpowered sag < 2 mm in 3 s (S2 P5)", 0),
      ("C2-9", "coupler pin load < 2.1 kN (S2 P6)", 0), ("C2-10", "sit-down: BALL < 40 s, arms within 0.5 deg, stow bits, touch-down < 0.3 m/s", 0), ("C2-11", "servo buses clean, no busy denial, no servo fault", 0)]
REF = dict(lift=45.3, feet=[24.6, 1.1, 24.7, 1.2], crank=3.70)
STALL_CRANK = 4.90; STALL_WINCH = 2.94 / 0.010; WEIGHT = 5.26 * 9.81

def main(tag="C2_standup", leg_tol=None, mu=0.6):
    S = Scn(tag, "stand-up and sit-down by the firmware sequencer", CR)
    w = world.World(aero=False, extra_mass_kg=0.25, mu=mu, record_every_us=10000)
    if leg_tol: w.LEG_TOL_DEG = leg_tol
    w.add_arm_extras(); w.add_contact_extras()
    S.data["mass_kg"] = w.mass; S.data["leg_tol_deg"] = w.LEG_TOL_DEG
    w.run(1.5); w.operator("CMD_ARM"); w.run(0.5)
    z0 = w.truth()["pos"][2] * 1e3 - 150.0; i0 = len(w.rec); t_cmd = w.t_us * 1e-6
    w.operator("CMD_LEGS")
    w.run(40.0, until=lambda w: w.fstate() in (fw.SI["LEGS"], fw.SI["HOLD_FAULT"], fw.SI["KILLED"]))
    st = fw.STATES[w.fstate()]; t_up = w.t_us * 1e-6 - t_cmd; inf = w.fl.info()
    S.data["state_after_up"] = st; S.data["t_up_s"] = t_up; S.data["seq_fail"] = fw.SEQ_FAIL[int(inf[4])]; S.data["seq_fail_step"] = inf[5]
    S.check("C2-1", t_up, st == "LEGS" and t_up < 40.0, f"state {st}, seq fail {S.data['seq_fail']} step {inf[5]:.0f}")
    w.run(0.3); i1 = len(w.rec)
    A = w.array(); C = w.cols(); col = lambda n: A[:, C.index(n)]
    t = col("t")
    lift = float(np.mean(col("z")[i1 - 5:i1]) * 1e3 - 150.0); S.data["lift_mm"] = lift
    S.check("C2-2", lift, lift >= 50.0, "S2 reference 45.3")
    S.check("C2-3", lift, abs(lift - REF["lift"]) <= 3.0, f"delta {lift - REF['lift']:+.2f} mm")
    feet = [float(np.mean(col(f"foot{k}")[i1 - 20:i1])) for k in range(4)]; S.data["feet_N"] = feet
    S.check("C2-4", sum(feet), sum(feet) >= 0.9 * WEIGHT and all(abs(a - b) <= 3.0 for a, b in zip(feet, REF["feet"])), "feet " + str([round(f, 1) for f in feet]) + f" weight {WEIGHT:.1f}")
    crank = {k: float(np.max(np.abs(col(f"crankL{k}")[i0:i1])) / 1000.0 * STALL_CRANK) for k in range(4)}; S.data["crank_torque_peak_Nm"] = crank
    cp = max(crank.values()); S.check("C2-5", cp, cp < 3.92 and abs(cp - REF["crank"]) <= 0.4, str({k: round(v, 2) for k, v in crank.items()}))
    winch = {k: float(np.max(np.abs(col(f"winchL{k}")[i0:i1])) / 1000.0 * STALL_WINCH) for k in range(4)}; S.data["winch_force_peak_N"] = winch
    tilt = float(np.max(col("tilt_deg")[i0:i1])); S.data["tilt_peak_deg"] = tilt; S.check("C2-6", tilt, tilt < 8.0, "S2 1.8 deg")
    slip = {}
    for k in range(4):
        F = col(f"cF{k}")[i0:i1]; g = col(f"cg{k}")[i0:i1]; x = col(f"cx{k}")[i0:i1]; y = col(f"cy{k}")[i0:i1]; s = 0.0
        for j in range(1, len(F)):
            if F[j] > 2.0 and F[j - 1] > 2.0 and g[j] == g[j - 1]: s += math.hypot(x[j] - x[j - 1], y[j] - y[j - 1])
        slip[k] = s * 1e3
    S.data["slip_mm"] = slip; S.check("C2-7", max(slip.values()), max(slip.values()) < 30.0, str({k: round(v, 1) for k, v in slip.items()}))
    zhold0 = w.truth()["pos"][2] * 1e3; w.run(3.0); zhold1 = w.truth()["pos"][2] * 1e3; sag = zhold0 - zhold1; S.data["sag_mm"] = sag
    en = [w.sens["servo"][f"a{k}.{n}"]["enable"] for k in range(4) for n in ("crank", "winch")]; S.data["big_servos_enabled_after_up"] = int(sum(bool(e) for e in en))
    S.check("C2-8", sag, abs(sag) < 2.0, f"servos still enabled: {sum(bool(e) for e in en)} of 8")
    cpl = float(np.max([np.max(col(f"cpl{k}")[i0:i1]) for k in range(4)])); S.data["coupler_peak_N"] = cpl; S.check("C2-9", cpl, cpl < 2100.0, "")
    # sit down
    j0 = len(w.rec); t_cmd2 = w.t_us * 1e-6; w.operator("CMD_STOW")
    w.run(40.0, until=lambda w: w.fstate() in (fw.SI["BALL"], fw.SI["HOLD_FAULT"], fw.SI["KILLED"]))
    st2 = fw.STATES[w.fstate()]; t_dn = w.t_us * 1e-6 - t_cmd2; w.run(0.5)
    A = w.array(); t = A[:, 0]; zz = A[:, C.index("z")] * 1e3 - 150.0; vz = A[:, C.index("vz")]
    sw = [w.swing_deg(k) for k in range(4)]; lm = w.lock_bits()
    near = np.where((t > t_cmd2) & (zz < 3.0) & (np.arange(len(t)) > j0))[0]
    v_td = float(np.min(vz[j0:])) if len(vz[j0:]) else 0.0
    S.data.update(dict(state_after_down=st2, t_down_s=t_dn, swing_end_deg=sw, lock_bits_end=lm, v_down_peak=v_td, belly_end_mm=float(zz[-1])))
    S.check("C2-10", t_dn, st2 == "BALL" and all(abs(s) <= 0.5 for s in sw) and all((lm[r] & 9) == 9 for r in (0, 1)) and abs(v_td) < 0.3, f"state {st2}, swing {[round(s, 2) for s in sw]}, lock {lm}, peak down speed {v_td:.3f} m/s, belly {zz[-1]:.1f} mm")
    bad = sum(b.stats["bad_cksum"] for b in w.sbus.values()) + w.steer_bus.stats["bad_cksum"]
    unans = sum(b.stats["reads"] + b.stats["writes"] + b.stats["pings"] - b.stats["replies"] for b in list(w.sbus.values()) + [w.steer_bus])
    ro = [r.telemetry() for r in w.ro]; denied = sum(int(x[10]) for x in ro); inf = w.fl.info()
    S.data["servo_bus_bad"] = bad; S.data["servo_bus_unanswered"] = unans; S.data["move_denied"] = denied; S.data["loads"] = {str(k): b.load(w.t_us) for k, b in w.sbus.items()}
    S.check("C2-11", bad + unans + denied, bad == 0 and unans == 0 and denied == 0 and inf[0] == 0, f"bad {bad}, unanswered {unans}, move_denied {denied}, fault_active {inf[0]:.0f}")
    S.data["wall_s_per_sim_s"] = w.wall / (w.t_us * 1e-6); S.data["trace_hash"] = w.trace_hash(); S.data["events"] = w.events[:20]
    w.save(tag); S.write()
    return S

if __name__ == "__main__": main()
