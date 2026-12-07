"""Servo current of the stand-up and the deploy, from the physics plant (MuJoCo plant, servo model of physics/plant.py).   python3 s_standup_current.py [variants]

Why: cosim D1 says the stand-up needs 13.8 A at 12 V on a rotor board and the firmware budget is 11 A.  13.8 A is the SUM OF STALL CURRENTS of two arms
(2 x (STS3250 4.2 A + STS3215 2.7 A)).  This script asks the plant what the servos really draw during the stand-up:  per-servo current (physics/plant.py Servo.update:
I = I_nl + (I_st - I_nl) * |torque| / stall torque), summed per rotor board (arms 0 and 2 on board A, arms 1 and 3 on board B).
Nothing in physics/ is edited and nothing is written there (no R.save, no write_json).  Output: sims/out/s_standup_current.json
"""
import os, sys, json, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
PHYS = os.path.abspath(os.path.join(HERE, "..", "..", "..", "physics"))
sys.path.insert(0, PHYS)
os.chdir(PHYS)      # the plant loads its MJCF relative to physics/
import scen_common as SC
from scen_common import Run
import plant as PL
import s2_standup as S2

BOARD = {0: "A", 2: "A", 1: "B", 3: "B"}


def run(variant, mu=0.6, crank_speed=40.0, do_down=True):
    p = PL.RobotPlant(aero=False, mu=mu, extra_mass_kg=0.25)
    R = Run(p, f"cur_{variant}", rec_every=0.005, verbose=False)
    S2.extras2(R)
    for k in range(4):
        for n in ("crank", "winch"):
            R.extra[f"a{k}_I{n}"] = (lambda pp, s, k=k, n=n: s["servo"][f"a{k}.{n}"]["current_A"])
        R.extra[f"a{k}_Tc"] = (lambda pp, s, k=k: abs(s["servo"][f"a{k}.crank"]["load_permille"]) / 1000.0 * 4.9)
    R.advance(1.0)
    i0 = len(R.rec["t"])
    S2.prepare(R)
    up = S2.stand_up(R, variant, crank_speed=crank_speed)
    R.advance(1.0)
    i1 = len(R.rec["t"])
    dn = None
    if do_down:
        for k in range(4):
            R.advance(0.0, dict(servo={f"a{k}.crank": dict(enable=True), f"a{k}.winch": dict(enable=True)}))
        for k in range(4):
            R.p.servos[f"a{k}.crank"].goal = R.sens["servo"][f"a{k}.crank"]["pos_deg"]; R.p.servos[f"a{k}.winch"].goal = R.sens["servo"][f"a{k}.winch"]["pos_deg"]
        R.advance(0.3)
        i2 = len(R.rec["t"])
        dn = S2.sit_down(R, crank_speed=crank_speed)
        R.advance(0.5)
        i3 = len(R.rec["t"])
    t = R.arr("t")
    out = dict(variant=variant, mu=mu, crank_speed_deg_s=crank_speed, t_up_s=up.get("t_up_s"), swing=up.get("swing"))
    def board_sum(i_a, i_b):
        res = {}
        for b in "AB":
            tot = np.zeros(i_b - i_a)
            for k in range(4):
                if BOARD[k] != b: continue
                tot += R.arr(f"a{k}_Icrank")[i_a:i_b] + R.arr(f"a{k}_Iwinch")[i_a:i_b]
            res[b] = tot
        return res
    for name, (a, bb) in dict(up=(i0, i1), down=(i2, i3) if do_down else (i0, i0 + 2)).items():
        sums = board_sum(a, bb)
        per = {}
        for k in range(4):
            per[str(k)] = dict(crank_peak_A=float(np.max(R.arr(f"a{k}_Icrank")[a:bb])), winch_peak_A=float(np.max(R.arr(f"a{k}_Iwinch")[a:bb])),
                               crank_torque_peak_Nm=float(np.max(R.arr(f"a{k}_Tc")[a:bb])))
        # the idle current of a torque-enabled servo is in the numbers (I_nl): 8 servos x 0.24 to 0.3 A
        out[name] = dict(board_12V_peak_A={b: float(np.max(sums[b])) for b in "AB"},
                         board_12V_p95_A={b: float(np.percentile(sums[b], 95)) for b in "AB"},
                         board_12V_mean_A={b: float(np.mean(sums[b])) for b in "AB"},
                         whole_robot_12V_peak_A=float(np.max(R.arr("servo12_I")[a:bb])), per_servo=per,
                         t_s=[float(t[a]), float(t[bb - 1])])
    # time series for the figure, 50 Hz
    step = max(1, int(0.02 / 0.005))
    out["series"] = dict(t=[float(x) for x in t[i0:i3 if do_down else i1:step]],
                         A=[float(x) for x in board_sum(i0, i3 if do_down else i1)["A"][::step]],
                         B=[float(x) for x in board_sum(i0, i3 if do_down else i1)["B"][::step]])
    out["tilt_peak_deg"] = float(np.max(R.arr("tilt_deg")[i0:i1]))
    out["belly_mm"] = float(R.arr("z")[i1 - 1] * 1e3 - 150.0)
    return out


if __name__ == "__main__":
    variants = sys.argv[1].split(",") if len(sys.argv) > 1 else ["sync", "A_first"]
    res = {}
    t0 = time.time()
    for v in variants:
        res[v] = run(v)
        r = res[v]
        print(v, "peak board A/B up:", r["up"]["board_12V_peak_A"], "down:", r["down"]["board_12V_peak_A"], "tilt", round(r["tilt_peak_deg"], 2), "belly", round(r["belly_mm"], 1), f"wall {time.time()-t0:.0f}s", flush=True)
    json.dump(res, open(os.path.join(HERE, "out", "s_standup_current.json"), "w"), indent=1)
