"""Stage 6: rotor torque headroom at hover (ESC limit 3.6 N m) and what changes it.   python3 torque_headroom.py   (about 4 min, writes out/torque_headroom.json)
Static trim of the whole robot (no ground, free air) with the CAD blade frames of rev 6, thrust sum = weight, yaw balance (sum of the two rotor aero torques = 0), as aero_tables.trim.
Options: payload mass, blade incidence (both rotors or one), blade chord (both or one), motor torque constant Kt at a fixed current limit (3.6 N m / 0.0788 = 45.7 A).  The 'limit' of the torque is Kt x I_lim.
For every option: hover torque of each rotor, fraction of the limit, rotor speeds, thrust margin at the limit (the speed scale that brings the larger torque to the limit, all thrust at that scale / weight - 1),
the top speed margin against the supply (V_oc / Kt, no load: an upper bound).  Criterion written before the run: hover torque at most 80 % of the limit [rev6 note, repo], thrust margin at the limit at least 30 % [assumed: gust 1.5 m/s + tilt 6 deg + 0.25 kg extra].
Tags: [sim] all numbers; the 80 % and 30 % limits are [assumed]."""
import os, sys, json, math, time
import numpy as np
PHYS = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, PHYS)
import aero_tables as AT, esc as ESCM

KT0 = ESCM.KT; I_LIM = 3.6 / KT0


def run(cfg, mass_extra=0.25, chord=None, kt_scale=1.0, label=""):
    import campaign_cfg as CC, plant as PL
    CC.CFG.clear(); CC.CFG.update(dict(aero=cfg))
    pl = CC.plant(PL, extra_mass_kg=mass_extra)
    for g, s in (chord or {}).items(): pl.aero.rot[g].chord_strip = pl.aero.rot[g].chord_strip * s
    m = pl.m; mass = float(sum(m.body_mass[1:])); W = mass * AT.G
    TM = lambda x: (lambda o: (np.array([o["A"]["T"] + o["B"]["T"], o["A"]["Mz"] + o["B"]["Mz"]]), o))(AT.loads(pl, x[0], x[1]))
    x = np.array([180.0, 210.0])
    for it in range(16):
        f, _ = TM(x); r = f - np.array([W, 0.0]); J = np.zeros((2, 2)); h = 0.5
        for j in range(2):
            dx = np.zeros(2); dx[j] = h; J[:, j] = (TM(x + dx)[0] - TM(x - dx)[0]) / (2 * h)
        x = x - np.linalg.solve(J, r)
        if np.linalg.norm(r) < 1e-3: break
    f, o = TM(x); tA, tB = abs(o["A"]["Mz"]), abs(o["B"]["Mz"])
    lim = KT0 * kt_scale * I_LIM
    lo, hi = 1.0, 1.8
    for _ in range(18):
        s = 0.5 * (lo + hi); o2 = AT.loads(pl, x[0] * s, x[1] * s)
        if max(abs(o2["A"]["Mz"]), abs(o2["B"]["Mz"])) < lim: lo = s
        else: hi = s
    o2 = AT.loads(pl, x[0] * lo, x[1] * lo)
    w_max = 29.6 * 0.94 / (KT0 * kt_scale)
    return dict(label=label, mass_kg=mass, W_N=W, rpm_A=float(x[0] * 30 / math.pi), rpm_B=float(x[1] * 30 / math.pi), tau_A=tA, tau_B=tB, limit_Nm=lim, frac_of_limit=max(tA, tB) / lim, T_A=o["A"]["T"], T_B=o["B"]["T"],
                speed_scale_at_limit=lo, rpm_A_at_limit=float(x[0] * lo * 30 / math.pi), rpm_B_at_limit=float(x[1] * lo * 30 / math.pi), thrust_margin=(o2["A"]["T"] + o2["B"]["T"]) / W - 1.0,
                limited_rotor="A" if abs(o2["A"]["Mz"]) > abs(o2["B"]["Mz"]) else "B", rpm_max_supply=w_max * 30 / math.pi, speed_headroom_to_supply_B=w_max / (x[1] * lo) - 1.0, iq_hover_A=tA / (KT0 * kt_scale),
                pass_80pct=bool(max(tA, tB) / lim <= 0.80), pass_margin30=bool((o2["A"]["T"] + o2["B"]["T"]) / W - 1.0 >= 0.30))


OPT = [
    ("rev 6 as built (0.25 kg margin on board)", {}, 0.25, None, 1.0),
    ("no extra mass (5.01 kg)", {}, 0.0, None, 1.0),
    ("+0.25 kg more (5.51 kg)", {}, 0.50, None, 1.0),
    ("+0.50 kg more (5.76 kg)", {}, 0.75, None, 1.0),
    ("incidence +1 deg both", dict(inc_offset_deg=1.0), 0.25, None, 1.0),
    ("incidence +2 deg both", dict(inc_offset_deg=2.0), 0.25, None, 1.0),
    ("incidence +3 deg both", dict(inc_offset_deg=3.0), 0.25, None, 1.0),
    ("incidence -2 deg both", dict(inc_offset_deg=-2.0), 0.25, None, 1.0),
    ("incidence A +2 deg only", dict(inc_offset_rotor={"A": 2.0}), 0.25, None, 1.0),
    ("incidence B +0.65 deg only (zero net spin momentum)", dict(inc_offset_rotor={"B": 0.65}), 0.25, None, 1.0),
    ("chord A +10 %", {}, 0.25, {"A": 1.1}, 1.0),
    ("chord both +10 %", {}, 0.25, {"A": 1.1, "B": 1.1}, 1.0),
    ("chord both +20 %", {}, 0.25, {"A": 1.2, "B": 1.2}, 1.0),
    ("chord both -10 %", {}, 0.25, {"A": 0.9, "B": 0.9}, 1.0),
    ("Kt +10 % (limit 3.96 N m at 45.7 A)", {}, 0.25, None, 1.10),
    ("Kt +25 % (limit 4.5 N m at 45.7 A)", {}, 0.25, None, 1.25),
    ("worst case of the sensitivity: cd0 +20 %, incidence -3 deg, lift slope -20 %", dict(cd0_scale=1.2, inc_offset_deg=-3.0, a_scale=0.8), 0.25, None, 1.0),
    ("worst case with 2 deg more incidence (net -1 deg instead of -3)", dict(cd0_scale=1.2, inc_offset_deg=-1.0, a_scale=0.8), 0.25, None, 1.0),
]

if __name__ == "__main__":
    which = [int(a) for a in sys.argv[1].split(",")] if len(sys.argv) > 1 else range(len(OPT))
    out = []
    for i in which:
        lab, cfg, mx, ch, kt = OPT[i]; t0 = time.time()
        r = run(cfg, mx, ch, kt, lab); out.append(r)
        print(f"{lab:75s} tau {r['tau_A']:.2f} N m = {100 * r['frac_of_limit']:.0f} % of {r['limit_Nm']:.2f}, rpm {r['rpm_A']:.0f}/{r['rpm_B']:.0f}, thrust margin at limit {100 * r['thrust_margin']:.0f} %  ({time.time() - t0:.0f} s)", flush=True)
    json.dump(out, open(os.path.join(PHYS, "out", "torque_headroom.json" if len(out) == len(OPT) else "torque_headroom_part.json"), "w"), indent=1)
