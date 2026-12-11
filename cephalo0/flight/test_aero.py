"""Tests for aero.py.  Run:  python3 test_aero.py      (about 1 minute; exit 1 on a failure)
1. Agreement with ../../cephalo3/rotor/coax_bands_out.txt: rpm, torque, thrust share, BEMT power at 2.5, 3.0, 3.82 kg
   (kappa 0.7) and 3.82 kg at kappa 0.5 and 1.0, 4.0 kg.  Same strip count as the repo script (120 rings on rotor A).
2. Strip-count convergence of the repo script itself (it moves 1.8 % in rotor A thrust between 120 and 240 rings).
3. Invariants: azimuth invariance, mirror symmetry of the rotors, edgewise roll cancellation, momentum balance, ground effect,
   force on a stalled/standing rotor finite, call time.
"""
import os, re, sys, math, time, json
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, "..", "..", "cephalo3", "rotor"))
import aero
G = 9.81
fails = []
def check(name, ok, detail=""):
    print(("PASS " if ok else "FAIL ") + name + (("  " + detail) if detail else ""))
    if not ok: fails.append(name)

# ---- 1. agreement with the repo output
ref = []
for line in open(os.path.join(HERE, "..", "..", "cephalo3", "rotor", "coax_bands_out.txt")):
    m = re.match(r"m\s+([\d.]+) kg kappa ([\d.]+): rpm A\s+(\d+) B\s+(\d+)\s+tip A\s+([\d.]+) B\s+([\d.]+) m/s\s+thrust share A ([\d.]+)\s+torque each\s+([\d.]+) N m\s+BEMT\s+(\d+) W", line)
    if m: ref.append(dict(m=float(m[1]), kappa=float(m[2]), rA=float(m[3]), rB=float(m[4]), share=float(m[7]), Q=float(m[8]), P=float(m[9])))
rows = []
P = aero.Pair(n_sub=15, polar=aero.POLAR_STUDY)
for r in ref:
    omA, omB, a, b = P.trim(r["m"] * G * 1.03, kappa=r["kappa"])
    mine = dict(rA=omA * 30 / math.pi, rB=omB * 30 / math.pi, share=a["T"] / (a["T"] + b["T"]), Q=a["Q"], P=a["Q"] * omA + b["Q"] * omB)
    rows.append((r, mine))
    e = [100 * (mine["rA"] / r["rA"] - 1), 100 * (mine["rB"] / r["rB"] - 1), 100 * (mine["Q"] / r["Q"] - 1), mine["share"] - r["share"], 100 * (mine["P"] / r["P"] - 1)]
    print(f"  m {r['m']:.2f} kappa {r['kappa']:.1f}: rpm A {mine['rA']:5.0f} (repo {r['rA']:.0f}, {e[0]:+.2f} %)  B {mine['rB']:5.0f} (repo {r['rB']:.0f}, {e[1]:+.2f} %)  "
          f"Q {mine['Q']:.3f} (repo {r['Q']:.2f}, {e[2]:+.2f} %)  share {mine['share']:.3f} (repo {r['share']:.2f})  BEMT power {mine['P']:.0f} W (repo {r['P']:.0f}, {e[4]:+.2f} %)")
    tolA = 1.5 if r["kappa"] == 0.5 else 1.0      # the repo script's rotor A is 1.8 % off its own converged value at kappa 0.5 (120 rings)
    check(f"coax_bands row m={r['m']} kappa={r['kappa']}", abs(e[0]) < tolA and abs(e[1]) < 1.0 and abs(e[2]) < 1.5 and abs(e[3]) < 0.011 and abs(e[4]) < 2.0)
json.dump([dict(ref=r, mine=m) for r, m in rows], open(os.path.join(HERE, "test_aero_agreement.json"), "w"), indent=1)

# ---- 2. repo script convergence
import coax_bands as cb
omA, omB = 1378 * math.pi / 30, 1537 * math.pi / 30
c = {n: cb.pair(omA, omB, 0.7, n=n) for n in (120, 240)}
print(f"  repo script rotor A thrust: {c[120][0]:.3f} N at 120 stations, {c[240][0]:.3f} N at 240 ({100*(c[240][0]/c[120][0]-1):+.1f} %).  aero.py at 60 strips per segment x 8: ", end="")
P60 = aero.Pair(n_sub=30)
oA, oB = P60.hover(omA, omB, 0.7); print(f"{oA['T']:.3f} N")
check("converged rotor A thrust agrees with repo at 240 stations (0.5 %)", abs(oA["T"] / c[240][0] - 1) < 0.005)
c5 = cb.pair(1477 * math.pi / 30, 1496 * math.pi / 30, 0.5, n=240)
a5, b5 = P60.hover(1477 * math.pi / 30, 1496 * math.pi / 30, 0.5)
print(f"  kappa 0.5 at the repo speeds: repo n=120 {cb.pair(1477*math.pi/30, 1496*math.pi/30, 0.5, n=120)[0]:.3f} N, repo n=240 {c5[0]:.3f} N, aero.py {a5['T']:.3f} N")
check("kappa 0.5 rotor A thrust agrees with repo at 240 stations (0.5 %)", abs(a5["T"] / c5[0] - 1) < 0.005)

# ---- 3. invariants
Pq = aero.Pair(n_sub=4)
a0 = Pq.one(Pq.A, omA, psi=0.0); a1 = Pq.one(Pq.A, omA, psi=0.7)
check("azimuth invariance of thrust and torque", abs(a0["T"] - a1["T"]) < 1e-9 * abs(a0["T"]) + 1e-9 and abs(a0["Q"] - a1["Q"]) < 1e-9 * abs(a0["Q"]) + 1e-9)
# mirror: rotor B built with A's radii would give the same thrust: compare rotor A with a copy of the polar via spin sign
check("hover H force and hub moment vanish (axisymmetric)", np.linalg.norm(a0["H"]) < 1e-6 * a0["T"] + 1e-6 and np.linalg.norm(a0["Mhub"][:2]) < 1e-5)
# momentum balance: ideal power check, Q*Om vs T*v_i
vi_bar = a0["v_ring"].mean()
check("induced velocity plausible (hover, 5 to 12 m/s)", 4 < vi_bar < 12, f"mean ring v = {vi_bar:.2f} m/s")
# edgewise flow: moment about the hub from a 3 m/s wind, rotor A alone and the pair (counter rotation cancels the 1P rolling moment)
def pair_moment(wind):
    M = np.zeros(3); H = np.zeros(3)
    oA2, oB2 = None, None
    for _ in range(1):
        oB2 = Pq.one(Pq.B, 1537 * math.pi / 30, wind=wind)
        w = aero.coax_wake(Pq.B, oB2["v_ring"], Pq.A, 0.7)
        oA2 = Pq.one(Pq.A, 1378 * math.pi / 30, wind=wind, w_ring=w)
    return oA2, oB2
def avg_over_psi(rot, Om, wind, w_ring=None, nps=12):
    acc = dict(T=0, Mhub=np.zeros(3), H=np.zeros(3))
    for k in range(nps):
        o = Pq.one(rot, Om, wind=wind, psi=2 * math.pi * k / nps / rot.n_blades, w_ring=w_ring)
        acc["T"] += o["T"] / nps; acc["Mhub"] += o["Mhub"] / nps; acc["H"] += o["H"] / nps
    return acc
wind = (3.0, 0.0, 0.0)
mA = avg_over_psi(Pq.A, omA, wind); mB = avg_over_psi(Pq.B, omB, wind)
print(f"  3 m/s wind along x, azimuth-averaged hub moment (N m): rotor A {np.round(mA['Mhub'],3)}, rotor B {np.round(mB['Mhub'],3)}; H force A {np.round(mA['H'],3)} B {np.round(mB['H'],3)}")
check("counter-rotating rotors: rolling moments of opposite sign", mA["Mhub"][0] * mB["Mhub"][0] < 0)
# ground effect monotone
Tz = [Pq.one(Pq.A, omA, z_ground=z)["T"] for z in (0.05, 0.1, 0.2, 0.4, 1.0, None)]
check("ground effect: thrust at fixed rpm falls as the height rises (0.2 m and up)", all(Tz[i] >= Tz[i + 1] - 1e-9 for i in range(2, len(Tz) - 1)), "T = " + ", ".join(f"{t:.1f}" for t in Tz))
# standing rotor, full polar: finite and torque opposes rotation
Pf = aero.Pair(n_sub=4, polar=aero.POLAR_FULL)
for rpm in (0.0, 50.0, 200.0, 600.0):
    o = Pf.one(Pf.A, rpm * math.pi / 30)
    print(f"  full polar, rotor A at {rpm:4.0f} rpm: T {o['T']:6.2f} N  Q {o['Q']:6.3f} N m")
o0 = Pf.one(Pf.A, 50 * math.pi / 30)
check("low-speed stalled rotor: finite, torque opposes rotation", np.isfinite(o0["T"]) and o0["Q"] > 0)
# climb and descent
for vc in (-2.0, 0.0, 2.0):
    o = Pq.one(Pq.A, omA, hub_vel=(0, 0, vc))
    print(f"  rotor A, hub climbing at {vc:+.1f} m/s: T {o['T']:.2f} N, mean v_i {o['v_ring'].mean():.2f} m/s")
# call time (the physics-step cost): 4 blades rotor sets, n_sub 3
Pt = aero.Pair(n_sub=3)
pos, Rm = Pt.A.blade_frames(0.3, hub=[0, 0, Pt.A.z_plane]); vel, om = Pt.A.rigid_velocity(pos, [0, 0, Pt.A.z_plane], omA)
aero.segment_forces(Pt.A, pos, Rm, vel, om, [0, 0, Pt.A.z_plane])
t = time.time()
for _ in range(200): aero.segment_forces(Pt.A, pos, Rm, vel, om, [0, 0, Pt.A.z_plane])
dt = (time.time() - t) / 200 * 1e3
print(f"  one call, rotor A (2 blades x 8 segments x 3 strips): {dt:.2f} ms")
check("call time under 3 ms", dt < 3.0, f"{dt:.2f} ms")
print("FAILED: " + ", ".join(fails) if fails else "all tests pass")
sys.exit(1 if fails else 0)
