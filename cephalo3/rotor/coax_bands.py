"""Cephalo-3 propeller mode with the body still (Forest, 2026-12-03): two counter-rotating rotors on the split ball.

Rotor A: arms 0 and 2 on the bottom cap, blades level from phi 54 deg (lower).  Rotor B: arms 1 and 3 on the band above
it, blades level from phi 78 deg (upper), turning the other way.  Geometry is read from ../cephalo3_mockup.json.
Rotor B's wake reaches rotor A contracted to area ratio kappa (assumed 0.5 to 1.0).  The two rotor speeds are found so
that the thrusts add up to the weight and the two drive torques are equal, so nothing is left to turn the fixed body.

The blade is taken as the faired lens the rotor study calls for (80 mm chord, 60 mm at the tip, 18 deg fixed pitch);
the mockup still draws the 40 mm strip.  Same section polar and planning figure of merit as rotor_study.py.
python3 coax_bands.py > coax_bands_out.txt
"""
import os, json, math
import numpy as np
from bemt import bemt_at, G, RHO, NU

HERE = os.path.dirname(os.path.abspath(__file__))
N = json.load(open(os.path.join(HERE, "..", "cephalo3_mockup.json")))
rA, rB = N["rotors"][0], N["rotors"][1]
LSEG = N["segment_chord_mm"] / 1e3
POL = dict(a=5.0, a0=0.0, clmax=0.9, cd0=0.045, k=0.03)     # as rotor_study.py section 6 (assumed)
FM_PLAN, KAPPA_INT, DRIVE = 0.45, 1.16, 0.72                # planning figure of merit, coaxial interference, drive chain (assumed)
PACK_WH, PACK_USE = 60.0, 0.8                               # pack (assumed, 137 Wh/kg as the repo's small pack)


def geom(r):
    r0, R = r["blade_root_radius_mm"] / 1e3, r["blade_tip_radius_mm"] / 1e3
    chord = lambda x: 0.080 if x < R - LSEG else 0.080 + (0.060 - 0.080) * (x - (R - LSEG)) / LSEG
    return dict(N=len(r["arms"]), chord=chord, pitch=lambda x: 18.0, r0=r0, R=R)


GA, GB = geom(rA), geom(rB)


def pair(omA, omB, kappa, n=120):
    """Upper rotor B in free air; lower rotor A with B's contracted wake added to its inflow."""
    TB, QB, st = bemt_at(omB, n=n, **GB, **POL)
    ru = np.array([s[0] for s in st]); vu = np.array([s[1] for s in st])
    rl = np.sqrt(GB["r0"] ** 2 + kappa * (ru ** 2 - GB["r0"] ** 2)); wl = vu / kappa
    w_add = lambda x: float(np.interp(x, rl, wl)) if rl[0] <= x <= rl[-1] else 0.0
    TA, QA, sta = bemt_at(omA, n=n, w_add=w_add, **GA, **POL)
    return TA, QA, TB, QB


def trim(T, kappa):
    """Rotor speeds with TA + TB = T and QA = QB."""
    def omA_for(omB):
        QB = pair(100.0, omB, kappa)[3]
        lo, hi = 10.0, 800.0
        for _ in range(30):
            mid = 0.5 * (lo + hi)
            if pair(mid, omB, kappa)[1] < QB: lo = mid
            else: hi = mid
        return 0.5 * (lo + hi)
    lo, hi = 20.0, 800.0
    for _ in range(26):
        mid = 0.5 * (lo + hi); oA = omA_for(mid)
        TA, QA, TB, QB = pair(oA, mid, kappa)
        if TA + TB < T: lo = mid
        else: hi = mid
    omB = 0.5 * (lo + hi); omA = omA_for(omB)
    return (omA, omB) + pair(omA, omB, kappa)


def blade_segments(r, masses):
    r0 = r["blade_root_radius_mm"] / 1e3
    return [(m, r0 + LSEG * (i + 0.5)) for i, m in enumerate(masses)]


# blade masses, root to tip (assumed: 20 g structure per segment, servos from joint-study/sim/servos.py: STS3032 20 g,
# STS3215 55 g).  A: joint 3 (leg exit) servo in the first blade segment, joints 4..9 servos in segments 3..8.
# B: joints 2..6 servos in segments 1..5.  The propeller exit servos sit in the last segment that stays in the slot.
SEGS_A = blade_segments(rA, [0.075] + [0.040] * 6 + [0.020])
SEGS_B = blade_segments(rB, [0.040] * 5 + [0.020])


def cf(om, segs):
    return [om * om * sum(m * x for m, x in segs[i:]) for i in range(len(segs))]


# bottom-up mass (g); the rotor study's unit masses where it has them
S32, S15 = 20, 55
shell = 4 * math.pi * 0.150 ** 2 * 1.2e-3 * 1270 * 1e3 * 1.25
MASS = [("arms A 2 x [10 segments x 20 + 2 x STS3215 + 6 x STS3032]", 2 * (10 * 20 + 2 * S15 + 6 * S32)),
        ("arms B 2 x [7 segments x 20 + 2 x STS3215 + 5 x STS3032]", 2 * (7 * 20 + 2 * S15 + 5 * S32)),
        ("shell, three parts (1.2 mm PETG + 25 %)", shell), ("cap and band rims with bearings", 330), ("2 rotor drives", 173),
        ("park and index drives, locks", 68), ("mast and deck", 180), ("power and signal across 2 turning joints", 120),
        (f"pack {PACK_WH:.0f} Wh at 137 Wh/kg", PACK_WH / 137 * 1e3), ("avionics, eye, harness", 125)]
listed = sum(v for _, v in MASS); m_est = listed * 1.08 / 1e3

if __name__ == "__main__":
    print(f"rotor A (lower, arms {rA['arms']}): blade {GA['r0']*1e3:.0f} to {GA['R']*1e3:.0f} mm at z {np.mean(rA['blade_z_range_mm']):.0f} mm")
    print(f"rotor B (upper, arms {rB['arms']}): blade {GB['r0']*1e3:.0f} to {GB['R']*1e3:.0f} mm at z {np.mean(rB['blade_z_range_mm']):.0f} mm; spacing {N['rotor_spacing_mm']:.0f} mm")
    print("bottom-up mass (g):")
    for a, b in MASS:
        print(f"  {b:6.0f}  {a}")
    print(f"  listed {listed:.0f} g, +8 % = {m_est:.2f} kg")
    AA = math.pi * (GA["R"] ** 2 - GA["r0"] ** 2)
    for m in (2.5, 3.0, round(m_est, 2), 4.0):
        T = m * G * 1.03
        for kappa in ((0.5, 0.7, 1.0) if m == round(m_est, 2) else (0.7,)):
            omA, omB, TA, QA, TB, QB = trim(T, kappa)
            Pbe = QA * omA + QB * omB
            vi = math.sqrt(T / (2 * RHO * AA)); Pid = KAPPA_INT * T * vi
            Psh = max(Pbe, Pid / FM_PLAN); Pel = Psh / DRIVE
            print(f"m {m:4.2f} kg kappa {kappa:.1f}: rpm A {omA*30/math.pi:5.0f} B {omB*30/math.pi:5.0f}  tip A {omA*GA['R']:4.1f} B {omB*GB['R']:4.1f} m/s  "
                  f"thrust share A {TA/(TA+TB):.2f}  torque each {QA:4.2f} N m  BEMT {Pbe:4.0f} W  ideal (coax, x{KAPPA_INT}) {Pid:4.0f} W  "
                  f"shaft {Psh:4.0f} W  electrical {Pel:4.0f} W  hover {PACK_WH*PACK_USE/Pel*60:3.1f} min  "
                  f"Re75 A {0.75*omA*GA['R']*0.080/NU:6.0f}  root pull A {cf(omA, SEGS_A)[0]:4.0f} N  B {cf(omB, SEGS_B)[0]:4.0f} N")
