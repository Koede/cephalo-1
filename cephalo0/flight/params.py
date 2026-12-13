"""Shared numbers for the Cephalo-0 flight study: mass list with positions, motor model, inertia and centre of gravity.
Every number carries its provenance in the comment: [repo] repo file, [calc] computed here, [assumed], [web] read in a web
search result this session (page itself not opened), [recall] unverified memory.
"""
import math, json, os
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
G = 9.81
R_BALL = 0.150                                     # [repo]
SEAM_PHI = (63.8, 86.6)                            # polar angle from the bottom pole of the cap/band and band/upper seams, real hinges [repo cephalo0-joints.md]
Z_A, Z_B = -0.078, -0.021                          # rotor planes [task, repo cephalo3_mockup.json]
PACK_WH, PACK_USE, WH_PER_KG = 60.0, 0.8, 137.0    # [repo coax_bands.py, assumed there]
V_BUS = 22.2                                       # 6S nominal [assumed]; 21 V under load [assumed]
DRIVE_ETA = 0.72                                   # pack-to-shaft: motors, ESC, wiring, slip rings [repo coax_bands.py, assumed there]
MARGIN = 1.08                                      # [repo coax_bands.py]

# ---- motor family.  One anchor: T-Motor U8 Lite KV100, read in a web-search result (store.tmotor.com listing text, the page
# itself could not be fetched here): 243 g with cable, 87.1 mm x 27 mm, 180 s peak current 19.1 A, 180 s max power 916.8 W at 12S,
# test table 100 % throttle 2.09 N m at 19.1 A.  Torque at the 180 s rating per mass = 2.09 / 0.243 = 8.6 N m/kg [web].
# Scaling to other sizes: torque for a given temperature rise in 180 s goes with mass (heat capacity and winding volume both
# go with mass) [assumed].  Hover is allowed to use only HOVER_DUTY of that rating [assumed].
MOTOR_NM_PER_KG_180S = 2.09 / 0.243
HOVER_DUTY = 0.80
MOTOR_BELL_FRACTION = 0.45                         # share of the motor mass that turns with the rotor (bell, magnets) [assumed]
ESC_G = 35.0                                       # one 40 A class ESC, 6S [assumed; no part chosen]
COUPLING_G = 30.0                                  # bell-to-shell drive disc and fasteners per rotor [assumed]

def motor_mass_for_torque(Q_hover):
    """Mass of one motor (kg) whose 180 s rating is Q_hover / HOVER_DUTY."""
    return Q_hover / HOVER_DUTY / MOTOR_NM_PER_KG_180S

# ---- blade masses, root to tip, per arm [repo coax_bands.py: 20 g/segment structure, STS3032 20 g, STS3215 55 g, assumed there]
SEGS_A = [0.075] + [0.040] * 6 + [0.020]
SEGS_B = [0.040] * 5 + [0.020]
ARM_A_G, ARM_B_G = 430.0, 350.0                    # whole arm incl. root segments in the slot [repo coax_bands.py MASS list]

def shell_fractions():
    c = [math.cos(math.radians(p)) for p in SEAM_PHI]
    cap = (1 - c[0]) / 2; band = (c[0] - c[1]) / 2; up = (c[1] + 1) / 2
    return cap, band, up

def zone_stats(phi1, phi2, n=400):
    """Spherical zone between polar angles (from the bottom pole): mean z and mean rho^2 (m, m^2) of the area."""
    ph = np.linspace(math.radians(phi1), math.radians(phi2), n)
    w = np.sin(ph)
    z = -R_BALL * np.cos(ph); r2 = (R_BALL * np.sin(ph)) ** 2
    return float((z * w).sum() / w.sum()), float((r2 * w).sum() / w.sum())

def build(Q_each=None, motor_kg=None, steer_g=0.0, steer_z=-0.05, pack_wh=PACK_WH, z_pack=-0.085, extra=None):
    """Component list [(name, mass kg, z m, rho2 m^2, owner)], owner in body, A, B.  rho2 = mean square distance from the mast.
    Q_each: hover torque used to size each motor (N m)."""
    if motor_kg is None:
        motor_kg = motor_mass_for_torque(Q_each) if Q_each else 0.0865   # study: 173 g for two
    cap, band, up = shell_fractions()
    shell_g = 4 * math.pi * R_BALL ** 2 * 1.2e-3 * 1270 * 1e3 * 1.25     # [repo coax_bands.py: 1.2 mm PETG +25 %]
    zc, r2c = zone_stats(0, SEAM_PHI[0]); zb, r2b = zone_stats(*SEAM_PHI); zu, r2u = zone_stats(SEAM_PHI[1], 180 - 30)
    L = []
    def add(n, g, z, r2, o): L.append((n, g / 1e3, z, r2, o))
    # arms: blade part (radius from the segment list, at the rotor plane), root part in the slot
    def blade(segs, r0, lseg, zp, o, n):
        for k, m in enumerate(segs):
            for arm in range(2):
                add(f"{n} blade seg {k}", m * 1e3, zp, (r0 + lseg * (k + 0.5)) ** 2, o)
    blade(SEGS_A, 0.1214, 0.0314, Z_A, "A", "A")
    blade(SEGS_B, 0.1467, 0.0314, Z_B, "B", "B")
    for arm in range(2):
        add("A root segments in slot (+ servos)", ARM_A_G - sum(SEGS_A) * 1e3, -0.125, 0.10 ** 2, "A")
        add("B root segment in slot (+ servos)", ARM_B_G - sum(SEGS_B) * 1e3, -0.058, 0.14 ** 2, "B")
    add("cap shell", shell_g * cap, zc, r2c, "A"); add("band shell", shell_g * band, zb, r2b, "B"); add("upper shell", shell_g * up, zu, r2u, "body")
    add("rim and bearings A", 165, -0.130, 0.075 ** 2, "A"); add("ring and bearings B", 165, -0.061, 0.137 ** 2, "B")
    mk = motor_kg * 1e3
    add("motor A bell (rotating)", mk * MOTOR_BELL_FRACTION, -0.100, 0.03 ** 2, "A"); add("motor A stator", mk * (1 - MOTOR_BELL_FRACTION), -0.100, 0.02 ** 2, "body")
    add("motor B bell (rotating)", mk * MOTOR_BELL_FRACTION, -0.045, 0.03 ** 2, "B"); add("motor B stator", mk * (1 - MOTOR_BELL_FRACTION), -0.045, 0.02 ** 2, "body")
    if Q_each: 
        add("drive discs A, B", 2 * COUPLING_G, -0.07, 0.05 ** 2, "body")
        add("ESC x2", 2 * ESC_G, -0.07, 0.03 ** 2, "body")
    add("park and index drives, locks", 68, -0.06, 0.04 ** 2, "body")
    add("mast and deck", 180, -0.04, 0.02 ** 2, "body")
    add("power and signal across turning joints", 120, -0.06, 0.04 ** 2, "body")
    add("pack", pack_wh / WH_PER_KG * 1e3, z_pack, 0.03 ** 2, "body")
    add("avionics, eye, harness", 125, 0.03, 0.05 ** 2, "body")
    if steer_g: add("steering mechanism", steer_g, steer_z, 0.02 ** 2, "body")
    if extra:
        for e in extra: add(*e)
    return L

def totals(L, margin=MARGIN):
    m = sum(x[1] for x in L) * margin
    s = sum(x[1] for x in L)
    zcg = sum(x[1] * x[2] for x in L) / s
    out = dict(m=m, z_cg=zcg)
    for o in ("A", "B"):
        out["m_" + o] = sum(x[1] for x in L if x[4] == o) * margin
        out["I_" + o] = sum(x[1] * x[3] for x in L if x[4] == o) * margin       # spin inertia about the mast
        out["z_" + o] = sum(x[1] * x[2] for x in L if x[4] == o) / max(sum(x[1] for x in L if x[4] == o), 1e-9)
    out["m_body"] = sum(x[1] for x in L if x[4] == "body") * margin
    # transverse inertia of everything about the CG (axisymmetric average): m (dz^2 + rho^2 / 2)
    out["I_t"] = sum(x[1] * ((x[2] - zcg) ** 2 + x[3] / 2) for x in L) * margin
    out["I_z"] = sum(x[1] * x[3] for x in L) * margin                           # whole-vehicle inertia about the mast
    out["I_body_z"] = sum(x[1] * x[3] for x in L if x[4] == "body") * margin
    return out

if __name__ == "__main__":
    L = build(Q_each=None)
    t = totals(L)
    print({k: round(v, 5) for k, v in t.items()})
