"""Digit-prop (claw-prop with a mid-span knuckle): shared blade model and physics.

6 in 3-blade claw-prop on a 2207 6S motor (Cephalo-1 rev 4 pod).  Units: SI in code, mm/g in printouts.
Blade axes: r = span (radial), z = pod axis (+z = thrust direction on a puller = the direction the fingers fold),
y = chordwise (tangential).  Root flap pin at R_PIN, knuckle at mid-span.
All aerodynamic and mass numbers are estimates (marked est. in docs); tape-spring moments are estimates to bench-test.
"""
import numpy as np

G = 9.81
RHO_AIR = 1.20
R_TIP = 0.0762                      # 6 in
R_PIN = 0.013                       # root flap pin (tangential M2 steel pin in an aluminium hub)
T_FAN = 12.6                        # N, mid estimate per claw-prop (cephalo4 FAN_MAX['mid'])
CT = 0.12                           # thrust coefficient of a printed 3-blade 6 in (est.; moulded 6x4x3 ~0.13-0.15)
D = 2 * R_TIP
N_MAX = np.sqrt(T_FAN / (CT * RHO_AIR * D ** 4))           # rev/s at 12.6 N
RPM_MAX = N_MAX * 60
OVERSPEED = 1.15                                            # proof factor on rpm (1.32 on loads)
RHO_PRINT = 1300.0                                          # CF-PETG / CF-nylon kg/m^3
FILL = 0.70                                                 # airfoil section area / (chord x thickness)

# ------------------------------------------------------------------ planform (est.)
def chord(r):
    return np.interp(r, [R_PIN, 0.030, R_TIP], [0.017, 0.016, 0.010])


def thick(r):
    return np.interp(r, [R_PIN, 0.030, 0.045, R_TIP], [0.0040, 0.0028, 0.0022, 0.0014])


def pitch_deg(r):
    """Geometric pitch for ~4 in pitch (est.): atan(P / (2 pi r))."""
    return np.degrees(np.arctan(0.1016 / (2 * np.pi * np.maximum(r, 0.01))))


R_GRID = np.linspace(R_PIN, R_TIP, 400)
DR = R_GRID[1] - R_GRID[0]


def seg_mass(r0, r1, extra=0.0):
    m = (R_GRID >= r0) & (R_GRID <= r1)
    dm = RHO_PRINT * FILL * chord(R_GRID[m]) * thick(R_GRID[m]) * DR
    M = dm.sum() + extra
    rc = (dm * R_GRID[m]).sum() / max(dm.sum(), 1e-12)
    return M, rc


def thrust_dist(T_blade):
    """dT/dr ~ c r^2 (blade element at constant lift coefficient), normalised to T_blade."""
    w = chord(R_GRID) * R_GRID ** 2
    w[R_GRID < 0.018] *= np.linspace(0, 1, (R_GRID < 0.018).sum())    # root cut-out
    return w / (w.sum() * DR) * T_blade


def omega(rpm):
    return rpm * 2 * np.pi / 60


def segment_loads(r_hinge, extra_mass=0.0, extra_r=None, rpm=None, T=T_FAN):
    """Loads on everything outboard of a hinge at r_hinge.
    Returns centrifugal force (N), aero opening moment about the hinge (N m, toward +z = fold direction),
    centrifugal restoring stiffness (N m/rad), equilibrium coning (deg), outboard mass (kg) and CG radius."""
    rpm = RPM_MAX if rpm is None else rpm
    w2 = omega(rpm) ** 2 * (rpm / RPM_MAX) ** 0 if False else omega(rpm) ** 2
    m, rc = seg_mass(r_hinge, R_TIP)
    if extra_mass:
        er = extra_r if extra_r is not None else r_hinge + 0.004
        rc = (m * rc + extra_mass * er) / (m + extra_mass); m += extra_mass
    Fcf = m * w2 * rc
    tb = thrust_dist(T / 3) * (rpm / RPM_MAX) ** 2
    msk = R_GRID >= r_hinge
    Ma = (tb[msk] * (R_GRID[msk] - r_hinge)).sum() * DR
    K = Fcf * (rc - r_hinge)          # CF restoring moment per radian of flap
    return dict(Fcf=Fcf, Ma=Ma, K=K, cone_deg=np.degrees(Ma / K), m=m, rc=rc)


# ------------------------------------------------------------------ steel tape spring (from a 1/2 in tape measure)
E_ST, NU_ST = 200e9, 0.30
TAPE_T = 0.12e-3          # thickness (est.; tape measures 0.10-0.15 mm)
TAPE_W = 12.7e-3          # full width, bonded ends
TAPE_WAIST = 6.0e-3       # trimmed width in the fold zone (sets the fold moment)
TAPE_R = 12.0e-3          # transverse radius (est.; measure the tape)
UTS_TAPE = 1600e6         # hardened carbon spring steel (est.)
D_TAPE = E_ST * TAPE_T ** 3 / (12 * (1 - NU_ST ** 2))


def tape_moments(w=TAPE_WAIST, R=TAPE_R):
    a = w / R
    steady_eq = (1 - NU_ST) * D_TAPE * a           # equal-sense fold: steady moment (Seffen & Pellegrino 1999)
    steady_op = (1 + NU_ST) * D_TAPE * a           # opposite-sense fold
    return dict(alpha=a, M_eq=steady_eq, M_eq_peak=1.5 * steady_eq, M_op=steady_op, M_op_peak=4.0 * steady_op,
                fold_stress=E_ST * TAPE_T / (2 * R))   # peak factors 1.5 / 4.0 are estimates


if __name__ == "__main__":
    print(f"rpm at {T_FAN} N (CT {CT}): {RPM_MAX:.0f}; proof {RPM_MAX * OVERSPEED:.0f}")
    mb, rcb = seg_mass(R_PIN, R_TIP)
    print(f"blade mass {mb * 1e3:.2f} g, CG r {rcb * 1e3:.1f} mm")
    for rh in (R_PIN, 0.042):
        L = segment_loads(rh, rpm=RPM_MAX * OVERSPEED)
        print(f"hinge r {rh * 1e3:.0f}: Fcf {L['Fcf']:.0f} N, Ma {L['Ma'] * 1e3:.1f} N mm, cone {L['cone_deg']:.2f} deg, "
              f"m {L['m'] * 1e3:.2f} g at {L['rc'] * 1e3:.1f}")
    print({k: (round(v * 1e3, 2) if k != 'alpha' and k != 'fold_stress' else round(v, 3)) for k, v in tape_moments().items()})
    print("D_tape", D_TAPE)
