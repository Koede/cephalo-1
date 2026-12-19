"""C7 aero attack: blade-element-momentum check of the claimed FM 0.45-0.55 / 0.70 for the coax slow-wing rotor.
Own code, own airfoil model (all section data [guessed], flagged).  Run: python3 -I c7_aero_bemt.py
Model: one rotor of the coax pair, 2 blades, R 0.50, chord 0.06, root cut-out r0, thrust T/2 = W/2 (W for M=4.912 kg).
Sections: thin cambered plate, CL = a*(alpha-alpha0) clipped at CLmax, post-stall drop; Cd = Cdmin(Re)+k*(CL-CLd)^2 (+ stall rise).
The study's coax recipe is P = k_int * P_ideal(T_total, A) / FM  with k_int = 1.28.  The equivalent FM of a BEM result is
FM_eq = k_int / (k_int*kappa_ind + P0/P_ideal)   (same form as the study's own 'BE check' line in C7 rough.py).
"""
import math
import numpy as np

RHO, NU, G = 1.2, 1.5e-5, 9.81
M = 4.912
W = M * G
R, c, NB = 0.50, 0.06, 2
A = math.pi * R * R
KINT = 1.28


def airfoil(alpha, Re, cd_scale=1.0, clmax=1.15):
    a0 = math.radians(-3.0)              # ~4 % camber plate [guessed]
    slope = 5.0                          # per rad, low-Re thin plate [guessed]
    cl = slope * (alpha - a0)
    if cl > clmax:                       # soft stall
        over = (cl - clmax)
        cl = clmax - 0.6 * over
    if cl < -0.6:
        cl = -0.6
    cdmin = 0.012 * (2e5 / max(Re, 2e4)) ** 0.3 * cd_scale
    cd = cdmin + 0.03 * (cl - 0.5) ** 2 * cd_scale
    if alpha - a0 > clmax / slope:       # stalled: big drag rise
        cd += 0.15 * (alpha - a0 - clmax / slope) * 4
    return cl, cd


def rotor(theta_of_r, Om, r0=0.04, N=60, cd_scale=1.0, clmax=1.15):
    """BEMT with Prandtl tip loss; returns T, P_induced, P_profile, CL(r)."""
    r = np.linspace(r0, R * 0.999, N)
    dr = r[1] - r[0]
    T = Pi = P0 = 0.0
    CLs, alphas = [], []
    for ri in r:
        th = theta_of_r(ri)
        lam = 0.05
        for _ in range(200):
            Ut = Om * ri
            Up = lam * Om * R
            phi = math.atan2(Up, Ut)
            alpha = th - phi
            Re = math.hypot(Ut, Up) * c / NU
            cl, cd = airfoil(alpha, Re, cd_scale, clmax)
            f = NB / 2 * (R - ri) / (ri * max(math.sin(phi), 1e-4))
            F = 2 / math.pi * math.acos(min(1, math.exp(-f))) if f < 30 else 1.0
            F = max(F, 0.05)
            sigma = NB * c / (math.pi * ri)
            # momentum: dT = 4 pi r rho vi^2 F dr (vi = lam Om R)
            # blade element: dT = 0.5 rho (Ut^2+Up^2) c NB (cl cos phi - cd sin phi)
            # solve lam by fixed-point on  lam = sqrt( (sigma a/16F)^2 ... ) simplified: use iteration
            Vr2 = Ut * Ut + Up * Up
            dTb = 0.5 * RHO * Vr2 * c * NB * (cl * math.cos(phi) - cd * math.sin(phi))
            vi = Up
            dTm = 4 * math.pi * ri * RHO * vi * vi * F
            # relax lam so that dTb = dTm per unit dr
            target = math.sqrt(max(dTb / (4 * math.pi * ri * RHO * F), 0)) / (Om * R)
            lam_new = 0.5 * lam + 0.5 * target
            if abs(lam_new - lam) < 1e-7:
                lam = lam_new
                break
            lam = lam_new
        Ut = Om * ri
        Up = lam * Om * R
        phi = math.atan2(Up, Ut)
        alpha = th - phi
        Re = math.hypot(Ut, Up) * c / NU
        cl, cd = airfoil(alpha, Re, cd_scale, clmax)
        Vr2 = Ut * Ut + Up * Up
        dT = 0.5 * RHO * Vr2 * c * NB * (cl * math.cos(phi) - cd * math.sin(phi)) * dr
        dPi = 0.5 * RHO * Vr2 * c * NB * (cl * math.sin(phi)) * Ut * dr
        dP0 = 0.5 * RHO * Vr2 * c * NB * (cd * math.cos(phi)) * Ut * dr
        T += dT; Pi += dPi; P0 += dP0
        CLs.append(cl); alphas.append(alpha)
    return T, Pi, P0, np.array(CLs), r


def solve(theta_fn_maker, Trot, cd_scale=1.0, clmax=1.15, r0=0.04):
    """find rpm and collective offset so thrust = Trot; scan rpm, pick min power."""
    best = None
    for rpm in np.arange(500, 1800, 25):
        Om = rpm * 2 * math.pi / 60
        lo, hi = -0.2, 0.6
        for _ in range(50):
            mid = 0.5 * (lo + hi)
            T, Pi, P0, CL, r = rotor(theta_fn_maker(mid), Om, r0=r0, cd_scale=cd_scale, clmax=clmax)
            if T < Trot:
                lo = mid
            else:
                hi = mid
        T, Pi, P0, CL, r = rotor(theta_fn_maker(0.5 * (lo + hi)), Om, r0=r0, cd_scale=cd_scale, clmax=clmax)
        if abs(T - Trot) / Trot < 0.01:
            P = Pi + P0
            if best is None or P < best[0]:
                best = (P, rpm, Pi, P0, CL.max(), 0.5 * (lo + hi), T, CL, r)
    return best


def report(tag, theta_maker, cd_scale, clmax=1.15, r0=0.04, rpm_fixed=None):
    Trot = W / 2
    if rpm_fixed:
        Om = rpm_fixed * 2 * math.pi / 60
        lo, hi = -0.2, 0.6
        for _ in range(50):
            mid = 0.5 * (lo + hi)
            T, Pi, P0, CL, r = rotor(theta_maker(mid), Om, r0=r0, cd_scale=cd_scale, clmax=clmax)
            if T < Trot: lo = mid
            else: hi = mid
        T, Pi, P0, CL, r = rotor(theta_maker(0.5 * (lo + hi)), Om, r0=r0, cd_scale=cd_scale, clmax=clmax)
        b = (Pi + P0, rpm_fixed, Pi, P0, CL.max(), 0.5 * (lo + hi), T, CL, r)
    else:
        b = solve(theta_maker, Trot, cd_scale, clmax, r0)
    if b is None:
        print(f"{tag:50s} no solution"); return
    P, rpm, Pi, P0, clmx, th0, T, CL, r = b
    Pid_rot = Trot ** 1.5 / math.sqrt(2 * RHO * A)          # ideal, this rotor alone on the full disc
    kappa = Pi / Pid_rot
    Pid_tot = W ** 1.5 / math.sqrt(2 * RHO * A)             # study's P_ideal (total thrust, one disc)
    P0_tot = 2 * P0
    FM_eq = KINT / (KINT * kappa + P0_tot / Pid_tot)
    FM_iso = Pid_rot / P
    print(f"{tag:50s} rpm {rpm:5.0f} CLmax {clmx:4.2f} CLmean(0.75R) {np.interp(0.375,r,CL):4.2f} kappa {kappa:4.2f} P0/Pid_tot {P0_tot/Pid_tot:4.2f} "
          f"FM_iso {FM_iso:4.2f} FM_eq(study recipe) {FM_eq:4.2f}  hover bus {(Pid_tot*KINT/FM_eq/0.83+30):4.0f} W -> {3600/(Pid_tot*KINT/FM_eq/0.83+30):4.2f} min")


if __name__ == "__main__":
    print(f"M {M} kg  W {W:.1f} N  Pideal(total,one disc) {W**1.5/math.sqrt(2*RHO*A):.0f} W ; study central FM 0.55 -> {W**1.5/math.sqrt(2*RHO*A)*KINT/0.55/0.83+30:.0f} W bus")
    untw = lambda off: (lambda r: off)
    # step twist: three stackable flat segments with their own set angle, relative to collective
    def step(off, d=(0.10, 0.0, -0.05)):
        def f(r):
            i = min(int(r / 0.17), 2)
            return off + d[i]
        return f
    ideal = lambda off: (lambda r: off + 0.06 * (0.5 / max(r, 0.08) - 1))  # roughly hyperbolic ideal-ish twist (not stackable)
    for cds, lab in ((0.7, "smooth wind-tunnel-grade foil (x0.7)"), (1.0, "good foil (x1.0)"), (1.5, "built blade, hinge gaps, foam (x1.5)"), (2.0, "rough/fouled (x2.0)")):
        print("-- Cd scale", lab)
        report(f"untwisted, cd x{cds}", untw, cds)
        report(f"3-step twist, cd x{cds}", step, cds)
        report(f"ideal-ish hyperbolic twist (not stackable), cd x{cds}", ideal, cds)
    print("-- study-assumed rpm 956 fixed (untwisted), cd x1.0 / 1.5")
    report("untwisted @956 rpm cd x1.0", untw, 1.0, rpm_fixed=956)
    report("untwisted @956 rpm cd x1.5", untw, 1.5, rpm_fixed=956)
    report("3-step @956 rpm cd x1.5", step, 1.5, rpm_fixed=956)
    print("-- stall margin under cyclic: lift-slope 5/rad, +-3 deg and +-6 deg adds to CL of the tip region")
    for rpm in (956,):
        pass
