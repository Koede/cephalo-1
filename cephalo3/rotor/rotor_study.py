"""Cephalo-3 rotor study (2026-12-03): four ways the whole arm can spin as the rotor blade, on one basis. See ../cephalo3-rotor-study.md.  python3 rotor_study.py > rotor_study_out.txt"""
import math, numpy as np
RHO, G, NU, A_SND = 1.225, 9.81, 1.46e-5, 340.3
RS = 0.150  # sphere radius

# ---------------------------------------------------------------- blade element + annular momentum
def bemt_at(om, N, chord, pitch, r0, R, a=5.0, a0=-2.0, clmax=0.9, cd0=0.04, k=0.02, n=240, w_add=None, tip=True):
    """Thrust, torque, per-station data at rotor speed om.  chord(r) m, pitch(r) deg.  w_add(r): extra axial inflow (m/s)."""
    r = np.linspace(r0, R, n + 1); rm = 0.5 * (r[1:] + r[:-1]); dr = np.diff(r)
    T = Q = 0.0; out = []
    for ri, d in zip(rm, dr):
        c = chord(ri); th = math.radians(pitch(ri) - a0); w = w_add(ri) if w_add else 0.0
        def res(v):
            ut = om * ri; up = v + w; W2 = ut * ut + up * up; phi = math.atan2(up, ut)
            cl = max(-clmax, min(clmax, a * (th - phi))); cd = cd0 + k * cl * cl
            dT = 0.5 * RHO * N * c * W2 * (cl * math.cos(phi) - cd * math.sin(phi)) * d
            dQ = 0.5 * RHO * N * c * W2 * (cl * math.sin(phi) + cd * math.cos(phi)) * ri * d
            F = 1.0
            if tip:
                f = N / 2 * (R - ri) / (ri * max(math.sin(phi), 1e-4)); F = 2 / math.pi * math.acos(min(1.0, math.exp(-f)))
            dTm = 4 * math.pi * RHO * max(F, 1e-3) * (v + w) * v * ri * d
            return dT - dTm, dT, dQ, cl, phi
        lo, hi = 0.0, 60.0
        if res(lo)[0] <= 0:
            v = 0.0
        else:
            for _ in range(50):
                mid = 0.5 * (lo + hi)
                if res(mid)[0] > 0: lo = mid
                else: hi = mid
            v = 0.5 * (lo + hi)
        _, dT, dQ, cl, phi = res(v)
        T += dT; Q += dQ; out.append((ri, v, cl, math.degrees(th - phi), dT))
    return T, Q, out

def hover(Treq, **kw):
    lo, hi = 10.0, 600.0
    for _ in range(45):
        mid = 0.5 * (lo + hi)
        if bemt_at(mid, **kw)[0] < Treq: lo = mid
        else: hi = mid
    om = 0.5 * (lo + hi); T, Q, st = bemt_at(om, **kw)
    return om, Q, st

def momentum(T, R, r0=RS):
    A = math.pi * (R * R - r0 * r0); vi = math.sqrt(T / (2 * RHO * A)); return A, vi, T * vi

def line(name, m, T, R, om, Q, c75, extra=""):
    A, vi, Pid = momentum(T, R)
    P = Q * om
    print(f"  {name:34s} m {m:4.2f} kg  T {T:5.1f} N  vi {vi:5.2f} m/s  P_ideal {Pid:5.0f} W  rpm {om*30/math.pi:6.0f}  tip {om*R:5.1f} m/s  M {om*R/A_SND:.3f}  Re75 {0.75*om*R*c75/NU:8.0f}  P_BE {P:5.0f} W  FM_BE {Pid/P:.2f}  Q {Q:5.2f} N m {extra}")
    return dict(A=A, vi=vi, Pid=Pid, om=om, Q=Q, P=P)

def cf_chain(om, segs):
    """segs: list of (mass kg, radius m) root to tip.  Returns hinge loads root to tip."""
    return [om * om * sum(m * r for m, r in segs[i:]) for i in range(len(segs))]

print("=" * 30, "1. HEADLINE CHECKS, each designer's own geometry and polar", "=" * 30)
# whole-ball-spins: 4 blades, chord 110 -> 60 over the tip segment, pitch 16, r 150..337.7, cd = 0.04 + 0.02 cl^2, a0 -2
Rw = 0.3377
ch_w = lambda r: 0.110 if r < 0.2908 else 0.110 + (0.060 - 0.110) * (r - 0.2908) / (Rw - 0.2908)
segs_w = [(0.040, 0.1735), (0.040, 0.2204), (0.040, 0.2673), (0.051, 0.3143)]
res_w = {}
for m in (1.5, 2.0, 2.5, 4.0):
    T = m * G * 1.03
    om, Q, st = hover(T, N=4, chord=ch_w, pitch=lambda r: 16.0, r0=0.150, R=Rw)
    d = line("whole-ball (designer geom)", m, T, Rw, om, Q, 0.110, f" CF_root {cf_chain(om, segs_w)[0]:5.0f} N")
    res_w[m] = d
# equator rings: 6 blades as one disc, chord 80, tip segment 80 -> 40, pitch 15, r 150..316, cd0 0.035
Re_ = 0.316
ch_e = lambda r: 0.080 if r < Re_ - 0.0446 else 0.080 + (0.040 - 0.080) * (r - (Re_ - 0.0446)) / 0.0446
segs_e = [(0.0377, 0.1603), (0.0377, 0.2049), (0.0377, 0.2495), (0.0184, 0.2941)]
res_e = {}
for m in (1.5, 2.5, 3.14, 3.65, 4.0):
    T = m * G * 1.05
    om, Q, st = hover(T, N=6, chord=ch_e, pitch=lambda r: 15.0, r0=0.150, R=Re_, cd0=0.035, k=0.0)
    d = line("equator rings (one disc, no swirl)", m, T, Re_, om, Q, 0.080, f" CF_root {cf_chain(om, segs_e)[0]:5.0f} N")
    res_e[m] = d
# top hub single rotor: 4 blades, chord 60, r 46.4..421.8, pitch 12.6, CL0 0.15 (a0 = -0.15/5 rad), cd0 0.08
Rt = 0.4218
segs_t = [(0.034, 0.0464 + 0.04693 * (i + 0.5)) for i in range(8)]
for m in (1.5, 2.5, 4.0):
    T = m * G * 1.006
    om, Q, st = hover(T, N=4, chord=lambda r: 0.060, pitch=lambda r: 12.6, r0=0.0464, R=Rt, a0=-math.degrees(0.15 / 5.0), clmax=0.95, cd0=0.08, k=0.0)
    A = math.pi * Rt ** 2; vi = math.sqrt(T / (2 * RHO * A))
    print(f"  top hub single (designer geom)     m {m:4.2f} kg  vi(full disc) {vi:4.2f}  P_ideal {T*vi:4.0f} W  rpm {om*30/math.pi:5.0f}  P_BE {Q*om:4.0f} W (x1.10 on induced not applied)  Q {Q:4.2f} N m  CF_root {cf_chain(om, segs_t)[0]:5.0f} N")

# ---------------------------------------------------------------- pole caps: two rotors, lower one in the upper wake
print("=" * 30, "2. POLE CAPS: two rotors, wake contraction and residual torque", "=" * 30)
Rp, e_p, Lp = 0.4054, 0.061, 0.043
def ch_p(r):
    k = (r - e_p) / Lp
    if k < 2: return 0.050
    if k < 7: return 0.070
    return 0.070 + (0.045 - 0.070) * (k - 7)
def pitch_p(root):
    return lambda r: root - max(int((r - e_p) / Lp) - 2, 0) * 1.0
segs_p = [(0.085, e_p + Lp * 0.5), (0.085, e_p + Lp * 1.5)] + [(0.042, e_p + Lp * (i + 0.5)) for i in range(2, 7)] + [(0.022, e_p + Lp * 7.5)]
POL_P = dict(a=5.0, a0=0.0, clmax=0.9, cd0=0.045, k=0.04)
def coax(om, low_root, kappa, n=160):
    Tu, Qu, st = bemt_at(om, N=2, chord=ch_p, pitch=pitch_p(16.0), r0=RS, R=Rp, n=n, **POL_P)
    ru = np.array([s[0] for s in st]); vu = np.array([s[1] for s in st])
    rl = np.sqrt(RS ** 2 + kappa * (ru ** 2 - RS ** 2)); wl = vu / kappa
    w_add = lambda r: float(np.interp(r, rl, wl)) if r <= rl[-1] else 0.0
    Tl, Ql, stl = bemt_at(om, N=2, chord=ch_p, pitch=pitch_p(low_root), r0=RS, R=Rp, n=n, w_add=w_add, **POL_P)
    return Tu, Qu, Tl, Ql
def coax_hover(T, low_root, kappa):
    lo, hi = 30.0, 400.0
    for _ in range(36):
        mid = 0.5 * (lo + hi); Tu, Qu, Tl, Ql = coax(mid, low_root, kappa)
        if Tu + Tl < T: lo = mid
        else: hi = mid
    om = 0.5 * (lo + hi); return (om,) + coax(om, low_root, kappa)
T4 = 4.0 * G * 1.03
lo, hi = 14.0, 24.0
for _ in range(22):
    mid = 0.5 * (lo + hi); om, Tu, Qu, Tl, Ql = coax_hover(T4, mid, 0.5)
    if Ql < Qu: lo = mid
    else: hi = mid
low_root = 0.5 * (lo + hi)
print(f"  lower root pitch for equal torque at equal rpm, fully contracted wake: {low_root:.2f} deg (designer 18.5, skeptic 18.56)")
pc = {}
for m in (1.5, 2.5, 4.0, 4.63, 5.13, 5.35):
    T = m * G * 1.03
    om, Tu, Qu, Tl, Ql = coax_hover(T, low_root, 0.5)
    A, vi, Pid = momentum(T, Rp)
    # root drag of the two inner segments in the sphere shadow is not in this figure
    bl = [(mm * (0.46 / 0.402) if m > 4.7 else mm, r) for mm, r in segs_p]
    cf = cf_chain(om, bl)
    pc[m] = dict(om=om, Q=Qu, P=(Qu + Ql) * om, Pid=Pid, cf=cf[0])
    print(f"  m {m:4.2f} kg: rpm {om*30/math.pi:5.0f}  tip {om*Rp:4.1f} m/s  vi {vi:4.2f}  P_ideal(single disc) {Pid:4.0f} W  shaft {(Qu+Ql)*om:4.0f} W  FM {Pid/((Qu+Ql)*om):.2f}  Q/cap {Qu:4.2f} N m  upper share {Tu/(Tu+Tl):.2f}  CF root {cf[0]:5.0f} N (blade {sum(b[0] for b in bl):.3f} kg)  joint1 {cf[1]:5.0f} N")
for kap in (0.5, 0.7, 1.0):
    om, Tu, Qu, Tl, Ql = coax_hover(T4, low_root, kap)
    print(f"  4.0 kg, wake area ratio {kap:.1f}: rpm {om*30/math.pi:5.0f}, residual torque on the shell at equal rpm {Qu-Ql:+.3f} N m ({abs(Qu-Ql)/Qu*100:.1f} % of one cap's torque)")
# floor clearance of the pitched lower blade edge
for c, th, lab in ((0.070, 18.5, "seg 2"), (0.070, 14.5, "seg 6")):
    crown = RS - math.sqrt(RS ** 2 - (c / 2) ** 2)
    zc = RS * (1 - math.cos(math.radians(24)))
    edge = zc + (-c / 2 * math.sin(math.radians(th)) + crown * math.cos(math.radians(th)))
    print(f"  lower blade {lab}: face centre line {zc*1e3:.2f} mm above the pole plane, low edge at pitch {th} deg: {edge*1e3:.1f} mm")
F15 = 2228 * 1.5
print(f"  root lug bearing area at 1.5 x thrust, 4.63 kg ({F15:.0f} N): {F15/22.5:.0f} mm2 at 22.5 MPa (45/2), {F15/17.5:.0f} mm2 at 17.5 MPa (35/2, the repo's bearing figure)")
print(f"  top-hub cap edge: unpitched lowest point {142.7-14:.1f} mm -> {math.degrees(math.acos((142.7-14)/150)):.1f} deg; pitched 12.6 deg {142.7-14*math.cos(math.radians(12.6))-30*math.sin(math.radians(12.6)):.1f} mm -> {math.degrees(math.acos((142.7-14*math.cos(math.radians(12.6))-30*math.sin(math.radians(12.6)))/150)):.1f} deg")

# ---------------------------------------------------------------- flapping rotor in a side wind: hub moment per m/s
print("=" * 30, "3. HUB MOMENT PER m/s OF AIRSPEED (own flap simulation, linear aero)", "=" * 30)
def hub_moment(N, e, segs, chord, pitch_eff_deg, r0, R, om, vi, V, grad=False, rigid=False, a=5.0, nrev=60, nstep=720):
    """One rotor.  Returns mean hub moment (Mx roll, My pitch) for wind V along +x, blades N, hinge at e.
    Sign aside, |My| and |Mx| are what matter.  rigid=True: no hinge, moment = integral r dL."""
    r = np.linspace(max(r0, e), R, 61); rm = 0.5 * (r[1:] + r[:-1]); dr = np.diff(r)
    c = np.array([chord(x) for x in rm]); th = np.radians(np.array([pitch_eff_deg(x) for x in rm])); x = rm - e
    Sb = sum(m * (rr - e) for m, rr in segs); Ib = sum(m * (rr - e) ** 2 for m, rr in segs)
    kx = math.tan(0.5 * math.atan2(V, vi)) if grad else 0.0
    dt = 2 * math.pi / om / nstep
    def acc(psi, b, bd):
        ut = om * rm + V * math.sin(psi)
        v = vi * (1 + kx * rm / R * math.cos(psi))
        up = v + x * bd + V * b * math.cos(psi)
        dL = 0.5 * RHO * c * a * (th * ut * ut - up * ut) * dr
        Ma = float((dL * x).sum()); L = float(dL.sum()); Mr = float((dL * rm).sum())
        bdd = (Ma - om * om * (Ib + e * Sb) * b) / Ib
        return bdd, L, Mr
    b = bd = 0.0; psi = 0.0; Mx = My = 0.0; cnt = 0
    for i in range(nrev * nstep):
        if rigid:
            _, L, Mr = acc(psi, 0.0, 0.0); arm_F = Mr
        else:
            # RK4
            k1 = acc(psi, b, bd); k2 = acc(psi + om * dt / 2, b + bd * dt / 2, bd + k1[0] * dt / 2)
            k3 = acc(psi + om * dt / 2, b + (bd + k1[0] * dt / 2) * dt / 2, bd + k2[0] * dt / 2); k4 = acc(psi + om * dt, b + (bd + k2[0] * dt / 2) * dt, bd + k3[0] * dt)
            Fz = k1[1] - Sb * k1[0]; arm_F = e * Fz
            b += dt * (bd + dt / 6 * (k1[0] + k2[0] + k3[0])); bd += dt / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0])
        if i >= (nrev - 1) * nstep or rigid and i >= nstep * 0:
            Mx += arm_F * math.sin(psi); My += -arm_F * math.cos(psi); cnt += 1
        psi += om * dt
        if rigid and i >= nstep - 1: break
    nu = math.sqrt(1 + e * Sb / Ib)
    lock = RHO * a * float(np.mean(c)) * R ** 4 / Ib
    return N * Mx / cnt, N * My / cnt, nu, lock, Sb, Ib

def report(name, ctrl, H=None, **kw):
    out = {}
    for lab, g, rg in (("uniform inflow", False, False), ("with fore-aft inflow gradient", True, False), ("rigid, no flapping, uniform", False, True)):
        Mx, My, nu, lock, Sb, Ib = hub_moment(grad=g, rigid=rg, V=1.0, **kw)
        out[lab] = (Mx, My)
        print(f"  {name:28s} {lab:32s} per rotor: Mx {Mx:+.3f}  My {My:+.3f} N m per m/s   (flap freq {nu:.2f}/rev, Lock {lock:.2f})")
    return out
# whole ball, designer geometry, 2.0 kg
om2 = None
T2 = 2.0 * G * 1.03; om2, Q2, _ = hover(T2, N=4, chord=ch_w, pitch=lambda r: 16.0, r0=0.150, R=Rw); A2, vi2, _ = momentum(T2, Rw)
o = report("whole-ball 2.0 kg (1 rotor)", 0.75, N=4, e=0.150, segs=segs_w, chord=ch_w, pitch_eff_deg=lambda r: 18.0, r0=0.150, R=Rw, om=om2, vi=vi2)
Izz = 0.0552; H = Izz * om2
for lab, (Mx, My) in o.items():
    M = math.hypot(Mx, My)
    print(f"      -> |M| {M:.3f} N m per m/s; precession {math.degrees(M/H):.1f} deg/s per m/s; flaps (0.75 N m, assumed) trim {0.75/M:.1f} m/s")
print(f"      designer's T/omega = {T2/om2:.3f} N m per m/s; skeptic 0.354")
# equator rings 3.14 kg: two rings, 3 blades each; pitch moments add, roll moments cancel
T3 = 3.14 * G * 1.05; om3 = res_e[3.14]["om"]; A3, vi3, _ = momentum(T3, Re_)
o = report("equator rings 3.14 kg (1 ring)", 0.113, N=3, e=0.138, segs=segs_e, chord=ch_e, pitch_eff_deg=lambda r: 17.0, r0=0.150, R=Re_, om=om3, vi=vi3)
for lab, (Mx, My) in o.items():
    print(f"      -> both rings: pitch moment {2*abs(My):.3f} N m per m/s (roll {abs(Mx):.3f} each, opposite); battery slide 0.113 N m is used up at {0.113/(2*abs(My)):.2f} m/s")
# pole caps 4.0 kg: two rotors, 2 blades each
om4 = pc[4.0]["om"]; A4, vi4, _ = momentum(T4, Rp)
o = report("pole caps 4.0 kg (1 rotor)", 0.437, N=2, e=e_p, segs=segs_p, chord=ch_p, pitch_eff_deg=lambda r: pitch_p(16.0)(r), r0=RS, R=Rp, om=om4, vi=vi4)
for lab, (Mx, My) in o.items():
    print(f"      -> both rotors: pitch moment {2*abs(My):.3f} N m per m/s; tray 0.437 N m is used up at {0.437/(2*abs(My)):.1f} m/s")

# ---------------------------------------------------------------- equator rings: sweep of a canted-hinge blade, both rings
print("=" * 30, "4. EQUATOR RINGS: canted root hinge, sweep on each ring", "=" * 30)
def rot(axis, ang):
    axis = np.asarray(axis, float); axis /= np.linalg.norm(axis); K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K
def ring_blade(sign_z, cant_deg):
    """Arm rooted on the ring at azimuth 0 (radial +x), stowed along the meridian toward the pole (sign_z = +1 upper).
    Hinge axis = tangential (y) turned by cant about the local radial.  Swing until the span is level."""
    zc = 0.040 * sign_z; rr = math.sqrt(RS ** 2 - zc ** 2); rad = np.array([rr, 0, zc]) / RS
    span0 = np.cross([0, 1, 0], rad) * 1.0     # meridian tangent
    if span0[2] * sign_z < 0: span0 = -span0     # pointing toward its own pole
    best = None
    for s in (+1, -1):
        ax = rot(rad, math.radians(s * cant_deg)) @ np.array([0, 1.0, 0])
        for ang in np.radians(np.arange(-130, 130.01, 0.05)):
            sp = rot(ax, ang) @ span0
            if abs(sp[2]) < 5e-4 and sp[0] > 0:
                chordv = rot(ax, ang) @ np.array([0, 1.0, 0])   # stowed chord = tangential
                best = (s, math.degrees(ang), sp, chordv)
                yield best
for sz, nm in ((+1, "upper ring"), (-1, "lower ring")):
    for s, ang, sp, ch in ring_blade(sz, 14.5):
        sweep_y = math.degrees(math.atan2(sp[1], sp[0]))   # + = span leans toward +y
        pitch_y = math.degrees(math.asin(ch[2] / np.linalg.norm(ch)))  # chord's +y end above (+) or below (-) level
        # nose-up requires the leading edge high: rotation sense that makes this blade lift
        lead = "+y" if pitch_y > 0 else "-y"      # the high end must lead
        sense = "counter-clockwise (blade moves toward +y)" if lead == "+y" else "clockwise (blade moves toward -y)"
        back = (sweep_y < 0) if lead == "+y" else (sweep_y > 0)
        print(f"  {nm}, cant {s*14.5:+.1f}: swing {ang:+.1f} deg, pitch {abs(pitch_y):.1f} deg, must turn {sense}, span leans {sweep_y:+.1f} deg toward +y -> swept {'BACK' if back else 'FORWARD'} {abs(sweep_y):.1f} deg")

# ---------------------------------------------------------------- common-basis mass estimates
print("=" * 30, "5. BOTTOM-UP MASS, one set of unit masses for all (g)", "=" * 30)
S32, S15 = 20, 55                      # repo: joint-study/sim/servos.py
shell = 4 * math.pi * RS ** 2 * 1.2e-3 * 1270 * 1e3 * 1.25   # 1.2 mm PETG skin + 25 % for slot liners and ribs (assumed)
print(f"  shell: sphere area {4*math.pi*RS**2:.4f} m2, 1.2 mm PETG 1.27 g/cm3, +25 %: {shell:.0f} g (assumed wall)")
def tot(items, margin):
    s = sum(v for _, v in items); return s, s * (1 + margin)
masses = {}
pole = [("arms 4 x [2 x (STS3215 + 32) + 5 x (STS3032 + 26) + 26 tip + 10 wire]", 4 * (2 * (S15 + 32) + 5 * (S32 + 26) + 26 + 10)), ("root servos 4 x STS3215", 4 * S15), ("shell", shell),
        ("column, frame", 200), ("2 cap rings with lugs and ring gear", 220), ("4 x 61808", 128), ("2 drives", 280), ("power across 2 spinning joints", 120), ("pack 6S 5000 (repo)", 810),
        ("avionics, eye, harness", 180), ("moving-mass tray", 160), ("pad, stalk, locks", 130)]
equa = [("arms 6 x [3 x (STS3032 + 24) + 22 tip + 4 wire]", 6 * (3 * (S32 + 24) + 22 + 4)), ("root joints 6 x (STS3215 + 20)", 6 * (S15 + 20)), ("2 rings", 330), ("2 drives (F90 46.6 repo)", 173), ("2 park drives", 68),
        ("shell", shell), ("mast, deck", 180), ("pack 60 Wh at 137 Wh/kg", 437), ("battery slide", 80), ("avionics, eye, harness", 125)]
whol = [("arms 4 x [3 x (STS3032 + 24) + 24 tip seg + 45 thruster unit + 8 flap]", 4 * (3 * (S32 + 24) + 24 + 45 + 8)), ("fixed upper segments", 46), ("4 x STS3215 in shell", 4 * S15), ("shell", shell),
        ("root fittings, cross ties, frame", 150), ("avionics, eye", 60), ("wiring", 60), ("pack 48 Wh at 137 Wh/kg", 350), ("free-turning foot", 40)]
toph = [("arms 28 segments x (STS3032 + 20)", 28 * (S32 + 20)), ("root actuators 4 x (STS3215 + 20)", 4 * (S15 + 20)), ("shell", shell), ("2 hubs, mast, bearings", 230), ("2 drives", 195),
        ("power to 2 hubs", 60), ("frame", 70), ("hub tilt or pack shift", 120), ("pack 48 Wh at 137 Wh/kg", 350), ("avionics, eye", 110), ("fasteners", 40)]
# whole-ball on the mockup now on disk: 10 segments, joints 2..9 move (8 per arm), joint 2 servo in the shell
blade_seg = S32 + 16; leg_seg = S32 + 14; tipu = 45 + 8
cur = [("arms 4 x [2 leg segs (STS3032 + 14) + 6 blade segs: 5 x (STS3032 + 16) + 16 + thruster unit 45 + flap 8]", 4 * (2 * leg_seg + 5 * blade_seg + 16 + tipu)),
       ("4 x STS3215 at the leg exit joint, in the shell", 4 * S15), ("shell", shell), ("blade-root fittings, cross ties, frame", 150), ("avionics, eye", 60), ("wiring", 80), ("pack 48 Wh at 137 Wh/kg", 350), ("free-turning foot", 40)]
for nm, it, mg, cl in (("pole-caps-coaxial (B)", pole, 0.08, 4.63), ("equator-rings (3+3)", equa, 0.08, 3.14), ("whole-ball-spins (designer geometry)", whol, 0.05, 2.01), ("top-hub 2+2 fallback", toph, 0.08, 2.60), ("whole-ball on the mockup now on disk", cur, 0.05, None)):
    s, t = tot(it, mg); masses[nm] = t / 1e3
    print(f"  {nm:40s} listed {s:5.0f} g, +{mg*100:.0f} % = {t/1e3:.2f} kg   (designer {cl}, )")
    if nm.startswith("whole-ball on"):
        for a_, b_ in it: print(f"       {b_:6.0f}  {a_}")

# ---------------------------------------------------------------- whole-ball on the current mockup geometry
print("=" * 30, "6. WHOLE BALL SPINS ON THE MOCKUP NOW ON DISK", "=" * 30)
P = dict(R=150.0, root_deg=30.0, n_seg=10, seg_deg=12.0, prop_n_fixed=4, arm_t_root=25.0, arm_t_tip=13.0)
Lseg = 2 * P["R"] * math.sin(math.radians(P["seg_deg"]) / 2)
phi_x = P["root_deg"] + P["prop_n_fixed"] * P["seg_deg"]
r_root = P["R"] * math.sin(math.radians(phi_x)) / 1e3; z_root = -P["R"] * math.cos(math.radians(phi_x))
nb = P["n_seg"] - P["prop_n_fixed"]; R_tip = r_root + nb * Lseg / 1e3
print(f"  exit joint at phi {phi_x:.0f} deg from the bottom pole: r {r_root*1e3:.1f} mm, z {z_root:.1f} mm; {nb} blade segments of {Lseg:.1f} mm; tip joint radius {R_tip*1e3:.1f} mm")
A_ann = math.pi * (R_tip ** 2 - RS ** 2); print(f"  annulus outside the ball {A_ann:.4f} m2, full disc {math.pi*R_tip**2:.4f} m2")
for c_ in (40, 60, 80, 95, 110):
    print(f"  crown of the sphere face across a {c_} mm chord: {(150-math.sqrt(150**2-(c_/2)**2)):.2f} mm; camber of a lens of thickness t with the sphere face underneath = t/2 - crown: t=15 -> {7.5-(150-math.sqrt(150**2-(c_/2)**2)):+.1f} mm ({(7.5-(150-math.sqrt(150**2-(c_/2)**2)))/c_*100:+.1f} % of chord)")
print(f"  camber is zero at chord = sqrt(4 R t) (shallow-arc form): t 13 -> {math.sqrt(4*150*13):.0f} mm, t 15 -> {math.sqrt(4*150*15):.0f} mm, t 20 -> {math.sqrt(4*150*20):.0f} mm")
for ph in (30, 78, 150):
    print(f"  slot width available per arm (4 arms) at phi {ph}: {2*math.pi*150*math.sin(math.radians(ph))/4:.0f} mm")
# canted exit hinge: the free part lies in a plane through the centre tilted delta about the radial through the exit joint
def cant_geom(delta):
    ph = math.radians(phi_x); d = math.radians(delta)
    rad = np.array([math.sin(ph), 0, -math.cos(ph)]); mer = np.array([math.cos(ph), 0, math.sin(ph)]); yh = np.array([0, 1.0, 0])
    nrm = math.cos(d) * yh + math.sin(d) * mer            # hinge axis = chord direction of the blade
    span0 = math.cos(d) * mer - math.sin(d) * yh          # stowed span direction at the exit joint
    lvl = np.cross([0, 0, 1.0], nrm); lvl /= np.linalg.norm(lvl)
    if lvl[0] < 0: lvl = -lvl
    pitch = math.degrees(math.asin(abs(nrm[2]))); sweep = math.degrees(math.atan2(lvl[1], lvl[0]))
    # first blade segment's stowed chord heading is 6 deg further round than the tangent at the joint
    swing = math.degrees(math.acos(float(np.clip(span0 @ lvl, -1, 1)))) + P["seg_deg"] / 2
    return pitch, sweep, swing, rad, span0, nrm
for dl in (0, 12, 16.4, 18.4, 20.5):
    p_, s_, w_, *_ = cant_geom(dl)
    print(f"  exit hinge canted {dl:4.1f} deg: blade pitch {p_:5.2f} deg, sweep {s_:+5.2f} deg, exit joint swing {w_:5.1f} deg")
def stowed_gap(delta, w_root, w_tip):
    """Smallest gap between neighbouring stowed blade strips (great circles through each exit joint, tilted delta), edges on the sphere, mm."""
    _, _, _, rad, span0, nrm = cant_geom(delta)
    pts = []
    for t in np.linspace(0, math.radians(nb * P["seg_deg"]), 73):
        cpt = math.cos(t) * rad + math.sin(t) * span0
        w = w_root + (w_tip - w_root) * max(0.0, (t / math.radians(nb * P["seg_deg"]) - (nb - 1) / nb) * nb)
        for sgn in (+1, -1):
            pts.append(150 * (cpt + sgn * (w / 2 / 150) * nrm) / np.linalg.norm(cpt + sgn * (w / 2 / 150) * nrm))
    A_ = np.array(pts); Rz = rot([0, 0, 1], math.pi / 2); B_ = A_ @ Rz.T
    dmin = min(float(np.min(np.linalg.norm(A_[:, None, :] - B_[None, :, :], axis=2))), 1e9)
    top = max(math.degrees(math.acos(-p[2] / 150)) for p in pts)
    return dmin, top
for dl, w0, w1 in ((16.4, 80, 60), (18.4, 80, 60), (18.4, 90, 60), (18.4, 110, 60), (20.5, 80, 60)):
    g_, top_ = stowed_gap(dl, w0, w1)
    print(f"  stowed, cant {dl}: strips {w0} mm tapering to {w1} mm over the tip segment: smallest edge-to-edge gap between neighbours {g_:.0f} mm; highest point at phi {top_:.0f} deg")

# hover, sphere face DOWN: polar assumed a 5.0/rad, zero-lift angle 0 (no useful camber), cl max 0.9, cd 0.045 + 0.03 cl^2
POL = dict(a=5.0, a0=0.0, clmax=0.9, cd0=0.045, k=0.03)
def ch_cur(c0, c1):
    return lambda r: c0 if r < R_tip - Lseg / 1e3 else c0 + (c1 - c0) * (r - (R_tip - Lseg / 1e3)) / (Lseg / 1e3)
print("  pitch and chord sweep at 2.5 kg (T = 1.03 m g), 4 blades, sphere face down:")
for c0 in (0.040, 0.060, 0.080, 0.095):
    for pt in (14.0, 16.0, 18.0, 20.0):
        T = 2.5 * G * 1.03
        om, Q, st = hover(T, N=4, chord=ch_cur(c0, min(c0, 0.060)), pitch=lambda r: pt, r0=max(r_root, RS), R=R_tip, **POL)
        clm = max(s[2] for s in st); cl75 = st[int(0.75 * len(st) * 0 + np.argmin([abs(s[0] - 0.75 * R_tip) for s in st]))][2]
        print(f"    chord {c0*1e3:3.0f} mm pitch {pt:4.1f}: rpm {om*30/math.pi:5.0f}  P_BE {Q*om:4.0f} W  cl at 75 % R {cl75:.2f}  largest cl {clm:.2f}{'  (at the assumed stall)' if clm > 0.88 else ''}")
c0, c1, pt = 0.080, 0.060, 18.0
m_cur = masses["whole-ball on the mockup now on disk"]
# blade: 6 segments.  5 x (20 + 16) g, tip segment 16 + 53 g
segs_c = [(0.036, r_root + Lseg / 1e3 * (i + 0.5)) for i in range(5)] + [(0.069, r_root + Lseg / 1e3 * 5.5)]
print(f"  blade mass {sum(s[0] for s in segs_c)*1e3:.0f} g, sum m r {sum(m*r for m,r in segs_c):.4f} kg m")
FM_PLAN = 0.45
rows = {}
for m in (1.5, 2.5, 4.0, m_cur):
    T = m * G * 1.03
    om, Q, st = hover(T, N=4, chord=ch_cur(c0, c1), pitch=lambda r: pt, r0=max(r_root, RS), R=R_tip, **POL)
    d = line("current mockup, 80->60 mm, 18 deg", m, T, R_tip, om, Q, c0)
    Pid = d["Pid"]; Psh = Pid / FM_PLAN; Qd = Psh / om; r_thr = R_tip - Lseg / 2e3
    cf = cf_chain(om, segs_c); F_thr = Qd / (4 * r_thr)
    Sb = sum(mm * (r - r_root) for mm, r in segs_c); Ib = sum(mm * (r - r_root) ** 2 for mm, r in segs_c)
    # coning: lift moment about the exit joint from the BEMT distribution
    ML = sum(s[4] / 4 * (s[0] - r_root) for s in st); MW = G * Sb; MC = om * om * sum(mm * r * (r - r_root) for mm, r in segs_c)
    el_lo = Psh / (0.54 * 0.80 * 0.95) + 10; el_hi = Psh / (0.50 * 0.72 * 0.95) + 10
    Ibody = 0.012 + 4 * sum(mm * r * r for mm, r in segs_c)
    rows[m] = dict(om=om, Psh=Psh, Qd=Qd, cf=cf, F=F_thr, el=(el_lo, el_hi), cone=math.degrees((ML - MW) / MC), H=Ibody * om)
    print(f"      planning: shaft {Psh:4.0f} W at FM {FM_PLAN} (assumed) -> drive torque {Qd:4.2f} N m = 4 thrusters x {F_thr:4.2f} N at r {r_thr*1e3:.0f} mm moving at {om*r_thr:4.1f} m/s; electrical {el_lo:4.0f} to {el_hi:4.0f} W; hover on 48 Wh x 0.8: {48*0.8/el_lo*60:.1f} to {48*0.8/el_hi*60:.1f} min")
    print(f"      hinge loads root to tip {[round(x) for x in cf]} N; coning {rows[m]['cone']:.2f} deg; flap freq {math.sqrt(1+r_root*Sb/Ib):.2f}/rev; accel at tip servo {om*om*(R_tip-Lseg/1e3)/G:4.0f} g; spin {math.degrees(om):5.0f} deg/s; Izz about {Ibody:.4f} kg m2, H {Ibody*om:.2f} N m s; torque on a non-spinning part 0 (nothing is despun)")
# hub moment for the current-mockup blade at its own mass
r_ = rows[m_cur]; T = m_cur * G * 1.03; _, vi_c, _ = momentum(T, R_tip)
o = report(f"current mockup {m_cur:.2f} kg", 0.75, N=4, e=r_root, segs=segs_c, chord=ch_cur(c0, c1), pitch_eff_deg=lambda r: pt, r0=max(r_root, RS), R=R_tip, om=r_["om"], vi=vi_c)
for lab, (Mx, My) in o.items():
    M = math.hypot(Mx, My); print(f"      -> |M| {M:.3f} N m per m/s, precession {math.degrees(M/r_['H']):.1f} deg/s per m/s of airspeed")
# what a larger ball or longer free blade buys (mass held at own estimate)
print("  sensitivity at the own-estimate mass, FM 0.45, mass held:")
for lab, Rt_, r0_ in (("as drawn (6 blade segments)", R_tip, RS), ("8 blade segments free (exit at phi 54)", 0.150 * math.sin(math.radians(54)) + 8 * Lseg / 1e3, RS), ("ball radius 200 mm, same proportions", R_tip * 200 / 150, 0.200)):
    A = math.pi * (Rt_ ** 2 - r0_ ** 2); vi = math.sqrt(T / (2 * RHO * A)); print(f"    {lab:40s} tip radius {Rt_*1e3:4.0f} mm, annulus {A:.3f} m2, ideal {T*vi:4.0f} W, shaft {T*vi/FM_PLAN:4.0f} W")

# ---------------------------------------------------------------- equal-basis comparison at each skeptic-corrected mass
print("=" * 30, "7. EQUAL BASIS: ideal power on the annulus, shaft at FM 0.45, each at its corrected mass", "=" * 30)
for nm, m, Rr, eta, pack in (("pole-caps-coaxial", masses["pole-caps-coaxial (B)"], Rp, 0.72, 111), ("equator-rings", masses["equator-rings (3+3)"], Re_, 0.72, 60),
                             ("whole-ball-spins (designer geom)", masses["whole-ball-spins (designer geometry)"], Rw, 0.39, 48), ("whole-ball, current mockup", m_cur, R_tip, 0.39, 48)):
    T = m * G * 1.03; A, vi, Pid = momentum(T, Rr); k = 0.906 if nm.startswith("pole") else 1.0
    Psh = k * Pid / FM_PLAN; Pel = Psh / eta + 12
    print(f"  {nm:34s} m {m:4.2f} kg  annulus {A:.3f} m2  vi {vi:4.2f} m/s  ideal {k*Pid:4.0f} W  shaft {Psh:4.0f} W  drive chain {eta:.2f} -> electrical {Pel:5.0f} W ({Pel/m:3.0f} W/kg)  {pack} Wh pack: {pack*0.8/Pel*60:.1f} min")
print("  download on the sphere, fraction of thrust = Cd k^2 pi Rs^2 / (4 A): ", [f"A {A:.3f}: {0.4*1*math.pi*RS**2/(4*A)*100:.1f} to {0.5*4*math.pi*RS**2/(4*A)*100:.1f} %" for A in (0.288, 0.446)])
