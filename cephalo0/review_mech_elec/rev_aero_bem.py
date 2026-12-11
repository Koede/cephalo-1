"""Independent blade-element check of the Cephalo-0 hover trim (reviewer, not the aero engineer).

Own code: classic BEM (momentum + blade element, Prandtl tip loss), written here from the textbook equations, not
taken from flight/aero.py.  Geometry from cephalo3_mockup.json [repo] (blade root and tip radii, chord 0.080 m,
two blades per rotor), real-hinge tip scale 0.972 [repo flight/aero.py HINGE_SCALE].  Fixed pitch 16 deg to the rotor
plane at every station (rev 6 CAD).  Question: at what rpm and torque does 51.6 N come out, for several polars,
and how sensitive is the answer to the bore play (+-2 deg of incidence)?
Run:  python3 rev_aero_bem.py
"""
import numpy as np, json, math, sys
from scipy.optimize import brentq

RHO, NU = 1.225, 1.46e-5
M = json.load(open("/home/user/cephalo-1/cephalo3/cephalo3_mockup.json"))
GEO = {}
for r in M["rotors"]:
    r0 = r["blade_root_radius_mm"] / 1e3
    R = r0 + (r["blade_tip_radius_mm"] / 1e3 - r0) * (726.7 / 747.6)
    GEO[r["group"]] = (r0, R)
CHORD = 0.080
NB = 2


def polar_plan(al, cd0=0.114, a=5.0, clmax=0.9, k=0.03):
    cl = np.clip(a * al, -clmax, clmax)
    cd = cd0 + k * cl ** 2
    # beyond stall: flat plate, as the engineer's 'full' mode (cd90 1.3)
    st = clmax / a
    if abs(al) > st:
        s = min(1.0, (abs(al) - st) / 0.15)
        s = s * s * (3 - 2 * s)
        clp = 1.3 * math.sin(al) * math.cos(al)
        cdp = cd0 + 1.3 * math.sin(al) ** 2
        cl = (1 - s) * cl + s * clp
        cd = (1 - s) * cd + s * cdp
    return cl, cd


def polar_thick(al, cd0=0.040, a=5.0, clmax=0.75, k=0.05):
    """reviewer polar for a 16..31 percent thick biconvex lens plate at Re 1e5 to 4e5: lift slope 5 per rad,
    clmax 0.75 near 11 deg [recall / NACA 00xx low-Re data trend, see review note], Cd0 0.04, quadratic polar, then flat plate."""
    return polar_plan(al, cd0, a, clmax, k)


def bem_rotor(Om, theta, r0, R, polar, extra_w=0.0, n=60):
    r = np.linspace(r0, R, n + 1)
    rm = 0.5 * (r[1:] + r[:-1]); dr = np.diff(r)
    T = 0.0; Q = 0.0; out = []
    for ri, dri in zip(rm, dr):
        ut = Om * ri

        def f(vi):
            up = vi + extra_w
            phi = math.atan2(up, ut)
            W2 = ut ** 2 + up ** 2
            al = theta - phi
            cl, cd = polar(al)
            dT_be = NB * 0.5 * RHO * W2 * CHORD * (cl * math.cos(phi) - cd * math.sin(phi)) * dri
            # Prandtl tip loss
            fl = NB / 2 * (R - ri) / (ri * max(math.sin(phi), 1e-3))
            F = 2 / math.pi * math.acos(min(1.0, math.exp(-fl)))
            F = max(F, 0.05)
            dT_m = 4 * math.pi * RHO * ri * F * vi * (vi + 0.0) * dri if extra_w == 0 else \
                4 * math.pi * RHO * ri * F * vi * (vi + extra_w) * dri
            return dT_be - dT_m
        try:
            vi = brentq(f, 1e-4, 40.0)
        except ValueError:
            vi = 1e-4
        up = vi + extra_w
        phi = math.atan2(up, ut); W2 = ut ** 2 + up ** 2; al = theta - phi
        cl, cd = polar(al)
        dT = NB * 0.5 * RHO * W2 * CHORD * (cl * math.cos(phi) - cd * math.sin(phi)) * dri
        dQ = NB * 0.5 * RHO * W2 * CHORD * (cl * math.sin(phi) + cd * math.cos(phi)) * ri * dri
        T += dT; Q += dQ
        out.append((ri, vi, math.degrees(al), cl, cd))
    return T, Q, np.array(out)


def hover(theta_deg, polar, wake_gain=0.0, Ttot=51.6, verbose=False):
    th = math.radians(theta_deg)
    r0A, RA = GEO["A"]; r0B, RB = GEO["B"]
    # find (OmA, OmB) with equal torque and total thrust Ttot
    def solve(OmB):
        TB, QB, ob = bem_rotor(OmB, th, r0B, RB, polar)
        # B (upper) wake adds inflow to A over the overlap radius range: mean induced of B times gain
        vbar = float(np.mean(ob[:, 1]))
        def fa(OmA):
            TA, QA, oa = bem_rotor(OmA, th, r0A, RA, polar, extra_w=wake_gain * vbar)
            return QA - QB
        OmA = brentq(fa, 60, 500)
        TA, QA, oa = bem_rotor(OmA, th, r0A, RA, polar, extra_w=wake_gain * vbar)
        return OmA, TA, QA, TB, QB, oa, ob
    def g(OmB):
        OmA, TA, QA, TB, QB, oa, ob = solve(OmB)
        return TA + TB - Ttot
    OmB = brentq(g, 80, 450)
    OmA, TA, QA, TB, QB, oa, ob = solve(OmB)
    Pshaft = QA * OmA + QB * OmB
    return dict(theta=theta_deg, rpmA=OmA * 60 / 2 / math.pi, rpmB=OmB * 60 / 2 / math.pi, TA=TA, TB=TB, QA=QA, QB=QB,
                P=Pshaft, tipA=OmA * RA, tipB=OmB * RB, aoa_tipA=oa[-3, 2], aoa_tipB=ob[-3, 2], aoa_midA=oa[len(oa) // 2, 2],
                cl_tipA=oa[-3, 3], cl_tipB=ob[-3, 3], oa=oa, ob=ob)


if __name__ == "__main__":
    print("geometry r0,R (m):", GEO)
    r0A, RA = GEO["A"]; r0B, RB = GEO["B"]
    Aunion = math.pi * (max(RA, RB) ** 2 - min(r0A, r0B) ** 2)
    Ttot = 51.6
    Pid = Ttot ** 1.5 / math.sqrt(2 * RHO * Aunion)
    print(f"annulus area (union) {Aunion:.4f} m2; disc loading {Ttot/Aunion:.0f} N/m2; ideal induced power {Pid:.0f} W")
    rows = []
    cases = [("plan polar (cd0 0.114, as flight/mass_loop.json)", polar_plan),
             ("study polar (cd0 0.045)", lambda al: polar_plan(al, cd0=0.045)),
             ("reviewer thick-plate polar (cd0 0.040 clmax 0.75 k 0.05)", polar_thick),
             ("reviewer thick, cd0 0.06 clmax 0.70 k 0.08", lambda al: polar_plan(al, 0.06, 5.0, 0.70, 0.08))]
    for name, pol in cases:
        for wg in (0.0, 1.0):
            for th in (14.0, 16.0, 18.0):
                try:
                    h = hover(th, pol, wake_gain=wg)
                except Exception as e:
                    print(name, wg, th, "no solution", e); continue
                fm = Pid / h["P"]
                rows.append(dict(polar=name, wake_gain=wg, **{k: (float(v) if not isinstance(v, np.ndarray) else None) for k, v in h.items() if k not in ("oa", "ob")}, FM=fm))
                print(f"{name[:48]:48s} wake {wg:.0f} th {th:4.1f}: rpm A {h['rpmA']:5.0f} B {h['rpmB']:5.0f}  Q {h['QA']:.2f}/{h['QB']:.2f} N m  P {h['P']:5.0f} W  FM(union) {fm:.2f}  "
                      f"tip {h['tipA']:.0f}/{h['tipB']:.0f} m/s  alpha tip A/B {h['aoa_tipA']:.1f}/{h['aoa_tipB']:.1f} deg  Cl tip {h['cl_tipA']:.2f}/{h['cl_tipB']:.2f}")
    json.dump(rows, open("/home/user/cephalo-1/cephalo0/review_mech_elec/rev_aero_bem.json", "w"), indent=1)
