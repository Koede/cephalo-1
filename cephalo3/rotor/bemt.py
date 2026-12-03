"""Blade element + annular momentum, copied from rotor_study.py (section polar and constants as there)."""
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

