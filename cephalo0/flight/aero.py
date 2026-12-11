"""Cephalo-0 propeller-mode aerodynamic model (blade element + annular momentum), for a physics engine.

One call per physics step.  Input: the pose and velocity of every blade segment in the world frame, the air state, and
the other rotor's wake.  Output: the force and moment on every segment (about the segment centre, world frame).

What is in it (fidelity statement, repeated in cephalo0-flight.md):
  * Blade element on the segment, cut into n_sub strips along the span.  Each strip sees its own velocity
    (segment velocity + angular velocity x offset), the wind, the induced inflow of its annulus, and the wake of the other rotor.
  * Section polar, assumed (no wind-tunnel data exists for the 80 mm faired lens): 'study' = the rotor study's polar
    (linear lift slope 5.0 /rad, clipped at Cl 0.9, Cd = 0.045 + 0.03 Cl^2, no pitching moment) so the test against
    rotor/coax_bands_out.txt is like for like; 'full' = the same up to stall, then a smooth blend to a flat plate
    (Cd90 1.3) so that spool-up, stall and reverse flow give finite numbers.  No Reynolds-number dependence (Re 1.8e5 to
    2.4e5 at 75 % radius in hover, 5e4 to 1e5 at 30 % speed).  No dynamic stall, no unsteady lift, no spanwise flow.
  * Induced inflow: annular momentum theory with Prandtl tip loss, Glauert correction for edgewise and climb flow
    (dT = 4 pi rho r dr F v sqrt(Vh^2 + (Vc + w + v)^2)), one value per annulus, azimuth-averaged.  Optional first-order
    lag (dynamic inflow, tau = 0.8 R / v_i, assumed from the usual Pitt-Peters magnitude).  No wake skew, no tip vortices,
    no vortex-ring state: do not use in descent faster than about 0.5 v_i.
  * Coaxial wake: rotor B's inflow profile reaches rotor A contracted to the area ratio kappa (0.5 to 1.0, default 0.7),
    added to A's axial inflow w, exactly as rotor/coax_bands.py does.  A's effect on B is left out (as there).
  * Ground effect: v_i multiplied by k = max(1 - (R/4z)^2, k_min) (Cheeseman-Bennett form, floored at k_min = 0.55).
    The form is for a full disc over a plane; here the disc is an annulus with a ball under its middle.  Unverified.
  * Left out: blade flapping dynamics (the engine's joints do that when the engine models them), elastic bending,
    blade-vortex interaction, body download on the ball and arms (the study's 3 % thrust margin stands for it),
    propeller-moment (tennis-racket) torque on the blade, compressibility (tip Mach 0.17).
Frames: segment frame x = span (outward), y = chord direction, z = suction-side normal, a proper rotation matrix.
The leading edge is +y for rotor A (le_sign +1) and -y for rotor B (le_sign -1), so that the two rotors turn the other way
with the same section.  Rotor A turns +z (counter-clockwise from above), rotor B turns -z.
"""
import os, json, math
import numpy as np
from numba import njit

HERE = os.path.dirname(os.path.abspath(__file__))
RHO, G, NU = 1.225, 9.81, 1.46e-5
_M = json.load(open(os.path.join(HERE, "..", "..", "cephalo3", "cephalo3_mockup.json")))
LSEG = _M["segment_chord_mm"] / 1e3
HINGE_SCALE = 726.7 / 747.6      # real-hinge propeller diameter over the mockup's [repo cephalo0-joints.md]


# ----------------------------------------------------------------------------------------------- polar
POLAR_STUDY = dict(a=5.0, a0=0.0, clmax=0.9, cd0=0.045, k=0.03, cm0=0.0, cd90=1.3, mode=0)
POLAR_FULL = dict(POLAR_STUDY, cm0=-0.03, mode=1)


def polar_array(p):
    return np.array([p["a"], p["a0"], p["clmax"], p["cd0"], p["k"], p["cm0"], p["cd90"], p["mode"]], float)


@njit(cache=True, fastmath=False)
def _polar(al, P):
    a, a0, clmax, cd0, k, cm0, cd90, mode = P[0], P[1], P[2], P[3], P[4], P[5], P[6], P[7]
    cl = a * (al - a0)
    if cl > clmax: cl = clmax
    if cl < -clmax: cl = -clmax
    cd = cd0 + k * cl * cl
    cm = 0.0
    if mode > 0.5:
        ast = clmax / a
        x = (abs(al - a0) - ast) / 0.15
        s = 0.0 if x < 0 else (1.0 if x > 1 else x * x * (3 - 2 * x))
        # fold the angle into -pi..pi already; plate model valid for all angles
        clp = cd90 * math.sin(al) * math.cos(al)
        cdp = cd0 + cd90 * math.sin(al) ** 2
        cl = (1 - s) * cl + s * clp
        cd = (1 - s) * cd + s * cdp
        cm = cm0 * (1 - s)
    return cl, cd, cm


@njit(cache=True)
def _strip(u0x, u0y, u0z, v, w, ax, ay, az, cx, cy, cz, nx, ny, nz, chord, dr, P, rho):
    """Force on one strip.  u0 = air velocity minus strip velocity (world); induced (v+w) down the -a axis.
    Returns dFx, dFy, dFz, dMp (pitching moment, about c x n), phi (angle of the flow to the disc plane)."""
    ux = u0x - (v + w) * ax; uy = u0y - (v + w) * ay; uz = u0z - (v + w) * az
    uc = ux * cx + uy * cy + uz * cz
    un = ux * nx + uy * ny + uz * nz
    V2 = uc * uc + un * un
    ua = ux * ax + uy * ay + uz * az
    upx = ux - ua * ax; upy = uy - ua * ay; upz = uz - ua * az
    phi = math.atan2(abs(ua), math.sqrt(upx * upx + upy * upy + upz * upz))
    if V2 < 1e-12:
        return 0.0, 0.0, 0.0, 0.0, phi
    V = math.sqrt(V2)
    al = math.atan2(un, -uc)
    cl, cd, cm = _polar(al, P)
    fc = uc / V; fn = un / V
    q = 0.5 * rho * V2 * chord * dr
    # lift direction  L = fn*c - fc*n ;  drag direction f = fc*c + fn*n
    lx = fn * cx - fc * nx; ly = fn * cy - fc * ny; lz = fn * cz - fc * nz
    fx = fc * cx + fn * nx; fy = fc * cy + fn * ny; fz = fc * cz + fn * nz
    return q * (cl * lx + cd * fx), q * (cl * ly + cd * fy), q * (cl * lz + cd * fz), cm * q * chord, phi


@njit(cache=True)
def _prandtl(Nb, R, r, phi):
    f = Nb / 2.0 * (R - r) / (r * max(math.sin(phi), 1e-4))
    F = 2.0 / math.pi * math.acos(min(1.0, math.exp(-f)))
    return max(F, 1e-3)


@njit(cache=True)
def _solve_rings(u0, chat, nrm, chord, dr, ring, nring, rnom, drring, a, w_ring, Vh, Vax, Nb, Rtip, P, rho, tip, v_out):
    ns = u0.shape[0]
    for ir in range(nring):
        # bisection on v for ring ir; strips with ring[s] == ir.  g(v) = blade-element thrust - momentum thrust
        lo = 0.0; hi = 60.0
        g = 0.0
        for s in range(ns):
            if ring[s] != ir: continue
            dFx, dFy, dFz, dMp, phi = _strip(u0[s, 0], u0[s, 1], u0[s, 2], 0.0, w_ring[ir], a[0], a[1], a[2],
                                             chat[s, 0], chat[s, 1], chat[s, 2], nrm[s, 0], nrm[s, 1], nrm[s, 2],
                                             chord[s], dr[s], P, rho)
            g += dFx * a[0] + dFy * a[1] + dFz * a[2]
        if g <= 0.0:
            v_out[ir] = 0.0
            continue
        for it in range(50):
            mid = 0.5 * (lo + hi)
            g = 0.0; Fm = 0.0; cnt = 0
            for s in range(ns):
                if ring[s] != ir: continue
                dFx, dFy, dFz, dMp, phi = _strip(u0[s, 0], u0[s, 1], u0[s, 2], mid, w_ring[ir], a[0], a[1], a[2],
                                                 chat[s, 0], chat[s, 1], chat[s, 2], nrm[s, 0], nrm[s, 1], nrm[s, 2],
                                                 chord[s], dr[s], P, rho)
                g += dFx * a[0] + dFy * a[1] + dFz * a[2]
                Fm += _prandtl(Nb, Rtip, rnom[ir], phi) if tip else 1.0
                cnt += 1
            Fm = Fm / max(cnt, 1)
            Vt = math.sqrt(Vh * Vh + (Vax + w_ring[ir] + mid) ** 2)
            dTm = 4 * math.pi * rho * rnom[ir] * drring[ir] * Fm * mid * Vt
            if g - dTm > 0: lo = mid
            else: hi = mid
        v_out[ir] = 0.5 * (lo + hi)


@njit(cache=True)
def _final(u0, chat, nrm, chord, dr, ring, a, w_ring, v_ring, P, rho, dF, dMp):
    for s in range(u0.shape[0]):
        ir = ring[s]
        dFx, dFy, dFz, mp, phi = _strip(u0[s, 0], u0[s, 1], u0[s, 2], v_ring[ir], w_ring[ir], a[0], a[1], a[2],
                                        chat[s, 0], chat[s, 1], chat[s, 2], nrm[s, 0], nrm[s, 1], nrm[s, 2],
                                        chord[s], dr[s], P, rho)
        dF[s, 0] = dFx; dF[s, 1] = dFy; dF[s, 2] = dFz; dMp[s] = mp


# ----------------------------------------------------------------------------------------------- rotor geometry
class Rotor:
    """One rotor: n_blades identical blades; blade = n_seg segments of length LSEG.  Geometry from cephalo3_mockup.json
    (as rotor/coax_bands.py).  tip_scale shortens the blade to the real-hinge diameter (0.972)."""

    def __init__(self, name, tip_scale=1.0, pitch_deg=18.0, n_sub=4, polar=POLAR_STUDY, z_plane=None):
        i = {"A": 0, "B": 1}[name]
        r = _M["rotors"][i]
        self.name = name
        self.n_blades = len(r["arms"])
        self.le_sign = 1.0 if name == "A" else -1.0
        self.spin_sign = 1.0 if name == "A" else -1.0     # direction of rotation about +z
        self.r0 = r["blade_root_radius_mm"] / 1e3
        self.R = self.r0 + (r["blade_tip_radius_mm"] / 1e3 - self.r0) * tip_scale
        self.n_seg = int(round((r["blade_tip_radius_mm"] - r["blade_root_radius_mm"]) / _M["segment_chord_mm"]))
        self.Lseg = (self.R - self.r0) / self.n_seg
        self.pitch = math.radians(pitch_deg)
        self.n_sub = n_sub
        self.polar = polar_array(polar)
        self.z_plane = (np.mean(r["blade_z_range_mm"]) / 1e3) if z_plane is None else z_plane
        # strip layout along one blade
        k = np.arange(self.n_seg * n_sub)
        self.dr1 = self.Lseg / n_sub
        self.r_strip = self.r0 + (k + 0.5) * self.dr1                       # nominal radius of each strip
        self.chord_strip = np.array([self.chord(x) for x in self.r_strip])
        self.nring = len(k)
        self.r_seg = self.r0 + self.Lseg * (np.arange(self.n_seg) + 0.5)
        self.area = math.pi * (self.R ** 2 - self.r0 ** 2)

    def chord(self, x):
        L = LSEG
        return 0.080 if x < self.R - L else 0.080 + (0.060 - 0.080) * (x - (self.R - L)) / L

    def blade_frames(self, psi, beta=0.0, hub=(0.0, 0.0, 0.0), pitch=None):
        """Nominal poses of all segments in the hub frame (z up).  psi: azimuth of blade 0 (rad).
        beta: rigid flap angle about the root, up positive.  pitch: None (fixed pitch), a scalar, an array (n_blades,) of per-blade
        pitch, or (n_blades, n_seg) of per-segment pitch (rad), for cyclic or flap studies.  Returns pos (N,3), R (N,3,3)."""
        nb, ns = self.n_blades, self.n_seg
        th_all = np.full((nb, ns), self.pitch) if pitch is None else np.broadcast_to(
            np.asarray(pitch, float).reshape((-1, 1)) if np.ndim(pitch) == 1 else np.asarray(pitch, float), (nb, ns))
        pos = np.zeros((nb * ns, 3)); Rm = np.zeros((nb * ns, 3, 3))
        for b in range(nb):
            ps = psi + b * 2 * math.pi / nb
            Rz = _rz(ps); Ry = _ry(-beta)
            e_span = Rz @ Ry @ np.array([1.0, 0, 0])
            for j in range(ns):
                Rb = Rz @ Ry @ _rx(th_all[b, j] * self.le_sign)
                pos[b * ns + j] = np.array(hub) + Rz @ np.array([self.r0 * 1.0, 0, 0]) + e_span * (self.Lseg * (j + 0.5))
                Rm[b * ns + j] = Rb
        return pos, Rm

    def rigid_velocity(self, pos, hub, Om, hub_vel=(0, 0, 0), omega_hub=(0, 0, 0)):
        """Segment velocity and angular velocity for a rotor turning at Om rad/s (positive = its own direction) on a hub
        that itself moves.  omega_hub: angular velocity of the hub (body)."""
        w = np.array(omega_hub, float) + np.array([0, 0, self.spin_sign * Om])
        rel = pos - np.array(hub)
        vel = np.array(hub_vel, float) + np.cross(w, rel)
        return vel, np.tile(w, (len(pos), 1))


def _rz(a):
    c, s = math.cos(a), math.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
def _ry(a):
    c, s = math.cos(a), math.sin(a); return np.array([[c, 0, s], [0, 1.0, 0], [-s, 0, c]])
def _rx(a):
    c, s = math.cos(a), math.sin(a); return np.array([[1.0, 0, 0], [0, c, -s], [0, s, c]])


# ----------------------------------------------------------------------------------------------- the call
def ground_factor(z, Reff, kmin=0.55):
    """Multiplier on the induced velocity of a rotor at height z above the floor (Cheeseman-Bennett form, floored)."""
    if z is None or z <= 0: return kmin
    return max(1.0 - (Reff / (4.0 * z)) ** 2, kmin)


def segment_forces(rot, pos, Rm, vel, omega, hub, a_hat=(0, 0, 1.0), hub_vel=(0, 0, 0), wind=(0, 0, 0),
                   w_ring=None, v_state=None, dt=None, z_ground=None, rho=RHO, tip=True, kmin=0.55, tau_scale=0.8):
    """Force and moment on every segment of one rotor.
    pos (N,3) segment centres, Rm (N,3,3) segment->world, vel (N,3), omega (N,3), all world frame, N = n_blades * n_seg,
    blade-major (blade b, segment j at b*n_seg + j).  hub (3,) a point on the rotor axis, a_hat the thrust axis (unit, world),
    hub_vel the hub velocity, wind the air velocity, w_ring (nring,) extra axial inflow from the other rotor's wake [m/s],
    v_state (nring,) previous induced velocities if dt is given (dynamic inflow), z_ground height of the rotor plane above the floor.
    Returns dict: F (N,3), M (N,3) about the segment centres, v_ring (nring,) induced velocity actually used, v_target."""
    nb, ns, nsub = rot.n_blades, rot.n_seg, rot.n_sub
    N = nb * ns
    a = np.asarray(a_hat, float); a = a / np.linalg.norm(a)
    spans = Rm[:, :, 0]; chats = rot.le_sign * Rm[:, :, 1]; nrms = Rm[:, :, 2]
    t = ((np.arange(nsub) + 0.5) / nsub - 0.5) * rot.Lseg                       # offsets along the span
    # strip arrays, segment-major then strip
    off = spans[:, None, :] * t[None, :, None]                                    # (N,nsub,3)
    spos = pos[:, None, :] + off
    svel = vel[:, None, :] + np.cross(omega[:, None, :], off)
    u0 = (np.asarray(wind, float)[None, None, :] - svel).reshape(-1, 3)
    chat = np.repeat(chats, nsub, axis=0); nrm = np.repeat(nrms, nsub, axis=0)
    jseg = np.tile(np.arange(ns), nb)                                             # segment index along the blade
    ring = (np.repeat(jseg, nsub) * nsub + np.tile(np.arange(nsub), N)).astype(np.int64)
    chord = rot.chord_strip[ring]; dr = np.full(len(ring), rot.dr1)
    wr = np.zeros(rot.nring) if w_ring is None else np.asarray(w_ring, float)
    hv = np.asarray(hub_vel, float) - np.asarray(wind, float)
    Vax = float(hv @ a); Vh = float(np.linalg.norm(hv - Vax * a))
    v_t = np.zeros(rot.nring)
    _solve_rings(u0, chat, nrm, chord, dr, ring, rot.nring, rot.r_strip, np.full(rot.nring, rot.dr1), a, wr, Vh, Vax,
                 float(nb), rot.R, rot.polar, rho, tip, v_t)
    k = ground_factor(z_ground, 0.5 * (rot.R + rot.r0), kmin) if z_ground is not None else 1.0
    v_t = v_t * k
    if dt is None or v_state is None:
        v = v_t
    else:
        vi = max(float(np.mean(v_t)), 1.0)
        tau = tau_scale * rot.R / vi
        v = v_state + (v_t - v_state) * (1 - math.exp(-dt / tau))
    dF = np.zeros((len(ring), 3)); dMp = np.zeros(len(ring))
    _final(u0, chat, nrm, chord, dr, ring, a, wr, v, rot.polar, rho, dF, dMp)
    F = dF.reshape(N, nsub, 3).sum(1)
    # moments about the segment centre: lever from centre to the quarter-chord point of each strip
    lever = off + 0.25 * chord.reshape(N, nsub)[:, :, None] * chats[:, None, :]
    M = np.cross(lever, dF.reshape(N, nsub, 3)).sum(1)
    cxn = np.cross(chats, nrms)
    M += (dMp.reshape(N, nsub).sum(1))[:, None] * cxn * 1.0
    return dict(F=F, M=M, v_ring=v, v_target=v_t, k_ground=k)


def hub_loads(F, M, pos, hub, a_hat=(0, 0, 1.0)):
    """Rotor totals about the hub point: thrust along a_hat, torque about a_hat (force of the air on the rotor, so a
    positive value for the turning direction means the air resists), in-plane force H (3-vector), moment about the hub (3-vector)."""
    a = np.asarray(a_hat, float); a = a / np.linalg.norm(a)
    Ft = F.sum(0); Mt = M.sum(0) + np.cross(pos - np.asarray(hub), F).sum(0)
    return dict(T=float(Ft @ a), H=Ft - (Ft @ a) * a, F=Ft, Mhub=Mt, Mz=float(Mt @ a))


def coax_wake(rotB, v_ringB, rotA, kappa=0.7):
    """Axial inflow added to rotor A's rings by rotor B's contracted wake (as coax_bands.pair)."""
    ru = rotB.r_strip; vu = np.asarray(v_ringB)
    rl = np.sqrt(rotB.r0 ** 2 + kappa * (ru ** 2 - rotB.r0 ** 2)); wl = vu / kappa
    x = rotA.r_strip
    w = np.interp(x, rl, wl)
    w[(x < rl[0]) | (x > rl[-1])] = 0.0
    return w


# ----------------------------------------------------------------------------------------------- hover helpers (test and design)
class Pair:
    """The two-rotor assembly in hover on a still hub: thrust, torque and inflow for given speeds."""

    def __init__(self, tip_scale=1.0, polar=POLAR_STUDY, n_sub=4, kappa=0.7, pitch_deg=18.0):
        self.A = Rotor("A", tip_scale, pitch_deg, n_sub, polar)
        self.B = Rotor("B", tip_scale, pitch_deg, n_sub, polar)
        self.kappa = kappa
        self.cache = {}

    def one(self, rot, Om, w_ring=None, wind=(0, 0, 0), hub_vel=(0, 0, 0), z_ground=None, psi=0.0, beta=0.0, pitch=None,
            a_hat=(0, 0, 1.0), full=False):
        hub = np.array([0, 0, rot.z_plane])
        pos, Rm = rot.blade_frames(psi, beta=beta, hub=hub, pitch=pitch)
        vel, om = rot.rigid_velocity(pos, hub, Om, hub_vel)
        out = segment_forces(rot, pos, Rm, vel, om, hub, a_hat, hub_vel, wind, w_ring, z_ground=z_ground)
        L = hub_loads(out["F"], out["M"], pos, hub, a_hat)
        out.update(L); out["pos"] = pos
        out["Q"] = rot.spin_sign * (-L["Mz"])        # torque the air puts against the rotation (positive in hover)
        return out

    def hover(self, OmA, OmB, kappa=None, z_ground=None, **kw):
        kappa = self.kappa if kappa is None else kappa
        zg = None if z_ground is None else z_ground
        oB = self.one(self.B, OmB, z_ground=(None if zg is None else zg + (self.B.z_plane - self.A.z_plane)), **kw)
        w = coax_wake(self.B, oB["v_ring"], self.A, kappa)
        oA = self.one(self.A, OmA, w_ring=w, z_ground=zg, **kw)
        return oA, oB

    def trim(self, T, kappa=None, equal_torque=True, z_ground=None):
        """Speeds with TA + TB = T and QA = QB (the coax_bands.trim logic)."""
        kappa = self.kappa if kappa is None else kappa

        def omA_for(omB):
            oB = self.one(self.B, omB)
            w = coax_wake(self.B, oB["v_ring"], self.A, kappa)
            QB = oB["Q"]
            lo, hi = 10.0, 800.0
            for _ in range(24):
                mid = 0.5 * (lo + hi)
                if self.one(self.A, mid, w_ring=w)["Q"] < QB: lo = mid
                else: hi = mid
            return 0.5 * (lo + hi)
        lo, hi = 20.0, 800.0
        for _ in range(22):
            mid = 0.5 * (lo + hi); oA = omA_for(mid)
            a, b = self.hover(oA, mid, kappa)
            if a["T"] + b["T"] < T: lo = mid
            else: hi = mid
        omB = 0.5 * (lo + hi); omA = omA_for(omB)
        a, b = self.hover(omA, omB, kappa)
        return omA, omB, a, b


if __name__ == "__main__":
    P = Pair()
    T = 3.82 * G * 1.03
    omA, omB, a, b = P.trim(T)
    print(f"3.82 kg kappa 0.7: rpm A {omA*30/math.pi:.0f} B {omB*30/math.pi:.0f}  TA {a['T']:.2f} TB {b['T']:.2f}  QA {a['Q']:.3f} QB {b['Q']:.3f}")
