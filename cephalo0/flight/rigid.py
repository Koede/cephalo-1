"""Rigid-body model of Cephalo-0 in propeller mode: fixed body on the mast, rotor A and rotor B on bearings, aerodynamics from aero.py.

State (world frame for position and attitude, body frame for velocity and rates):
  p (3), euler (psi, theta, phi) ZYX, vb (3), wb (3), OmA, OmB (rotor speeds relative to the body about the mast, rad/s, each positive in its own direction).
Frames: body origin at the centre of gravity, z along the mast (up).  Rotor A turns +z, rotor B turns -z (relative to the body).
Equations (body frame):
  m (dvb/dt + wb x vb) = F_aero + m R^T g + F_steer
  Is dwb/dt + wb x (Is wb + h z) + dh/dt z = M_aero + M_steer,        h = I_A OmA - I_B OmB (relative spin momentum)
  I_i (dOm_i/dt + s_i dwz/dt) = tau_i s... see rotor_acc():  motor torque against the aerodynamic torque and bearing friction.
Is = diag(I_t, I_t, I_z): the whole vehicle, rotors counted as locked to the body, rotors treated as axisymmetric (azimuth average).
Aerodynamics are azimuth-averaged: each rotor is evaluated at NPS azimuths of its blades and the loads are averaged (quasi-steady disc
model with blade-element strips; no dynamic inflow lag, no flapping).  Download of the slipstream on the ball: 3 % of thrust [repo, 3 % margin].
Ground effect from aero.ground_factor, applied to both rotors by their plane height above the floor.
Left out: elastic blades, blade flapping, thrust lag from inflow dynamics (about 0.05 s), body-slipstream interaction, wall effects.
"""
import math, sys, os
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import aero, params as PR
G = 9.81
S_A, S_B = 1.0, -1.0

def rot_zyx(psi, th, ph):
    cz, sz, cy, sy, cx, sx = math.cos(psi), math.sin(psi), math.cos(th), math.sin(th), math.cos(ph), math.sin(ph)
    return np.array([[cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
                     [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
                     [-sy, cy * sx, cy * cx]])

def euler_rates(th, ph, w):
    p, q, r = w
    return np.array([(q * math.sin(ph) + r * math.cos(ph)) / math.cos(th), q * math.cos(ph) - r * math.sin(ph),
                     p + math.tan(th) * (q * math.sin(ph) + r * math.cos(ph))])   # psi_dot, theta_dot, phi_dot

class Vehicle:
    def __init__(self, polar=None, tip_scale=aero.HINGE_SCALE, kappa=0.7, nps=3, n_sub=2, mass_case=None, ballast_h0=True,
                 z_cg=None, steer_g=0.0, I_scale=1.0, kmin=0.55, download=0.03 / 1.03):
        from mass_loop import calibrate_plan
        if polar is None:
            import json
            mj = os.path.join(HERE, "mass_loop.json")
            polar = json.load(open(mj))["plan_polar"] if os.path.exists(mj) else calibrate_plan()[0]
        self.polar = polar
        self._frames = {}
        self.P = aero.Pair(n_sub=n_sub, polar=polar, tip_scale=tip_scale, kappa=kappa)
        self.nps, self.kappa, self.kmin, self.download = nps, kappa, kmin, download
        # masses: closed-loop design (motors sized for planning torque)
        import json
        ml = json.load(open(os.path.join(HERE, "mass_loop.json")))
        Q = ml["cases"]["design"]["Q"]
        L = PR.build(Q_each=Q, steer_g=150.0, extra=[("ballast on rotor B (h = 0)", 25, 0.0, 0.32 ** 2, "B")])
        t = PR.totals(L)
        self.t = t; self.L = L
        self.m = t["m"]; self.z_cg = t["z_cg"] if z_cg is None else z_cg
        self.I_t = t["I_t"] * I_scale; self.I_z = t["I_z"]; self.I_A = t["I_A"]; self.I_B = t["I_B"]
        self.ballast_g = 0.0
        self.hubA = np.array([0, 0, PR.Z_A - self.z_cg]); self.hubB = np.array([0, 0, PR.Z_B - self.z_cg])
        self.rhoA = np.array([0, 0, 0.0])
        self.bearing_b = 0.0008          # N m s/rad viscous bearing friction per rotor [assumed]
        self.Cd_body_A = 0.5 * 0.0707    # sphere drag area (Cd 0.5 x frontal area) [assumed]
        self.wake_k = 0.7
        self.trim()
        if ballast_h0:
            self.balance_h()

    # ---- aero in the body frame
    def aero(self, vb, wb, wind_b, OmA, OmB, z_world=None):
        """Return F (3), M (3, about the CG), MzA, MzB (aerodynamic z moments on the rotors), TA, TB, diagnostics.  Body frame."""
        P = self.P
        out = {}
        def loads(rot, Om, hub, w_ring, zg):
            Ft = np.zeros(3); Mt = np.zeros(3); vr = None
            vh = vb + np.cross(wb, hub)
            for k in range(self.nps):
                key = (rot.name, k)
                if key not in self._frames:
                    psi = (2 * math.pi / rot.n_blades) * k / self.nps
                    self._frames[key] = rot.blade_frames(psi, hub=hub)
                pos, Rm = self._frames[key]
                vel, om = rot.rigid_velocity(pos, hub, Om, hub_vel=vh, omega_hub=wb)
                o = aero.segment_forces(rot, pos, Rm, vel, om, hub, (0, 0, 1.0), vh, wind_b, w_ring, z_ground=zg, kmin=self.kmin)
                F, M = o["F"], o["M"]
                Ft += F.sum(0) / self.nps
                Mt += (M.sum(0) + np.cross(pos, F).sum(0)) / self.nps        # about the CG (body origin)
                vr = o["v_ring"] if vr is None else vr + o["v_ring"]
            return Ft, Mt, vr / self.nps
        zA = None if z_world is None else z_world + self.hubA[2] * 1.0
        zB = None if z_world is None else z_world + self.hubB[2] * 1.0
        FB, MB, vB = loads(P.B, OmB, self.hubB, None, zB)
        w = aero.coax_wake(P.B, vB, P.A, self.kappa)
        FA, MA, vA = loads(P.A, OmA, self.hubA, w, zA)
        # moment about the mast axis on each rotor: z component of the moment about the hub (hub on the axis, so same as about the CG axis)
        Mz = lambda M_, F_, hub: M_[2] - (np.cross(hub, F_))[2]
        MzA, MzB = Mz(MA, FA, self.hubA), Mz(MB, FB, self.hubB)
        F = FA + FB
        F = F + np.array([0, 0, -self.download * (FA[2] + FB[2])])
        M = MA + MB
        vrel = vb - wind_b
        F = F - 0.5 * aero.RHO * self.Cd_body_A * np.linalg.norm(vrel) * vrel
        return dict(F=F, M=M, MzA=MzA, MzB=MzB, TA=FA[2], TB=FB[2], vA=vA, vB=vB, FA=FA, FB=FB, MA=MA, MB=MB)

    def trim(self):
        from scipy.optimize import fsolve
        zero = np.zeros(3)
        def res(x):
            o = self.aero(zero, zero, zero, x[0] * 100, x[1] * 100)
            return [o["F"][2] - self.m * G, o["MzA"] * 1.0 + o["MzB"] * 1.0]
        x0 = [15.0, 17.0]
        x = fsolve(res, x0, xtol=1e-10)
        self.OmA0, self.OmB0 = x[0] * 100, x[1] * 100
        o = self.aero(zero, zero, zero, self.OmA0, self.OmB0)
        self.Q0 = (-o["MzA"] * S_A)                 # torque the air puts against rotor A
        self.QA0, self.QB0 = -o["MzA"] * S_A, -o["MzB"] * S_B
        return self.OmA0, self.OmB0

    def balance_h(self):
        """Add ballast to rotor B (at 0.32 m) so that the net relative spin momentum is zero in hover."""
        hA = self.I_A * self.OmA0; hB = self.I_B * self.OmB0
        dI = (hA / self.OmB0) - self.I_B
        if dI > 0:
            self.ballast_g = dI / 0.32 ** 2 * 1e3
            self.I_B += dI
            self.I_z += dI; self.t["m"] += self.ballast_g * 1e-3 * PR.MARGIN
            self.t["I_t"] += dI / 2
            self.I_t += dI / 2; self.m += self.ballast_g * 1e-3 * PR.MARGIN
            self.trim()
            # mass changed: re-balance once more
            hA = self.I_A * self.OmA0; dI2 = hA / self.OmB0 - self.I_B
            if abs(dI2) > 1e-5: self.I_B += dI2; self.I_z += dI2
        return self.ballast_g

    @property
    def h0(self):
        return self.I_A * self.OmA0 - self.I_B * self.OmB0

    # ---- dynamics
    def accel(self, x, tauA, tauB, wind_w=(0, 0, 0), steer=None):
        """x = [p(3), psi, th, ph, vb(3), wb(3), OmA, OmB].  Returns xdot and a dict of aero values."""
        p = x[0:3]; psi, th, ph = x[3:6]; vb = x[6:9]; wb = x[9:12]; OmA, OmB = x[12], x[13]
        R = rot_zyx(psi, th, ph)
        wind_b = R.T @ np.asarray(wind_w, float)
        zc = p[2]
        o = self.aero(vb, wb, wind_b, OmA, OmB, z_world=zc)
        F = o["F"].copy(); M = o["M"].copy()
        if steer is not None:
            Fs, Ms = steer(self, x, o)
            F += Fs; M += Ms
        gb = R.T @ np.array([0, 0, -G])
        vdot = F / self.m + gb - np.cross(wb, vb)
        h = self.I_A * OmA - self.I_B * OmB
        # rotor accelerations: I_i (s_i dOm_i/dt + dwz/dt) = s_i tau_i + Mz_i - s_i b Om_i (aero Mz on rotor i)
        # Euler: Is dw/dt + w x (Is w + h z) + dh/dt z = M
        # unknowns dwz/dt, dOmA/dt, dOmB/dt in z: solve the 3x3 coupled z system, x and y directly
        Is = np.diag([self.I_t, self.I_t, self.I_z])
        rhs_z = M[2] - (np.cross(wb, Is @ wb + np.array([0, 0, h])))[2]
        # dh/dt = I_A dOmA - I_B dOmB ; rotor eq: dOmA = (tauA + MzA*S_A... ) handled below
        # rotor A (s=+1): I_A (dOmA + dwz) = tauA + MzA - b OmA ;  rotor B (s=-1): I_B (-dOmB + dwz) = -tauB + MzB + b OmB
        # => I_A dOmA = tauA + MzA - b OmA - I_A dwz ;  I_B dOmB = tauB - MzB - b OmB + I_B dwz
        b = self.bearing_b
        cA = tauA + o["MzA"] - b * OmA; cB = tauB - o["MzB"] - b * OmB
        # dh/dt = (cA - I_A dwz) - (cB + I_B dwz)
        # Is_zz dwz + dh/dt = rhs_z with Is_zz = I_z (rotors counted locked, includes I_A and I_B)  ->  (I_z - I_A - I_B) dwz = rhs_z - cA + cB
        Ib = self.I_z - self.I_A - self.I_B
        dwz = (rhs_z - cA + cB) / Ib
        dOmA = (cA - self.I_A * dwz) / self.I_A
        dOmB = (cB + self.I_B * dwz) / self.I_B
        dh = self.I_A * dOmA - self.I_B * dOmB
        wdot = np.zeros(3)
        rhs = M - np.cross(wb, Is @ wb + np.array([0, 0, h]))
        wdot[0] = rhs[0] / self.I_t; wdot[1] = rhs[1] / self.I_t; wdot[2] = dwz
        e = euler_rates(th, ph, wb)
        xdot = np.concatenate([R @ vb, e, vdot, wdot, [dOmA, dOmB]])
        return xdot, o

    def hover_state(self, z=1.0):
        x = np.zeros(14); x[2] = z; x[12] = self.OmA0; x[13] = self.OmB0
        return x

    def hover_torques(self):
        return self.QA0 + self.bearing_b * self.OmA0, self.QB0 + self.bearing_b * self.OmB0

    def jacobian(self, z=5.0, steer=None, eps=None, with_inputs=False):
        """A (14x14) around hover (central differences), B for [tauA, tauB]."""
        x0 = self.hover_state(z); tA, tB = self.hover_torques()
        f0, _ = self.accel(x0, tA, tB, steer=steer)
        eps = eps or np.array([1e-3] * 3 + [1e-3] * 3 + [1e-2] * 3 + [1e-2] * 3 + [0.2, 0.2])
        A = np.zeros((14, 14))
        for i in range(14):
            xp = x0.copy(); xm = x0.copy(); xp[i] += eps[i]; xm[i] -= eps[i]
            A[:, i] = (self.accel(xp, tA, tB, steer=steer)[0] - self.accel(xm, tA, tB, steer=steer)[0]) / (2 * eps[i])
        B = np.zeros((14, 2))
        for j, (da, db) in enumerate(((1e-3, 0), (0, 1e-3))):
            B[:, j] = (self.accel(x0, tA + da, tB + db, steer=steer)[0] - self.accel(x0, tA - da, tB - db, steer=steer)[0]) / 2e-3
        return A, B, f0

NAMES = ["x", "y", "z", "psi", "theta", "phi", "u", "v", "w", "p", "q", "r", "OmA", "OmB"]

if __name__ == "__main__":
    V = Vehicle()
    print(f"mass {V.m:.3f} kg, z_cg {V.z_cg*1e3:.1f} mm, trim rpm A {V.OmA0*30/math.pi:.0f} B {V.OmB0*30/math.pi:.0f}, Q each {V.QA0:.3f} {V.QB0:.3f}, ballast {V.ballast_g:.0f} g, h0 {V.h0:.3f} N m s")
    A, B, f0 = V.jacobian()
    print("residual accel at trim (should be ~0):", np.round(f0, 4))
