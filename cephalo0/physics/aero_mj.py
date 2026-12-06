"""Aerodynamic loads on the real MuJoCo blade segments (flight/aero.py blade-element model, one force and moment per arm segment body).

The flight study put the aero on a rigid single body.  Here every blade segment is a MuJoCo body (arm segments a{k}_seg{i} on their hinges), so
flapping, hinge loads and the rotor reaction on the fixed body come from the physics, not from a rigid-body assumption.

Segment frames.  aero.py wants for every blade segment the centre, the frame (span, chord, normal) and the velocity in the world frame.
  * centre / velocity / angular velocity come from the MuJoCo body of the segment at run time.
  * frame = body rotation @ Rfix.  Rfix is a constant of the CAD: the rotation that turns the segment body frame into the (span, chord, normal) frame at the nominal deployed
    pose (every blade joint at its stop).  It is found by forward kinematics at build time (mj_kinematics on a scratch MjData, nothing in the running sim is posed).
  * incidence: the aero model rotates the frame by `incidence_deg` about the span.  The rev 5 CAD has ZERO incidence at the deployed pose (measured, see note).  The flight study
    used 18 deg (cant of the exit hinge in the old mock-up).  The default here is the study value so that the flight comparison is like for like, and S4 also runs 0 deg to show the loss.
Rotor B's wake reaches rotor A through aero.coax_wake (kappa 0.7), ground effect through aero.ground_factor, dynamic inflow lag tau = 0.8 R / v_i (as in flight/rigid.py).
Not in: body download on the ball and arms, blade-vortex interaction, Reynolds effects, stall hysteresis (see flight/aero.py docstring).
"""
import os, sys, math
import numpy as np
import mujoco
PHYS = os.path.dirname(os.path.abspath(__file__))
FLIGHT = os.path.abspath(os.path.join(PHYS, "..", "flight"))
REV6DIR = os.path.abspath(os.path.join(PHYS, "..", "rev6"))
if FLIGHT not in sys.path: sys.path.insert(0, FLIGHT)
import aero
_SOLVE_ORIG = aero._solve_rings          # kept so that inflow="none" can be switched on and off in one process

# nominal deployed joint angles (deg, relative to stowed): the stops of the CAD.  rev 6: the exit hinge swing is the swing about its canted axis (rev6_joints.deltas)
sys.path.insert(0, REV6DIR)
import rev6_joints as _J6, rev6_features as _F6
_C6 = _J6.C
NOMINAL = {"A": {2: float(_J6.deltas("propeller", _C6.arm_p(_C6.P, 0))[2]), **{j: -12.0 for j in range(3, 10)}},
           "B": {0: 0.0, 1: float(_J6.deltas("propeller", _C6.arm_p(_C6.P, 1))[1]), **{j: -12.0 for j in range(2, 7)}}}
BLADE = {"A": list(range(2, 10)), "B": list(range(1, 7))}              # segment indices that form the blade
ARMS = {"A": (0, 2), "B": (1, 3)}
# CAD blade radii and rotor planes [repo rev5/changes_for_others.md F1]
def _radii():
    """blade inner / outer radius from the mast axis and mean z of the blade [CAD rev 6, posed solids, hypot(x, y) so that the sweep of the canted blade counts]"""
    import numpy as _np
    out = {}
    for gi, g in enumerate("AB"):
        Pa = _C6.arm_p(_C6.P, gi); segs = _J6.build_group(Pa)[0]; Ms = _J6.poses("propeller", Pa); npf = _J6.EXIT_J[g]
        V = _np.concatenate([_C6.verts(segs[i].transform(Ms[i][:3])) for i in range(npf, Pa["n_seg"])])
        rr = _np.hypot(V[:, 0], V[:, 1]); out[g] = (float(rr.min()) / 1e3, float(rr.max()) / 1e3, 0.5 * float(V[:, 2].min() + V[:, 2].max()) / 1e3)
    return out
RADII = _radii()      # r0, R, mean z of the blade (m)


def plan_polar():
    """the design polar of the flight study and of body2 (flight/mass_loop.json): POLAR_STUDY with cd0 raised to 0.114 so that the hover figure of merit is 0.45 [repo flight/mass_loop.py calibrate_plan]"""
    import json
    return json.load(open(os.path.join(FLIGHT, "mass_loop.json")))["plan_polar"]


class AeroMJ:
    def __init__(self, m, incidence_deg=-1.0, kappa=0.7, n_sub=2, polar=None, kmin=0.55, enable_ground=True, true_frames=None, inc_offset_deg=0.0, inflow="dynamic", inc_offset_rotor=None):
        # stage 6 (physics campaign on rev 6): incidence_deg < 0 (the default now) = CAD frames of rev 6 (16.0 deg from the canted exit hinges); 0..30 = flight-study fixed pitch on a horizontal chord.
        # inc_offset_deg: extra incidence about the span on top of either (aero sensitivity runs).  inflow: "dynamic" (annular momentum with first-order lag, default), "static" (no lag), "none" (no induced velocity at all: an upper bound on thrust, not a physical model).
        self.true_frames = (incidence_deg is None or incidence_deg < 0) if true_frames is None else true_frames      # rev 6: incidence_deg < 0 (or None) = use the CAD frames
        if incidence_deg is None or incidence_deg < 0: incidence_deg = 0.0
        incidence_deg = incidence_deg + inc_offset_deg
        self.inflow = inflow
        self.inc_rot = {g: math.radians((inc_offset_rotor or {}).get(g, 0.0)) for g in "AB"}      # extra incidence per rotor (design study: balance the spin momentum of the two rotors)
        def _zero(*a): a[-1][:] = 0.0                                     # aero._solve_rings(..., v_out): v_out[:] = 0.  The module function is replaced in this process only.
        aero._solve_rings = _zero if inflow == "none" else _SOLVE_ORIG
        self.m = m; self.kappa = kappa; self.kmin = kmin; self.incidence = math.radians(incidence_deg); self.ground = enable_ground
        polar = polar or plan_polar()
        self.rot = {}
        for g in "AB":
            r = aero.Rotor(g, tip_scale=1.0, pitch_deg=0.0, n_sub=n_sub, polar=polar)
            r0, R, zp = RADII[g]; n = len(BLADE[g])
            r.r0 = r0; r.R = R; r.n_seg = n; r.Lseg = (R - r0) / n; r.dr1 = r.Lseg / n_sub
            k = np.arange(n * n_sub); r.r_strip = r0 + (k + 0.5) * r.dr1
            r.chord_strip = np.array([r.chord(x) for x in r.r_strip]); r.nring = len(k); r.z_plane = zp
            r.area = math.pi * (R ** 2 - r0 ** 2)
            self.rot[g] = r
        bid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
        self.bid = {g: [[bid(f"a{k}_seg{i}") for i in BLADE[g]] for k in ARMS[g]] for g in "AB"}
        self.bF = bid("F")
        self.bodies = {g: [b for arm in self.bid[g] for b in arm] for g in "AB"}
        self.v_state = {g: None for g in "AB"}
        self.Rfix = None; self.out = {}
        self.calibrate()

    def calibrate(self):
        """Rfix per blade segment at the nominal deployed pose (scratch MjData, forward kinematics only)."""
        m = self.m; d = mujoco.MjData(m)
        for g in "AB":
            for k in ARMS[g]:
                for j, deg in NOMINAL[g].items():
                    jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"a{k}_j{j}")
                    if jid >= 0: d.qpos[m.jnt_qposadr[jid]] = math.radians(deg)
        mujoco.mj_kinematics(m, d)
        self.Rfix = {}
        self.half = {}
        for g in "AB":
            for ai, k in enumerate(ARMS[g]):
                bodies = self.bid[g][ai]
                for si, b in enumerate(bodies):
                    p = d.xpos[b]
                    nxt = d.xpos[bodies[si + 1]] if si + 1 < len(bodies) else None
                    prv = d.xpos[bodies[si - 1]] if si > 0 else None
                    span = (nxt - p) if nxt is not None else (p - prv)
                    span = span / np.linalg.norm(span)
                    Rb0 = d.xmat[b].reshape(3, 3)
                    if self.true_frames:        # rev 6: the chord is the segment's own lateral axis (it carries the canted-hinge incidence); no incidence is added
                        chord = Rb0[:, 1] - (Rb0[:, 1] @ span) * span; chord /= np.linalg.norm(chord)
                    else:
                        chord = np.cross([0, 0, 1.0], span); chord /= np.linalg.norm(chord)
                    nrm = np.cross(span, chord)
                    Rw = np.stack([span, chord, nrm], axis=1)
                    Rb = d.xmat[b].reshape(3, 3)
                    self.Rfix[b] = Rb.T @ Rw
                    # centre of the blade element = midpoint of the pins of this segment and the next (last segment: half a segment past its pin)
                    L = np.linalg.norm(nxt - p) if nxt is not None else self.rot[g].Lseg
                    self.half[b] = 0.5 * L * (Rb.T @ span)          # body-frame offset from the body origin (pin) to the element centre

    def frames(self, d, g):
        pos = []; Rm = []; vel = []; om = []
        inc = self.incidence + self.inc_rot[g]; le = self.rot[g].le_sign
        c, s = math.cos(inc * le), math.sin(inc * le)
        Rx = np.array([[1.0, 0, 0], [0, c, -s], [0, s, c]])
        v6 = np.zeros(6)
        for b in self.bodies[g]:
            Rb = d.xmat[b].reshape(3, 3)
            p = d.xpos[b] + Rb @ self.half[b]
            pos.append(p); Rm.append(Rb @ self.Rfix[b] @ Rx)
            mujoco.mj_objectVelocity(self.m, d, mujoco.mjtObj.mjOBJ_BODY, b, v6, 0)       # world-frame axes, about the body centre
            # mj_objectVelocity gives (angular, linear) of the body at its centre of mass xipos, in world axes
            vel.append(v6[3:] + np.cross(v6[:3], p - d.xipos[b])); om.append(v6[:3].copy())
        return np.array(pos), np.array(Rm), np.array(vel), np.array(om)

    def apply(self, d, om_A, om_B, wind=(0.0, 0.0, 0.0), dt=1e-3, z_floor=0.0):
        """compute and apply the loads (xfrc_applied) on every blade segment.  om_A, om_B: rotor speeds relative to the fixed body (rad/s, signed about +z).
        Returns a dict of rotor totals for logging."""
        m = self.m
        RF = d.xmat[self.bF].reshape(3, 3); a_hat = RF[:, 2]
        hub0 = d.xpos[self.bF]
        v6 = np.zeros(6); mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, self.bF, v6, 0)
        out = {}
        w_ring = None
        for g in ("B", "A"):                                # B is above A: its wake falls through A
            rot = self.rot[g]
            hub = hub0 + RF @ np.array([0, 0, rot.z_plane])
            hub_vel = v6[3:] + np.cross(v6[:3], hub - d.xipos[self.bF])
            pos, Rm, vel, om = self.frames(d, g)
            zg = (hub[2] - z_floor) if self.ground else None
            o = aero.segment_forces(rot, pos, Rm, vel, om, hub, a_hat, hub_vel, wind, w_ring if g == "A" else None, v_state=self.v_state[g], dt=(dt if self.inflow == "dynamic" else None),
                                    z_ground=zg, kmin=self.kmin)
            self.v_state[g] = o["v_ring"]
            if g == "B": w_ring = aero.coax_wake(self.rot["B"], o["v_ring"], self.rot["A"], self.kappa)
            F, M = o["F"].copy(), o["M"].copy()
            # exposure: a segment that is still folded on the sphere or inside a slot sees no air.  Factor 1 when its span is within 0.15 of horizontal, 0 beyond 0.5 [assumed, only matters in transit]
            sz = np.abs(Rm[:, :, 0] @ a_hat); f = np.clip(1.0 - (sz - 0.15) / 0.35, 0.0, 1.0)      # span component along the mast axis (not along the world z: a tilted vehicle keeps its blades)
            F *= f[:, None]; M *= f[:, None]
            for i, b in enumerate(self.bodies[g]):
                com = d.xipos[b]
                d.xfrc_applied[b, :3] = F[i]
                d.xfrc_applied[b, 3:] = M[i] + np.cross(pos[i] - com, F[i])
            L = aero.hub_loads(F, M, pos, hub, a_hat)
            out[g] = dict(T=L["T"], Mz=L["Mz"], k_ground=o["k_ground"], v_mean=float(np.mean(o["v_ring"])))
        self.out = out
        return out

    def clear(self, d):
        for g in "AB":
            for b in self.bodies[g]: d.xfrc_applied[b, :] = 0.0
