"""Shared set-up for the Cephalo-0 arm drive work: the CAD segments (re-cut with a hard flexion stop), mass properties from the
solids, material densities, servo constants and the pocket geometry.  Everything is in mm in the stowed arm frame (arm in the
x-z plane, +x outward, +z up, y across the arm; polar angle phi from the bottom pole) unless a name ends in _m.

Provenance tags: [CAD] measured on the solids, [calc], [repo] <file>, [assumed], [recall].
"""
import os, sys, math, json
HERE = os.path.dirname(os.path.abspath(__file__))
CEPH0 = os.path.dirname(HERE)
REPO = os.path.dirname(CEPH0)
for p in (CEPH0, os.path.join(REPO, "cephalo3")):
    if p not in sys.path: sys.path.insert(0, p)
import numpy as np
import manifold3d as mf
import trimesh
import cephalo0_joints as J0

C = J0.C
J = J0.J
P = C.P
R = P["R"]

# ---------------------------------------------------------------- design choices of this work (all flagged in the note)
RELIEF_DEG = 0.0        # Stage 0 had 18 deg of palm relief each side (closes at +36 deg).  Here the palm relief is removed so the
                        # stowed end faces are a hard FLEXION stop: the ground reaction pushes every leg knuckle into more curl.
LEG_CURL_DEG = 12.0     # leg curl per knuckle = stowed curl, so the flexion stop is the leg posture (Stage 0: 6 deg).
LEG_FIRST_DEG = {"A": 85.0, "B": 84.8}   # heading of the first free leg segment below the horizontal (swing 157.0 / 156.8 deg)
PROP_KINK = False        # arm A: joint 2 swings 72 deg (not 60) and the leg-exit hinge (joint 3) stays at 0 in propeller mode.
                        # The first blade segment then droops 12 deg (a 6.5 mm step); the leg-exit hinge is never at a free position.

# ---------------------------------------------------------------- materials, g/cm3
RHO = dict(petg=1.27, nylon_cf=1.15, pa12=1.01, brass=8.5, steel=7.85, alu=2.7, cfrp=1.5, dyneema=0.97)   # [assumed] typical, not measured
FILL = 0.40             # printed segment: 1.2 mm shell + ribs, mass = FILL x solid volume x density [assumed; the Stage-1 flight study used 20 g per segment]
G = 9.81

# ---------------------------------------------------------------- servos.  stall N m, stall A, no-load A, no-load speed rad/s (output), mass g, dims mm (shaft axis along the 3rd)
SERVO = {
    "STS3250": dict(stall=4.90, I_stall=4.2, I_nl=0.30, w_nl=5.24, mass=74.5, dims=(45.2, 24.7, 35.0), V=12.0, backlash_deg=0.5, ratio=345.0),
    "STS3215": dict(stall=2.94, I_stall=2.7, I_nl=0.24, w_nl=4.72, mass=55.0, dims=(45.2, 24.7, 35.0), V=12.0, backlash_deg=0.5, ratio=345.0),
    "STS3032": dict(stall=0.44, I_stall=1.0, I_nl=0.15, w_nl=8.7, mass=20.0, dims=(23.2, 12.1, 28.5), V=12.0, backlash_deg=0.8, ratio=345.0),
}   # [repo] joint-study/sim/servos.py, cephalo0/flight/steering.py, octopus-drone/code/stress4.py, cephalo2/monitor4.py (maker pages read there, not here).  ratio 1:345 [recall]
RING_COUNTS = 4096      # position counts per turn of the STS family [recall]
J_ROTOR = 1.0e-7        # kg m2 motor rotor inertia, reflected x ratio^2 -> 0.012 kg m2 at the output [assumed; repo joint-study/sim uses 0.012 to 0.02]

# ---------------------------------------------------------------- pocket (zone contract)
POCKET = dict(depth_mm=45.0, half_width_mm=45.0, phi_lo=25.0, phi_hi=100.0,
              r_floor=R - max(P["arm_t_root"], P["arm_t_tip"]) - P["slot_gap"],      # slot floor radius 123.5
              wall=P["wall"])

GROUPS = {"A": 0, "B": 1}
ARM_NAME = {"A": "A", "B": "B"}


STOP_DEG = 0.5          # back stop this far past straight (Stage 0: 2.0).  With the pins 3 to 6 mm below the blade CG the hover pull rolls every
                        # knuckle onto its back stop, so 2 deg per knuckle would cone the blade 14 deg down at the tip.


def setup(relief=RELIEF_DEG, stop=STOP_DEG):
    """Re-cut the segments with the palm relief and back stop set (module J0 is not edited, only its parameters in this process)."""
    J["relief_deg"] = relief
    J["stop_deg"] = stop
    J0._CACHE.clear()
    J0.install()


setup()


def arm_params(g):
    return C.arm_p(P, GROUPS[g])


def group(g):
    """(segs, hw, info, H) for 'A' or 'B'."""
    return J0.build_group(arm_params(g))


def pins(g):
    """Pin axis points (x, z) of every joint of the arm, stowed frame."""
    return [np.array(p) for p in J0.pin_points(arm_params(g))]


def seg_thickness(g, phi):
    return C.thickness(arm_params(g), phi)


def mesh_of(m):
    me = m.to_mesh()
    return trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3], np.asarray(me.tri_verts), process=False)


def mass_props(m, rho_gcm3, fill=1.0):
    """Mass (g), centre of mass (mm) and inertia tensor about the CM (g mm2) of a Manifold at density rho x fill."""
    tm = mesh_of(m)
    dens = rho_gcm3 * fill * 1e-3                       # g/mm3
    tm.density = dens
    mp = tm.mass_properties
    return dict(mass_g=float(mp.mass), com=np.array(mp.center_mass), inertia=np.array(mp.inertia), volume_mm3=float(tm.volume))


def seg_hw(g):
    """hardware (pins steel, bushes brass) of every joint, summed per owner segment: {owner: (mass_g, com mm, [(manifold, rho)...])}."""
    segs, hw, info, H = group(g)
    out = {}
    for h in hw:
        rho = RHO["steel"] if h["name"].startswith("pin") else RHO["brass"]
        mp = mass_props(h["solid"], rho, 1.0)
        o = out.setdefault(h["owner"], [])
        o.append((mp["mass_g"], mp["com"], mp["inertia"], h["name"]))
    return out


def segment_table(g):
    """Per segment: mass and CM (printed shell + steel pins + brass bushes), solid volume, joint index."""
    segs, hw, info, H = group(g)
    hws = seg_hw(g)
    rows = []
    for i, s in enumerate(segs):
        mp = mass_props(s, RHO["petg"], FILL)
        m = mp["mass_g"]; c = mp["com"] * m
        I = mp["inertia"].copy()
        parts = [(m, mp["com"], mp["inertia"])]
        for (mh, ch, Ih, nm) in hws.get(i, []):
            m += mh; c = c + ch * mh
            parts.append((mh, ch, Ih))
        com = c / m
        # parallel-axis sum of all parts about the combined CM
        It = np.zeros((3, 3))
        for (mi, ci, Ii) in parts:
            d = ci - com
            It += Ii + mi * ((d @ d) * np.eye(3) - np.outer(d, d))
        rows.append(dict(i=i, mass_g=m, com=com, inertia=It, solid_cm3=mp["volume_mm3"] / 1000.0, shell_g=mp["mass_g"]))
    return rows


def deltas_mine(g, mode):
    """Joint deltas (deg, from stowed) of this work's modes.  Stage-0 deltas except: leg curl 12 (knuckles 0) and the A propeller kink."""
    Pa = arm_params(g); n = Pa["n_seg"]
    d = list(J0.deltas(mode, Pa))
    if mode == "leg":
        h1 = LEG_FIRST_DEG[g]
        j0 = Pa["leg_n_fixed"]
        stow_h = C.stowed_headings(Pa)[j0]
        d = [0.0] * n
        d[j0] = -(stow_h + h1)
    if mode == "propeller" and g == "A" and PROP_KINK:
        d[2] = -72.0; d[3] = 0.0
    return d


def servo_motor(name, V=None):
    """DC motor constants at the output shaft from the table: tau = kt*V_applied - c*w (N m); I = tau/kt_I ... returns dict."""
    s = SERVO[name]; V = V or s["V"]
    kt = s["stall"] / s["V"]                    # N m per volt at the output (stall torque scales with voltage)
    c = s["stall"] / s["w_nl"]                  # N m s/rad: stall torque over no-load speed (both at the rated voltage)
    R_eq = s["V"] / s["I_stall"]                # ohm, terminal resistance seen at the supply (includes driver)
    ratio = s["ratio"]
    J_out = J_ROTOR * ratio ** 2
    return dict(name=name, V=V, kt_out=kt, c_out=c, R=R_eq, I_stall=s["I_stall"], tau_stall=s["stall"], w_nl=s["w_nl"], J_out=J_out,
                ratio=ratio, mass_g=s["mass"], dims=s["dims"], I_nl=s["I_nl"])


if __name__ == "__main__":
    for g in "AB":
        print(g, [(r["i"], round(r["mass_g"], 1)) for r in segment_table(g)])
