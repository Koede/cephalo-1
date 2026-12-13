"""MuJoCo model generator for one Cephalo-0 arm, built from the CAD: pin points, masses and inertias from the solids (arms_common), cord
channel meshes (arms_cad), crank-rocker from arms_linkage.  python3 mjcf_gen.py writes mjcf/arm_{A,B}_{prop,leg}.xml and mjcf/meshes/.

What is a joint, what is a stop, what is a drive (Forest's rule: no joint is posed by script, joints move only from actuator commands or loads):
  * hinge joints sit on the real pin axes (axis -y, + = CCW from +x toward +z, same sign as cephalo0_joints.mat()), q = delta from stowed.
  * knuckle stops: range [-12.5, 0.0] deg measured on the solids (measure_knuckle_range): back stop = groove end, flexion stop = stowed end faces.
  * the exit-hinge deploy stops are joint ranges at the swing each mode needs (60 deg A / 84 deg B prop-exit; leg-exit at the leg end).
  * cord: ONE spatial tendon per arm: anchor on the winch slide joint -> guide -> (site, wrap cylinder at the lever radius, site) at every cord joint.
    One-sided: tendon range upper limit = cord length.  Winch = slide joint, armature J_out / r_spool^2, DC-motor torque-speed model in the actuator.
  * leg-exit swing: crank-rocker (crank body on a servo hinge, coupler body, connect equality to the lever pin site on the swinging segment).
  * lock bolts: slide joint + capsule on the rotor, jaw boxes on the swinging segment; the contact carries the load.
Everything the model lacks is in the note (cephalo0-arms.md section 'Model fidelity').
"""
import os, sys, math, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import trimesh
import arms_common as AC
import arms_linkage as LK
import arms_cad as CD

C = AC.C; J0 = AC.J0
M = 1e-3
MESH_DIR = os.path.join(HERE, "mjcf", "meshes")

# ---------------------------------------------------------------- design constants of the drive
SPOOL_R = 10.0          # mm, winch spool radius [assumed]
TAIL_K = 0.5            # N m/rad torsion spring on the undriven tail knuckles toward the flexion stop [assumed]
JOINT_DAMP = 0.002      # N m s/rad viscous part of the bush [assumed]
MU_BUSH = 0.15          # brass bush on hardened steel pin, dry [assumed]
PIN_R = 1.5             # mm, Ø3 pin
JAW_RHO = 14.0          # mm, lock jaw radius from the hinge pin
JAW_Y = 28.0            # mm, lock jaw y position (outer lug)
JAW_HALF = (3.0, 4.0, 2.0)   # mm half sizes (radial, y, tangential)
BOLT_R = 1.5            # mm Ø3 steel bolt
BOLT_GAP = 0.3          # mm clearance between bolt and jaw face at the lock angle
BOLT_STROKE = 12.0      # mm
BOLT_TIP_Y = 25.0       # mm, bolt tip y when extended (jaw spans y 24 to 32)
CRANK_OVER_DEG = 3.0
CORD_EA = 2.5e4         # N, UHMWPE braid axial stiffness EA [assumed]
CORD_K = 6.0e4          # N/m = EA / L for about 0.4 m of loaded cord path incl. the run to the spool [assumed]
SITE_OFF = 0.5          # mm, cord sites sit this far along the tangent from the contact point of the wrap cylinder
DRUM_FAC = 0.998

DESIGN = {
    "A": dict(fm=2, jp=2, jl=3, O=(89.6, -49.7), c=10.0, zeta=0.0, prop_swing=-60.0, prop_j3=-12.0),
    "B": dict(fm=0, jp=1, jl=0, O=(99.1, -25.8), c=10.0, zeta=-30.0, prop_swing=-84.0, prop_j3=0.0),
}


def leg_swing(g):
    return AC.deltas_mine(g, "leg")[DESIGN[g]["jl"]]


def p3(x, z, y=0.0): return f"{x * M:.7g} {y * M:.7g} {z * M:.7g}"
def g6(I):
    I = np.asarray(I) * 1e-9
    return f"{I[0, 0]:.6e} {I[1, 1]:.6e} {I[2, 2]:.6e} {I[0, 1]:.6e} {I[0, 2]:.6e} {I[1, 2]:.6e}"


def quat_y(th_deg):
    """quaternion (w x y z) of a rotation by th about +y"""
    h = math.radians(th_deg) / 2
    return f"{math.cos(h):.7g} 0 {math.sin(h):.7g} 0"


def export_meshes(g):
    os.makedirs(MESH_DIR, exist_ok=True)
    pins = AC.pins(g); names = {}
    n = AC.arm_params(g)["n_seg"]; fm = DESIGN[g]["fm"]
    for i in range(n):
        fp = os.path.join(CD.HERE, "stl", f"arm_{g}_seg{i:02d}_cord.stl")
        if not os.path.exists(fp):
            CD.run(CD.HERE)
        m = trimesh.load(fp)
        if i >= fm:
            m.apply_translation([-pins[i][0], 0.0, -pins[i][1]])
        out = os.path.join(MESH_DIR, f"arm_{g}_seg{i:02d}.stl")
        m.export(out)
        names[i] = f"arm_{g}_seg{i:02d}"
    return names


def measure_knuckle_range(g="A", j=5):
    """Free range of a knuckle on the solids, deg from the stowed pose (cross-check of the joint range used in the model)."""
    Pa = AC.arm_params(g); segs = AC.group(g)[0]
    def over(d):
        dd = [0.0] * Pa["n_seg"]; dd[j] = d
        Mx = J0.poses_from(dd, Pa)
        return (segs[j - 1].transform(Mx[j - 1][:3]) ^ segs[j].transform(Mx[j][:3])).volume()
    angs = np.arange(-14, 2.01, 0.1)
    free = [a for a in angs if over(a) <= 0.01]
    return float(min(free)), float(max(free))


def linkage_for(g):
    """Crank-rocker data for the leg-exit hinge: dict(O, a, b, c, v0, P0, Q0, phi0, phi_end, ths, phis, ...)."""
    d = DESIGN[g]; jl = d["jl"]
    Pa = AC.arm_params(g); ph = C.joint_phis(Pa)[jl]
    H = AC.pins(g)[jl]
    n = np.array([-math.sin(math.radians(ph)), math.cos(math.radians(ph))])
    v0 = d["c"] * LK.rot(n, d["zeta"])
    th_end = leg_swing(g)
    O = np.array(d["O"], float)
    syn = LK.synthesize(H, v0, th_end, O)
    out = None
    for br in (0, 1):
        sw = LK.sweep(H, v0, O, syn["a"], syn["b"], th_end, n=600, start_branch=br)
        if sw is None: continue
        ths, phis, Qs = sw
        dd = np.diff(phis)
        if not (np.all(dd > 0) or np.all(dd < 0)): continue
        adv, tr = LK.advantage_and_transmission(H, v0, O, syn["a"], syn["b"], ths, Qs)
        out = dict(O=O, a=syn["a"], b=syn["b"], c=d["c"], zeta=d["zeta"], H=H, v0=v0, P0=H + v0, Q0=Qs[0], phi0=float(phis[0]),
                   phi_end=float(phis[-1]), ths=ths, phis=phis, Qs=Qs, adv=adv, angle=tr, branch=br, D0=syn["D0"], D1=syn["D1"])
        break
    return out


# ---------------------------------------------------------------- the builder
def build(g, mode, spin=False, stance=False, linkage=None, name=None, j3_stop=True, write=True, rotor_kg=None, tendon_slack_mm=0.0):
    """MJCF text of one arm.  mode 'prop' | 'leg'.
    prop: prop-exit swing free (-60 / -84), leg-exit: A joint 3 limited at -12 (retractable stop, j3_stop=True) / B joint 0 held at 0 by its bolt.
    leg : prop-exit at the stowed pose held by its bolt, leg-exit driven by the crank-rocker (S_L).
    spin: rotor on a vertical hinge (mast).  stance: floor plane + belly sphere + rotor on a vertical slide (stand-up test)."""
    d = DESIGN[g]; Pa = AC.arm_params(g); n = Pa["n_seg"]; fm = d["fm"]; jp = d["jp"]; jl = d["jl"]
    segs, hw, info, H = AC.group(g)
    pins = AC.pins(g); tab = AC.segment_table(g)
    ph = C.joint_phis(Pa)
    swing_l = leg_swing(g)
    cps = CD.cord_points(g); cord_joints = sorted(cps)
    cord_last = CD.CORD_LAST[g]
    kmin = -(Pa["seg_deg"] + AC.J["stop_deg"])
    meshes = export_meshes(g)
    tail = [j for j in range(cord_last + 1, n) if info[j]["kind"] == "knuckle"]
    if linkage is None and mode == "leg":
        linkage = linkage_for(g)
    name = name or f"arm_{g}_{mode}"

    jr = {}
    for j in range(fm, n):
        if info[j]["kind"] == "knuckle":
            jr[j] = (kmin, 0.0)
        elif j == jp:
            jr[j] = (d["prop_swing"] - 0.1, 0.0)
        elif j == jl:
            if mode == "leg":
                jr[j] = (swing_l - 0.1, 0.0)
            elif g == "A":
                jr[j] = (d["prop_j3"] - 0.1, 0.0) if j3_stop else (swing_l - 0.1, 0.0)
            else:
                jr[j] = (swing_l - 0.1, 0.0)          # B body hinge in propeller mode: held at 0 by its bolt (block CW) and the flexion stop (CCW)
        else:
            jr[j] = None

    latches = []
    def mk_latch(j, jaws, nm, rho=JAW_RHO, bolt_r=BOLT_R, along=False, jaw_half=JAW_HALF):
        ph_j = ph[j]
        vec = np.array([math.cos(math.radians(ph_j)), math.sin(math.radians(ph_j))]) if along else np.array([-math.sin(math.radians(ph_j)), math.cos(math.radians(ph_j))])
        th_b = math.degrees(math.atan2(vec[1], vec[0]))
        bolt = pins[j] + rho * np.array([math.cos(math.radians(th_b)), math.sin(math.radians(th_b))])
        return dict(j=j, th_b=th_b, bolt=bolt, jaws=jaws, name=nm, rho=rho, bolt_r=bolt_r, jaw_half=jaw_half)
    if g == "A":
        latches.append(mk_latch(2, [(0.0, "cw"), (d["prop_swing"], "ccw")] if mode == "prop" else [(0.0, "cw")], "L2"))
    else:
        # B body hinge in propeller mode carries the whole centrifugal moment of the blade about the pin (tens of N m): second pin Ø4 at 24 mm along the segment
        latches.append(mk_latch(0, [(0.0, "cw")], "L0", rho=24.0, bolt_r=2.0, along=True, jaw_half=(4.0, 4.0, 3.0)))
        if mode == "prop":
            latches.append(mk_latch(1, [(0.0, "cw"), (d["prop_swing"], "ccw")], "L1"))

    L = []; w = L.append
    w(f'<mujoco model="cephalo0_{name}">')
    w('  <compiler angle="degree" meshdir="meshes" autolimits="true" inertiafromgeom="false"/>')
    w(f'  <option timestep="{0.0002 if mode == "leg" else 0.0005}" integrator="implicitfast" gravity="0 0 -9.81" cone="elliptic" impratio="5"/>')
    w('  <default>')
    w(f'    <joint damping="{JOINT_DAMP}" armature="0"/>')
    w('    <geom contype="0" conaffinity="0" density="0" rgba="0.82 0.78 0.55 1"/>')
    w('  </default>')
    w('  <asset>')
    for i, nm in meshes.items():
        w(f'    <mesh name="{nm}" file="{nm}.stl" scale="0.001 0.001 0.001"/>')
    w('  </asset>')
    w('  <worldbody>')
    if stance:
        w('    <geom name="floor" type="plane" size="1 1 0.01" pos="0 0 -0.150" contype="1" conaffinity="1" friction="0.6 0.005 0.0001" solref="0.002 1" rgba="0.5 0.5 0.5 1"/>')
    w('    <body name="mount" pos="0 0 0">')
    if stance:
        w('      <joint name="lift" type="slide" axis="0 0 1" damping="2"/>')
    if spin:
        w('      <joint name="spin" type="hinge" axis="0 0 1" damping="0" armature="0.03"/>')
    pk = json.load(open(os.path.join(HERE, "loads.json")))["pocket"][g]
    rot_m = 0.5 if rotor_kg is None else rotor_kg
    w(f'      <inertial pos="0 0 0" mass="{rot_m:.5f}" diaginertia="0.004 0.004 0.006"/>')
    for i in range(fm):
        w(f'      <geom type="mesh" mesh="{meshes[i]}"/>')
    if stance:
        w('      <geom name="belly" type="sphere" size="0.150" contype="1" conaffinity="1" friction="0.6 0.005 0.0001" solref="0.002 1" rgba="0.7 0.7 0.9 0.12"/>')
    spec_path = os.path.join(HERE, "parts_spec.json")
    spec_parts = {p["id"]: p for p in json.load(open(spec_path))["arms"][g]["parts"]} if os.path.exists(spec_path) else {}
    for nm, it in pk.items():
        dm = AC.SERVO.get(it["model"], dict(dims=(23.2, 12.1, 28.5)))["dims"]
        sp = spec_parts.get(f"servo_{nm}")
        if sp is not None:
            cx, cy, cz = sp["center_xyz_mm"]; q = quat_y(sp["rotation_about_y_deg"]); sz = sp["size_xyz_mm"]
            w(f'      <body name="servo_{nm}" pos="{p3(cx, cz, cy)}" quat="{q}">')
            w(f'        <inertial pos="0 0 0" mass="{it["mass_g"] / 1000:.5f}" diaginertia="1e-6 1e-6 1e-6"/>')
            w(f'        <geom type="box" size="{sz[0] / 2 * M:.5f} {sz[1] / 2 * M:.5f} {sz[2] / 2 * M:.5f}" rgba="0.2 0.2 0.25 0.5"/>')
        else:
            w(f'      <body name="servo_{nm}" pos="{p3(*it["axis"])}">')
            w(f'        <inertial pos="0 0 0" mass="{it["mass_g"] / 1000:.5f}" diaginertia="1e-6 1e-6 1e-6"/>')
            w(f'        <geom type="box" size="{dm[0] / 2 * M:.5f} {dm[2] / 2 * M:.5f} {dm[1] / 2 * M:.5f}" rgba="0.2 0.2 0.25 0.5"/>')
        w('      </body>')

    first = cord_joints[0]; c0 = cps[first]
    t0, n0 = c0["t"], c0["n"]
    su0 = c0["P"] - SITE_OFF * t0
    guide = su0 - 24.0 * t0
    u = -t0
    D0 = 60.0
    anchor_home = guide + D0 * u
    w(f'      <site name="guide" pos="{p3(*guide)}" size="0.0015" rgba="1 0 0 1"/>')
    jw = AC.J_ROTOR * AC.SERVO["STS3215"]["ratio"] ** 2 / (SPOOL_R * M) ** 2
    w(f'      <body name="winch" pos="{p3(*anchor_home)}">')
    w(f'        <joint name="winch" type="slide" axis="{u[0]:.7g} 0 {u[1]:.7g}" range="{-(D0 - 6) * M:.5f} {0.012:.5f}" limited="true" damping="0" armature="{jw:.4f}" solreflimit="0.002 1"/>')
    w('        <inertial pos="0 0 0" mass="0.01" diaginertia="1e-6 1e-6 1e-6"/>')
    w('        <site name="anchor" pos="0 0 0" size="0.0015" rgba="1 0 0 1"/>')
    w('      </body>')

    for lt in latches:
        bx, bz = lt["bolt"]
        w(f'      <body name="bolt_{lt["name"]}" pos="{p3(bx, bz)}">')
        w(f'        <joint name="bolt_{lt["name"]}" type="slide" axis="0 1 0" range="0 {BOLT_STROKE * M:.5f}" limited="true" damping="2" solreflimit="0.002 1"/>')
        w('        <inertial pos="0 0 0" mass="0.02" diaginertia="1e-7 1e-7 1e-7"/>')
        w(f'        <geom name="boltg_{lt["name"]}" type="capsule" fromto="0 {BOLT_TIP_Y * M:.6f} 0 0 {(BOLT_TIP_Y + 24) * M:.6f} 0" size="{lt["bolt_r"] * M:.6f}" '
          f'contype="2" conaffinity="4" friction="0.15 0.005 0.0001" solref="0.002 1" solimp="0.95 0.99 0.001" rgba="0.8 0.8 0.9 1"/>')
        w('      </body>')

    if mode == "leg":
        lk = linkage
        Ox, Oz = lk["O"]; Q0 = lk["Q0"]; P0 = lk["P0"]
        sgn = np.sign(lk["phi_end"] - lk["phi0"])
        lo_ = min(lk["phi0"] - sgn * CRANK_OVER_DEG, lk["phi_end"] + sgn * CRANK_OVER_DEG)
        hi_ = max(lk["phi0"] - sgn * CRANK_OVER_DEG, lk["phi_end"] + sgn * CRANK_OVER_DEG)
        w(f'      <body name="crank" pos="{p3(Ox, Oz)}">')
        w(f'        <joint name="crank" type="hinge" axis="0 -1 0" ref="{lk["phi0"]:.6f}" range="{lo_:.4f} {hi_:.4f}" limited="true" '
          f'damping="0.0" armature="{AC.J_ROTOR * AC.SERVO["STS3250"]["ratio"] ** 2:.5f}" solreflimit="0.002 1"/>')
        w('        <inertial pos="0 0 0" mass="0.03" diaginertia="1e-6 1e-6 1e-6"/>')
        qx, qz = (Q0 - lk["O"])
        w(f'        <geom type="capsule" fromto="0 0 0 {qx * M:.6f} 0 {qz * M:.6f}" size="0.0025" rgba="0.2 0.5 0.9 1"/>')
        w(f'        <body name="coupler" pos="{p3(qx, qz)}">')
        w('          <joint name="coupler" type="hinge" axis="0 -1 0" damping="0.0005"/>')
        w('          <inertial pos="0 0 0" mass="0.03" diaginertia="1e-6 1e-6 1e-6"/>')
        dx, dz = (P0 - Q0)
        w(f'          <geom type="capsule" fromto="0 0 0 {dx * M:.6f} 0 {dz * M:.6f}" size="0.0025" rgba="0.2 0.7 0.5 1"/>')
        w(f'          <site name="cp" pos="{p3(dx, dz)}" size="0.0015" rgba="0 1 0 1"/>')
        w('        </body>')
        w('      </body>')

    indent = [6]
    opened = []

    def open_body(i, parent_pin):
        pad = " " * indent[0]
        rel = pins[i] - parent_pin
        w(f'{pad}<body name="seg{i}" pos="{p3(*rel)}">')
        r = jr.get(i)
        if r is not None:
            lo, hi = r
            w(f'{pad}  <joint name="j{i}" type="hinge" axis="0 -1 0" range="{lo:.4f} {hi:.4f}" limited="true" solreflimit="0.002 1" solimplimit="0.99 0.995 0.0005" '
              f'damping="{JOINT_DAMP}"' + (f' stiffness="{TAIL_K}" springref="0"' if i in tail else '') + '/>')
        m = tab[i]
        com = m["com"] - np.array([pins[i][0], 0.0, pins[i][1]])
        w(f'{pad}  <inertial pos="{p3(com[0], com[2], com[1])}" mass="{m["mass_g"] / 1000:.6f}" fullinertia="{g6(m["inertia"])}"/>')
        w(f'{pad}  <geom type="mesh" mesh="{meshes[i]}"/>')
        w(f'{pad}  <site name="pin{i}" pos="0 0 0" size="0.0008" rgba="1 1 0 1"/>')
        return pad

    parent_pin = np.array([0.0, 0.0])
    w(f'      <site name="su_{first}" pos="{p3(*(c0["P"] - SITE_OFF * t0))}" size="0.0012" rgba="1 0.4 0 1"/>')
    w(f'      <geom name="drum_{first}" type="cylinder" size="{c0["lever"] * DRUM_FAC * M:.6f} 0.0015" pos="{p3(*pins[first])}" euler="90 0 0" rgba="0.3 0.3 1 0.4"/>')
    for i in range(fm, n):
        pad = open_body(i, parent_pin)
        opened.append(pad); indent[0] += 2
        parent_pin = pins[i]
        if i in cps:
            c = cps[i]
            sd = c["P"] + SITE_OFF * c["t"]
            w(f'{pad}  <site name="sd_{i}" pos="{p3(*(sd - pins[i]))}" size="0.0012" rgba="1 0.4 0 1"/>')
        if (i + 1) in cps:
            c1 = cps[i + 1]
            w(f'{pad}  <site name="su_{i + 1}" pos="{p3(*(c1["P"] - SITE_OFF * c1["t"] - pins[i]))}" size="0.0012" rgba="1 0.4 0 1"/>')
            w(f'{pad}  <geom name="drum_{i + 1}" type="cylinder" size="{c1["lever"] * DRUM_FAC * M:.6f} 0.0015" pos="{p3(*(pins[i + 1] - pins[i]))}" euler="90 0 0" rgba="0.3 0.3 1 0.4"/>')
        if i == cord_last:
            c = cps[i]
            w(f'{pad}  <site name="tip_anchor" pos="{p3(*(c["P"] + 9.0 * c["t"] - pins[i]))}" size="0.0015" rgba="1 0 0 1"/>')
        if mode == "leg" and i == jl:
            P0 = linkage["P0"]
            w(f'{pad}  <site name="lp" pos="{p3(*(P0 - pins[i]))}" size="0.0015" rgba="0 1 0 1"/>')
        for lt in latches:
            if lt["j"] == i:
                rho = lt["rho"]; jh = lt["jaw_half"]; delta = math.degrees((jh[2] + lt["bolt_r"] + BOLT_GAP) / rho)
                for k, (ql, side) in enumerate(lt["jaws"]):
                    th_j0 = lt["th_b"] - (delta if side == "ccw" else -delta) - ql
                    cx, cz = rho * math.cos(math.radians(th_j0)), rho * math.sin(math.radians(th_j0))
                    w(f'{pad}  <geom name="jaw_{lt["name"]}_{k}" type="box" size="{jh[0] * M:.6f} {jh[1] * M:.6f} {jh[2] * M:.6f}" '
                      f'pos="{p3(cx, cz, JAW_Y)}" quat="{quat_y(-th_j0)}" contype="4" conaffinity="2" friction="0.15 0.005 0.0001" '
                      f'solref="0.002 1" solimp="0.95 0.99 0.001" rgba="0.9 0.3 0.3 1"/>')
        if stance and i == n - 1:
            w(f'{pad}  <geom name="foot" type="mesh" mesh="{meshes[i]}" contype="1" conaffinity="1" friction="0.6 0.005 0.0001" solref="0.002 1" rgba="0.9 0.5 0.5 1"/>')
    for pad in reversed(opened):
        w(f'{pad}</body>')
    w('    </body>')
    w('  </worldbody>')

    if mode == "leg":
        w('  <equality>')
        w('    <connect name="coupler_pin" site1="cp" site2="lp" solref="0.0004 1" solimp="0.99 0.999 0.0005"/>')
        w('  </equality>')

    path = [("site", "anchor"), ("site", "guide")]
    for j in cord_joints:
        path += [("site", f"su_{j}"), ("geom", f"drum_{j}"), ("site", f"sd_{j}")]
    path.append(("site", "tip_anchor"))
    w('  <tendon>')
    w(f'    <spatial name="cord" width="0.001" stiffness="{CORD_K}" damping="1.0" springlength="0 {{LC}}" rgba="1 0.2 0.2 1">')
    for kind, nm in path:
        w(f'      <{kind} {kind}="{nm}"/>')
    w('    </spatial>')
    w('  </tendon>')

    sv = AC.servo_motor("STS3215"); sl = AC.servo_motor("STS3250")
    r_s = SPOOL_R * M
    w('  <actuator>')
    w(f'    <general name="winch_motor" joint="winch" gainprm="{sv["kt_out"] / r_s:.5f}" biastype="affine" biasprm="0 0 {-sv["c_out"] / r_s ** 2:.4f}" '
      f'ctrlrange="-12 12" ctrllimited="true" forcerange="{-sv["tau_stall"] / r_s:.3f} {sv["tau_stall"] / r_s:.3f}"/>')
    if mode == "leg":
        w(f'    <general name="crank_motor" joint="crank" gainprm="{sl["kt_out"]:.5f}" biastype="affine" biasprm="0 0 {-sl["c_out"]:.5f}" '
          f'ctrlrange="-12 12" ctrllimited="true" forcerange="{-sl["tau_stall"]:.3f} {sl["tau_stall"]:.3f}"/>')
    for lt in latches:
        w(f'    <position name="bolt_{lt["name"]}_act" joint="bolt_{lt["name"]}" kp="30000" kv="60" ctrlrange="0 {BOLT_STROKE * M:.5f}" forcerange="-400 400"/>')
    if spin:
        w('    <velocity name="rotor_speed" joint="spin" kv="60" ctrlrange="-300 300"/>')
    w('  </actuator>')

    w('  <sensor>')
    w('    <tendonpos name="cord_len" tendon="cord"/>')
    for j in range(fm, n):
        if jr.get(j) is not None:
            w(f'    <jointpos name="q{j}" joint="j{j}"/>')
        w(f'    <force name="F{j}" site="pin{j}"/>')
        w(f'    <torque name="T{j}" site="pin{j}"/>')
    w('    <jointpos name="winch_x" joint="winch"/>')
    for lt in latches:
        w(f'    <jointpos name="bolt_{lt["name"]}_x" joint="bolt_{lt["name"]}"/>')
    w('  </sensor>')
    w('</mujoco>')
    xml = "\n".join(L)
    import mujoco
    xml_tmp = xml.replace("{LC}", "10")
    m_ = mujoco.MjModel.from_xml_string(xml_tmp, assets=_mesh_assets(meshes))
    d_ = mujoco.MjData(m_); mujoco.mj_forward(m_, d_)
    L0 = float(d_.ten_length[0])
    xml = xml.replace("{LC}", f"{L0 + tendon_slack_mm * M:.6f}")
    if write:
        os.makedirs(os.path.join(HERE, "mjcf"), exist_ok=True)
        open(os.path.join(HERE, "mjcf", f"{name}.xml"), "w").write(xml)
    return xml, L0


def _mesh_assets(meshes):
    return {f"{nm}.stl": open(os.path.join(MESH_DIR, f"{nm}.stl"), "rb").read() for nm in meshes.values()}


if __name__ == "__main__":
    import mujoco
    for g in "AB":
        for mode in ("prop", "leg"):
            xml, L0 = build(g, mode, spin=(mode == "prop"), name=f"arm_{g}_{mode}")
            m = mujoco.MjModel.from_xml_path(os.path.join(HERE, "mjcf", f"arm_{g}_{mode}.xml"))
            dd = mujoco.MjData(m); mujoco.mj_forward(m, dd)
            print(g, mode, "bodies", m.nbody, "joints", m.njnt, "cord length at stowed %.2f mm" % (dd.ten_length[0] * 1e3))
