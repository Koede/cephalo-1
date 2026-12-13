"""Cephalo-0 body2 (version 2): writes the MuJoCo fragment mjcf/cephalo0_body.xml from the CAD (body_design.py).   python3 body_mjcf.py
What it builds (SI units, frame as the CAD: sphere centre at the origin, +z up, arm 0 on +x):
  F        the fixed body, free joint (set FIXED=True to weld it to the world).  Mass, centre and inertia summed from the CAD solids.
  rotorA   hinge on the mast axis.  Owner A parts + the rev 5 arms 0 and 2 as child bodies arm0, arm2 (welded in the propeller pose; mass, centre and inertia tensor of the CAD lumps:
           every segment, the three pocket servos and the hardware) + the blade-tip ballast.  Torque from the RO80 motor model (general actuator).
  rotorB   hinge on the mast axis.  Owner B parts + arms 1 and 3 as child bodies arm1, arm3.
  (the assembled robot with hinged arms is robot_mjcf.py)
  carriage slide along the stage X' axis (az 45 deg) on the deck rods; stops = posts.     crankX hinge, servo model.   Yoke: pin in slot (contact).
  tray     slide along Y' (az 135 deg) on the carriage; carries the pack.                  crankY hinge, servo model.   Yoke: pin in slot (contact).
  lockA (child of rotorB: the two seam pins), lockB (child of F: the B park pin)  sliding pins (rod friction 0.5 N; the 8 N bistable detent is not modelled), servo pull 20 N; walls with funnels are convex hulls (park_mjcf.py).
Visual meshes are the CAD STL files (no contact).  Contact geoms are primitives or convex wedges sized from the same CAD numbers.
Fidelity: rigid bodies; ideal bearings (hinge joints, small viscous + Coulomb friction); no electrical inductance in the motor model; no slip-ring
drag; servo = torque and speed limited position loop, no backlash; yoke and lock contacts are MuJoCo soft contacts tuned stiff (solref 0.001).
"""
import os, sys, math, json
import numpy as np
import manifold3d as mf
import trimesh
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from body_params import *
import body_design as BD

OUT = os.path.join(HERE, "mjcf")
G_TO_KG, MM = 1e-3, 1e-3
KQ_FILE = os.path.join(HERE, "out", "body_mass_loop.json")

def combine(items):
    """items: [(m_g, com_mm[3], I_gmm2[3x3] about its com)] -> (m_g, com_mm, I_gmm2 about the combined com)"""
    m = sum(i[0] for i in items)
    com = sum(i[0] * np.asarray(i[1], float) for i in items) / m
    I = np.zeros((3, 3))
    for mi, ci, Ii in items:
        d = np.asarray(ci, float) - com
        I += np.asarray(Ii, float) + mi * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return m, com, I

def fmt(v): return " ".join(f"{x:.9g}" for x in v)

def inertial(m_g, com_mm, I):
    """<inertial> with SI numbers; fullinertia order Ixx Iyy Izz Ixy Ixz Iyz in kg m2"""
    I = np.asarray(I) * 1e-9
    return f'<inertial pos="{fmt(np.asarray(com_mm) * MM)}" mass="{m_g * G_TO_KG:.9g}" fullinertia="{fmt([I[0,0], I[1,1], I[2,2], I[0,1], I[0,2], I[1,2]])}"/>'

def stage_w(x, y, z=0.0):
    """stage frame (x', y') in mm -> world mm"""
    a = math.radians(BD.STAGE_AZ); c, s = math.cos(a), math.sin(a)
    return (x * c - y * s, x * s + y * c, z)

def prism_mesh(poly, z0, z1, name):
    """convex prism (polygon in x-y, mm) -> STL in mjcf/contact/ in mm, returns file name"""
    cs = mf.CrossSection([[tuple(map(float, p)) for p in poly]])
    if cs.area() <= 0: cs = mf.CrossSection([[tuple(map(float, p)) for p in poly[::-1]]])
    m = cs.extrude(z1 - z0).translate([0, 0, z0])
    os.makedirs(os.path.join(OUT, "contact"), exist_ok=True)
    f = os.path.join(OUT, "contact", name + ".stl")
    BD.to_trimesh(m).export(f)
    return name

def build_mjcf(fixed=False, ballast_g=None, with_meshes=True, tag="", arms="lumps", arm_mode="propeller", write=True):
    """arms = "lumps": the rev 5 arms are welded lump bodies arm0..arm3 (propeller-mode models T1 to T4).
    arms = "none": no arm bodies and no tip ballast; robot_mjcf.py attaches the real rev 5 arm models (hinges, servos) to rotorA and rotorB."""
    parts, sh = BD.build(arm_mode=arm_mode)
    ML_ = json.load(open(KQ_FILE)) if os.path.exists(KQ_FILE) else {}
    ballast_side = ML_.get("ballast_side", "A")
    if ballast_g is None:
        ballast_g = ML_.get("ballast_g", 9.0)
    groups = {k: [] for k in ("F", "rotorA", "rotorB", "carriage", "tray", "crankX", "crankY", "lockA", "lockB", "arm0", "arm1", "arm2", "arm3")}
    where = {"A": "rotorA", "B": "rotorB", "MX": "carriage", "MY": "tray", "CX": "crankX", "CY": "crankY"}
    for p in parts:
        g = "lockA" if p.name.startswith("seam_pin") else "lockB" if p.name == "park_pin_B" else where.get(p.owner, "F")
        if p.solid is None and p.name.startswith("arm") and p.name[3].isdigit():
            if arms == "none": continue                                                                      # the real arm models replace the lumps
            g = "arm" + p.name[3]                                                                           # the rev 5 arm lumps become the arm bodies
        m, c, I, V = p.props()
        groups[g].append((m, c, I))
    for sgn in ((1, -1) if arms == "lumps" else ()):      # ballast at the blade tip radius 320 mm on the rotor with less angular momentum (mass loop), split on its two arms
        if ballast_side == "A": groups["arm0" if sgn > 0 else "arm2"].append((ballast_g / 2, np.array([sgn * 320.0, 0.0, -79.0]), np.zeros((3, 3))))
        else: groups["arm1" if sgn > 0 else "arm3"].append((ballast_g / 2, np.array([0.0, sgn * 320.0, -21.0]), np.zeros((3, 3))))
    IN = {k: combine(v) for k, v in groups.items() if v}
    M_total = sum(v[0] for v in IN.values())
    meshes, geoms = [], {k: [] for k in groups}
    if with_meshes:
        for p in parts:
            if p.solid is None: continue
            g = "lockA" if p.name.startswith("seam_pin") else "lockB" if p.name == "park_pin_B" else where.get(p.owner, "F")
            col = {"F": "0.55 0.58 0.62 1", "rotorA": "0.85 0.45 0.2 1", "rotorB": "0.25 0.5 0.8 1", "carriage": "0.3 0.7 0.35 1", "tray": "0.9 0.8 0.2 1"}.get(g, "0.7 0.3 0.6 1")
            if p.name in ("shell_cap", "shell_band", "shell_upper", "eye_lens"): col = col.rsplit(" ", 1)[0] + " 0.25"
            meshes.append(f'<mesh name="{p.fn}" file="{p.fn}.stl" scale="0.001 0.001 0.001"/>')
            geoms[g].append(f'<geom type="mesh" mesh="{p.fn}" contype="0" conaffinity="0" group="1" rgba="{col}"/>')
    # ---- contact geometry --------------------------------------------------------------------------------------------------
    S = BD
    zc = (S.Z_CARR[0] + S.Z_CARR[1]) / 2 * MM; hz = (S.Z_CARR[1] - S.Z_CARR[0]) / 2 * MM
    ang = BD.STAGE_AZ
    def sbox(owner, name, x0, x1, y0, y1, z0, z1, extra=""):
        cx, cy, _ = stage_w((x0 + x1) / 2, (y0 + y1) / 2)
        geoms[owner].append(f'<geom name="{name}" type="box" pos="{cx*MM:.6f} {cy*MM:.6f} {(z0+z1)/2*MM:.6f}" size="{(x1-x0)/2*MM:.6f} {(y1-y0)/2*MM:.6f} {(z1-z0)/2*MM:.6f}" euler="0 0 {math.radians(ang):.9f}" group="2" contype="2" conaffinity="1" {extra}/>')
    # X' yoke slot in the carriage tab: walls (stage frame)
    sx0, sx1 = BD.SLOT_X
    zz0, zz1 = BD.Z_CARR
    sbox("carriage", "slotX_left", -8.0, -3.1, sx0, sx1, zz0, zz1); sbox("carriage", "slotX_right", 3.1, 8.0, sx0, sx1, zz0, zz1)
    sbox("carriage", "slotX_near", -8.0, 8.0, 66.0, sx0, zz0, zz1); sbox("carriage", "slotX_far", -8.0, 8.0, sx1, 92.0, zz0, zz1)
    # Y' yoke slot in the tray plate: walls
    tx0, tx1 = BD.SLOT_Y
    z0t, z1t = BD.Z_TRAY
    sbox("tray", "slotY_up", tx0, tx1, 3.1, 25.0, z0t, z1t); sbox("tray", "slotY_dn", tx0, tx1, -25.0, -3.1, z0t, z1t)
    sbox("tray", "slotY_end0", -70.0, tx0, -25.0, 25.0, z0t, z1t); sbox("tray", "slotY_end1", tx1, 70.0, -25.0, 25.0, z0t, z1t)
    # crank pins (cylinders r = 3 mm), at the neutral pose
    r = BD.CRANK["r"]
    px, py, _ = stage_w(BD.XC[0], BD.XC[1] - r)
    geoms["crankX"].append(f'<geom name="pinX" type="cylinder" fromto="{px*MM:.6f} {py*MM:.6f} {(BD.Z_CARR[0]+0.1)*MM:.6f} {px*MM:.6f} {py*MM:.6f} {BD.Z_CX[1]*MM:.6f}" size="{3.0*MM:.6f}" group="2" contype="1" conaffinity="2"/>')
    px, py, _ = stage_w(BD.YC[0] + r, BD.YC[1])
    geoms["crankY"].append(f'<geom name="pinY" type="cylinder" fromto="{px*MM:.6f} {py*MM:.6f} {BD.Z_CY[0]*MM:.6f} {px*MM:.6f} {py*MM:.6f} {(BD.Z_TRAY[1]-0.2)*MM:.6f}" size="{3.0*MM:.6f}" group="2" contype="1" conaffinity="2"/>')
    # v3 park: B pin from below into the B drum flange (fixed side), two seam pins from rotor B down into the A lugs (park_mjcf.py)
    import park_mjcf as PM
    PINFO = PM.build(OUT, geoms, meshes)
    # ---- XML ---------------------------------------------------------------------------------------------------------------
    mo = MOTOR
    Vlim = PACK["V_nom"] / math.sqrt(3)
    Kt = 1.5 * mo["Ke_phase_sine"]
    gain_motor = Kt * Vlim / mo["R_phase"]                  # N m per unit duty (Vq = duty * Vbus / sqrt 3)
    bias_motor = -Kt * mo["Ke_phase_sine"] / mo["R_phase"]  # N m per rad/s of back-EMF
    sv = SERVO
    kp_servo = 20.0
    th_max = math.radians(BD.CRANK["theta_max_deg"]) + math.radians(1.0)
    def body_xml(name, indent, extra_joint, children=""):
        m, com, I = IN[name]
        return f'{indent}<body name="{name}">\n{indent}  {inertial(m, com, I)}\n{extra_joint}\n' + "".join(f"{indent}  {g}\n" for g in geoms[name]) + children + f"{indent}</body>\n"
    ax = stage_w(1, 0); ay = stage_w(0, 1)
    cxw = stage_w(*BD.XC); cyw = stage_w(*BD.YC)
    tray = body_xml("tray", "        ", f'        <joint name="slideY" type="slide" axis="{ay[0]:.6f} {ay[1]:.6f} 0" range="-0.0335 0.0335" damping="1.0" frictionloss="0.2"/>')
    carriage = body_xml("carriage", "      ", f'      <joint name="slideX" type="slide" axis="{ax[0]:.6f} {ax[1]:.6f} 0" range="-0.0335 0.0335" damping="1.0" frictionloss="0.2"/>', tray)
    crankX = body_xml("crankX", "      ", f'      <joint name="hingeCX" type="hinge" axis="0 0 1" pos="{cxw[0]*MM:.6f} {cxw[1]*MM:.6f} 0" range="{-th_max:.5f} {th_max:.5f}" damping="{sv["stall_Nm_12V"]/sv["no_load_rad_s"]:.4f}" armature="0.0003"/>')
    crankY = body_xml("crankY", "      ", f'      <joint name="hingeCY" type="hinge" axis="0 0 1" pos="{cyw[0]*MM:.6f} {cyw[1]*MM:.6f} 0" range="{-th_max:.5f} {th_max:.5f}" damping="{sv["stall_Nm_12V"]/sv["no_load_rad_s"]:.4f}" armature="0.0003"/>')
    # v3: bistable pins (detent 8 N as joint friction), q = 0 engaged, q > 0 retracted; the servo pulls with up to PIN_F_N (ctrl +1 retract, -1 engage, -0.25 = pressed with 5 N through the compliant link)
    stA, stB = PINFO["A"]["stroke_mm"] * MM, PINFO["B"]["stroke_mm"] * MM
    # the bistable detent (8 N, holds at the two ends only) is NOT modelled: friction here is 0.5 N (rod friction); in the runs the servo holds the pin [model limitation, stated in the note]
    def lock_body(nm, jn, axis, stroke, shift):
        m, c, I = IN[nm]
        IN[nm] = (m, np.asarray(c, float) + np.asarray(shift, float), I)      # CAD solids are drawn retracted: the body is at the engaged pose when q = 0
        return body_xml(nm, "      ", f'      <joint name="{jn}" type="slide" axis="{axis}" range="-0.0005 {stroke + 0.0005:.6f}" frictionloss="0.5" damping="0.3"/>')
    lockA = lock_body("lockA", "slideLA", "0 0 1", stA, PINFO["A"]["com_shift"])
    lockB = lock_body("lockB", "slideLB", "0 0 -1", stB, PINFO["B"]["com_shift"])
    def arm_xml(k, indent):
        m, com, I = IN[f"arm{k}"]
        return f'{indent}<body name="arm{k}">\n{indent}  {inertial(m, com, I)}\n{indent}</body>\n'
    ARM_A = (arm_xml(0, "        ") + arm_xml(2, "        ")) if arms == "lumps" else ""
    ARM_B = (arm_xml(1, "        ") + arm_xml(3, "        ")) if arms == "lumps" else ""
    rotorA = body_xml("rotorA", "      ", '      <joint name="hingeA" type="hinge" axis="0 0 1" pos="0 0 0" damping="0.0002" frictionloss="0.004"/>', ARM_A)
    rotorB = body_xml("rotorB", "      ", '      <joint name="hingeB" type="hinge" axis="0 0 1" pos="0 0 0" damping="0.0002" frictionloss="0.004"/>', ARM_B + lockA)
    mF, cF, IF = IN["F"]
    fj = "" if fixed else '      <freejoint name="Ffree"/>\n'
    xml = f'''<mujoco model="cephalo0_body">
  <!-- generated by body_mjcf.py from the CAD in body_design.py; do not edit by hand.  SI units.  Fidelity: see the docstring of body_mjcf.py -->
  <compiler angle="radian" meshdir="../stl" autolimits="true" inertiafromgeom="false"/>
  <option timestep="0.0002" gravity="0 0 -9.81" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <default>
    <geom solref="0.001 1" solimp="0.99 0.999 0.0002" friction="0.3 0.005 0.0001" margin="0" gap="0"/>
    <joint solreflimit="0.0006 1" solimplimit="0.999 0.9999 0.0001" solreffriction="0.0006 1" solimpfriction="0.999 0.9999 0.0001"/>
  </default>
  <asset>
    {chr(10).join("    " + m for m in meshes).strip()}
  </asset>
  <worldbody>
    <body name="F">
{fj}      {inertial(mF, cF, IF)}
{"".join("      " + g + chr(10) for g in geoms["F"])}{rotorA}{rotorB}{carriage}{crankX}{crankY}{lockB}    </body>
  </worldbody>
  <contact>
    <!-- everything else is visual only; the yoke pins and the lock pins meet only their own walls -->
  </contact>
  <actuator>
    <!-- RO80 FOC drive: torque = Kt (duty Vbus/sqrt3 - Ke w) / R_phase, Kt = 1.5 Ke_phase.  ctrl = duty in -1..1; |torque| <= 3.9 N m (50 A peak [web]) -->
    <general name="motorA" joint="hingeA" gainprm="{gain_motor:.6g}" biasprm="0 0 {bias_motor:.6g}" biastype="affine" ctrlrange="-1 1" forcerange="-3.9 3.9"/>
    <general name="motorB" joint="hingeB" gainprm="{gain_motor:.6g}" biasprm="0 0 {bias_motor:.6g}" biastype="affine" ctrlrange="-1 1" forcerange="-3.9 3.9"/>
    <!-- STS3215 at 12 V: position loop kp, torque limit = stall, speed limit = stall / damping -->
    <position name="servoX" joint="hingeCX" kp="{kp_servo}" kv="0" forcerange="-{sv['stall_Nm_12V']} {sv['stall_Nm_12V']}" ctrlrange="{-th_max:.5f} {th_max:.5f}"/>
    <position name="servoY" joint="hingeCY" kp="{kp_servo}" kv="0" forcerange="-{sv['stall_Nm_12V']} {sv['stall_Nm_12V']}" ctrlrange="{-th_max:.5f} {th_max:.5f}"/>
    <!-- v3 pin servos (SCS0009 class 0.23 N m on a 11.5 mm horn = 20 N): ctrl +1 retract (pull to q > 0), -1 engage, -0.25 = 5 N press through the compliant link -->
    <general name="pullA" joint="slideLA" gainprm="20" ctrlrange="-1 1"/>
    <general name="pullB" joint="slideLB" gainprm="20" ctrlrange="-1 1"/>
  </actuator>
  <sensor>
    <jointpos name="encA" joint="hingeA"/><jointvel name="velA" joint="hingeA"/>
    <jointpos name="encB" joint="hingeB"/><jointvel name="velB" joint="hingeB"/>
    <jointpos name="posCX" joint="hingeCX"/><jointpos name="posCY" joint="hingeCY"/>
    <jointpos name="posX" joint="slideX"/><jointpos name="posY" joint="slideY"/>
    <jointpos name="posLA" joint="slideLA"/><jointpos name="posLB" joint="slideLB"/>
    <actuatorfrc name="tauA" actuator="motorA"/><actuatorfrc name="tauB" actuator="motorB"/>
    <subtreecom name="cg" body="F"/><subtreelinvel name="vcg" body="F"/>
    <framequat name="quatF" objtype="body" objname="F"/><frameangvel name="wF" objtype="body" objname="F"/>
  </sensor>
</mujoco>
'''
    path = os.path.join(OUT, ("cephalo0_body_fixed" if fixed else "cephalo0_body") + tag + ".xml")
    if write: open(path, "w").write(xml)
    return path, dict(parts=parts, xml=xml, IN=IN, M_total_g=M_total, ballast_g=ballast_g, gain_motor=gain_motor, bias_motor=bias_motor, Kt=Kt, Vlim=Vlim, th_max=th_max)

if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    p1, info = build_mjcf(fixed=False)
    p2, _ = build_mjcf(fixed=True)
    print("wrote", p1, p2)
    print(f"total mass {info['M_total_g']:.1f} g (ballast {info['ballast_g']:.1f} g)")
    for k, v in info["IN"].items():
        print(f"  {k:9s} {v[0]:8.1f} g  com {np.round(v[1],1)} mm  Izz {v[2][2][2]*1e-9:.5f} kg m2")
    print(f"motor: gain {info['gain_motor']:.4g} N m / duty, bias {info['bias_motor']:.4g} N m s/rad, Kt {info['Kt']:.4f} N m/A, Vlim {info['Vlim']:.2f} V")
