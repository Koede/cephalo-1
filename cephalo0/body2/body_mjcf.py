"""Cephalo-0 body2 (version 2): writes the MuJoCo fragment mjcf/cephalo0_body.xml from the CAD (body_design.py).   python3 body_mjcf.py
What it builds (SI units, frame as the CAD: sphere centre at the origin, +z up, arm 0 on +x):
  F        the fixed body, free joint (set FIXED=True to weld it to the world).  Mass, centre and inertia summed from the CAD solids.
  rotorA   hinge on the mast axis.  Owner A parts + the rev 5 arms 0 and 2 as child bodies arm0, arm2 (welded in the propeller pose; mass, centre and inertia tensor of the CAD lumps:
           every segment, the three pocket servos and the hardware) + the blade-tip ballast.  Torque from the RO80 motor model (general actuator).
  rotorB   hinge on the mast axis.  Owner B parts + arms 1 and 3 as child bodies arm1, arm3.
  (the assembled robot with hinged arms is robot_mjcf.py)
  carriage slide along the stage X' axis (az 45 deg) on the deck rods; stops = posts.     crankX hinge, servo model.   Yoke: pin in slot (contact).
  tray     slide along Y' (az 135 deg) on the carriage; carries the pack.                  crankY hinge, servo model.   Yoke: pin in slot (contact).
  lockA, lockB   sliding lock pins with return spring (fail locked) and a solenoid / servo pull; walls of the notch / hole are convex contact meshes.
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
        g = "lockA" if p.name == "lock_pin_A" else "lockB" if p.name == "lock_pin_B" else where.get(p.owner, "F")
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
            g = "lockA" if p.name == "lock_pin_A" else "lockB" if p.name == "lock_pin_B" else where.get(p.owner, "F")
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
    # lock A: pin 4 x 6 x 4 mm along +y; the pole disc ring (r 15..26) as convex 12 deg sectors, the two sectors beside the notch carry the
    # 4.2 mm notch with its 1.5 mm lead-in at the bore.  Sag of the convex hull against the bore is below 0.1 mm.
    zA0, zA1 = -146.0, -144.0
    def sector(r0, r1, a0, a1, n=4):
        """polygon of an annular sector between azimuths a0..a1 (deg from +y, toward +x), points (x, y) in mm"""
        th = np.radians(np.linspace(a0, a1, n))
        return [(r1 * math.sin(t), r1 * math.cos(t)) for t in th] + [(r0 * math.sin(t), r0 * math.cos(t)) for t in th[::-1]]
    def wallA(sign):
        pts = [(sign * 2.1, 25.9), (sign * 2.1, 16.5), (sign * 3.6, 14.58)]
        for th in np.linspace(14.0, 24.0, 4):
            pts.append((sign * 15.0 * math.sin(math.radians(th)), 15.0 * math.cos(math.radians(th))))
        pts.append((sign * 26.0 * math.sin(math.radians(24.0)), 26.0 * math.cos(math.radians(24.0))))
        return pts
    pieces = [("notchA_p", wallA(1)), ("notchA_n", wallA(-1))]
    for k in range(26):
        pieces.append((f"ringA_{k}", sector(15.0, 26.0, 24.0 + 12.0 * k, 36.0 + 12.0 * k)))
    for nm, poly in pieces:
        prism_mesh(poly, zA0, zA1, nm)
        meshes.append(f'<mesh name="{nm}" file="../mjcf/contact/{nm}.stl" scale="0.001 0.001 0.001"/>')
        geoms["rotorA"].append(f'<geom name="{nm}" type="mesh" mesh="{nm}" group="2" contype="2" conaffinity="1"/>')
    geoms["lockA"].append(f'<geom name="pinA" type="box" pos="0 {16.5*MM:.6f} {-144.0*MM:.6f}" size="{2.0*MM:.6f} {5.5*MM:.6f} {2.0*MM:.6f}" group="2" contype="1" conaffinity="2"/>')
    # lock B: pin 4 mm round along +y from outside; the flange ring (r 24..34, z 1.75..6.5) as convex sectors, hole 4.2 mm with a 1.5 mm countersink
    zf0 = -30.25 + 2 + STACK["boss_h"] + STACK["drum"]["L"]; zl = zf0 + 4.75; zcB = zf0 + 2.35
    def wallB(sign):
        pts = [(sign * 2.1, 24.0), (sign * 2.1, 32.5), (sign * 3.6, 34.0)]
        for th in np.linspace(6.1, 24.0, 5):
            pts.append((sign * 34.0 * math.sin(math.radians(th)), 34.0 * math.cos(math.radians(th))))
        pts.append((sign * 24.0 * math.sin(math.radians(24.0)), 24.0 * math.cos(math.radians(24.0))))
        pts.append((sign * 24.0 * math.sin(math.radians(6.0)), 24.0 * math.cos(math.radians(6.0))))
        return pts
    pieces = [("holeB_p", wallB(1)), ("holeB_n", wallB(-1))]
    for k in range(26):
        pieces.append((f"ringB_{k}", sector(24.0, 34.0, 24.0 + 12.0 * k, 36.0 + 12.0 * k)))
    for nm, poly in pieces:
        prism_mesh(poly, zf0, zl, nm)
        meshes.append(f'<mesh name="{nm}" file="../mjcf/contact/{nm}.stl" scale="0.001 0.001 0.001"/>')
        geoms["rotorB"].append(f'<geom name="{nm}" type="mesh" mesh="{nm}" group="2" contype="2" conaffinity="1"/>')
    geoms["lockB"].append(f'<geom name="pinB" type="cylinder" fromto="0 {25.0*MM:.6f} {zcB*MM:.6f} 0 {49.8*MM:.6f} {zcB*MM:.6f}" size="{2.0*MM:.6f}" group="2" contype="1" conaffinity="2"/>')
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
    spring_k, preload = 250.0, 1.5      # N/m, N at engaged [assumed]
    lockA = body_xml("lockA", "      ", f'      <joint name="slideLA" type="slide" axis="0 1 0" range="-0.0095 0.0005" stiffness="{spring_k}" springref="{preload/spring_k:.6f}" damping="0.3"/>')
    lockB = body_xml("lockB", "      ", f'      <joint name="slideLB" type="slide" axis="0 1 0" range="-0.0005 0.0105" stiffness="{spring_k}" springref="{-preload/spring_k:.6f}" damping="0.3"/>')
    def arm_xml(k, indent):
        m, com, I = IN[f"arm{k}"]
        return f'{indent}<body name="arm{k}">\n{indent}  {inertial(m, com, I)}\n{indent}</body>\n'
    ARM_A = (arm_xml(0, "        ") + arm_xml(2, "        ")) if arms == "lumps" else ""
    ARM_B = (arm_xml(1, "        ") + arm_xml(3, "        ")) if arms == "lumps" else ""
    rotorA = body_xml("rotorA", "      ", '      <joint name="hingeA" type="hinge" axis="0 0 1" pos="0 0 0" damping="0.0002" frictionloss="0.004"/>', ARM_A)
    rotorB = body_xml("rotorB", "      ", '      <joint name="hingeB" type="hinge" axis="0 0 1" pos="0 0 0" damping="0.0002" frictionloss="0.004"/>', ARM_B)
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
{"".join("      " + g + chr(10) for g in geoms["F"])}{rotorA}{rotorB}{carriage}{crankX}{crankY}{lockA}{lockB}    </body>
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
    <!-- lock pullers: solenoid on A (6 N), micro servo arm on B (6 N) [assumed]; ctrl 1 = pull against the spring -->
    <general name="pullA" joint="slideLA" gainprm="-6" ctrlrange="0 1"/>
    <general name="pullB" joint="slideLB" gainprm="6" ctrlrange="0 1"/>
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
