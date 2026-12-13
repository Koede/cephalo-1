"""Cephalo-0 body2: the ASSEMBLED ROBOT in MuJoCo = the body (body_mjcf.py, no arm lumps) + the four rev 5 arm models as real bodies with their real joints and actuators.
    python3 robot_mjcf.py          writes mjcf/cephalo0_robot.xml, mjcf/arm_meshes/, mjcf/robot_cad_list.json, mjcf/ROBOT_NAMES.md
    python3 mjcf/robot_smoke_test.py

How it is built (nothing is posed by script; every arm joint sits at q = 0 = the stowed ball-mode pose of the CAD, and moves only from actuators and loads):
  1. The body model comes from body_mjcf.build_mjcf(arms="none", arm_mode="ball"): the CAD of the body in ball mode, rotors A and B on the mast hinges, stage, locks.
  2. The rev 5 arm generator (cephalo0/rev5/mjcf_gen.py build(g, "prop", spin=False, stance=False), the model of record) is called for group A and group B.  Its XML is parsed,
     every name gets the prefix a{k}_ (k = arm number, arm k at azimuth 90 k deg), angles are converted from degrees to radians (this model is in radians), and the arm's
     mount body is rotated by 90 k deg about z and attached to rotor A (arms 0, 2: the bottom cap) or rotor B (arms 1, 3: the band).  Meshes are the rev 5 arm meshes (copied to
     mjcf/arm_meshes/); tendon, equality, actuators and sensors are merged.
  3. Masses.  The rev 5 generator uses placeholders (mount 0.5 kg, bolt 20 g, winch 10 g, servo inertia 1e-6).  They are replaced by the CAD lumps of arm_masses.py:
        mount = fixed segments (group A: segments 0, 1) + winch spool and cord (6.4 g, at the winch servo) + for group B the 9 g crank and coupler lump (B's crank is the leg-exit crank
                of the leg model; in this propeller-capable model B's leg-exit linkage is not modelled);
        every segment body = its CAD mass and inertia tensor + the hardware lumps that sit on it (stop pad and lever pin, torsion springs, the tip ballast of the mass loop on arms 0, 2);
        bolts 3 g each (per CAD), servos with the box inertia tensor from parts_spec, crank and coupler 4.5 g each (rev 5 model, = 9 g CAD), winch slide body 0.01 g (its inertia is
        the joint armature).  The lock cam and housing 3 g of the rev 5 hardware list is NOT added: body2 draws and weighs those parts as rotor parts.
  4. A floor plane and three concentric contact spheres (R = 150 mm) on the cap (rotor A), the band (rotor B) and the upper body (F): the ball rests on the floor at the bottom pole.
     The spheres are contact proxies of the shell, only against the floor (contype 0 / conaffinity 8; floor contype 8); rolling over the seams is not modelled.
     Rolling resistance 0.5 mm [assumed] (condim 6) so that the ball with its 0.5 mm CG offset does not rock for ever.
Frames: world, +z up; the CAD sphere centre is the F body origin, placed 150 mm above the floor.  Units SI in the XML.
"""
import os, sys, json, math, shutil
import xml.etree.ElementTree as ET
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from body_params import *            # also puts rev5 on sys.path
import body_design as BD
import body_mjcf as BM
import arm_masses as AM
import importlib.util as _iu
_spec = _iu.spec_from_file_location('arm_gen6', os.path.join(REV6, 'phys6', 'arm_gen.py')); MG = _iu.module_from_spec(_spec); sys.modules['arm_gen6'] = MG; _spec.loader.exec_module(MG)      # body3: the rev 6.1 arm generator (canted axes), read only
import arms_common as AC
import rev5_features as RF

OUT = os.path.join(HERE, "mjcf")
MESH_OUT = os.path.join(OUT, "arm_meshes")
GROUP = AM.GROUP                      # arm k -> "A" or "B"
ROTOR = {"A": "rotorA", "B": "rotorB"}
M = 1e-3
R_BALL = 0.150

def fnum(v): return " ".join(f"{x:.9g}" for x in v)

def inertial_el(m_g, com_mm, I_gmm2):
    I = np.asarray(I_gmm2) * 1e-9
    e = ET.Element("inertial")
    e.set("pos", fnum(np.asarray(com_mm) * M)); e.set("mass", f"{m_g * 1e-3:.9g}")
    e.set("fullinertia", fnum([I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]]))
    return e

def set_inertial(body, el):
    old = body.find("inertial")
    idx = list(body).index(old) if old is not None else 0
    if old is not None: body.remove(old)
    body.insert(idx, el)

def pt_inertia(m_g, r_mm=3.0):
    """a point lump carries the inertia of a 3 mm sphere (MuJoCo needs a positive definite tensor; the effect on the arm inertia is below 1e-5)"""
    return 0.4 * m_g * r_mm ** 2 * np.eye(3)

def lump_tuple(o):
    I = np.asarray(o["I"], float)
    if not I.any(): I = pt_inertia(o["mass"])
    return (o["mass"], np.asarray(o["com"], float), I)

def arm_lumps_by_target(g, ballast_g=0.0, ballast_on=False):
    """Group the CAD lumps (arm frame, ball pose) of group g by the MJCF body that carries them.  Returns dict target -> list of (m, com, I) and the full list for the CAD total."""
    L = AM.group_lumps(g, "ball")
    n = AC.arm_params(g)["n_seg"]; d = RF.DESIGN[g]; j_exit = d["jl"]
    T = {"mount": [], **{f"seg{i}": [] for i in range(n)}}
    ball = None
    for o in L:
        nm = o["name"]
        if o["kind"] == "segment":
            i = int(nm.split("_")[1])
            T["mount" if o["fixed"] else f"seg{i}"].append(lump_tuple(o))
        elif nm.startswith("servo_") or nm.startswith("lock_bolt_"): continue          # their own bodies in the rev 5 model
        elif nm == "winch_spool_and_cord":
            # the arm model has two massless-in-CAD helper bodies: the winch slide (0.01 g) and, on A arms, the crank slot slide (0.1 g).  Their mass is taken out of this lump so that the model total equals the CAD list. [sim]
            helper = 0.01 + (0.1 if g == "A" else 0.0)
            mm, cc, II = lump_tuple(o); f = (mm - helper) / mm
            T["mount"].append((mm - helper, cc, II * f))
        elif nm == "crank_and_coupler_links":
            if g == "B": T["mount"].append(lump_tuple(o))                                  # A: crank and coupler bodies exist (4.5 g + 4.5 g)
        elif nm in ("stop_pad_and_lever_pin", "lever_pin"): T[f"seg{j_exit}"].append(lump_tuple(o))
        elif nm == "torsion_springs_and_E_clips": T[f"seg{n - 2}"].append(lump_tuple(o))
        else: raise RuntimeError("unplaced hardware lump " + nm)
    if ballast_on and ballast_g > 0:
        o = [x for x in L if x["name"] == f"segment_{n - 1}"][0]
        T[f"seg{n - 1}"].append((ballast_g, np.asarray(o["com"], float), pt_inertia(ballast_g)))
    return T

def prefix_arm(root_el, k, deg_to_rad=True):
    """prefix every name and reference with a{k}_ and convert angle attributes (degrees in the rev 5 model) to radians."""
    pre = f"a{k}_"
    name_attrs = ("name", "joint", "site", "site1", "site2", "tendon", "geom", "body", "actuator")
    for e in root_el.iter():
        for a in name_attrs:
            if e.get(a) is not None: e.set(a, pre + e.get(a))
        if deg_to_rad:
            if e.tag == "joint" and e.get("type", "hinge") == "hinge":
                for a in ("range", "ref", "springref"):
                    if e.get(a) is not None: e.set(a, fnum([math.radians(float(x)) for x in e.get(a).split()]))
            if e.get("euler") is not None: e.set("euler", fnum([math.radians(float(x)) for x in e.get("euler").split()]))
        if e.tag == "joint" and e.get("damping") is None: e.set("damping", str(MG.JOINT_DAMP))

def build_robot(write=True):
    ML = json.load(open(BM.KQ_FILE))
    ballast_g, ballast_side = ML["ballast_g"], ML["ballast_side"]
    os.makedirs(MESH_OUT, exist_ok=True)
    MG.MESH_DIR = MESH_OUT                                         # the rev 5 generator exports its meshes here (rev5/ itself is not touched)
    _, info = BM.build_mjcf(fixed=False, with_meshes=True, arms="none", arm_mode="ball", write=False)
    base = ET.fromstring(info["xml"])
    world = base.find("worldbody"); Fb = world.find("body[@name='F']")
    Fb.set("pos", f"0 0 {R_BALL}")
    assets = base.find("asset")
    for sec in ("tendon", "equality"):
        if base.find(sec) is None: base.insert(list(base).index(base.find("actuator")), ET.Element(sec))
    act, sen, ten, eq = base.find("actuator"), base.find("sensor"), base.find("tendon"), base.find("equality")
    # floor and the three concentric contact spheres
    fl = ET.Element("geom", dict(name="floor", type="plane", size="1 1 0.01", pos="0 0 0", contype="8", conaffinity="0", condim="6", friction="0.8 0.005 0.0005", solref="0.002 1", rgba="0.6 0.6 0.6 1"))
    world.insert(0, fl)
    for body, nm in (("rotorA", "ball_cap"), ("rotorB", "ball_band"), ("F", "ball_upper")):
        b = Fb if body == "F" else Fb.find(f"body[@name='{body}']")
        b.append(ET.Element("geom", dict(name=nm, type="sphere", size=f"{R_BALL}", contype="0", conaffinity="8", condim="6", friction="0.8 0.005 0.0005", solref="0.002 1", rgba="0.5 0.7 0.9 0.08", group="3")))
    # ---- the four arms
    arm_meta = {}; added_meshes = set(); cad_extra = []
    arm_xml_cache = {}
    for k in range(4):
        g = GROUP[k]
        if g not in arm_xml_cache:
            xml, L0 = MG.build(g, "prop", spin=False, stance=False, write=False)
            arm_xml_cache[g] = (xml, L0)
        xml, L0 = arm_xml_cache[g]
        a = ET.fromstring(xml)
        # meshes (once per group)
        for me in a.find("asset"):
            if me.get("name") not in added_meshes:
                e = ET.SubElement(assets, "mesh", dict(name=me.get("name"), file="../mjcf/arm_meshes/" + me.get("file"), scale=me.get("scale")))
                added_meshes.add(me.get("name"))
        mount = a.find("worldbody/body[@name='mount']")
        joints_before = [e.get("name") for e in a.iter("joint")]
        # default geom attributes of the rev 5 model (contype 0, conaffinity 0, colour)
        for e in a.find("worldbody").iter("geom"):
            if e.get("contype") is None: e.set("contype", "0"); e.set("conaffinity", "0")
            if e.get("rgba") is None: e.set("rgba", "0.82 0.78 0.55 1")
            if e.get("density") is None: e.set("density", "0")
        # CAD masses
        use_ballast = (g == ballast_side and k in (0, 2, 1, 3) and ((ballast_side == "A" and k in (0, 2)) or (ballast_side == "B" and k in (1, 3))))
        T = arm_lumps_by_target(g, ballast_g=ballast_g / 2.0, ballast_on=use_ballast)
        tab = AC.segment_table(g); pins = AC.pins(g)
        # mount
        mI = BM.combine(T["mount"])
        set_inertial(mount, inertial_el(*mI))
        for bname, tgt in [(e.get("name"), e) for e in mount.iter("body")]:
            nm = bname
            if nm.startswith("seg"):
                i = int(nm[3:]); lst = T[nm]
                m_, c_, I_ = BM.combine(lst)
                pin = np.array([pins[i][0], 0.0, pins[i][1]])
                set_inertial(tgt, inertial_el(m_, c_ - pin, I_))
            elif nm.startswith("servo_"):
                # mass and box inertia from the CAD (parts_spec); position and orientation as in the rev 5 model
                sp = [p for p in json.load(open(os.path.join(REV5, "parts_spec.json")))["arms"][g]["parts"] if p["id"] == nm][0]
                sx, sy, sz = sp["size_xyz_mm"]
                I = AM.box_inertia(sp["mass_g"], sx, sy, sz)
                e = ET.Element("inertial", dict(pos="0 0 0", mass=f"{sp['mass_g'] * 1e-3:.9g}", diaginertia=fnum(np.diag(I) * 1e-9)))
                set_inertial(tgt, e)
            elif nm.startswith("bolt_"):
                lt_name = nm[5:]
                base_nm = lt_name[:-1] if lt_name.endswith("n") and lt_name != "L1" and lt_name not in ("L0", "L2") else lt_name
                lump = [o for o in AM.group_lumps(g, "ball") if o["name"] == "lock_bolt_" + lt_name][0]
                bx, bz = [lt for lt in RF.features(g)["info"]["locks"] if lt["name"] == base_nm][0]["bolt"]
                e = ET.Element("inertial", dict(pos=fnum(np.array([0.0, lump["com"][1], 0.0]) * M), mass=f"{lump['mass'] * 1e-3:.9g}", diaginertia="1e-9 1e-9 1e-9"))
                set_inertial(tgt, e)
            elif nm == "winch":
                set_inertial(tgt, ET.Element("inertial", dict(pos="0 0 0", mass="1e-5", diaginertia="1e-12 1e-12 1e-12")))
        # prefix and angle units (degrees -> radians), THEN the mount is turned to the arm azimuth (already radians)
        prefix_arm(a, k)
        mount.set("pos", "0 0 0"); mount.set("euler", f"0 0 {math.radians(90.0 * k):.9g}")
        rotor = Fb.find(f"body[@name='{ROTOR[g]}']")
        rotor.append(mount)
        for sec, dst in (("equality", eq), ("tendon", ten), ("actuator", act), ("sensor", sen)):
            s_ = a.find(sec)
            if s_ is not None:
                for e in list(s_): dst.append(e)
        arm_meta[k] = dict(group=g, rotor=ROTOR[g], joints=[f"a{k}_{j}" for j in joints_before], L0_mm=L0 * 1e3, mount_mass_g=mI[0])
        # CAD side of the arm for the list: everything of the arm lumps (the same lumps), counted again in cad_list()
    # compiler/ option text for the file; remove the model name comment
    base.set("model", "cephalo0_robot")
    ET.indent(base, space="  ")
    xml = ET.tostring(base, encoding="unicode")
    xml = xml.replace("<mujoco model=\"cephalo0_robot\">", "<mujoco model=\"cephalo0_robot\">\n  <!-- generated by robot_mjcf.py: body (body_mjcf.py, ball mode, no arm lumps) + the four rev 5 arm models; do not edit by hand.  SI units, radians. -->", 1)
    path = os.path.join(OUT, "cephalo0_robot.xml")
    if write: open(path, "w").write(xml)
    # ---- the CAD list for the same state: parts of the body in ball mode + the arm lumps (already in the parts list as arm{k}_*) + the tip ballast
    parts = info["parts"]
    items = []
    for p in parts:
        m, c, I, V = p.props(); items.append((m, np.asarray(c, float), np.asarray(I, float)))
    nb = 2
    for k in range(4):
        g = GROUP[k]
        if g == ballast_side and ((g == "A" and k in (0, 2)) or (g == "B" and k in (1, 3))):
            n = AC.arm_params(g)["n_seg"]
            o = [x for x in AM.arm_world(k, "ball") if x["name"] == f"arm{k}_segment_{n - 1}"][0]
            items.append((ballast_g / 2.0, np.asarray(o["com"], float), np.zeros((3, 3))))
            cad_extra.append(dict(arm=k, mass_g=ballast_g / 2.0, com_mm=[float(x) for x in o["com"]]))
    mt, ct, It = BM.combine(items)
    cad = dict(mode="ball", n_parts=len(parts), mass_g=float(mt), cg_mm=[float(x) for x in ct], ballast_g=ballast_g, ballast_side=ballast_side, ballast_lumps=cad_extra,
               arm_mass_g={k: float(sum(o["mass"] for o in AM.arm_world(k, "ball"))) for k in range(4)})
    if write: json.dump(dict(cad=cad, arms=arm_meta), open(os.path.join(OUT, "robot_cad_list.json"), "w"), indent=1)
    return path, cad, arm_meta

def write_names(path):
    import mujoco
    m = mujoco.MjModel.from_xml_path(path)
    def nm(obj, i): return mujoco.mj_id2name(m, obj, i)
    L = ["# Cephalo-0 assembled robot (mjcf/cephalo0_robot.xml): names", "",
         "Generated by robot_mjcf.py from the compiled model.  Arm k (k = 0..3, azimuth 90 k deg) has the prefix `a{k}_`.  Arms 0 and 2 are group A on rotor A (hingeA), arms 1 and 3 are group B on rotor B (hingeB).",
         "All arm joints are at q = 0 in the file: that is the stowed ball-mode pose.  Angles in rad, lengths in m, torques in N m, slide forces in N.",
         "body3: the arms are the rev 6.1 arm models (rev6/phys6/arm_gen.py).  Park pins (new in body3): `slideLB` = the B pin on the fixed body, `slideLA` = the two A seam pins on rotor B (one joint, both pins); q = 0 is engaged (tip in the bush), q = stroke is retracted (8.5 mm B, 18 mm seam).  Contact meshes in mjcf/contact/.", "",
         "## Joints (type, range, what moves it)", "", "| name | type | range | driven by |", "|---|---|---|---|"]
    acts = {}
    for i in range(m.nu):
        acts[nm(mujoco.mjtObj.mjOBJ_JOINT, m.actuator_trnid[i, 0])] = nm(mujoco.mjtObj.mjOBJ_ACTUATOR, i)
    for i in range(m.njnt):
        t = {0: "free", 1: "ball", 2: "slide", 3: "hinge"}[int(m.jnt_type[i])]
        rng = f"{m.jnt_range[i, 0]:.4g} .. {m.jnt_range[i, 1]:.4g}" if m.jnt_limited[i] else "free"
        n_ = nm(mujoco.mjtObj.mjOBJ_JOINT, i)
        drv = acts.get(n_, "passive (spring / stop / load)")
        if n_.endswith("coupler") and "a" == n_[0]: drv = "passive (closed by the equality `coupler_pin`)"
        L.append(f"| {n_} | {t} | {rng} | {drv} |")
    L += ["", "## Actuators", "", "| name | joint / target | ctrl range | meaning |", "|---|---|---|---|"]
    mean = {"winch_motor": "STS3215 winch: voltage command in V (-12..12) -> cord force at the spool radius (DC motor torque-speed model)",
            "crank_motor": "STS3250 leg/exit crank: voltage command in V (-12..12)", "motorA": "RO80 FOC drive of rotor A: duty -1..1", "motorB": "RO80 FOC drive of rotor B: duty -1..1",
            "servoX": "stage X' crank servo: position target in rad", "servoY": "stage Y' crank servo: position target in rad", "pullA": "park pins of rotor A (the two seam pins on rotor B, joint slideLA): +1 retract, -1 engage (down into the lugs of A), about -0.25 = pressed with 5 N through the compliant link; the bistable detent is not modelled", "pullB": "park pin of rotor B (on the fixed body, joint slideLB): +1 retract, -1 engage (up into the bush in the B drum flange), -0.25 = pressed"}
    for i in range(m.nu):
        n_ = nm(mujoco.mjtObj.mjOBJ_ACTUATOR, i); j = nm(mujoco.mjtObj.mjOBJ_JOINT, m.actuator_trnid[i, 0])
        key = n_.split("_", 1)[1] if n_[0] == "a" and n_[1].isdigit() else n_
        me = mean.get(key, "bolt position target in m (0 = bolt in the jaw = locked; stroke = retracted)" if "bolt" in n_ else "")
        L.append(f"| {n_} | {j} | {m.actuator_ctrlrange[i, 0]:.4g} .. {m.actuator_ctrlrange[i, 1]:.4g} | {me} |")
    L += ["", "## Sensors", "", "| name | type | target | dim |", "|---|---|---|---|"]
    tn = {v: k for k, v in mujoco.mjtSensor.__members__.items()} if hasattr(mujoco.mjtSensor, "__members__") else {}
    for i in range(m.nsensor):
        n_ = nm(mujoco.mjtObj.mjOBJ_SENSOR, i)
        ty = mujoco.mjtSensor(m.sensor_type[i]).name.replace("mjSENS_", "").lower()
        L.append(f"| {n_} | {ty} | object id {int(m.sensor_objid[i])} | {int(m.sensor_dim[i])} |")
    L += ["", "## Tendons and equalities", ""]
    for i in range(m.ntendon): L.append(f"- tendon `{nm(mujoco.mjtObj.mjOBJ_TENDON, i)}`: the cord of one arm, one-sided (upper limit = stowed cord length)")
    for i in range(m.neq): L.append(f"- equality `{nm(mujoco.mjtObj.mjOBJ_EQUALITY, i)}`: coupler pin of the crank-rocker (connect)")
    L += ["", f"Model: {m.nbody} bodies, {m.njnt} joints, {m.nu} actuators, {m.nsensor} sensors, {m.ntendon} tendons, {m.neq} equalities, timestep {m.opt.timestep} s."]
    open(os.path.join(OUT, "ROBOT_NAMES.md"), "w").write("\n".join(L) + "\n")

if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    path, cad, meta = build_robot()
    print("wrote", path)
    print(f"CAD list (ball mode, {cad['n_parts']} parts + ballast {cad['ballast_g']:.1f} g on side {cad['ballast_side']}): {cad['mass_g']:.1f} g, CG {np.round(cad['cg_mm'], 3)} mm")
    write_names(path)
    print("wrote", os.path.join(OUT, "ROBOT_NAMES.md"))
