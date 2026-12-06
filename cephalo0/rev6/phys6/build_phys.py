"""Cephalo-0 physics: the assembled robot model with BOTH propeller and leg hardware on all four arms.
    python3 build_phys.py            writes mjcf/cephalo0_phys.xml  (about 30 s)

Start: body2/mjcf/cephalo0_robot.xml (body + four rev 5 arms in the propeller-capable model, B without a leg-exit crank).
What this script changes, and why (every change is also listed in cephalo0-physics.md section 2):
  1. The four arm mounts are cut out and rebuilt by arm_gen.py (a copy of rev5/mjcf_gen.py, mode "robot"):
       * group A exit hinge j2: range -134.1 deg (leg end) instead of the propeller pad at -60.1 deg.  The propeller position is held by the bolt L2 in the
         propeller bore (jaw box, 0.3 mm play), as the real hardware does, not by a joint limit.  (rev 5 had the pad as a joint limit in the propeller model.)
       * group B gets its leg-exit crank-rocker (crank and coupler bodies, connect equality) beside the swing hinge, and keeps bolts L0, L0n, L1.
  2. Masses: same CAD lumps as body2/robot_mjcf.py (copied logic).  B crank and coupler are now real bodies of 4.5 g each, so the 9 g lump is not put on the mount.
  3. Contacts: every non-fixed arm segment collides with the floor (feet and knees), friction mu (default 0.6, set at run time).  Nothing else collides.
  4. Rotor motors: ctrl = torque in N m (the FOC / ESC model is in esc.py, not in the XML).
  5. mesh paths absolute; timestep set here.
Nothing in this script sets a joint angle.
"""
import os, sys, math, json, copy
import xml.etree.ElementTree as ET
import numpy as np
PHYS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(PHYS, ".."))
REPO = os.path.abspath(os.path.join(PHYS, "..", ".."))
BODY2 = os.path.join(REPO, "body2"); REV5 = os.path.join(REPO, "rev5"); REV6 = os.path.abspath(os.path.join(PHYS, ".."))
for p in (PHYS, BODY2, REV6):
    if p not in sys.path: sys.path.insert(0, p)
import arm_gen as MG
MG.MESH_DIR = os.path.join(PHYS, "mjcf", "arm_meshes")
import robot_mjcf as RM            # body2 (imports body CAD modules, reads only)
import arm_masses as AM
import arms_common as AC
import rev6_features as RF
import body_mjcf as BM

SRC = os.path.join(BODY2, "mjcf", "cephalo0_robot.xml")
OUT = os.path.join(PHYS, "mjcf", "cephalo0_phys.xml")
GROUP = AM.GROUP; ROTOR = {"A": "rotorA", "B": "rotorB"}
M = 1e-3
DT = 2.0e-4
SLOT = True          # coupler lost motion (0.3 mm), the smallest change that keeps the crank-rocker out of the propeller load path; see cephalo0-physics.md


def arm_lumps(g, ballast_g, ballast_on):
    """as body2 robot_mjcf.arm_lumps_by_target, except that group B's crank and coupler are real bodies now (no 9 g lump on the mount)"""
    L = AM.group_lumps(g, "ball"); n = AC.arm_params(g)["n_seg"]; d = RF.DESIGN[g]; j_exit = d["jl"]
    T = {"mount": [], **{f"seg{i}": [] for i in range(n)}}
    for o in L:
        nm = o["name"]
        if o["kind"] == "segment":
            i = int(nm.split("_")[1]); T["mount" if o["fixed"] else f"seg{i}"].append(RM.lump_tuple(o))
        elif nm.startswith("servo_") or nm.startswith("lock_bolt_"): continue
        elif nm == "winch_spool_and_cord": T["mount"].append(RM.lump_tuple(o))
        elif nm == "crank_and_coupler_links": continue                      # both groups: real crank and coupler bodies
        elif nm in ("stop_pad_and_lever_pin", "lever_pin"): T[f"seg{j_exit}"].append(RM.lump_tuple(o))
        elif nm == "torsion_springs_and_E_clips": T[f"seg{n - 2}"].append(RM.lump_tuple(o))
        else: raise RuntimeError("unplaced hardware lump " + nm)
    if ballast_on and ballast_g > 0:
        o = [x for x in L if x["name"] == f"segment_{n - 1}"][0]
        T[f"seg{n - 1}"].append((ballast_g, np.asarray(o["com"], float), RM.pt_inertia(ballast_g)))
    return T


def build(write=True, dt=DT, out=None):
    ML = json.load(open(BM.KQ_FILE)); ballast_g, ballast_side = ML["ballast_g"], ML["ballast_side"]
    base = ET.parse(SRC).getroot()
    comp = base.find("compiler"); comp.set("meshdir", os.path.join(BODY2, "stl"))
    base.find("option").set("timestep", f"{dt}")
    world = base.find("worldbody"); Fb = world.find("body[@name='F']")
    assets = base.find("asset")
    act, sen, ten, eq = base.find("actuator"), base.find("sensor"), base.find("tendon"), base.find("equality")
    # ---- remove the four old arms (bodies, tendons, equalities, actuators, sensors)
    for rotor in ("rotorA", "rotorB"):
        r = Fb.find(f"body[@name='{rotor}']")
        for b in list(r.findall("body")):
            if b.get("name", "").startswith("a") and b.get("name", "")[1:2].isdigit(): r.remove(b)
    def drop(sec):
        for e in list(sec):
            nm = e.get("name", "")
            if len(nm) > 2 and nm[0] == "a" and nm[1].isdigit() and nm[2] == "_": sec.remove(e)
    for sec in (ten, eq, act, sen): drop(sec)
    for me in list(assets):
        p = me.get("file", "")
        if "arm_meshes" in p: assets.remove(me)
    # ---- rebuild the arms
    added = set(); meta = {}
    cache = {}
    for k in range(4):
        g = GROUP[k]
        if g not in cache: cache[g] = MG.build(g, "robot", spin=False, stance=False, write=False, slot=SLOT)
        xml, L0 = cache[g]
        a = ET.fromstring(xml)
        for me in a.find("asset"):
            if me.get("name") not in added:
                ET.SubElement(assets, "mesh", dict(name=me.get("name"), file=os.path.join(MG.MESH_DIR, me.get("file")), scale=me.get("scale")))
                added.add(me.get("name"))
        mount = a.find("worldbody/body[@name='mount']")
        joints_before = [e.get("name") for e in a.iter("joint")]
        for e in a.find("worldbody").iter("geom"):
            if e.get("contype") is None: e.set("contype", "0"); e.set("conaffinity", "0")
            if e.get("rgba") is None: e.set("rgba", "0.82 0.78 0.55 1")
            if e.get("density") is None: e.set("density", "0")
        use_ballast = (g == ballast_side)
        T = arm_lumps(g, ballast_g / 2.0, use_ballast)
        tab = AC.segment_table(g); pins = AC.pins(g)
        mI = BM.combine(T["mount"]); RM.set_inertial(mount, RM.inertial_el(*mI))
        spec = json.load(open(os.path.join(REV6, "parts_spec.json")))["arms"][g]["parts"]
        for tgt in list(mount.iter("body")):
            nm = tgt.get("name")
            if nm.startswith("seg"):
                i = int(nm[3:]); m_, c_, I_ = BM.combine(T[nm])
                pin = np.array([pins[i][0], 0.0, pins[i][1]])
                RM.set_inertial(tgt, RM.inertial_el(m_, c_ - pin, I_))
                # floor contact for every moving segment (feet and knees); mesh vs plane
                for ge in tgt.findall("geom"):
                    if ge.get("type") == "mesh":
                        ge.set("contype", "0"); ge.set("conaffinity", "8"); ge.set("condim", "3")
                        ge.set("friction", "0.6 0.005 0.0001"); ge.set("solref", "0.003 1"); ge.set("name", f"foot_{k}_{i}")
            elif nm.startswith("servo_"):
                sp = [p for p in spec if p["id"] == nm][0]; sx, sy, sz = sp["size_xyz_mm"]
                I = AM.box_inertia(sp["mass_g"], sx, sy, sz)
                RM.set_inertial(tgt, ET.Element("inertial", dict(pos="0 0 0", mass=f"{sp['mass_g'] * 1e-3:.9g}", diaginertia=RM.fnum(np.diag(I) * 1e-9))))
            elif nm.startswith("bolt_"):
                lt_name = nm[5:]
                base_nm = lt_name[:-1] if lt_name.endswith("n") and lt_name not in ("L0", "L2", "L1") else lt_name
                lump = [o for o in AM.group_lumps(g, "ball") if o["name"] == "lock_bolt_" + lt_name][0]
                RM.set_inertial(tgt, ET.Element("inertial", dict(pos=RM.fnum(np.array([0.0, lump["com"][1], 0.0]) * M), mass=f"{lump['mass'] * 1e-3:.9g}", diaginertia="1e-9 1e-9 1e-9")))
            elif nm == "winch":
                RM.set_inertial(tgt, ET.Element("inertial", dict(pos="0 0 0", mass="1e-5", diaginertia="1e-12 1e-12 1e-12")))
        RM.prefix_arm(a, k)
        mount.set("pos", "0 0 0"); mount.set("euler", f"0 0 {math.radians(90.0 * k):.9g}")
        Fb.find(f"body[@name='{ROTOR[g]}']").append(mount)
        for sec, dst in (("equality", eq), ("tendon", ten), ("actuator", act), ("sensor", sen)):
            s_ = a.find(sec)
            if s_ is not None:
                for e in list(s_): dst.append(e)
        meta[k] = dict(group=g, joints=[f"a{k}_{j}" for j in joints_before], L0_mm=L0 * 1e3)
    # ---- rotor motors: ctrl = torque (N m).  The FOC / ESC model is Python (esc.py)
    for nm in ("motorA", "motorB"):
        e = act.find(f"general[@name='{nm}']")
        e.set("gainprm", "1"); e.set("biasprm", "0 0 0"); e.set("biastype", "none"); e.set("ctrlrange", "-6 6")
    # ---- IMU on the avionics board (z = +92 mm on the fixed body, between the three boards at 85.5 / 96.5 / 107.5 [repo body2])
    ET.SubElement(Fb, "site", dict(name="imu", pos="0 0 0.092", size="0.003"))
    ET.SubElement(sen, "gyro", dict(name="imu_gyro", site="imu"))
    ET.SubElement(sen, "accelerometer", dict(name="imu_acc", site="imu"))
    # ---- test stand: a weld of the fixed body to the world at its start pose, inactive unless a scenario switches it on (S3 "held"); its force is the load cell reading
    eq.append(ET.Element("weld", dict(name="stand", body1="F", active="false", solref="0.004 1")))
    # ---- floor: friction is set at run time; make the floor collide with feet and the three ball spheres
    fl = world.find("geom[@name='floor']"); fl.set("friction", "0.6 0.005 0.0005")
    base.set("model", "cephalo0_phys")
    ET.indent(base, space="  ")
    xml = ET.tostring(base, encoding="unicode")
    if write:
        os.makedirs(os.path.dirname(OUT), exist_ok=True)
        open(out or OUT, "w").write(xml)
        json.dump(meta, open(os.path.join(PHYS, "mjcf", "phys_meta.json"), "w"), indent=1)
    return xml, meta


if __name__ == "__main__":
    import mujoco, time
    if len(sys.argv) > 1 and sys.argv[1] == "noslot":
        SLOT = False; build(out=os.path.join(PHYS, "mjcf", "cephalo0_phys_noslot.xml")); sys.exit(0)
    if len(sys.argv) > 2 and sys.argv[1] == "slot":          # python3 build_phys.py slot <total lost motion mm>   ->  mjcf/cephalo0_phys_slot<mm>.xml  (rev 6: for the coupler play sweep of S2)
        tot = float(sys.argv[2]); MG.SLOT_HALF = tot / 2.0
        build(out=os.path.join(PHYS, "mjcf", "cephalo0_phys_slot%s.xml" % sys.argv[2].replace(".", "p"))); sys.exit(0)
    if len(sys.argv) > 2 and sys.argv[1] == "slotstiff":      # python3 build_phys.py slotstiff <total mm>: same, with a 10 times heavier slot armature and the shortest stable limit time constant (limit stiffness x 100 instead of 0.3 kg / 0.6 ms)
        tot = float(sys.argv[2]); MG.SLOT_HALF = tot / 2.0; MG.SLOT_ARM = 3.0; MG.SLOT_SOLREF = 0.0004
        build(out=os.path.join(PHYS, "mjcf", "cephalo0_phys_stiff%s.xml" % sys.argv[2].replace(".", "p"))); sys.exit(0)
    t0 = time.time()
    xml, meta = build()
    m = mujoco.MjModel.from_xml_path(OUT); d = mujoco.MjData(m); mujoco.mj_forward(m, d)
    mass = float(m.body_subtreemass[0])
    print(f"wrote {OUT}: {m.nbody} bodies, {m.njnt} joints, {m.nu} actuators, {m.nsensor} sensors, {m.ntendon} tendons, {m.neq} equalities, mass {mass*1e3:.1f} g, dt {m.opt.timestep}  ({time.time()-t0:.0f} s)")
