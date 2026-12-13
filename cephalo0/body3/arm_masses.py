"""Cephalo-0 body3: the rev 6 arm masses (rev 5 in body2) as real lumps (mass, centre, inertia tensor) for the four arms, in ball mode and in propeller mode.
Reads the rev 5 CAD of record (cephalo0/rev5: arms_common, rev5_joints, parts_spec.json, loads.json) and imports it; nothing in rev5 is edited.

What is in a lump list per arm (all [CAD] volume x density unless tagged):
  segments    solid x PETG 1.27 g/cm3 x 40 % fill [assumed] + steel pins + brass bushes, from rev5 arms_common.segment_table.
              Ball mode: stowed pose.  Propeller mode: every moving segment rotated about its real pin axis by rev5_joints.poses('propeller').
              Group A segments 0 and 1 are FIXED to the cap and are NOT in the rev 5 arm mass of 357.7 g (that number holds the moving segments 2 to 9 only): added here.
  servos      the three pocket servos (STS3215, STS3250, SCS0009) as boxes from parts_spec.json, masses from the repo servo table.
  hardware    winch spool and cord, crank and coupler links, lock bolts, cams, stop pad, lever pin, springs, E-clips: masses from rev5 parts_list.csv [assumed there],
              placed at the part they belong to (spool at the winch servo axis, links at the crank axis, bolts at their bores, rest on the swinging segment).
In propeller mode the crank and coupler stay where the stowed STL puts them (9 g): the crank turns 76 deg in the real linkage; its effect on the rotor inertia is below 0.01 percent.
Frame: world, +z up, arm k at azimuth 90 k deg (arm 0 on +x).  Units: mm, g, g mm2.
"""
import os, sys, json, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from body_params import *                      # puts rev 6 on the path and aliases rev5_joints / rev5_features to rev 6
REV5 = REV6                                    # body3: the arm lumps come from rev 6 (arms_common, parts_spec.json)
import arms_common as AC
import rev5_features as RF

J0 = AC.J0
GROUP = {0: "A", 1: "B", 2: "A", 3: "B"}
# rev 5 parts_list hardware, except the lock bolts (one lump per bolt, below) and the lock cam + housing (3 g in the rev 5 list): body2 draws and weighs
# the cam, housing, bush and lever as rotor parts (body_housings.py), so the 3 g placeholder is NOT counted here again (it would double count 12 g in the robot).
HW_A = [("winch_spool_and_cord", 6.4, "W"), ("crank_and_coupler_links", 9.0, "crankaxis"),
        ("stop_pad_and_lever_pin", 1.0, "seg_exit"), ("torsion_springs_and_E_clips", 2.8, "seg_tail")]
HW_B = [("winch_spool_and_cord", 6.4, "W"), ("crank_and_coupler_links", 9.0, "crankaxis"),
        ("lever_pin", 0.5, "seg_exit"), ("torsion_springs_and_E_clips", 2.2, "seg_tail")]
BOLT_G = 3.0       # g per lock bolt (rev 5 parts_list: Ø4 steel bolt, 3 g)

_CACHE = {}

def rot_y(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])

def rot_z(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])

def box_inertia(m, sx, sy, sz):
    return m / 12.0 * np.diag([sy * sy + sz * sz, sx * sx + sz * sz, sx * sx + sy * sy])

def group_lumps(g, mode):
    """Lumps of one arm of group g in the arm frame (arm 0 pose): list of dict(name, mass, com[3], I[3x3] about com, kind)."""
    key = (g, mode)
    if key in _CACHE: return _CACHE[key]
    Pa = AC.arm_params(g); n = Pa["n_seg"]
    tab = AC.segment_table(g)
    M = J0.poses(mode if mode != "ball" else "ball", Pa)
    out = []
    for i, r in enumerate(tab):
        T = M[i]; R = T[:3, :3]
        com = (T @ np.r_[r["com"], 1.0])[:3]
        I = R @ r["inertia"] @ R.T
        out.append(dict(name=f"segment_{i}", mass=r["mass_g"], com=com, I=I, kind="segment", fixed=(i < RF.DESIGN[g]["fm"])))
    spec = json.load(open(os.path.join(REV5, "parts_spec.json")))["arms"][g]["parts"]
    sv = {}
    for p in spec:
        if p["id"].startswith("servo_"):
            c = np.array(p["center_xyz_mm"]); sx, sy, sz = p["size_xyz_mm"]
            R = rot_y(p["rotation_about_y_deg"])
            I = R @ box_inertia(p["mass_g"], sx, sy, sz) @ R.T
            # parts_spec centre is (x, y, z) with y across the arm
            out.append(dict(name=p["id"], mass=p["mass_g"], com=c, I=I, kind="servo", fixed=True))
            sv[p["id"][6:]] = c
    bolts = {p["id"]: p for p in spec if p["id"].startswith("bolt_")}
    crank = [p for p in spec if p["id"] == "crank"][0]
    where = {"W": sv["W"], "crankaxis": np.array(crank["from_xyz_mm"]),
             }
    # swinging-segment hardware sits on the first swinging segment (exit hinge segment) and the tail segment
    j_exit = RF.DESIGN[g]["jl"]
    for lt in RF.features(g)["info"]["locks"]:                      # one lump per lock bolt, at its real bore, mid-length of the bolt (locked position)
        for sd in lt["sides"]:
            nm = lt["name"] + ("" if sd > 0 or len(lt["sides"]) == 1 else "n")
            bx, bz = lt["bolt"]; ym = sd * (RF.BOLT_TIP_Y[lt["name"]] + 0.5 * RF.BOLT_LEN[lt["name"]])
            out.append(dict(name=f"lock_bolt_{nm}", mass=BOLT_G, com=np.array([bx, ym, bz], float), I=np.zeros((3, 3)), kind="hardware", fixed=True))
    for nm, m, wh in (HW_A if g == "A" else HW_B):
        if wh == "seg_exit": com = [o for o in out if o["name"] == f"segment_{j_exit}"][0]["com"].copy()
        elif wh == "seg_tail": com = [o for o in out if o["name"] == f"segment_{n - 2}"][0]["com"].copy()
        else: com = np.array(where[wh], float).copy()
        out.append(dict(name=nm, mass=m, com=com, I=np.zeros((3, 3)), kind="hardware", fixed=True))
    _CACHE[key] = out
    return out

def arm_world(k, mode):
    """Lumps of arm k in the world frame."""
    g = GROUP[k]; Rz = rot_z(90.0 * k)
    res = []
    for o in group_lumps(g, mode):
        res.append(dict(name=f"arm{k}_{o['name']}", owner=g, mass=o["mass"], com=Rz @ o["com"], I=Rz @ o["I"] @ Rz.T, kind=o["kind"], arm=k, fixed=o["fixed"]))
    return res

def totals(g, mode):
    L = group_lumps(g, mode)
    m = sum(o["mass"] for o in L)
    mov = sum(o["mass"] for o in L if not (o["kind"] == "segment" and o["fixed"]))
    c = sum(o["mass"] * o["com"] for o in L) / m
    return dict(mass_all_g=m, mass_rev5_definition_g=mov, mass_fixed_segments_g=m - mov, com_mm=c.tolist())

if __name__ == "__main__":
    for g in "AB":
        for mode in ("ball", "propeller"):
            t = totals(g, mode)
            print(g, mode, {k: (round(v, 1) if not isinstance(v, list) else [round(x, 1) for x in v]) for k, v in t.items()})
    # blade masses (segments beyond the exit hinge)
    for g in "AB":
        L = group_lumps(g, "propeller"); j = RF.DESIGN[g]["jp"]
        blade = sum(o["mass"] for o in L if o["kind"] == "segment" and int(o["name"].split("_")[1]) > (j if g == "A" else j))
        print(g, "blade (segments beyond the propeller exit hinge) g:", round(blade, 1))
