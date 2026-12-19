"""Assembly of the real Pointer Half-Gauntlet: hand, plate group, finger group, module; poses and STL export."""
import json
from exo_core import *
import exo_core as C
import exo_plate as PL
import exo_finger as FG
import exo_module as MD

WRIST = (-108.0, 0.0, -3.0)          # wrist flexion/extension axis (along y), through the carpus (est.)


def hand_parts(index_flex=0.0):
    """hand solids by name: body split at the wrist into hand and forearm, fingers, thumb (index rigid, rotated with the exo finger group)"""
    P = C.hand_part_manifolds()
    out = {}
    body = P["body"]
    xw = WRIST[0]
    out["hand_palm"] = (body ^ box(xw, 20.0, -100, 60, -60, 60), "hand", "skin")
    out["forearm"] = (body ^ box(-300.0, xw, -100, 60, -60, 60), "forearm", "skin")
    out["hand_index"] = (P["index"], "finger", "skin")
    for n in ("middle", "ring", "little", "thumb"):
        out["hand_" + n] = (P[n], "hand", "skin")
    return out


def assembly(flex=0.0, module="driver", s=None, with_hand=True, with_cords=False):
    if s is None:
        s = FG.coupled_s(flex)
    A = {}
    if with_hand:
        A.update(hand_parts())
    A.update(PL.plate_group())
    fg = FG.finger_group(s)
    for n in ("hinge_pin", "hinge_spacer", "bearing_a", "bearing_b", "hinge_shim", "bearing_retainer"):      # pin side of the hinge is fixed to the plate
        m, g, k = fg[n]
        fg[n] = (m, "plate", k)
    A.update(fg)
    A.update(MD.seat_hardware())
    if module:
        A.update(MD.module_group(module, s if module == "driver" else 0.0))
    for n, m in MD.rocker_ring().items():
        A[n] = (m, "hand", "electronics" if "switch" in n else "shell")
    if with_cords:
        for n, m in FG.cords(flex, s).items():
            A[n] = (m, "finger", "cord")
    return A


def posed(A, flex=0.0, wrist=0.0):
    """finger group turns about the MCP axis by flex; hand+plate+finger turn about the wrist by wrist (+ = flexion toward the palm)"""
    out = {}
    for n, (m, g, k) in A.items():
        if g == "finger" and flex:
            m = rot_y(m, flex)
        if wrist and g in ("finger", "hand", "plate"):
            m = rot_y(m, wrist, WRIST)
        out[n] = (m, g, k)
    return out


def export_stl(A, folder):
    os.makedirs(folder, exist_ok=True)
    info = {}
    for n, (m, g, k) in A.items():
        if g in ("hand", "forearm") and k == "skin" or n.startswith("hand_"):
            continue
        me = m.to_mesh()
        V = np.asarray(me.vert_properties)[:, :3]
        F = np.asarray(me.tri_verts)
        trimesh.Trimesh(V, F, process=False).export(os.path.join(folder, n + ".stl"))
        info[n] = dict(group=g, kind=k, volume_mm3=round(vol(m), 1), bbox=[round(float(v), 2) for v in m.bounding_box()])
    return info


if __name__ == "__main__":
    A = assembly(0.0)
    info = export_stl(A, os.path.join(HERE, "stl2"))
    print(len(A), "parts")
