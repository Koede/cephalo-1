"""Exports what the arm hardware needs cut out of the body's rotor shells (the change list for the body engineer), in each arm's stowed frame
(x outward, z up, y across, mm; arm 0 of the group sits at the pose where the body part is placed by C.place).
python3 export_body_cutters.py -> body_cutters/body_cutter_{A,B}_arm_frame.stl, body_cutters/body_cutters.json
The same solids are subtracted from the body parts inside rev6_joints.body (rev6_features.apply_body_features); the CAD checks test the result."""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np, trimesh
import rev6_features as RF
import rev6_joints as J0

C = J0.C
OUT = os.path.join(HERE, "body_cutters"); os.makedirs(OUT, exist_ok=True)
info = {}
for g in "AB":
    cut = RF.body_cutter(g, C.P)
    mesh = cut.to_mesh()
    tm = trimesh.Trimesh(mesh.vert_properties[:, :3], mesh.tri_verts, process=False)
    tm.export(os.path.join(OUT, f"body_cutter_{g}_arm_frame.stl"))
    F = RF.features(g)
    gp, gq = F["guide_ground"]
    info[g] = dict(volume_mm3=round(float(cut.volume()), 1), bbox_min=[round(float(v), 2) for v in tm.bounds[0]], bbox_max=[round(float(v), 2) for v in tm.bounds[1]],
                   guide_hole_d2_from_xz=[round(float(gp[0]), 2), round(float(gp[-1]), 2)] if len(gp) >= 2 else None,
                   guide_hole_to_xz=[round(float(gq[0]), 2), round(float(gq[-1]), 2)] if len(gq) >= 2 else None,
                   bolt_bores=[dict(bolt=lt["name"], xz=[round(float(lt["bolt"][0]), 2), round(float(lt["bolt"][1]), 2)], sides_y_sign=list(lt["sides"]), y_ranges=[[40.0, 62.0] if s > 0 else [-62.0, -40.0] for s in lt["sides"]], diameter_mm=RF.BORE_D) for lt in F["info"]["locks"]])
json.dump(info, open(os.path.join(OUT, "body_cutters.json"), "w"), indent=1)
print(json.dumps(info, indent=1))
