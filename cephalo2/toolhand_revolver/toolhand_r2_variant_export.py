"""Export one R2 variant's meshes (for the minimisation mockups).  R2_OVERRIDE='{"n":4,...}' python3 toolhand_r2_variant_export.py NAME [sel s]
Writes scratch npz: part -> (vertices, faces) in the tool-hand frame, plus mass and basic extents.  Variants are study geometry only."""
import sys, os, json
import numpy as np
import toolhand_r2_cad as C
name = sys.argv[1]; sel = int(sys.argv[2]) if len(sys.argv) > 2 else 0; s = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
A = C.assembly(sel=sel, s=s); out = {}
for n, (m, g) in A.items():
    me = m.to_mesh(); out[n + "__v"] = np.asarray(me.vert_properties)[:, :3].astype(np.float32); out[n + "__f"] = np.asarray(me.tri_verts).astype(np.int32)
tab = C.part_table(); mass = sum(r["mass_g"] for r in tab); printed = sum(r["mass_g"] for r in tab if r["kind"] == "print")
byname = {r["part"]: r["mass_g"] for r in tab}
allv = np.vstack([out[k] for k in out if k.endswith("__v")])
meta = dict(mass=mass, printed=printed, byname=byname, E=C.E, rmax=float(np.hypot(allv[:, 0], allv[:, 1]).max()), ztop=float(allv[:, 2].max()), n=C.P["n"], motors=len(C.MOTOR_ANG))
dst = os.environ.get("R2_OUT", ".")
np.savez_compressed(os.path.join(dst, "variant_%s.npz" % name), meta=json.dumps(meta), **out)
print(name, meta)
