"""Rev 6: rotor inertia and mass of the deployed blades, rev 5 (no cant) against rev 6 (canted exit hinge), from the posed CAD solids.
python3 rev6_inertia.py   (about 1 min; writes rev6_inertia.json)
Method: every segment is posed in the propeller configuration (rev6_joints.poses), its volume moments are taken from the mesh (divergence theorem, exact for the triangle mesh), PETG 1.27 g/cm3 [assumed, rev 5 value],
infill factor 1.0 (solid; the real part is lighter, so absolute values are an upper bound, the ratio rev 6 / rev 5 is what matters).  Inertia about the rotor axis (z of the stowed-frame, through the sphere centre) for ONE arm;
a rotor has two arms of a group, so multiply by 2."""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import rev6_joints as J0
import rev6_features as F
C = J0.C
RHO = 1.27e-3        # g / mm3 [assumed]


def mesh_props(m):
    me = m.to_mesh(); V = np.asarray(me.vert_properties)[:, :3].astype(float); T = np.asarray(me.tri_verts).astype(int)
    a, b, c = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]
    vol6 = np.einsum("ij,ij->i", a, np.cross(b, c))
    vol = vol6.sum() / 6.0
    # second moments of a closed triangle mesh: sum over the tetrahedra (0, a, b, c): integral x_i x_j dV = D / 120 * (a_i a_j + b_i b_j + c_i c_j + (a_i + b_i + c_i)(a_j + b_j + c_j)), D = a . (b x c)
    f = lambda i, j: (vol6 / 120.0 * (a[:, i] * a[:, j] + b[:, i] * b[:, j] + c[:, i] * c[:, j] + (a[:, i] + b[:, i] + c[:, i]) * (a[:, j] + b[:, j] + c[:, j]))).sum()
    first = (vol6[:, None] * (a + b + c)).sum(0) / 24.0
    return vol, first, f(0, 0), f(1, 1)


def group_inertia(g, cants, mode="propeller"):
    J0.configure(*cants)
    Pa = F.Pa_of(g); segs = J0.build_group(Pa)[0]; Ms = J0.poses(mode, Pa)
    vol = 0.0; first = np.zeros(3); Ixx = 0.0; Iyy = 0.0
    for i, s_ in enumerate(segs):
        v, f1, xx, yy = mesh_props(s_.transform(Ms[i][:3]))
        vol += v; first += f1; Ixx += xx; Iyy += yy
    mass = vol * RHO                                  # g
    I_zz = (Ixx + Iyy) * RHO * 1e-9                    # g mm2 -> kg m2:  1 g = 1e-3 kg, 1 mm2 = 1e-6 m2
    return dict(volume_mm3=round(vol, 0), mass_g=round(mass, 1), cg_mm=[round(x / vol, 1) for x in first], I_rotor_axis_kgm2=I_zz)


if __name__ == "__main__":
    cfg = json.load(open(os.path.join(HERE, "rev6_config.json")))
    out = {}
    for g in "AB":
        r5 = group_inertia(g, (0.0, 0.0)); r6 = group_inertia(g, (cfg["cant_A"], cfg["cant_B"]))
        out[g] = dict(rev5=r5, rev6=r6, ratio_I=r6["I_rotor_axis_kgm2"] / r5["I_rotor_axis_kgm2"], ratio_mass=r6["mass_g"] / r5["mass_g"])
        print(f"group {g}: rev 5 mass {r5['mass_g']} g, I {r5['I_rotor_axis_kgm2']:.5f} kg m2 per arm; rev 6 mass {r6['mass_g']} g, I {r6['I_rotor_axis_kgm2']:.5f}; ratio I {out[g]['ratio_I']:.3f}, mass {out[g]['ratio_mass']:.3f}  [CAD, PETG 1.27 g/cm3 solid, assumed]")
    J0.configure(cfg["cant_A"], cfg["cant_B"])
    json.dump(out, open(os.path.join(HERE, "rev6_inertia.json"), "w"), indent=1)
