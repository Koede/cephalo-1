"""leg_cad5 z12: bake the round-3 Cephalo-3 leg (all 41 poses, closed ball -> stance) into a compact JSON for a three.js viewer.  [CAD manifold3d]
Run:  ZV=10 N1=40 N2=28 python3 z12_export3d.py <out.json>
One leg is exported in world coordinates (leg 0 at azimuth 45 deg); the viewer repeats it at +90 deg steps.  The dome carries the relief cuts of all four legs, the lunes (claws) carry the own-groove and neighbour-window relief,
exactly the solids the collision checks use.  Vertices are int16 at 0.04 mm, faces uint16, base64."""
import sys, os, json, base64
os.environ.setdefault("ZV", "10"); os.environ.setdefault("N1", "40"); os.environ.setdefault("N2", "28")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from z0_lib import *

OUT = sys.argv[1] if len(sys.argv) > 1 else "model3d.json"
NF = int(os.environ.get("NF", "41")); Q = 0.04
geo = dict(GEO_NEW, a_c=30.0); ly = layers(8.61, 9.0)
def defl(C, ds): h = C / 2; return math.sqrt((h + ds / 2) ** 2 - h ** 2)
TENS = dict(s1=(defl(L1_NEW, 0.45 / 2),) * 2, s2=(defl(L2_NEW, 0.45 / 2),) * 2)
ENV = Env3(DP_NEW, geo, ly, tens=TENS, lock=dict(which=("shoulder", "elbow")), label="export")

def mesh_of(m):
    me = m.to_mesh(); V = np.asarray(me.vert_properties)[:, :3].astype(float); T = np.asarray(me.tri_verts).astype(np.uint32)
    return V, T
def b64(a): return base64.b64encode(np.ascontiguousarray(a).tobytes()).decode()
def qv(V): return np.round(V / Q).astype("<i2")
def pack(m): V, T = mesh_of(m); return dict(v=b64(qv(V)), f=b64(T.astype("<u2")), nv=int(len(V)), nt=int(len(T)))

rd, ro, rn = build_relief(ENV)
dome_cut = union([rotz(rd, 90.0 * k) for k in range(4)]); dome = ENV.dome - dome_cut
claw = ENV.claw0 - (ro + rn)
print("dome tri", dome.num_tri(), "claw tri", claw.num_tri(), "relief vol", round(vol(dome_cut), 1), round(vol(ro + rn), 1), flush=True)
cV, _ = mesh_of(claw); claw_minz = float(cV[:, 2].min())

ts = np.linspace(0.0, 1.0, NF); frames = []; meta_frames = []
for t in ts:
    k, sol = ENV.sol(float(t))
    fr = {n: mesh_of(to_world(m, 0)) + (g,) for n, (m, g) in sol.items()}
    frames.append(fr)
    du, dz = float(k["du"]), float(k["dz"])
    meta_frames.append(dict(t=float(t), du=du, dz=dz, h1=float(k["h1"]), h2=float(k["h2"]), zoff=-(claw_minz + dz),
                            claw_off=[du * math.cos(math.radians(45)), du * math.sin(math.radians(45)), dz]))
names = list(frames[0].keys())
out = dict(Q=Q, ts=[float(x) for x in ts], frames=meta_frames, dome=pack(dome), claw=pack(claw), parts={})
static_n = 0; moving_n = 0; bytes_est = 0
for n in names:
    g = frames[0][n][2]; Vs = [frames[i][n][0] for i in range(NF)]; Ts = [frames[i][n][1] for i in range(NF)]
    same_topo = all(len(V) == len(Vs[0]) and np.array_equal(T, Ts[0]) for V, T in zip(Vs, Ts))
    static = same_topo and all(np.allclose(V, Vs[0], atol=1e-6) for V in Vs)
    if static:
        out["parts"][n] = dict(g=g, kind="static", v=b64(qv(Vs[0])), f=b64(Ts[0].astype("<u2"))); static_n += 1; bytes_est += len(Vs[0]) * 6 + len(Ts[0]) * 6
    elif same_topo:
        out["parts"][n] = dict(g=g, kind="morph", vs=[b64(qv(V)) for V in Vs], f=b64(Ts[0].astype("<u2"))); moving_n += 1; bytes_est += NF * len(Vs[0]) * 6 + len(Ts[0]) * 6
    else:
        out["parts"][n] = dict(g=g, kind="swap", vs=[b64(qv(V)) for V in Vs], fs=[b64(T.astype("<u2")) for T in Ts]); moving_n += 1
        bytes_est += sum(len(V) * 6 + len(T) * 6 for V, T in zip(Vs, Ts))
    print(f"{n:24s} {g:5s} {out['parts'][n]['kind']:6s} v0={len(Vs[0])}", flush=True)
sm = ENV.ball
out["meta"] = dict(NF=NF, Z=int(os.environ["ZV"]), links=(int(os.environ["N1"]), int(os.environ["N2"])), ball_R=float(R), est_bytes=bytes_est, zoff0=meta_frames[0]["zoff"], zoff1=meta_frames[-1]["zoff"],
                   claw_minz=claw_minz, foot_radius=float(meta_frames[-1]["du"]))
json.dump(out, open(OUT, "w"), separators=(",", ":"))
print("static", static_n, "moving", moving_n, "est MB", round(bytes_est * 1.34 / 1e6, 2), "file MB", round(os.path.getsize(OUT) / 1e6, 2))
print("zoff t=0", meta_frames[0]["zoff"], "t=1", meta_frames[-1]["zoff"], "monotone:", all(meta_frames[i + 1]["zoff"] >= meta_frames[i]["zoff"] - 1e-9 for i in range(NF - 1)))
