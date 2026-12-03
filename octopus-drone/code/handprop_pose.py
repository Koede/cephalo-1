"""Put the CAD hand into the joint angles the MuJoCo grasp reached and check the true solids against each other and
against the handle.  python3 handprop_pose.py -> handprop_pose.json, renders hp_pose_<handle>.png"""
import json, sys
import numpy as np, mujoco
import handprop as H, scaleblade as S, shovel_bench as B

res = {}
for handle in (sys.argv[1:] or ["round28", "round32", "round38", "oval38x28", "oval28x38", "dgrip28"]):
    out, rec, m = S.run_case(handle, 90, "pull", record=True)
    st = min(rec, key=lambda r: abs(r["t"] - 1.6))
    q = st["q"]
    lag = [float(np.degrees(q[m.joint(f"lag{k}").qposadr[0]])) for k in range(4)]
    curl = [[float(np.degrees(q[m.joint(f"k{k}_{i}").qposadr[0]])) for i in range(1, H.NJ + 1)] for k in range(4)]
    Pp = H.parts()
    A = {"hub": Pp["hub_lower"] + Pp["hub_upper"], "saddle": Pp["saddle"]}
    for k in range(4):
        A[f"grip{k}"] = H.app(Pp["grip"], H.G_frame(k, lag[k]))
        for j, M in enumerate(H.scale_frames(k, lag[k], curl[k])):
            A[f"s{k}_{j + 1}"] = H.app(Pp[f"scale{j + 1:02d}"], M)
    # handle solid in the pod frame: pod z = Z_R + (world z of handle centre - pod z) mirrored (claw points down)
    hc = st["obj"] - st["pod"]                       # world offset; pod frame = Rz(90) @ diag(1,-1,-1)
    Rp = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]]) @ np.diag([1.0, -1, -1])
    c_pod = Rp.T @ hc * 1e3 + np.array([0, 0, H.Z_R])
    ax = Rp.T @ np.array([1.0, 0, 0])
    h = B.HANDLES[handle]
    if h["kind"] == "round":
        hs = H.cyl(c_pod - ax * 60, c_pod + ax * 60, h["r"] * 1e3, 48)
    else:
        a, b = h["a"] * 1e3, h["b"] * 1e3; r = min(a, b)
        side = Rp.T @ np.array([0, 1.0, 0]); up = Rp.T @ np.array([0, 0, 1.0])
        off = (side * (a - r)) if a >= b else (up * (b - r))
        hs = H.cyl(c_pod - off - ax * 60, c_pod - off + ax * 60, r, 40) + H.cyl(c_pod + off - ax * 60, c_pod + off + ax * 60, r, 40)
        hs = hs.hull()
    w = {}
    names = [n for n in A if n[0] == "s" and n[1].isdigit()]
    def upd(key, a, b):
        v = (a ^ b).volume()
        g = -v if v > 1e-3 else a.min_gap(b, 6.0)
        w[key] = round(float(min(w.get(key, 99), g)), 2)
    for i, n1 in enumerate(names):
        k1 = n1[1]
        upd("finger vs hub", A[n1], A["hub"]); upd("finger vs saddle", A[n1], A["saddle"]); upd("finger vs handle", A[n1], hs)
        for n2 in names[i + 1:]:
            if n2[1] != k1:
                upd("finger vs other finger", A[n1], A[n2])
    upd("saddle vs handle", A["saddle"], hs)
    res[handle] = dict(lag=[round(x, 1) for x in lag], curl_sum=[round(sum(c)) for c in curl], pull_mm=out["pull_mm"], gaps=w)
    print(handle, res[handle], flush=True)
json.dump(res, open("handprop_pose.json", "w"), indent=1)
