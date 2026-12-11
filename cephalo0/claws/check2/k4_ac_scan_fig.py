"""Skeptic check2 k4: (1) a_c scan of the 9T sprocket/chain vs the own claw in the closed ball (own CAD), (2) one figure: lever vs pop-out parameter for single-offset and two-set parallelograms on the chosen geometry, plus link buckling margins."""
import os, sys, math, json
sys.dont_write_bytecode = True
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
import numpy as np, manifold3d as mf
src = open("/home/user/cephalo-1/cephalo0/claws/check2/k2_cad_rebuild.py").read().split("W45 = lambda")[0]
exec(src)
W45 = lambda m, k=0: rotz(m, 45 + 90 * k)
out = {}
rows = []
for ac in (17, 19, 20, 21, 22):
    A_C = float(ac)
    claw0, dome0 = build(96)
    E, A, T = pose(0.0); pr = parts(E, A)
    claws = [rotz(claw0, 90 * k) for k in range(4)]
    v = lambda m: float(m.volume()) if not m.is_empty() else 0.0
    w = {n: vol(W45(pr[n][0], 0) ^ claws[0]) for n in ("W", "chain2", "wrist_pin", "link2")}
    nb = {n: sum(vol(W45(pr[n][0], 0) ^ claws[k]) for k in (1, 2, 3)) for n in ("W", "chain2", "wrist_pin", "S2_servo")}
    rows.append((ac, {k: round(x, 2) for k, x in w.items()}, {k: round(x, 2) for k, x in nb.items()}))
    print(ac, rows[-1], flush=True)
out["a_c_scan_own_and_neighbour"] = rows
json.dump(out, open("/home/user/cephalo-1/cephalo0/claws/check2/k4_results.json", "w"), indent=1)
# ---- figure
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
k1 = json.load(open("/home/user/cephalo-1/cephalo0/claws/check2/k1_results.json"))
ts = np.linspace(0, 1, 401)
A_C = 20.0
h1 = []; h2 = []
for t in ts:
    E, A, T = pose(t); h1.append(math.degrees(math.atan2(*(E - P0)[::-1])) % 360); h2.append(math.degrees(math.atan2(*(A - E)[::-1])) % 360)
h1 = np.array(h1); h2 = np.array(h2); S = 16.0
fig, ax = plt.subplots(1, 3, figsize=(16, 4.6))
for h, lab, sig, c in ((h1, "shoulder stage", 9.1, "C0"), (h2, "elbow stage", 115.45, "C3")):
    ax[0].plot(ts, S * np.abs(np.sin(np.radians(h - sig))), c, label=f"{lab}: single offset {S:.0f} mm at {sig:.0f} deg (best)")
ax[0].plot(ts, np.maximum(np.abs(0 * np.sin(np.radians(h1)) - (-S) * np.cos(np.radians(h1))), np.abs(-S * np.sin(np.radians(h1)))), "C2", label="shoulder, two sets 90 deg apart (larger lever)")
ax[0].axhline(S / math.sqrt(2), color="gray", ls=":"); ax[0].set_xlabel("pop-out parameter t"); ax[0].set_ylabel("bar moment arm, mm"); ax[0].legend(fontsize=7); ax[0].set_title("independent recompute, chosen geometry (a_c 20, pin -11.5)\n[calc]")
ax[1].bar(["link 1\n5x14x90", "link 2\n3x12x50"], [k1["link1_Pcr_N"], k1["link2_Pcr_N"]], color=["C0", "C3"], label="Euler Pcr, E=2000 MPa [assumed], pinned-pinned")
ax[1].axhline(k1["link1_compression_N"], color="k", ls="--", label=f"chain tension sum {k1['link1_compression_N']:.0f} N (4 kg, mu 0.4, 20 N slack)")
ax[1].set_ylabel("N"); ax[1].legend(fontsize=7); ax[1].set_title("chain tension is a compression load on the links\n(not checked in the build) [calc]")
ac = [r[0] for r in rows]; ax[2].plot(ac, [r[1]["W"] + r[1]["chain2"] + r[1]["wrist_pin"] for r in rows], "o-", label="own claw: W + chain2 + pin"); ax[2].plot(ac, [r[2]["W"] + r[2]["chain2"] + r[2]["wrist_pin"] for r in rows], "s-", label="neighbour claws")
ax[2].set_xlabel("a_c, mm"); ax[2].set_ylabel("mm3 in closed ball"); ax[2].legend(fontsize=7); ax[2].set_title("own a_c scan (build chose a_c=20)\n[CAD, own rebuild]")
plt.tight_layout(); plt.savefig("/home/user/cephalo-1/cephalo0/claws/check2/k4_fig_levers_buckling_ac.png", dpi=110)
print("fig done")
