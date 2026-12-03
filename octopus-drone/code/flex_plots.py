"""Charts for the flex-flight study: python3 flex_plots.py -> cephalo1_flex_redundancy.png, cephalo1_flex_envelope.png"""
import json, numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import flex4 as F

R = json.load(open("flex_redundancy_100.json"))["cases"]
groups = {}
for r in R: groups.setdefault((r["edf"], len(r["dead"]), r["block"]), []).append(r)
keys = [k for k in sorted(groups, key=lambda k: (not k[0], k[1], k[2])) if k[1] <= 4 and not (k[0] and k[1] == 0)]
keys = [k for k in keys if max(max(r["best"]) for r in groups[k]) == 2]          # classes where something is still flyable


def lab(k):
    edf, n, b = k
    s = ("EDF out, " if not edf else "")
    if n == 0: return s + "all 8 rotors"
    if n == 1: return s + "1 rotor out"
    how = {1: "none adjacent", 2: "2 adjacent", 3: "3 adjacent", 4: "4 adjacent"}[b]
    return s + f"{n} rotors out, {how}"


fig, axs = plt.subplots(1, 2, figsize=(15, 7.2), sharey=True)
for ax, key, title in ((axs[0], "asis", "Arms stay where they are"), (axs[1], "best", "After re-posing (dead arms tuck, live arms close the gap)")):
    M = np.array([[np.mean([r[key][m] == 2 for r in groups[k]]) for m in range(len(F.ORDER))] for k in keys])
    ax.imshow(M, cmap="Blues", vmin=0, vmax=1, aspect="auto")
    for a in range(M.shape[0]):
        for b in range(M.shape[1]):
            ax.text(b, a, f"{M[a, b] * 100:.0f}", ha="center", va="center", fontsize=9, color="white" if M[a, b] > 0.55 else "#1a1a1a")
    ax.set_xticks(range(len(F.ORDER))); ax.set_xticklabels([n.title() for n in F.ORDER], rotation=40, ha="right", fontsize=9)
    ax.set_title(title, fontsize=12, loc="left")
    ax.set_yticks(range(len(keys))); ax.set_yticklabels([f"{lab(k)}  ({len(groups[k])})" for k in keys], fontsize=9)
    for sp in ax.spines.values(): sp.set_visible(False)
    ax.tick_params(length=0)
fig.suptitle("Cephalo-1 flex flight: % of failure cases in which each mode can still hover with margin\n"
             "(busiest rotor <= 85 % of its ceiling, >= 3 N m roll/pitch authority left; XL claw-props, 2 packs full; static analysis, thrust estimated)",
             fontsize=12, x=0.02, ha="left")
fig.tight_layout(rect=(0, 0, 1, 0.92)); fig.savefig("cephalo1_flex_redundancy.png", dpi=130); plt.close(fig)

E = np.load("flex_envelope.npz"); rs, zs, ok, cap = E["rs"], E["zs"], E["ok"], E["load"]
fig, ax = plt.subplots(figsize=(7.5, 8))
Z = np.where(ok, np.minimum(cap, 28), np.nan)
im = ax.pcolormesh(rs * 1000, zs * 1000, Z, cmap="viridis", vmin=12, vmax=28, shading="nearest")
ax.plot(F.TRACK_PTS[:, 1] * 1000, F.TRACK_PTS[:, 0] * 1000, color="#d1495b", lw=2.5, label="height track used by the modes")
ax.scatter([360], [-100], marker="v", s=90, color="#d1495b", zorder=3, label="'deep' pose (axis leans out 20 deg)")
ax.add_patch(plt.Rectangle((0, 0), 125, 156, color="#bbbbbb")); ax.add_patch(plt.Rectangle((0, -92), 55, 92, color="#777777"))
ax.text(8, 60, "body", fontsize=9); ax.axhline(0, color="#999999", lw=0.6)
ax.set_xlim(0, 620); ax.set_ylim(-160, 520); ax.set_aspect("equal")
ax.set_xlabel("hub radius from the body axis (mm)"); ax.set_ylabel("hub height above the plate underside (mm)")
ax.set_title("Where one arm can hold its rotor with the thrust axis vertical\ncolour = thrust the arm can carry there (N, servos at 0.75 x stall, static)", fontsize=11, loc="left")
fig.colorbar(im, ax=ax, shrink=0.7, label="N"); ax.legend(loc="upper right", fontsize=9, frameon=False)
fig.tight_layout(); fig.savefig("cephalo1_flex_envelope.png", dpi=130)
