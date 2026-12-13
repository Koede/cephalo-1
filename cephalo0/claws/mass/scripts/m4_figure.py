"""Figure for the claw-tetrapod mass and battery study: left mass by category (today vs low / planned / high), right runtime.
Reads results/m1_baseline.json, m2_mass_range.json, m3_battery.json.  Writes figures/claws_mass_runtime.png (matplotlib Agg).
Run: PYTHONDONTWRITEBYTECODE=1 python3 m4_figure.py
"""
import sys, json, os
sys.dont_write_bytecode = True
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

BASE = "/home/user/cephalo-1/cephalo0/claws/mass"
m2 = json.load(open(f"{BASE}/results/m2_mass_range.json"))
m3 = json.load(open(f"{BASE}/results/m3_battery.json"))

def cat(row):
    n = row["item"]
    if row["action"] == "goes away": return "gone with flight (rotors, arms, motors, ESC, rings, park, mast)"
    if "pack" in n or n.startswith("BMS"): return "pack and BMS"
    if any(k in n for k in ("controller", "eye", "rotor boards")): return "boards, eye, servo supply boards"
    if any(k in n for k in ("dome shell", "deck", "ribs", "CG trim", "harness")): return "dome, deck, fixed structure, harness"
    if "CG steering" in n: return "CG steering stage (optional)"
    if "claws" in n: return "4 claws (hollow lunes)"
    if "servos" in n or "locks" in n: return "leg servos and claw locks"
    return "links, joints, dome base, leg wiring"

cats = ["pack and BMS", "boards, eye, servo supply boards", "dome, deck, fixed structure, harness", "CG steering stage (optional)",
        "4 claws (hollow lunes)", "leg servos and claw locks", "links, joints, dome base, leg wiring",
        "gone with flight (rotors, arms, motors, ESC, rings, park, mast)"]
colors = ["#4c78a8", "#72b7b2", "#9d9da1", "#bab0ac", "#e45756", "#f58518", "#eeca3b", "#d8d8d8"]
cols = {"today": "today_g", "low": "low", "planned": "planned", "high": "high"}
data = {c: {k: 0.0 for k in cols} for c in cats}
for r in m2["rows"]:
    c = cat(r)
    for k, f in cols.items():
        data[c][k] += r[f]
# today: the servos, claws etc. rows are 0 today; arm servos are inside "gone"
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14.5, 6.8), gridspec_kw=dict(width_ratios=[1.15, 1]))
labels = ["today\nraw 5.14 kg\n(closed loop 5.42)", "tetrapod LOW\n%.2f kg" % (m2["total_with_margin_g"]["low"] / 1e3),
          "tetrapod PLANNED\n%.2f kg" % (m2["total_with_margin_g"]["planned"] / 1e3), "tetrapod HIGH\n%.2f kg" % (m2["total_with_margin_g"]["high"] / 1e3)]
left = [0, 0, 0, 0]
keys = ["today", "low", "planned", "high"]
for c, col in zip(cats, colors):
    vals = [data[c][k] / 1e3 for k in keys]
    ax1.barh(range(4), vals, left=left, color=col, edgecolor="white", label=c, height=0.62)
    left = [a + b for a, b in zip(left, vals)]
ax1.set_yticks(range(4)); ax1.set_yticklabels(labels, fontsize=9); ax1.invert_yaxis()
ax1.set_xlabel("raw mass, kg (tetrapod labels include the 1.05 / 1.08 margin)")
ax1.set_title("Mass by group: raw sums of the body3 list and of the planning rows\n[CAD] today; [assumed] added rows; [calc] claw shells", fontsize=10)
ax1.legend(fontsize=7.5, loc="upper center", bbox_to_anchor=(0.5, -0.16), ncol=2, frameon=False)
ax1.set_xlim(0, 5.6)

# runtime panel: minutes, log axis, dots (not bars: a log axis has no zero), whiskers 0.5..2 N m, both servo models
g = m3["grid"]
def mins(key, k): return g[key][k]["min_pack_model"]
def mins80(key, k): return g[key][k]["min_80pct"]
off = {"A": -0.12, "B": 0.12}
for model, col, lab in [("A", "#e45756", "A: repo linear current law (conservative)"), ("B", "#4c78a8", "B: copper-loss law (not measured)")]:
    for i, k in enumerate(["stand", "walk"]):
        mid = mins(f"STS3215|1.0|{model}", k)
        lo = mins(f"STS3215|2.0|{model}", k); hi = mins(f"STS3215|0.5|{model}", k)
        x = i + off[model]
        ax2.errorbar(x, mid, yerr=[[mid - lo], [hi - mid]], fmt="o", color=col, ecolor=col, capsize=4, ms=8, lw=1.6, label=lab if i == 0 else None)
        ax2.text(x + (0.06 if model == "B" else -0.06), mid, f"{mid:.0f}", ha="left" if model == "B" else "right", va="center", fontsize=9, color=col)
        ax2.text(x, lo * 0.86, f"{lo:.0f} at 2 N m", ha="center", va="top", fontsize=7, color=col)
        ax2.text(x, hi * 1.06, f"{hi:.0f} at 0.5 N m", ha="center", va="bottom", fontsize=7, color=col)
idle = m3["idle"]["servos_enabled_unloaded"]["min_pack_model"]
ax2.plot([2], [idle], "s", color="#6d6d70", ms=9, label="idle: 12 servos enabled, unloaded, camera off")
ax2.text(2, idle * 1.12, f"{idle:.0f} min = {idle / 60:.1f} h", ha="center", fontsize=9, color="#4a4a4d")
td = m3["today_legs_stand_time"]["min_pack_model"]
ax2.axhline(td, color="#54a24b", ls="--", lw=1.2)
ax2.text(-0.45, td * 1.05, "today's leg mode standing (toggles hold, servos off): %.0f min" % td, ha="left", va="bottom", fontsize=8, color="#3f8a3a")
ax2.set_yscale("log"); ax2.set_ylim(6, 800); ax2.set_xlim(-0.5, 2.5)
ax2.set_xticks([0, 1, 2]); ax2.set_xticklabels(["standing", "slow walk (30 % duty)", "idle"])
ax2.set_ylabel("runtime on the repo pack, min (pack model, 40 mohm, to 26.4 V)")
ax2.set_title("Runtime, 12 STS3215 at 1 N m each; whiskers 2 N m (low) to 0.5 N m (high)\n[calc] repo constants; nothing measured", fontsize=10)
ax2.legend(fontsize=7.5, loc="center right", frameon=False)
ax2.grid(axis="y", which="both", alpha=0.25)
fig.tight_layout()
os.makedirs(f"{BASE}/figures", exist_ok=True)
fig.savefig(f"{BASE}/figures/claws_mass_runtime.png", dpi=130)
print("saved")
