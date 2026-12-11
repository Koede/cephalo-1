"""Figures from the saved traces.   python3 scen/plots.py [c2 c3 c4 c5 c1]    writes figs/*.png"""
import os, sys, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import TR, FG
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
STATES = ["BOOT", "DISARMED", "BALL", "DEPLOY_PROP", "PROP_READY", "PROP_SPOOL", "PROP_FLY", "PROP_LAND", "SPINDOWN", "PARK", "STOW_PROP", "DEPLOY_LEGS", "LEGS", "STOW_LEGS", "HOLD_FAULT", "KILLED"]
def load(name):
    d = np.load(os.path.join(TR, name + ".npz")); cols = list(d["cols"]); a = d["a"]
    return {c: a[:, i] for i, c in enumerate(cols)}, d
def state_bands(ax, t, st):
    ch = np.where(np.diff(st) != 0)[0] + 1; idx = [0] + list(ch) + [len(t) - 1]
    for i in range(len(idx) - 1):
        ax.axvline(t[idx[i]], color="0.8", lw=0.5)
        ax.text(t[idx[i]], 1.0, STATES[int(st[idx[i]])], transform=ax.get_xaxis_transform(), rotation=90, va="top", ha="right", fontsize=6, color="0.4")

def c2():
    D, _ = load("C2_standup"); t = D["t"]; r = json.load(open(os.path.join(TR, "C2_standup.json")))
    fig, ax = plt.subplots(4, 1, figsize=(9, 10), sharex=True)
    ax[0].plot(t, (D["z"] - 0.15) * 1e3, label="belly height"); ax[0].axhline(45.3, color="r", ls="--", lw=0.8, label="physics S2: 45.3 mm"); ax[0].axhline(50, color="k", ls=":", lw=0.8, label="needed 50 mm"); ax[0].set_ylabel("mm"); ax[0].legend(fontsize=7)
    ax[1].plot(t, D["tilt_deg"]); ax[1].axhline(8, color="k", ls=":", lw=0.8); ax[1].axhline(1.8, color="r", ls="--", lw=0.8); ax[1].set_ylabel("tilt deg (S2 1.8, limit 8)")
    for k in range(4): ax[2].plot(t, D[f"foot{k}"], label=f"foot {k}")
    for v in (24.6, 1.1): ax[2].axhline(v, color="r", ls="--", lw=0.6)
    ax[2].set_ylabel("foot force N (S2 dashed)"); ax[2].legend(fontsize=7, ncol=4)
    for k in range(4): ax[3].plot(t, np.abs(D[f"crankL{k}"]) / 1000 * 4.9, label=f"crank {k}")
    ax[3].axhline(3.70, color="r", ls="--", lw=0.8); ax[3].axhline(3.92, color="k", ls=":", lw=0.8); ax[3].set_ylabel("crank torque N m"); ax[3].set_xlabel("s"); ax[3].legend(fontsize=7, ncol=4)
    state_bands(ax[0], t, D["state"]); fig.suptitle("C2 stand-up and sit-down by the firmware sequencer, " + r["verdict"]); fig.tight_layout(); fig.savefig(os.path.join(FG, "C2_standup.png"), dpi=110); plt.close(fig)

def c3(name="C3_cycle"):
    D, _ = load(name); t = D["t"]; r = json.load(open(os.path.join(TR, name + ".json")))
    fig, ax = plt.subplots(6, 1, figsize=(10, 14), sharex=True)
    ax[0].plot(t, D["z"] - 0.15); ax[0].set_ylabel("belly height m"); ax[1].plot(t, D["tilt_deg"]); ax[1].set_ylabel("tilt deg")
    ax[1].plot(t, np.hypot(D["x"], D["y"]), label="distance from origin m"); ax[1].legend(fontsize=7)
    ax[2].plot(t, np.abs(D["wA"]) * 30 / np.pi, label="rotor A"); ax[2].plot(t, np.abs(D["wB"]) * 30 / np.pi, label="rotor B"); ax[2].set_ylabel("rpm"); ax[2].legend(fontsize=7)
    ax[3].plot(t, D["tqA"], label="torque A"); ax[3].plot(t, D["tqB"], label="torque B"); ax[3].axhline(3.6, color="k", ls=":", lw=0.8); ax[3].axhline(-3.6, color="k", ls=":", lw=0.8); ax[3].set_ylabel("motor torque N m"); ax[3].legend(fontsize=7)
    ax[4].plot(t, D["v_pack"], label="pack terminal V"); ax[4].set_ylabel("V"); a2 = ax[4].twinx(); a2.plot(t, D["i_pack"], color="C3", label="pack current A"); a2.set_ylabel("A", color="C3"); ax[4].axhline(27, color="k", ls=":", lw=0.8)
    ax[5].plot(t, D["steerx"], label="steer x"); ax[5].plot(t, D["steery"], label="steer y"); ax[5].set_ylabel("stage servo deg"); ax[5].legend(fontsize=7); ax[5].set_xlabel("s")
    state_bands(ax[0], t, D["state"]); fig.suptitle(f"{name}: full cycle through the real firmware, buses and power electronics, " + r["verdict"]); fig.tight_layout(); fig.savefig(os.path.join(FG, name + ".png"), dpi=110); plt.close(fig)

def c4():
    import glob
    rows = []
    for f in sorted(glob.glob(os.path.join(TR, "C4_*.json"))):
        r = json.load(open(f)); rows.append(r)
    if not rows: return
    fig, ax = plt.subplots(figsize=(11, 0.55 * len(rows) + 1.5)); ax.axis("off")
    cell = []
    for r in rows:
        o = r["data"].get("obs", {}); st = " > ".join(f"{s}@{t:.2f}" for t, s in o.get("states", [])[:5]); fl = ", ".join(f"{k}@{v:.3f}" for k, v in o.get("faults", {}).items())
        td = o.get("td"); cell.append([r["name"][3:], r["verdict"], fl or "-", st, f"{td['speed']:.2f} m/s" if td else "-"])
    tb = ax.table(cellText=cell, colLabels=["case", "verdict", "faults (s after injection)", "FSM", "impact"], loc="center", cellLoc="left"); tb.auto_set_font_size(False); tb.set_fontsize(7); tb.auto_set_column_width(range(5))
    fig.suptitle("C4 in-flight faults"); fig.tight_layout(); fig.savefig(os.path.join(FG, "C4_faults.png"), dpi=110); plt.close(fig)

if __name__ == "__main__":
    sel = sys.argv[1:] or ["c2", "c3", "c4"]
    for s in sel:
        try: globals()[s]()
        except Exception as e: print("plot", s, "failed:", repr(e))
