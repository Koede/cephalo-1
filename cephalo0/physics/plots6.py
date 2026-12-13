"""Stage 6 figures (PNG) from the results.   python3 plots6.py   (about 30 s).  Missing inputs are skipped.
figs/S6_thrust_table.png   thrust against rotor speed, tolerance band (aero_tables.py)
figs/S6_aero_sens.png      static hover trim for the aero cases and the closed-loop outcome (run_sens.py)
figs/S6_gains.png          take-off and hold traces for the controller sets
figs/S6_policies.png       ESC A loss at hover, policies a, b, c1, c2, d
figs/S6_headroom.png       rotor torque headroom and the options
Colours as plots.py: blue, orange, aqua, yellow; thin lines, no decoration."""
import os, math, json, glob
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
PHYS = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.join(PHYS, "out"); TR = os.path.join(PHYS, "traces"); FIG = os.path.join(PHYS, "figs"); os.makedirs(FIG, exist_ok=True)
COL = ["#257de0", "#f47230", "#00b894", "#f2a600", "#7a5af8"]; INK = "#191919"; INK2 = "#666666"; GRID = "#e7e7e7"; AX = "#c2c2c2"
plt.rcParams.update({"font.size": 9, "axes.edgecolor": AX, "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2, "axes.titlecolor": INK, "axes.titlesize": 10, "axes.titlelocation": "left", "figure.dpi": 120})
RPM = 30.0 / math.pi


def J(p):
    f = os.path.join(OUT, p)
    return json.load(open(f)) if os.path.exists(f) else None


def N(p):
    f = os.path.join(TR, p)
    return np.load(f) if os.path.exists(f) else None


def style(ax, xl=None, yl=None, title=None):
    ax.grid(True, color=GRID, lw=0.6); ax.set_axisbelow(True)
    for s in ("top", "right"): ax.spines[s].set_visible(False)
    if xl: ax.set_xlabel(xl)
    if yl: ax.set_ylabel(yl)
    if title: ax.set_title(title)


def fig_thrust():
    t = J("thrust_table.json")
    if not t: return
    W = 51.61
    r = np.array([x["rpm_A"] for x in t]); rb = np.array([x["rpm_B"] for x in t])
    fig, ax = plt.subplots(1, 2, figsize=(9.5, 3.8))
    ax[0].plot(r, [x["A_alone"]["T"] for x in t], color=COL[0], label="rotor A alone"); ax[0].plot(rb, [x["B_alone"]["T"] for x in t], color=COL[1], label="rotor B alone (own rpm axis)")
    ax[0].plot(r, [x["pair"]["T_A"] for x in t], color=COL[0], ls="--", label="rotor A in the wake of B (kappa 0.7)")
    ax[0].set_ylabel("thrust (N)"); style(ax[0], "rotor speed (rpm)", None, "Thrust against speed, free air [sim]"); ax[0].legend(frameon=False, fontsize=8)
    ax[1].plot(r, [x["pair"]["T_total"] for x in t], color=COL[2], label="pair total, B at 1.175 x A speed")
    ax[1].axhline(W, color=INK2, lw=0.8); ax[1].text(r[0], W + 1.0, "weight 51.6 N", color=INK2, fontsize=8)
    for tol, ls in ((0.05, ":"), (-0.05, ":")): ax[1].plot(r, [x["pair"]["T_total"] * (1 + tol) for x in t], color=COL[2], lw=0.8, ls=ls)
    ax[1].set_ylabel("thrust (N)"); style(ax[1], "rotor A speed (rpm)", None, "Pair thrust with a +-5 % band [sim]"); ax[1].legend(frameon=False, fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(FIG, "S6_thrust_table.png")); plt.close(fig)


def fig_aero():
    d = J("aero_trim_sens.json")
    if not d: return
    names = [k for k, v in d.items() if isinstance(v, dict) and "rpm_A" in v]
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.2))
    y = np.arange(len(names))
    ax[0].barh(y - 0.2, [d[k]["rpm_A"] for k in names], 0.4, color=COL[0], label="A"); ax[0].barh(y + 0.2, [d[k]["rpm_B"] for k in names], 0.4, color=COL[1], label="B")
    ax[0].set_yticks(y); ax[0].set_yticklabels(names, fontsize=8); ax[0].invert_yaxis(); style(ax[0], "hover rpm, free air, 5.26 kg", None, "Static hover trim [sim]"); ax[0].legend(frameon=False, fontsize=8)
    ax[1].barh(y, [100 * d[k]["torque_frac_of_3p6"] for k in names], 0.5, color=COL[3]); ax[1].axvline(80, color=INK2, lw=0.8); ax[1].text(80.5, -0.6, "80 %", color=INK2, fontsize=8)
    ax[1].axvline(100, color="#c0392b", lw=0.8); ax[1].set_yticks(y); ax[1].set_yticklabels([]); ax[1].invert_yaxis(); style(ax[1], "torque per rotor, % of the 3.6 N m ESC limit", None, "Hover torque and closed-loop cup take-off (delivered controller) [sim]")
    sens = J("aero_sens.json") or {}
    for i, k in enumerate(names):
        c = (sens.get(k) or {}).get("closed_loop_cmd")
        if k == "nominal":
            nom = J("ctl/cmdnom/S4_takeoff_cup.json")
            if nom: c = dict(hold8_tilt_deg=nom["hover_last8"]["tilt_max_deg"])
        if c: ax[1].text(100 * d[k]["torque_frac_of_3p6"] + 1.5, i, "flies" if c["hold8_tilt_deg"] < 20 else "LOST", va="center", fontsize=8, color=INK if c["hold8_tilt_deg"] < 20 else "#c0392b")
        else: ax[1].text(100 * d[k]["torque_frac_of_3p6"] + 1.5, i, "not flown", va="center", fontsize=7, color=INK2)
    fig.tight_layout(); fig.savefig(os.path.join(FIG, "S6_aero_sens.png")); plt.close(fig)


def fig_gains():
    sets = [("refcmd", "0.25 / 0.1"), ("midcmd", "0.35 / 0.14"), ("cmdnom", "0.5 / 0.2 (delivered)")]      # all with KGYRO_CMD 1
    fig, ax = plt.subplots(3, 1, figsize=(8.5, 7.5), sharex=True)
    for i, (s, lab) in enumerate(sets):
        d = N(f"ctl/{s}/takeoff_cup.npz")
        if d is None: continue
        t = d["t"] - d["t"][0]
        ax[0].plot(t, np.hypot(d["x"], d["y"]), color=COL[i], label=lab); ax[1].plot(t, d["tilt_deg"], color=COL[i]); ax[2].plot(t, d["z"] - 0.15, color=COL[i])
    ax[0].set_ylabel("distance from start (m)"); ax[1].set_ylabel("tilt (deg)"); ax[2].set_ylabel("belly height (m)")
    style(ax[0], None, None, "Cup take-off, three gain sets, seed 1 [sim]"); style(ax[1]); style(ax[2], "time (s)"); ax[0].legend(frameon=False, fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(FIG, "S6_gains.png")); plt.close(fig)


def fig_policies():
    fig, ax = plt.subplots(2, 1, figsize=(8.5, 6.2), sharex=True); any_ = False
    for i, pol in enumerate(("a", "b", "c1", "c2", "d")):
        d = N(f"ctl/final_pol/S7_F3pol_{pol}_A.npz")
        if d is None: continue
        any_ = True
        t = d["t"] - d["t"][0]; m = t >= 2.8
        ax[0].plot(t[m] - 3.0, d["z"][m] - 0.15, color=COL[i % 5], label=f"policy {pol}")
        ax[1].plot(t[m] - 3.0, d["wz"][m] if "wz" in d else np.zeros(m.sum()), color=COL[i % 5])
    if not any_: plt.close(fig); return
    ax[0].set_ylabel("belly height (m)"); ax[1].set_ylabel("body yaw rate (rad/s)"); style(ax[0], None, None, "ESC A dead from t = 0 at hover, policies [sim]"); style(ax[1], "time after the fault (s)"); ax[0].legend(frameon=False, fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(FIG, "S6_policies.png")); plt.close(fig)


def fig_headroom():
    d = J("torque_headroom.json")
    if not d: return
    fig, ax = plt.subplots(1, 2, figsize=(11.5, 5.0))
    y = np.arange(len(d)); lab = [r["label"][:46] for r in d]
    ax[0].barh(y, [100 * r["frac_of_limit"] for r in d], 0.5, color=COL[3]); ax[0].axvline(80, color=INK2, lw=0.8); ax[0].axvline(100, color="#c0392b", lw=0.8)
    ax[0].set_yticks(y); ax[0].set_yticklabels(lab, fontsize=7); ax[0].invert_yaxis(); style(ax[0], "hover torque, % of the limit of that option", None, "Rotor torque at hover [sim]")
    ax[1].barh(y, [100 * r["thrust_margin"] for r in d], 0.5, color=COL[2]); ax[1].axvline(30, color=INK2, lw=0.8); ax[1].set_yticks(y); ax[1].set_yticklabels([]); ax[1].invert_yaxis()
    style(ax[1], "thrust margin at the torque limit (%)", None, "Thrust left above the weight [sim]")
    fig.tight_layout(); fig.savefig(os.path.join(FIG, "S6_headroom.png")); plt.close(fig)


if __name__ == "__main__":
    for f in (fig_thrust, fig_aero, fig_gains, fig_policies, fig_headroom):
        try: f(); print("ok", f.__name__)
        except Exception as e: print("FAILED", f.__name__, repr(e))
