"""Figures (PNG) from the traces.  Stage 6: PLOT_TR=ctl/cmdnom (a sub-folder of traces/) reads the S4 and S5 traces of a controller set; the figures of missing traces are skipped.   python3 plots.py   (about 40 s).  Missing traces are skipped.  Colours: the four-slot categorical order blue, orange, aqua, yellow (validated, light surface); every line is labelled at its end and in a legend."""
import os, math, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
PHYS = os.path.dirname(os.path.abspath(__file__)); TR = os.path.join(PHYS, "traces", os.environ.get("PLOT_TR", "")); FIG = os.path.join(PHYS, "figs"); os.makedirs(FIG, exist_ok=True)
COL = ["#257de0", "#f47230", "#00b894", "#f2a600"]; INK = "#191919"; INK2 = "#666666"; GRID = "#e7e7e7"; AX = "#c2c2c2"
RPM = 30.0 / math.pi
plt.rcParams.update({"font.size": 9, "axes.edgecolor": AX, "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2, "axes.titlecolor": INK, "axes.titlesize": 10, "axes.titlelocation": "left", "legend.frameon": False, "figure.facecolor": "white", "axes.facecolor": "white"})


def load(name):
    p = os.path.join(TR, name + ".npz")
    return np.load(p) if os.path.exists(p) else None


def panel(ax, series, ylabel, title=None, t0=None, hline=None):
    """series: list of (t, y, label).  Thin lines, a legend, a label at the end of each line."""
    for i, (t, y, lab) in enumerate(series):
        c = COL[i % 4]
        ax.plot(t, y, color=c, lw=1.4, label=lab)
    ax.set_ylabel(ylabel); ax.grid(True, color=GRID, lw=0.6); ax.set_axisbelow(True)
    for s in ("top", "right"): ax.spines[s].set_visible(False)
    if title: ax.set_title(title)
    if hline is not None:
        for h, lab in hline: ax.axhline(h, color=INK2, lw=0.8, ls=(0, (4, 3))); ax.text(ax.get_xlim()[0], h, " " + lab, color=INK2, va="bottom", fontsize=8)
    if len(series) > 1: ax.legend(loc="best", fontsize=8, ncol=min(len(series), 4))


def save(fig, name):
    fig.tight_layout(); fig.savefig(os.path.join(FIG, name), dpi=130); plt.close(fig); print("wrote", name)


def s2():
    z = {v: load(f"S2_{v}") for v in ("sync", "B_lead1.0", "A_first")}
    if z["sync"] is None: return
    fig, ax = plt.subplots(3, 1, figsize=(8, 8.5), sharex=False)
    panel(ax[0], [(d["t"], (d["z"] - 0.15) * 1e3, lab) for lab, d in (("all four arms in step (sync)", z["sync"]), ("B arms 1 s ahead", z["B_lead1.0"]), ("A arms only first", z["A_first"])) if d is not None], "belly lift, mm", "S2 stand-up: height of the body above its ball-mode rest height, mu 0.6, 5.26 kg", hline=[(50.0, "criterion 50 mm")])
    d = z["sync"]
    panel(ax[1], [(d["t"], d[f"a{k}_foot_F"], f"foot of arm {k} ({'A' if k % 2 == 0 else 'B'} group)") for k in range(4)], "foot force, N", "S2 foot loads (sync): the A legs carry the weight")
    panel(ax[2], [(d["t"], np.abs(d[f"a{k}_crank_load"]) * 4.9 / 1000.0, f"crank torque, arm {k}") for k in range(4)], "crank servo torque, N m", "S2 crank servo torque (STS3250 stall 4.9 N m)", hline=[(4.9, "stall")])
    ax[2].set_xlabel("time, s")
    save(fig, "S2_standup.png")


def s3():
    d = load("S3_deploy")
    if d is None: return
    fig, ax = plt.subplots(4, 1, figsize=(8, 10.5))
    panel(ax[0], [(d["t"], np.abs(d["wA"]) * RPM, "rotor A"), (d["t"], np.abs(d["wB"]) * RPM, "rotor B")], "rotor speed, rpm", "S3 deploy: spool to 200 rpm, cord payout, spool to hover speed (1625 / 1878 rpm)")
    panel(ax[1], [(d["t"], np.abs(d["tauA"]), "torque A"), (d["t"], np.abs(d["tauB"]), "torque B"), (d["t"], d["ibusA"] + d["ibusB"], "bus current, A (ESCs)")], "N m, A", "ESC torque and bus current", hline=[(3.6, "ESC torque limit 3.6 N m")])
    panel(ax[2], [(d["t"], d["a0_q2"], "A exit hinge, arm 0"), (d["t"], d["a0_q3"], "A blade joint j3, arm 0"), (d["t"], d["a1_q1"], "B swing hinge, arm 1"), (d["t"], d["a1_q2"], "B blade joint j2, arm 1")], "joint angle, deg", "arm joints (from the actuators, nothing posed)")
    panel(ax[3], [(d["t"], d[f"a{k}_cord_T"], f"cord tension, arm {k}") for k in range(4)], "cord tension, N", "cord load")
    ax[3].set_xlabel("time, s")
    save(fig, "S3_deploy.png")


def s4():
    d = load("takeoff_cup")
    if d is not None:
        fig, ax = plt.subplots(4, 1, figsize=(8, 10.5))
        panel(ax[0], [(d["t"], d["z"] - 0.15, "belly height, m")], "m", "S4/S5 take-off from the launch cup, then hover (controller v2 in the loop)")
        panel(ax[1], [(d["t"], d["x"], "x, m"), (d["t"], d["y"], "y, m"), (d["t"], d["tilt_deg"] / 10.0, "tilt, deg / 10")], "m, deg/10", "position and tilt")
        panel(ax[2], [(d["t"], np.abs(d["wA"]) * RPM, "rotor A rpm"), (d["t"], np.abs(d["wB"]) * RPM, "rotor B rpm")], "rpm", "rotor speeds")
        panel(ax[3], [(d["t"], np.abs(d["tauA"]), "torque A"), (d["t"], np.abs(d["tauB"]), "torque B"), (d["t"], np.abs(d["steerx"]) / 49.6 * 3.6, "stage X travel (x 3.6 N m = full)"), (d["t"], np.abs(d["steery"]) / 49.6 * 3.6, "stage Y travel (x 3.6 N m = full)")], "N m", "ESC torque and steering stage use")
        ax[3].set_xlabel("time, s")
        save(fig, "S4_takeoff_cup.png")
    runs = [("S4_hold", "hold"), ("S4_impulse", "tap")]
    fig, ax = plt.subplots(3, 1, figsize=(8, 8))
    for i, (nm, lab) in enumerate(runs):
        r = load(nm)
        if r is None: continue
        ax[0].plot(r["t"] - r["t"][0], np.hypot(r["x"], r["y"]), color=COL[i], lw=1.4, label=lab)
        ax[1].plot(r["t"] - r["t"][0], r["tilt_deg"], color=COL[i], lw=1.4, label=lab)
        ax[2].plot(r["t"] - r["t"][0], np.maximum(np.abs(r["steerx"]), np.abs(r["steery"])) / 49.6 * 100, color=COL[i], lw=1.4, label=lab)
    for a, yl, ti in zip(ax, ("horizontal offset, m", "tilt, deg", "stage travel, %"), ("S4 hold and tap: offset from the set-point", "tilt", "steering stage use")):
        a.set_ylabel(yl); a.set_title(ti); a.grid(True, color=GRID, lw=0.6); a.legend(fontsize=8)
        for s in ("top", "right"): a.spines[s].set_visible(False)
    ax[2].set_xlabel("time, s"); save(fig, "S4_hold_tap.png")
    fig, ax = plt.subplots(3, 1, figsize=(8, 8))
    ok = False
    for i, u in enumerate(("0.3", "1.0")):
        r = load(f"S4_draught_{u}")
        if r is None: continue
        ok = True; t = r["t"] - r["t"][0]
        ax[0].plot(t, np.hypot(r["x"], r["y"]), color=COL[i], lw=1.4, label=f"draught {u} m/s from 3 s")
        ax[1].plot(t, r["tilt_deg"], color=COL[i], lw=1.4, label=f"draught {u} m/s")
        ax[2].plot(t, np.maximum(np.abs(r["steerx"]), np.abs(r["steery"])) / 49.6 * 100, color=COL[i], lw=1.4, label=f"draught {u} m/s")
    if ok:
        for a, yl in zip(ax, ("horizontal offset, m", "tilt, deg", "stage travel, %")):
            a.set_ylabel(yl); a.grid(True, color=GRID, lw=0.6); a.legend(fontsize=8)
            for s in ("top", "right"): a.spines[s].set_visible(False)
        ax[0].set_title("S4 draught"); ax[2].set_xlabel("time, s"); save(fig, "S4_draught.png")
    else: plt.close(fig)


def s5_s7():
    for nm, title in (("S5_landing_bare", "bare floor mu 0.6"), ("S5_landing_bowl", "landing bowl mu 0.6"), ("S5_landing_cup", "launch cup mu 0.6"), ("S5_landing_bare_slick", "bare floor mu 0.05"), ("S5_landing_bowl_slick", "landing bowl mu 0.05")):
        pass
    land = [(n, t) for n, t in (("S5_landing_bare", "flat floor, mu 0.6"), ("S5_landing_cup", "launch cup (lands beside it), mu 0.6"), ("S5_landing_bowl", "bowl, hover point 0.19 m off its centre"), ("S5_landing_bowl_centred", "bowl centred under the hover point")) if load(n) is not None]
    if land:
        fig, ax = plt.subplots(3, 1, figsize=(8, 8))
        for i, (n, t) in enumerate(land):
            r = load(n); tt = r["t"] - r["t"][0]; k0 = int(np.searchsorted(tt, 2.0))
            ax[0].plot(tt, r["z"] - 0.15, color=COL[i % 4], lw=1.4, label=t); ax[1].plot(tt, r["tilt_deg"], color=COL[i % 4], lw=1.4, label=t)
            ax[2].plot(tt, np.hypot(r["x"] - r["x"][k0], r["y"] - r["y"][k0]), color=COL[i % 4], lw=1.4, label=t)
        for a, yl in zip(ax, ("belly height above the flat floor, m", "tilt, deg", "horizontal travel since the land command (2 s), m")):
            a.set_ylabel(yl); a.grid(True, color=GRID, lw=0.6); a.legend(fontsize=8)
            for s_ in ("top", "right"): a.spines[s_].set_visible(False)
        ax[0].set_title("S5 landing from hover with the controller's land mode, mu 0.6"); ax[2].set_xlabel("time, s"); save(fig, "S5_landing.png")
    cg = [(n, t) for n, t in (("S4_cg_0.001", "CG error 1 mm"), ("S4_cg_0.002", "CG error 2 mm"), ("S4_cg_3_0.003", "CG error 3 mm"), ("S4_cg_hi_0.003", "CG error 3 mm"), ("S4_cg_hi_0.004", "CG error 4 mm")) if load(n) is not None]
    if cg:
        fig, ax = plt.subplots(3, 1, figsize=(8, 8))
        for i, (n, t) in enumerate(cg):
            r = load(n); tt = r["t"] - r["t"][0]
            ax[0].plot(tt, np.hypot(r["x"], r["y"]), color=COL[i], lw=1.4, label=t); ax[1].plot(tt, r["tilt_deg"], color=COL[i], lw=1.4, label=t)
            ax[2].plot(tt, np.maximum(np.abs(r["steerx"]), np.abs(r["steery"])) / 49.6 * 100, color=COL[i], lw=1.4, label=t)
        for a, yl in zip(ax, ("horizontal offset from the set-point, m", "tilt, deg", "stage travel, %")):
            a.set_ylabel(yl); a.grid(True, color=GRID, lw=0.6); a.legend(fontsize=8)
            for s_ in ("top", "right"): a.spines[s_].set_visible(False)
        ax[0].set_title("S4 hover with a CG error: tilt is held, the position wanders (slow loop)"); ax[2].set_xlabel("time, s"); save(fig, "S4_cg.png")
    for g in "AB":
        r = load(f"S7_F3_{g}")
        if r is None: continue
        t = r["t"] - r["t"][0]
        fig, ax = plt.subplots(3, 1, figsize=(8, 8))
        panel(ax[0], [(t, r["z"] - 0.15, "belly height, m")], "m", f"S7 F3: ESC {g} loses all torque from 3 s to 4 s at hover")
        panel(ax[1], [(t, np.abs(r["wA"]) * RPM, "rotor A rpm"), (t, np.abs(r["wB"]) * RPM, "rotor B rpm")], "rpm", "rotor speeds")
        panel(ax[2], [(t, r["tilt_deg"], "tilt, deg"), (t, r["yaw_deg"] / 10.0, "yaw, deg / 10")], "deg", "attitude")
        ax[2].set_xlabel("time, s"); save(fig, f"S7_F3_{g}.png")
    r = load("S7_F4")
    if r is not None:
        t = r["t"] - r["t"][0]
        fig, ax = plt.subplots(2, 1, figsize=(8, 6))
        panel(ax[0], [(t, r["z"] - 0.15, "belly height, m"), (t, r["tilt_deg"] / 10.0, "tilt, deg / 10")], "m", "S7 F4: BMS cut-off at hover (all power gone at 2 s)")
        panel(ax[1], [(t, np.abs(r["wA"]) * RPM, "rotor A rpm"), (t, np.abs(r["wB"]) * RPM, "rotor B rpm")], "rpm", "rotors coast"); ax[1].set_xlabel("time, s")
        save(fig, "S7_F4.png")


def s6():
    d = load("S6_return")
    if d is None: return
    fig, ax = plt.subplots(3, 1, figsize=(8, 8))
    panel(ax[0], [(d["t"], np.abs(d["wA"]) * RPM, "rotor A"), (d["t"], np.abs(d["wB"]) * RPM, "rotor B")], "rpm", "S6 return: spin down with ESC braking, park pins, bolts out, arms back")
    panel(ax[1], [(d["t"], d["a0_q2"], "A exit hinge, arm 0"), (d["t"], d["a1_q1"], "B swing hinge, arm 1"), (d["t"], d["a0_q3"], "A blade joint j3, arm 0"), (d["t"], d["a1_q0"], "B body hinge j0, arm 1")], "deg", "arm joints")
    panel(ax[2], [(d["t"], d[f"a{k}_cord_T"], f"cord, arm {k}") for k in range(4)], "N", "cord tension"); ax[2].set_xlabel("time, s")
    save(fig, "S6_return.png")


if __name__ == "__main__":
    for f in (s2, s3, s4, s5_s7, s6): f()
