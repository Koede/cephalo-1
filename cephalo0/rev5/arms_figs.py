"""Figures from sim_traces/*.npz, sim_results.json, loads.json.  python3 arms_figs.py -> figures/*.png"""
import os, sys, json, math
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mjcf_gen as G, arms_common as AC

OUT = os.path.join(HERE, "figures"); os.makedirs(OUT, exist_ok=True)
plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.alpha": 0.25})
col = {"a": "#1f77b4", "b": "#d62728", "c": "#2ca02c", "d": "#7f7f7f", "e": "#ff7f0e"}
res = json.load(open(os.path.join(HERE, "sim_results.json")))
loads = json.load(open(os.path.join(HERE, "loads.json")))


def fig_cycle():
    fig, axs = plt.subplots(3, 2, figsize=(11, 8.2), sharex="col")
    for k, g in enumerate("AB"):
        d = np.load(os.path.join(HERE, "sim_traces", f"prop_cycle_{g}_full.npz")); t = d["t"]
        jp = G.DESIGN[g]["jp"]; jl = G.DESIGN[g]["jl"]
        kn = jp + 3
        ax = axs[0, k]; ax.plot(t, d["omega"] * 30 / math.pi, color=col["d"]); ax.set_ylabel("rotor speed (rpm)"); ax.set_title(f"Group {g} arm, propeller cycle (MuJoCo, actuator commands only)")
        ax = axs[1, k]
        ax.plot(t, d[f"q{jp}"], color=col["a"], label=f"joint {jp} exit hinge" + (" (propeller swing)" if g == "A" else " (swing hinge)"))
        if jl != jp: ax.plot(t, d[f"q{jl}"], color=col["b"], label=f"joint {jl} body hinge (held by bolts)")
        ax.plot(t, d[f"q{kn}"], color=col["c"], label=f"joint {kn} knuckle")
        ax.set_ylabel("joint angle from stowed (deg)"); ax.legend(fontsize=7, loc="lower right")
        ax = axs[2, k]
        ax.plot(t, d["cord_T"], color=col["b"], label="cord tension (N)")
        ax.set_ylabel("cord tension (N)", color=col["b"])
        ax2 = ax.twinx(); ax2.plot(t, d["winch"], color=col["a"], label="winch (mm)"); ax2.set_ylabel("winch position (mm)", color=col["a"]); ax2.grid(False)
        ax.set_xlabel("time (s)")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig1_propeller_cycle.png"), dpi=140); plt.close(fig)


def fig_pins():
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.8))
    for k, g in enumerate("AB"):
        r = res[f"prop_cycle_{g}"]["hover"]["joints"]
        hand = {row["joint"]: row["tension_N"] for row in loads["propeller"][f"{g}_hover"]["rows"]}
        js = sorted(int(j) for j in r)
        js = [j for j in js if j in hand]
        x = np.arange(len(js)); w = 0.38
        axs[k].bar(x - w / 2, [hand[j] for j in js], w, color=col["d"], label="hand calc (CAD CGs)")
        axs[k].bar(x + w / 2, [r[str(j)]["F_pin_N"] for j in js], w, color=col["a"], label="MuJoCo pin reaction")
        axs[k].set_xticks(x); axs[k].set_xticklabels([f"j{j}" for j in js]); axs[k].set_ylabel("pin load at hover (N)")
        axs[k].set_title(f"Group {g}: blade tension at each pin, {res[f'prop_cycle_{g}']['hover']['rpm']:.0f} rpm"); axs[k].legend(fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig2_pin_loads_sim_vs_hand.png"), dpi=140); plt.close(fig)


def fig_leg():
    fig, axs = plt.subplots(2, 3, figsize=(12, 6.2))
    for k, g in enumerate("BA"):
        d = np.load(os.path.join(HERE, "sim_traces", f"stance_{g}.npz")); t = d["t"]; jl = G.DESIGN[g]["jl"]
        axs[k, 0].plot(t, d[f"q{jl}"], color=col["a"]); axs[k, 0].set_ylabel("leg-exit swing (deg)"); axs[k, 0].set_title(f"Group {g}: stand-up from the belly, W/4 load")
        axs[k, 1].plot(t, d["body_z_mm"], color=col["c"]); axs[k, 1].set_ylabel("body height change (mm)")
        ax = axs[k, 2]; ax.plot(t, d["crank_tau"], color=col["b"], label="servo torque (N m)"); ax.set_ylabel("S_L servo torque (N m)", color=col["b"])
        ax2 = ax.twinx(); ax2.plot(t, d["foot_F"], color=col["d"]); ax2.set_ylabel("foot force (N)"); ax2.grid(False)
        for a in axs[k]: a.set_xlabel("time (s)")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig3_stance_standup.png"), dpi=140); plt.close(fig)


def fig_linkage():
    fig, axs = plt.subplots(1, 3, figsize=(12, 3.8))
    for g, c in (("A", col["a"]), ("B", col["b"])):
        lk = G.linkage_for(g)
        th = -lk["ths"] if lk["ths"][-1] < 0 else lk["ths"]
        axs[0].plot(abs(lk["ths"]), lk["adv"], color=c, label=f"group {g}")
        axs[1].plot(abs(lk["ths"]), lk["angle"], color=c, label=f"group {g}")
        # coupler force per N m of hinge torque: 1 / (distance from the hinge to the coupler line)
        H = lk["H"]; v0 = lk["v0"]; import arms_linkage as LK
        arm = []
        for t_, Q in zip(lk["ths"], lk["Qs"]):
            P = LK.lever_pin(H, v0, t_); u = (Q - P) / np.linalg.norm(Q - P)
            r = P - H; arm.append(abs(r[0] * u[1] - r[1] * u[0]) / 1000.0)
        arm = np.array(arm)
        axs[2].semilogy(abs(lk["ths"]), 1.0 / np.maximum(arm, 1e-4), color=c, label=f"group {g}")
    axs[0].set_ylabel("hinge torque per crank torque"); axs[1].set_ylabel("coupler vs lever-pin direction (deg)"); axs[2].set_ylabel("coupler force per N m of hinge torque (N)")
    for a in axs: a.set_xlabel("leg-exit swing (deg)"); a.legend(fontsize=8)
    axs[0].set_title("Crank-rocker advantage"); axs[1].set_title("Transmission angle"); axs[2].set_title("Coupler pin load grows at the ends")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig4_linkage.png"), dpi=140); plt.close(fig)


if __name__ == "__main__":
    fig_cycle(); fig_pins(); fig_leg(); fig_linkage()
    print("figures written to", OUT)
