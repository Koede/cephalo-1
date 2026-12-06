#!/usr/bin/env python3
"""Plots figures/cosim_trace.csv (written by python/demo_hover.py) as figures/cosim_hover.png.  usage: python3 tools/trace_figure.py"""
import os, csv, sys
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(root, "python")); import cosim
rows = list(csv.DictReader(open(os.path.join(root, "figures", "cosim_trace.csv"))))
col = lambda k: [float(r[k]) for r in rows]
t = col("t_s"); st = [int(float(x)) for x in col("fsm_state")]
fig, ax = plt.subplots(4, 1, figsize=(11, 9), sharex=True, gridspec_kw={"height_ratios": [1.1, 1, 1, 0.8]})
ax[0].step(t, st, where="post", color="#333"); ax[0].set_yticks(range(len(cosim.STATES))); ax[0].set_yticklabels(cosim.STATES, fontsize=6.5); ax[0].set_ylabel("FSM state"); ax[0].grid(alpha=0.3)
ax[1].plot(t, col("z_m"), color="#1b6ca8", label="height z (stub plant)"); ax[1].set_ylabel("z (m)"); ax[1].grid(alpha=0.3); ax[1].legend(loc="upper left", fontsize=8)
ax[2].plot(t, col("wA"), color="#c0392b", label="rotor A speed"); ax[2].plot(t, [-x for x in col("wB")], color="#2e8b57", label="rotor B speed (sign flipped)")
ax[2].plot(t, col("cmd_wA"), "--", color="#c0392b", lw=0.8, label="command A"); ax[2].set_ylabel("rad/s"); ax[2].grid(alpha=0.3); ax[2].legend(loc="upper left", fontsize=8)
ax[3].plot(t, col("pack_v"), color="#7d3c98"); ax[3].set_ylabel("pack (V)"); ax[3].set_xlabel("time (s)"); ax[3].grid(alpha=0.3)
fig.suptitle("Cephalo-0 co-simulation hover: all five MCU firmwares at real task rates, stub plant [sim]\n(controller spool time shortened from 7.0 s to 2.5 s for this demo)", fontsize=10)
fig.tight_layout(rect=(0, 0, 1, 0.95)); fig.savefig(os.path.join(root, "figures", "cosim_hover.png"), dpi=120)
print("wrote figures/cosim_hover.png")
