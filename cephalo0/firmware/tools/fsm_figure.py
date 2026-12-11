#!/usr/bin/env python3
"""Draws the mode state machine and the fault matrix from the compiled tables (tools/dump_fsm.c), so the pictures cannot drift from the code.
usage: python3 tools/fsm_figure.py            writes figures/fsm_states.png, figures/fsm_faults.png and figures/fsm_tables.md (the same tables as text)"""
import os, subprocess, sys, tempfile
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch
root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
tmp = tempfile.mkdtemp(); exe = os.path.join(tmp, "dump_fsm")
subprocess.check_call(["cc", "-std=c11", "-I" + os.path.join(root, "include"), os.path.join(root, "tools/dump_fsm.c"), os.path.join(root, "src/cx_fsm.c"), "-o", exe])
rows = subprocess.check_output([exe], text=True).splitlines()
states = rows[0].split()[1:]; events = rows[1].split()[1:]; faults = rows[2].split()[1:]
T = {}; F = {}
for r in rows[3:]:
    p = r.split()
    if p[0] == "T": T[p[1]] = p[2:]
    elif p[0] == "F": F[p[1]] = p[2]
os.makedirs(os.path.join(root, "figures"), exist_ok=True)
# ---- text tables
with open(os.path.join(root, "figures", "fsm_tables.md"), "w") as f:
    f.write("Transition table (row = state, column = event).  A state name is the next state, `.` means ignored and logged, `x` means refused with a reason.\n\n")
    f.write("| state | " + " | ".join(e.replace("CMD_", "c_") for e in events) + " |\n|---|" + "---|" * len(events) + "\n")
    for s in states: f.write("| " + s + " | " + " | ".join(T[s]) + " |\n")
    f.write("\nFault matrix (row = fault, column = state in the order BOOT DISARMED BALL DEPLOY_PROP PROP_READY PROP_SPOOL PROP_FLY PROP_LAND SPINDOWN PARK STOW_PROP DEPLOY_LEGS LEGS STOW_LEGS HOLD_FAULT KILLED).  N none, L land, H hold, K kill.\n\n")
    f.write("| fault | " + " | ".join(str(i) for i in range(len(states))) + " |\n|---|" + "---|" * len(states) + "\n")
    for k in faults: f.write("| " + k + " | " + " | ".join(F[k]) + " |\n")
# ---- state diagram
pos = {"BOOT": (0.4, 8.4), "DISARMED": (3.4, 8.4), "BALL": (6.4, 8.4), "HOLD_FAULT": (10.8, 8.4), "KILLED": (15.0, 8.4),
       "LEGS": (0.4, 5.9), "DEPLOY_LEGS": (3.4, 5.9), "DEPLOY_PROP": (8.2, 5.9), "PROP_READY": (11.2, 5.9), "PROP_SPOOL": (14.2, 5.9), "PROP_FLY": (17.2, 5.9),
       "STOW_LEGS": (3.4, 3.4), "STOW_PROP": (6.2, 3.4), "PARK": (11.2, 3.4), "SPINDOWN": (14.2, 3.4), "PROP_LAND": (17.2, 3.4)}
fig, ax = plt.subplots(figsize=(15.5, 8.6)); ax.set_xlim(-1.0, 18.8); ax.set_ylim(1.0, 10.1); ax.axis("off")
W, H = 2.2, 0.8; box = {}
for s_, (x, y) in pos.items():
    col = {"HOLD_FAULT": "#f3c969", "KILLED": "#e07b6a", "BOOT": "#d9d9d9"}.get(s_, "#bcd7ee" if s_ in ("PROP_SPOOL", "PROP_FLY", "PROP_LAND") else "#dfeedd")
    b = FancyBboxPatch((x - W / 2, y - H / 2), W, H, boxstyle="round,pad=0.02,rounding_size=0.15", fc=col, ec="#333", lw=1.2, zorder=3); ax.add_patch(b); box[s_] = b
    ax.text(x, y, s_, ha="center", va="center", fontsize=9.5, weight="bold", zorder=4)
edges = {}
for s_ in states:
    for e, n in zip(events, T[s_]):
        if n in (".", "x") or n == "KILLED" or (n == "HOLD_FAULT" and s_ != "HOLD_FAULT"): continue
        edges.setdefault((s_, n), []).append(e.replace("CMD_", "").replace("SELFTEST_", "ST_"))
rad_of = {("DISARMED", "BALL"): 0.3, ("BALL", "DISARMED"): 0.3, ("HOLD_FAULT", "DISARMED"): 0.2}
for (a, b), ev in edges.items():
    (x0, y0), (x1, y1) = pos[a], pos[b]; rad = rad_of.get((a, b), 0.0)
    ax.add_patch(FancyArrowPatch((x0, y0), (x1, y1), patchA=box[a], patchB=box[b], shrinkA=0, shrinkB=0, connectionstyle="arc3,rad=%g" % rad,
                                 arrowstyle="-|>", mutation_scale=13, lw=1.2, color="#222", zorder=2))
    dx, dy = x1 - x0, y1 - y0; cx, cy = (x0 + x1) / 2 + rad * dy, (y0 + y1) / 2 - rad * dx
    mx, my = 0.5 * ((x0 + x1) / 2 + cx), 0.5 * ((y0 + y1) / 2 + cy)
    if a == "STOW_LEGS" and b == "BALL": mx, my = x0 + 0.62 * dx, y0 + 0.62 * dy
    if a == "STOW_PROP" and b == "BALL": mx, my = x0 + 0.62 * dx, y0 + 0.62 * dy
    if abs(dy) < 1e-9 and (a, b) not in rad_of:                      # short horizontal edges: label above the gap so the arrow head stays visible
        ax.text(mx, my + 0.62, ", ".join(ev), ha="center", va="center", fontsize=7.6, color="#7a1f1f", zorder=5); continue
    if (a, b) == ("DISARMED", "BALL"): mx, my = (x0 + x1) / 2, y0 - 0.62
    if (a, b) == ("BALL", "DISARMED"): mx, my = (x0 + x1) / 2, y0 + 0.62
    if (a, b) == ("HOLD_FAULT", "DISARMED"): mx, my = (x0 + x1) / 2, y0 + 1.15
    ax.text(mx, my, ", ".join(ev), ha="center", va="center", fontsize=7.6, color="#7a1f1f", zorder=5, bbox=dict(fc="white", ec="none", pad=0.8, alpha=0.95))
ax.text(10.8, 7.45, "from BALL, DEPLOY_*, PROP_READY, STOW_*, LEGS:\nFAULT_LAND, FAULT_HOLD", ha="center", va="top", fontsize=7.4, color="#7a5a00")
ax.text(15.0, 7.45, "from every state: CMD_KILL, FAULT_KILL,\nSELFTEST_FAIL (BOOT); power cycle to leave", ha="center", va="top", fontsize=7.4, color="#7a1f1f")
ax.text(-0.9, 1.15, "Airborne rule: FAULT_LAND and FAULT_HOLD in PROP_SPOOL go to SPINDOWN, in PROP_FLY to PROP_LAND.  An airborne fault never drops to a ground state.\n"
        "Arrows show only the moves between working states.  HOLD_FAULT leaves by ACK_FAULT or CMD_DISARM to DISARMED.  Blue = rotors loaded (fsm_is_air).\n"
        "Source: src/cx_fsm.c table TRANS; this picture is drawn by tools/fsm_figure.py from the compiled table (tools/dump_fsm.c).", fontsize=8.2, va="bottom")
ax.set_title("Cephalo-0 flight MCU mode state machine (16 states, 20 events)", fontsize=12, weight="bold")
fig.savefig(os.path.join(root, "figures", "fsm_states.png"), dpi=130, bbox_inches="tight"); plt.close(fig)
# ---- fault matrix
col = {"N": "#f2f2f2", "L": "#9ec9e8", "H": "#f3c969", "K": "#e07b6a"}
fig, ax = plt.subplots(figsize=(13, 7.2)); ax.set_xlim(0, len(states)); ax.set_ylim(0, len(faults)); ax.invert_yaxis()
for i, k in enumerate(faults):
    for j, c in enumerate(F[k]):
        ax.add_patch(plt.Rectangle((j, i), 1, 1, fc=col[c], ec="white")); ax.text(j + 0.5, i + 0.5, "" if c == "N" else c, ha="center", va="center", fontsize=9)
ax.set_xticks([j + 0.5 for j in range(len(states))]); ax.set_xticklabels(states, rotation=55, ha="left", fontsize=8.5); ax.xaxis.tick_top()
ax.set_yticks([i + 0.5 for i in range(len(faults))]); ax.set_yticklabels(faults, fontsize=8.5)
ax.set_title("Cephalo-0 fault matrix: L land, H hold on the ground, K kill, blank none\n(the invariant checked by tests/test_fsm.c: no airborne fault maps to H)", fontsize=10, pad=62)
for s in ("top", "right", "bottom", "left"): ax.spines[s].set_visible(False)
ax.tick_params(length=0)
fig.savefig(os.path.join(root, "figures", "fsm_faults.png"), dpi=130, bbox_inches="tight"); plt.close(fig)
print("wrote figures/fsm_states.png fsm_faults.png fsm_tables.md")
