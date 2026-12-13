"""R2-lite revolver hand: reaching drill speed AND the 1.0 N m screw seat with fixed-mesh spin motors (options study, 2026-12-11).  -> toolhand_r2_drill_study.png/.json
Targets (mine, est.): drill 100 rpm at 0.15 N m (1.6 W at the bit), seat 1.0 N m.  Pololu 12 V HPCB N20 data (shrink study / pololu.com/product/3042): ratio -> (no-load rpm, stall kg cm), 0.75 A stall, 9.5 g.
Physics: at fixed ratio a motor's output power peaks at T_stall x w0 / 4, so drill speed needs a high no-load speed and the seat needs stall torque: the product is power."""
import os, json, math
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle
from matplotlib.transforms import Affine2D
import toolhand_r2_cad as C

HERE = os.path.dirname(os.path.abspath(__file__)); KG = 9.80665 / 100
RATIO = C.P["ring_z"] / C.P["pin_z"]; ETA = 0.85; R_WIRE = 12 / 0.75; PIN_R = C.PIN_PD / 2000.0
N20 = {50: (650, 0.67), 75: (450, 1.0), 100: (330, 1.3), 150: (220, 1.8)}
OPTS = [("B", "B  now: 3 x N20 150:1", 3, 150, "#2d8f5a"), ("G", "G  4 x N20 100:1", 4, 100, "#7f8fa6"), ("H", "H  4 x N20 75:1", 4, 75, "#c9822b"), ("J", "J  5 x N20 75:1", 5, 75, "#b03a5b")]
rows = []
for key, name, n, r, col in OPTS:
    rpm, kgcm = N20[r]; Tm = kgcm * KG; T85 = n * Tm * RATIO * ETA; w0 = rpm / RATIO
    at = lambda T: dict(speed=round(w0 * max(0, 1 - T / T85), 1), share=round(T / T85, 2), amps=round(T / T85 * 0.75 + 0.065, 2), heat_W=round((T / T85 * 0.75 + 0.065) ** 2 * R_WIRE, 1))
    stress = Tm / PIN_R / (C.P["g_b"] * C.P["g_m"] * 0.2)
    rows.append(dict(key=key, name=name, n=n, ratio=r, stall85=round(T85, 2), stall95=round(n * Tm * RATIO * 0.95, 2), no_load=round(w0, 1), drill=at(0.15), seat=at(1.0), tooth_stall=round(stress, 1),
                     gearbox=round(Tm / 0.196, 2), stall_pin_A=round(n * 0.75, 2), mass_g={3: 0, 4: 12.6, 5: 25.0}[n], coupler=round(n * Tm * RATIO * 0.95 / 1.9, 2), color=col))
json.dump(rows, open(os.path.join(HERE, "toolhand_r2_drill_study.json"), "w"), indent=1)
fig = plt.figure(figsize=(17, 11.5)); gs = fig.add_gridspec(2, 4, height_ratios=[1, 1.15], hspace=0.35, wspace=0.18)
ring_od = (C.P["ring_z"] + 2) * C.P["g_m"]; pin_od = (C.P["pin_z"] + 2) * C.P["g_m"]; mr = C.MOTOR_R
for i, o in enumerate(rows):
    ax = fig.add_subplot(gs[0, i]); ax.set_aspect("equal"); ax.set(xlim=(-42, 42), ylim=(-42, 42)); ax.set_xticks([]); ax.set_yticks([])
    ax.add_patch(Circle((0, 0), ring_od / 2, fc="#d9d4c7", ec="k")); ax.add_patch(Circle((0, 0), C.P["sp_bore"], fc="white", ec="k", lw=.8))
    angs = C.MOTOR_ANG if o["n"] == 3 else [a0 + k * 360 / o["n"] for k, a0 in [(k, 0) for k in range(o["n"])]]
    for a in angs:
        x, y = mr * math.cos(math.radians(a)), mr * math.sin(math.radians(a))
        ax.add_patch(Circle((x, y), pin_od / 2, fc="#f0e68c", ec="k", lw=.8))
        r = Rectangle((-5, -6), 10, 12, fc=o["color"], ec="k", alpha=.85); ax.add_patch(r); r.set_transform(Affine2D().rotate_deg(a).translate(x, y) + ax.transData)
    ax.set_title(o["name"], fontsize=11.5, fontweight="bold", color=o["color"])
    ax.set_xlabel("stall %.2f N m, no-load %.0f rpm\nmass %+.0f g (est.)" % (o["stall85"], o["no_load"], o["mass_g"]), fontsize=9.5)
ax = fig.add_subplot(gs[1, :2]); T = np.linspace(0, 2.0, 200)
for o in rows: ax.plot(T, np.maximum(0, o["no_load"] * (1 - T / o["stall85"])), color=o["color"], lw=2.4, label=o["name"])
ax.plot([0.15], [100], "o", color="#2f9a63", ms=11); ax.annotate("drill target: 100 rpm at 0.15 N m", (0.15, 100), (10, 4), textcoords="offset points", fontsize=9)
ax.plot([1.0], [20], "s", color="#d2542d", ms=9); ax.annotate("seat 1.0 N m (any speed above ~15 rpm)", (1.0, 20), (8, 6), textcoords="offset points", fontsize=9)
ax.axvline(1.9, color="k", ls="--", lw=1.3); ax.text(1.88, 60, "coupler design twist 1.9 N m", rotation=90, ha="right", fontsize=8.5)
ax.set(xlim=(0, 2.0), ylim=(0, 135), xlabel="torque at the bit (N m)", ylabel="barrel speed (rpm)", title="Torque-speed line of each option (efficiency 0.85)"); ax.grid(alpha=.3); ax.legend(fontsize=9, loc="upper right")
ax = fig.add_subplot(gs[1, 2:]); ax.axis("off")
tab = [["stall torque (N m)"] + ["%.2f" % o["stall85"] for o in rows], ["no-load speed (rpm)"] + ["%.0f" % o["no_load"] for o in rows],
       ["drill: speed at 0.15 N m (100 wanted)"] + ["%.0f" % o["drill"]["speed"] for o in rows], ["drill: heat per motor (W)"] + ["%.1f" % o["drill"]["heat_W"] for o in rows],
       ["seat: speed at 1.0 N m (rpm)"] + ["%.0f" % o["seat"]["speed"] for o in rows], ["seat: share of motor stall"] + ["%.0f %%" % (100 * o["seat"]["share"]) for o in rows],
       ["seat: heat per motor (W, short move)"] + ["%.1f" % o["seat"]["heat_W"] for o in rows], ["pinion tooth at stall (30 MPa)"] + ["%.0f" % o["tooth_stall"] for o in rows],
       ["stall current, all spin motors (A)"] + ["%.2f" % o["stall_pin_A"] for o in rows], ["stall / coupler design twist"] + ["%.2f" % o["coupler"] for o in rows], ["mass change (g, est.)"] + ["%+.0f" % o["mass_g"] for o in rows]]
tb = ax.table(cellText=tab, colLabels=[""] + [o["key"] for o in rows], loc="center", cellLoc="center", colWidths=[.46, .13, .13, .13, .13]); tb.auto_set_font_size(False); tb.set_fontsize(9); tb.scale(1, 1.75)
for (r_, c_), cell in tb.get_celld().items():
    if c_ == 4 and r_ > 0: cell.set_facecolor("#f5dde4")
    if r_ == 0: cell.set_facecolor("#e8e8e8")
fig.suptitle("Reaching drill speed (100 rpm at 0.15 N m) and the 1.0 N m screw seat: fixed-mesh N20 spin options (plan view of the barrel to scale)", fontsize=13.5, y=0.965)
fig.savefig(os.path.join(HERE, "toolhand_r2_drill_study.png"), dpi=110, bbox_inches="tight")
for o in rows: print(o["key"], o["stall85"], o["no_load"], o["drill"], o["seat"], o["tooth_stall"], o["coupler"])
