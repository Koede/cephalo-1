"""R2-lite revolver tool hand: how to raise the barrel torque (options study, 2026-12-11).  python3 toolhand_r2_torque_study.py -> toolhand_r2_torque_study.png/.json
Question: the hand must tighten real screws (M2 0.25, M2.5 0.5, M3 1.0 N m, wood/drywall 0.5-1.0, stretch M4 2.4 N m; typical tightening torques, est.).  The built hand stalls at 1.14-1.27 N m
and turns 11 rpm at the 1.0 N m seat move.  Options change the spin drive only.  Motor data: Pololu 12 V HPCB N20 (pololu.com/product/3042/specs: 150.58:1, 220 rpm, 1.8 kg cm stall,
0.75 A, 9.5 g; the 100:1 row from the datasheet used in the shrink study), Pololu 20D 100:1 CB (product 3478: 140 rpm, 6.1 kg cm, 1.6 A, 46 g, gearbox limit 5 kg cm), ST3215-HS from the rev 1 data."""
import os, json, math
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle
import toolhand_r2_cad as C

HERE = os.path.dirname(os.path.abspath(__file__)); G = 9.80665; KG = G / 100.0
P = C.P; ETA = 0.85; COUPLER = 1.9; GB_LIM = 0.196
RING_Z, PIN_Z, M = P["ring_z"], P["pin_z"], P["g_m"]; RATIO = RING_Z / PIN_Z
PIN_R = PIN_Z * M / 2 / 1000.0
N20 = {100: dict(rpm=330, T=1.3 * KG, A=0.75, mass=9.5), 150: dict(rpm=220, T=1.8 * KG, A=0.75, mass=9.5)}
R_WIRE = 12.0 / 0.75
TARGETS = [("M2", 0.25), ("M2.5", 0.5), ("M3 / wood", 1.0), ("M4 (stretch)", 2.4)]


def lewis(F, b, m, Y):
    return F / (b * m * Y)


def option(key, name, n, mot, ratio, b, extra_mass, extra_h, note, angles=None, limit=None):
    Tm = mot["T"]; T85 = n * Tm * ratio * ETA; T95 = n * Tm * ratio * 0.95
    w0 = mot["rpm"] / ratio
    cap = T85 if limit is None else min(T85, limit)
    def at(T):
        share = T / T85 if T85 else 9
        w = w0 * max(0.0, 1 - share)
        I = share * mot["A"] + 0.065
        return dict(speed=round(w, 1), share=round(share, 2), amps=round(I, 2), heat_W=round(I ** 2 * R_WIRE, 1))
    stall_F = Tm / PIN_R if mot is not None and ratio == RATIO else 0.0
    d = dict(key=key, name=name, n=n, stall85=round(T85, 2), stall95=round(T95, 2), no_load_rpm=round(w0, 1), at_0p3=at(0.3), at_1p0=at(1.0), at_1p5=at(1.5),
             gearbox_stall_over_limit=round(Tm / GB_LIM, 2), pinion_b=b, pinion_stress_stall=round(lewis(stall_F, b, M, 0.2), 1) if stall_F else None,
             pinion_stress_1p0=round(lewis(1.0 / (n * ratio * ETA) / PIN_R, b, M, 0.2), 1) if stall_F else None, coupler_stall_over_design=round(T85 / COUPLER, 2),
             mass_delta_g=extra_mass, tip_delta_mm=extra_h, note=note, stall_pin_A=round(n * mot["A"], 2))
    d["screws"] = {nm: ("yes" if T * 1.0 <= 0.8 * T85 else "at the limit" if T <= T85 else "no") for nm, T in TARGETS}
    return d


opts = [
    option("A", "A  now: 3 x N20 100:1", 3, N20[100], RATIO, 6.0, 0.0, 0.0, "built"),
    option("B", "B  3 x N20 150:1, pinion b 8", 3, N20[150], RATIO, 8.0, 0.6, 2.0, "same motors size/layout; pinion and ring 2 mm wider (stress 38 -> 29 MPa at stall)"),
    option("C", "C  4 x N20 150:1 at 90 deg, b 8", 4, N20[150], RATIO, 8.0, 12.6, 2.0, "back to four motors; the coupler is then the limit (needs reinforcing or a 75 % current limit)"),
]
# E: ST3215-HS, 1:1 (rev 1 as built), figures from the rev 1 data in this repo
E = dict(key="E", name="E  ST3215-HS servo 1:1", n=1, stall85=1.96, stall95=1.96, no_load_rpm=106.0,
         at_0p3=dict(speed=round(106 * (1 - 0.3 / 1.96), 1), share=round(0.3 / 1.96, 2), amps=round(0.3 / 1.96 * 2.4, 2), heat_W=None),
         at_1p0=dict(speed=round(106 * (1 - 1.0 / 1.96), 1), share=round(1.0 / 1.96, 2), amps=round(1.0 / 1.96 * 2.4, 2), heat_W=None),
         at_1p5=dict(speed=round(106 * (1 - 1.5 / 1.96), 1), share=round(1.5 / 1.96, 2), amps=round(1.5 / 1.96 * 2.4, 2), heat_W=None),
         gearbox_stall_over_limit=None, pinion_b=None, pinion_stress_stall=None, pinion_stress_1p0=None, coupler_stall_over_design=round(1.96 / COUPLER, 2),
         mass_delta_g=30.0, tip_delta_mm=0.0, note="proven rev 1 part, 68 g, box 45 x 25 x 35: reach +1 mm; mass and height changes are estimates (shrink study)", stall_pin_A=2.4)
E["screws"] = {nm: ("yes" if T <= 0.8 * 1.96 else "at the limit" if T <= 1.96 else "no") for nm, T in TARGETS}
opts.append(E)
D = dict(key="D", name="D  3 x 20D 100:1 (Pololu 3478)", n=3, stall85=round(3 * 0.598 * RATIO * ETA, 1), note="gearbox limit 5 kg cm, 46 g and 20 mm dia each: +110 g, does not fit the 12 mm slots, pinion would see 100 N", mass_delta_g=110.0)
json.dump(dict(options=opts, rejected=[D], targets=TARGETS, eta=ETA), open(os.path.join(HERE, "toolhand_r2_torque_study.json"), "w"), indent=1)

# ---------------------------------------------------------------- figure
cols = {"A": "#7f8fa6", "B": "#2d8f5a", "C": "#c9822b", "E": "#8e5ea2"}
fig = plt.figure(figsize=(17, 11.5))
gs = fig.add_gridspec(2, 4, height_ratios=[1.0, 1.15], hspace=0.35, wspace=0.18)
ring_od = (RING_Z + 2) * M; pin_od = (PIN_Z + 2) * M; mr = C.MOTOR_R


def plan(ax, o):
    ax.set_aspect("equal"); lim = 42; ax.set(xlim=(-lim, lim), ylim=(-lim, lim)); ax.set_xticks([]); ax.set_yticks([])
    ax.add_patch(Circle((0, 0), ring_od / 2, fc="#d9d4c7", ec="k", lw=1)); ax.add_patch(Circle((0, 0), P["sp_bore"], fc="white", ec="k", lw=.8))
    if o["key"] == "E":
        cx = ring_od / 2 + 8.0
        ax.add_patch(Rectangle((cx - 12.35, -12.35), 45.2, 24.7, fc="#c6b3d6", ec="k", lw=1))
        ax.add_patch(Circle((cx, 0), 4, fc="#888", ec="k")); ax.text(cx + 10, 17, "servo box 45 x 25 mm (est. position)", fontsize=8, ha="center")
    else:
        for a in (C.MOTOR_ANG if o["n"] == 3 else (0, 90, 180, 270)):
            x, y = mr * math.cos(math.radians(a)), mr * math.sin(math.radians(a))
            ax.add_patch(Circle((x, y), pin_od / 2, fc="#f0e68c", ec="k", lw=.8))
            r = Rectangle((-5, -6), 10, 12, fc=cols[o["key"]], ec="k", lw=1, alpha=.85); ax.add_patch(r)
            from matplotlib.transforms import Affine2D
            r.set_transform(Affine2D().rotate_deg(a).translate(x, y) + ax.transData)
    ax.set_title(o["name"], fontsize=11.5, fontweight="bold", color=cols[o["key"]])
    t = "stall %.2f N m\nno-load %.0f rpm\nmass %+.0f g, tip %+.0f mm" % (o["stall85"], o["no_load_rpm"], o["mass_delta_g"], o["tip_delta_mm"])
    ax.set_xlabel(t, fontsize=9.5)


for i, o in enumerate(opts):
    plan(fig.add_subplot(gs[0, i]), o)
ax = fig.add_subplot(gs[1, :2]); T = np.linspace(0, 2.6, 200)
for o in opts:
    ax.plot(T, np.maximum(0, o["no_load_rpm"] * (1 - T / o["stall85"])), color=cols[o["key"]], lw=2.4, label=o["name"])
for nm, tq in TARGETS:
    ax.axvline(tq, color="#b33", lw=1, ls=":"); ax.text(tq + 0.015, 106, nm, rotation=90, fontsize=8.5, color="#b33", va="top")
ax.axvline(COUPLER, color="k", lw=1.5, ls="--"); ax.text(COUPLER - 0.03, 30, "coupler design twist 1.9 N m", rotation=90, fontsize=8.5, ha="right", va="bottom")
ax.set(xlim=(0, 2.6), ylim=(0, 112), xlabel="torque at the bit (N m)", ylabel="barrel speed (rpm)", title="Torque-speed line of each option (efficiency 0.85)"); ax.grid(alpha=.3); ax.legend(fontsize=8.5, loc="lower left", bbox_to_anchor=(0.0, 0.0))
ax = fig.add_subplot(gs[1, 2:]); ax.axis("off")
hdr = ["", "A now", "B 150:1", "C 4 x 150:1", "E servo"]
def f(v, s="%s"): return "-" if v is None else s % v
rows = [["stall torque (N m)"] + ["%.2f" % o["stall85"] for o in opts],
        ["speed at 0.3 N m (rpm)"] + [f(o["at_0p3"]["speed"], "%.0f") for o in opts],
        ["speed at 1.0 N m seat (rpm)"] + [f(o["at_1p0"]["speed"], "%.0f") for o in opts],
        ["motor share of stall at 1.0 N m"] + ["%.0f %%" % (100 * o["at_1p0"]["share"]) for o in opts],
        ["heat per motor at 1.0 N m (W)"] + [f(o["at_1p0"]["heat_W"], "%.1f") for o in opts],
        ["M3 / wood 1.0 N m"] + [o["screws"]["M3 / wood"] for o in opts],
        ["M4 2.4 N m"] + [o["screws"]["M4 (stretch)"] for o in opts],
        ["pinion tooth at stall (30 MPa)"] + [f(o["pinion_stress_stall"], "%.0f") for o in opts],
        ["N20 gearbox, stall / 0.196 limit"] + [f(o["gearbox_stall_over_limit"], "%.2f") for o in opts],
        ["stall / coupler design twist"] + ["%.2f" % o["coupler_stall_over_design"] for o in opts],
        ["mass change (g)"] + ["%+.0f" % o["mass_delta_g"] for o in opts],
        ["tip height change (mm; servo est.)"] + ["%+.0f" % o["tip_delta_mm"] for o in opts],
        ["main risk", "slow at seat", "wider pinion", "coupler cap", "+30 g (est.)"]]
tb = ax.table(cellText=rows, colLabels=hdr, loc="center", cellLoc="center", colWidths=[.34, .15, .16, .18, .17]); tb.auto_set_font_size(False); tb.set_fontsize(8.8); tb.scale(1, 1.7)
for (r, c), cell in tb.get_celld().items():
    if c == 2 and r > 0: cell.set_facecolor("#dff0e6")
    if r == 0: cell.set_facecolor("#e8e8e8")
fig.suptitle("How to make the revolver hand tighten real screws: four ways to raise the barrel torque (barrel plan view to scale; motors 12 x 10 mm; recommended B tinted)", fontsize=13.5, y=0.965)
fig.savefig(os.path.join(HERE, "toolhand_r2_torque_study.png"), dpi=110, bbox_inches="tight")
for o in opts: print(o["key"], o["stall85"], o["no_load_rpm"], o["at_1p0"], o["pinion_stress_stall"], o["screws"])
