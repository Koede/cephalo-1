"""hand3 S3 curl limit, design study (2026-12-11).  Forest chose: encoders on the 8 curl motors (firmware limit 75 % with all four
fingers, 85 % for one) + a hard stop on each winch screw at 85 %.  This study sizes both from the CAD, by range math (radius / z /
azimuth intervals and 2D frame sections), and draws the options.  No CAD is changed here.
python3 curl_limit_study/curl_limit_study.py  ->  curl_limit_study.json, fig_*.png
Encoder options (Pololu, specs read 2026-12-11):
  A  4761 magnetic encoder kit on the 3072 extended-shaft motors the BOM already has (the sleeve driver uses one): board 14.2 x 11.6,
     about 5 mm past the motor end cap, 4.2 mm past the 10 x 12 section on one side, side-entry 6-pin JST SH; 0.75 g a board.
  B  5185 (30:1 HPCB 6 V with 12 CPR encoder, side connector), pre-assembled: OL 32.5 mm (6.9 past the plain motor), 11 g.
  C  5184 (same, back connector): connector and cable leave downward, below the encoder.
Motor: Pololu 3062/3072 30:1 HPCB 6 V: 1100 rpm, stall 0.45 kg cm (extrapolated), 1.5 A; OL 25.6 mm (the model has 0.6 kg cm, 24.7)."""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "hand3e")); sys.path.insert(0, ROOT)
import numpy as np
import hand3_multidigit as MD, hand3_cam_s3 as S, hand3_hub_v3 as V3, hand3_design as H
from shapely.geometry import Polygon
from shapely import affinity
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt

G = 9.81e-2                                    # kg cm -> N m
MOTOR = dict(stall_Nm=0.45 * G, stall_A=1.5, noload_A=0.15, rpm=1100, OL=25.6, model_OL=MD.N20["L"], model_stall_Nm=MD.N20["stall_kgcm"] * G)
ENC = {"A 4761 kit": dict(below=5.0, over=4.2, plug=5.5, down=0.0, g=0.75, usd=4.48, note="kit on the BOM's 3072 motor; same as the sleeve driver"),
       "B 5185 side": dict(below=6.9, over=4.2, plug=5.5, down=0.0, g=1.5, usd=5.00, note="pre-assembled; overhang side not stated (assumed as A)"),
       "C 5184 back": dict(below=6.9, over=3.5, plug=0.0, down=6.5, g=1.5, usd=5.00, note="plug and cable bend straight down")}
X, Y = MD.SCREW["x"], MD.SCREW["y"]; GX, GY = MD.N20["gx"], MD.N20["gy"]; CLR = 0.3
LIFT_TOP = MD.LIFT["z"][1]
Z_MOTOR_BOTTOM_MODEL = 24.3                     # drivers() bounding box (lift 0)
Z_MOTOR_BOTTOM = Z_MOTOR_BOTTOM_MODEL + MOTOR["model_OL"] - MOTOR["OL"]          # same shaft / key height, real 25.6 mm motor


def sec(m, z):
    P = None
    for p in m.slice(z).to_polygons():
        g = Polygon(p); P = g if P is None else P.symmetric_difference(g)
    return P


def rect(az, x0, x1, y0, y1):
    return affinity.rotate(Polygon([(x0, y0), (x1, y0), (x1, y1), (x0, y1)]), az, origin=(0, 0))


def envelope(e, wall=0.0):
    """Encoder + plug footprint (radial overhang outward) in the driver frame, and its z range at lift 0.  The cup (floor + outer and
    side walls, `wall` thick) is a pocket in a deeper lift ring; it carries the motor on the encoder board's rim, outside the magnet."""
    # no cup wall on the inner side: the frame pocket already locates the motor
    x0 = X - GX / 2 - CLR; x1 = X + GX / 2 + e["over"] + e["plug"] + CLR + wall
    z0 = Z_MOTOR_BOTTOM - e["below"] - e["down"] - CLR - wall
    return (x0, x1, Y - GY / 2 - CLR - wall, Y + GY / 2 + CLR + wall), (z0, Z_MOTOR_BOTTOM)


fr = S.frame_s3()
res = dict(motor=MOTOR, z_motor_bottom_real=round(Z_MOTOR_BOTTOM, 2), lift_ring_top=LIFT_TOP,
           model_motor_into_ring_mm=round(LIFT_TOP - Z_MOTOR_BOTTOM, 2), options={})
zs = np.arange(2.25, 22.0, 0.5)
for name, e in ENC.items():
    (x0, x1, y0, y1), (z0, z1) = envelope(e, wall=1.2)                    # a printed cup (1.2 wall) that carries the encoder end
    per = {}
    for a in MD.DRIVER_AZ:
        F = rect(a, x0, x1, y0, y1); hit = [(float(z), round(sec(fr, z).intersection(F).area, 1)) for z in zs if z >= z0 and sec(fr, z).intersection(F).area > 0.05]
        per[a] = dict(frame_mm2_max=max([h[1] for h in hit], default=0.0), z_hit=[hit[0][0], hit[-1][0]] if hit else None)
    neighbours = round(rect(60, x0, x1, y0, y1).distance(rect(90, x0, x1, y0, y1)), 2)
    r_out = float(np.hypot(x1, max(abs(y0), abs(y1))))
    res["options"][name] = dict(cup_z=[round(z0, 2), round(z1, 2)], cup_r_out=round(r_out, 1), per_driver=per, gap_between_30deg_neighbours=neighbours,
                                frame_notches=[a for a, v in per.items() if v["frame_mm2_max"] > 0], **e)

# hard stop at 85 %: the leg's bottom bridge grows so the slider lands on it
L = MD.LEG; SL = MD.SLIDER; st = MD.STROKE
bridge_now = MD.SCREW["z"][0] + 1.5
slider_bottom = lambda c: SL["z_top0"] - c * st - SL["h"]
res["stop"] = dict(stroke_mm=round(st, 2), bridge_top_now=bridge_now, slider_bottom_at_100=round(slider_bottom(1.0), 2),
                   bridge_top_new=round(slider_bottom(0.85), 2), grow_mm=round(slider_bottom(0.85) - bridge_now, 2),
                   firmware_limit_all_four=0.75, firmware_limit_one=0.83, encoder_counts_per_mm=round(12 * 29.86 / MD.SCREW["lead"], 0),
                   counts_full_stroke=int(round(12 * 29.86 * st / MD.SCREW["lead"])))
# loads
k = 110.0 / 0.0265                               # N of nut force per N m of screw torque (hand3_multidigit_check winch numbers)
F_stall = MOTOR["stall_Nm"] * k
I_lim = MOTOR["noload_A"] + (MOTOR["stall_A"] - MOTOR["noload_A"]) * 0.0265 / MOTOR["stall_Nm"]
area = (SL["x"][1] - SL["x"][0]) * 2 * SL["y"] - np.pi * (MD.SCREW["d"] / 2 + 0.15) ** 2
res["loads"] = dict(winch_margin_real_motor=round(MOTOR["stall_Nm"] / 0.0265, 2), winch_margin_in_model=2.2,
                    sleeve_margin_real_motor=round(MOTOR["stall_Nm"] / 0.0206, 2), sleeve_margin_in_model=2.86,
                    nut_force_at_stall_N=round(F_stall, 0), leg_SF_at_stall=round(2.06 * 110 / F_stall, 2),
                    current_limit_for_110N_A=round(I_lim, 2), slider_on_stop_MPa_at_110N=round(110 / area, 1), slider_on_stop_MPa_at_stall=round(F_stall / area, 1),
                    screw_tension_MPa_at_stall=round(F_stall / 2.07, 0),
                    backoff_torque_ratio=round(np.tan(np.radians(np.degrees(np.arctan(0.15 / np.cos(np.radians(30)))) - 4.2)) /
                                               np.tan(np.radians(np.degrees(np.arctan(0.15 / np.cos(np.radians(30)))) + 4.2)), 2))
json.dump(res, open(os.path.join(HERE, "curl_limit_study.json"), "w"), indent=1, default=float)
print(json.dumps(res, indent=1, default=float))

# ---- figure 1: section at the encoder height, every driver with option A's cup
fig, axs = plt.subplots(1, 3, figsize=(15, 5.2))
for ax, (name, e) in zip(axs, ENC.items()):
    o = res["options"][name]; zc = 0.5 * (o["cup_z"][0] + o["cup_z"][1])
    P = sec(fr, zc)
    for g in getattr(P, "geoms", [P]):
        xx, yy = g.exterior.xy; ax.fill(xx, yy, color="#c9ced6", lw=0)
        for h in g.interiors: xx, yy = h.xy; ax.fill(xx, yy, color="white", lw=0)
    t = np.linspace(0, 2 * np.pi, 200)
    for r in MD.LIFT["r"]: ax.plot(r * np.cos(t), r * np.sin(t), color="#e0a030", lw=1)
    (x0, x1, y0, y1), _ = envelope(e, 1.2)
    for a in MD.DRIVER_AZ:
        hit = o["per_driver"][a]["frame_mm2_max"] > 0
        ax.fill(*rect(a, x0, x1, y0, y1).exterior.xy, color="#d84a3a" if hit else "#3f7fd6", alpha=0.45)
        ax.fill(*rect(a, X - GX / 2, X + GX / 2, Y - GY / 2, Y + GY / 2).exterior.xy, color="#1f2937", alpha=0.8)
        ax.text(*(42 * np.array([np.cos(np.radians(a)), np.sin(np.radians(a))])), f"{a}", ha="center", va="center", fontsize=8)
    ax.set_title(f"{name}: cup z {o['cup_z'][0]:.1f}-{o['cup_z'][1]:.1f}\nframe section at z {zc:.1f}; red = cup meets frame", fontsize=10)
    ax.set_aspect("equal"); ax.set_xlim(-48, 48); ax.set_ylim(-48, 48); ax.grid(alpha=0.2)
fig.suptitle("Encoder cups under the 8 curl drivers. Dark: motor. Blue: encoder cup clear. Red: cup meets the frame. Orange: lift ring.", fontsize=11, y=0.99)
fig.tight_layout(rect=(0,0,1,0.95)); fig.savefig(os.path.join(HERE, "fig_encoders.png"), dpi=110)

# ---- figure 2: the winch leg in section with the new stop
fig, ax = plt.subplots(figsize=(8.4, 6.6))
ax.add_patch(plt.Rectangle((L["x_in"], L["z0"]), L["x_out"] - L["x_in"], bridge_now - L["z0"], color="#9aa3ad", label="leg bridge now"))
s = res["stop"]
ax.add_patch(plt.Rectangle((L["x_in"], bridge_now), L["x_out"] - L["x_in"], s["grow_mm"], color="#d84a3a", alpha=0.8, label=f"added: stop at 85 % (+{s['grow_mm']} mm)"))
ax.add_patch(plt.Rectangle((L["x_rim"], L["z_rim"]), L["x_out"] - L["x_rim"], 3, color="#9aa3ad"))
ax.add_patch(plt.Rectangle((L["x_in"], SL["z_top0"] + 0.2), L["x_out"] - L["x_in"], L["z_rim"] - SL["z_top0"] - 0.2, color="#9aa3ad", label="leg top (0 % stop, already there)"))
ax.plot([X, X], MD.SCREW["z"], color="#333", lw=2.5, label="M2 lead screw")
for c, col in ((0.0, "#3f7fd6"), (0.75, "#2e9e5b"), (0.85, "#e0a030")):
    zb = slider_bottom(c); ax.add_patch(plt.Rectangle((SL["x"][0], zb), SL["x"][1] - SL["x"][0], SL["h"], fill=False, ec=col, lw=2, label=f"slider at {int(c * 100)} %"))
ax.add_patch(plt.Rectangle((SL["x"][0], slider_bottom(1.0)), SL["x"][1] - SL["x"][0], SL["h"], fill=False, ec="#999", lw=1, ls="--", label="slider at 100 % (now reachable)"))
ax.set_xlim(20, 34); ax.set_ylim(62, 94); ax.set_aspect("equal"); ax.set_xlabel("radius x (mm)"); ax.set_ylabel("z (mm)")
ax.set_title("Winch leg section: the 85 % hard stop", fontsize=11); ax.legend(fontsize=8, loc="center left", bbox_to_anchor=(1.02, 0.5)); ax.grid(alpha=0.2)
fig.tight_layout(); fig.savefig(os.path.join(HERE, "fig_stop.png"), dpi=120)
