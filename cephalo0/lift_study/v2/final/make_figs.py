#!/usr/bin/env python3
"""Cephalo-0 v2 arm-frame study: the three report figures.

Reads final_round2.json (same folder) and the legs_sweep model (calc/legs/legs_sweep.py, imported, nothing re-swept there).
Writes ../fig_variants.png, ../fig_top_variants.png, ../fig_leg_walk.png.
Run: python3 -I make_figs.py   (numpy, matplotlib).  Every number drawn comes from final_round2.json or is recomputed here
with the same functions [calc]; segment outlines are sketches, not CAD.
"""
import json, math, os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Circle, Arc, FancyArrowPatch, Rectangle

HERE = os.path.dirname(os.path.abspath(__file__))
V2 = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(V2, "calc", "legs"))
import legs_sweep as LS                                   # noqa: E402

J = json.load(open(os.path.join(HERE, "final_round2.json")))
RS = 150.0                                                # mm sphere radius [repo]
W_CRIT = {"C1": 0.18, "C2": 0.18, "C3": 0.11, "C4": 0.15, "C5": 0.12, "C6": 0.12, "C7": 0.09, "C8": 0.05}
NAMES = {"V1": "V1 rev6.1 baseline", "V2": "V2-R2 feather-yoke quad", "V3": "V3 twin-band quad",
         "V4": "V4-R2 hexapod 3+3", "V5": "V5 swashplate", "V6": "V6 rotor-yaw shuffle",
         "V7": "V7 worm / belt", "V8": "V8 2-axis knee"}
plt.rcParams.update({"font.size": 10, "axes.titlesize": 11})
CA, CB, CF, CS = "#1f6fb4", "#d9761c", "#666666", "#2a9d4b"

# =============================================================== figure 1: variant comparison
def fig_variants():
    sc, tot = J["scores"], J["totals"]
    order = sorted(tot, key=lambda k: tot[k])
    hover = {"V1": 2.59, "V2": J["cand"]["Q"]["h"]["res"]["full"]["t"], "V3": 1.80, "V4": J["cand"]["H"]["h"]["res"]["full"]["t"],
             "V5": 1.79, "V6": 1.91, "V7": 1.96, "V8": 2.30}       # [calc: scores.json / final_round2.json / V3 refine]
    cost = {"V1": 1676, "V2": J["cand"]["Q"]["bom"]["total"], "V3": 2455, "V4": J["cand"]["H"]["bom"]["total"],
            "V5": 1999, "V6": 2279, "V7": 1400, "V8": 1966}         # USD [calc on guessed prices]
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(16, 6.8), gridspec_kw=dict(width_ratios=[1.25, 1]))
    cmap = plt.get_cmap("tab10")
    left = np.zeros(len(order))
    for i, c in enumerate(W_CRIT):
        vals = np.array([W_CRIT[c] * sc[k][c] for k in order])
        a1.barh(range(len(order)), vals, left=left, color=cmap(i), edgecolor="white", label=f"{c} (w {W_CRIT[c]:.2f})")
        left += vals
    for j, k in enumerate(order):
        a1.text(left[j] + 0.05, j, f"{tot[k]:.2f}", va="center", fontweight="bold")
    a1.set_yticks(range(len(order)), [NAMES[k] for k in order])
    a1.set_xlim(0, 8.2)
    a1.set_xlabel("weighted score (0-10), Round 2 [calc]")
    a1.set_title("Round 2 totals by criterion (V2, V4 rebuilt; V3 corrected by its attack)")
    a1.legend(loc="lower right", fontsize=8, ncol=2, frameon=True)
    for k in order:
        x, y = hover[k], sc[k]["C2"]
        gate = sc[k]["C1"] > 0
        a2.scatter(x, y, s=cost[k] / 6, color=(CS if gate else "#c0392b"), alpha=0.75, edgecolor="k", zorder=3)
        a2.annotate(f"{k}\n{cost[k]:.0f} USD", (x, y), textcoords="offset points", xytext=(10, -4), fontsize=8.5)
    a2.axvline(1.5, color="k", ls="--", lw=1)
    a2.text(1.52, 0.3, "1.5 min: C1 = 0 below this", fontsize=8.5, rotation=90, va="bottom")
    a2.set_xlabel("hover on 60 Wh, full disc (min) [calc]")
    a2.set_ylabel("C2 walking score (0-10) [calc]")
    a2.set_xlim(1.2, 2.8); a2.set_ylim(-0.5, 10.5)
    a2.set_title("Fly vs walk. Green: passes the flight gate (C1 > 0).\nRed: fails it on torque, voltage or mass. Bubble area ~ build cost")
    a2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(V2, "fig_variants.png"), dpi=130)
    plt.close(fig)

# =============================================================== drawing helpers
def box(ax, p0, ang, L, T, color, outward=1, alpha=0.85, lw=1.0):
    """segment drawn as a rectangle from p0 along angle ang (rad), thickness T on the 'outward' side (+1 left of the direction)."""
    d = np.array([math.cos(ang), math.sin(ang)]); n = np.array([-d[1], d[0]]) * outward
    p0 = np.asarray(p0, float)
    pts = [p0, p0 + d * L, p0 + d * L - n * T, p0 - n * T]
    ax.add_patch(Polygon(pts, closed=True, fc=color, ec="k", lw=lw, alpha=alpha))
    return p0 + d * L

def sphere(ax, seamA, seamB, eye=True, label=True):
    ax.add_patch(Circle((0, 0), RS, fc="#f4f4f4", ec="k", lw=1.2))
    for pol, txt in ((seamA, "seam cap A / band B"), (seamB, "seam band B / body")):
        r = RS * math.sin(math.radians(pol)); z = -RS * math.cos(math.radians(pol))
        ax.plot([-r, r], [z, z], color="k", lw=0.8, ls=(0, (4, 2)))
    if label:
        ax.text(0, -RS + 25, "cap A\n(rotor A)", ha="center", fontsize=8, color=CA)
        zb = -RS * math.cos(math.radians((seamA + seamB) / 2))
        ax.text(0, zb - 6, "band B (rotor B)", ha="center", fontsize=8, color=CB)
        ax.text(0, 70, "fixed body\n+ mast", ha="center", fontsize=8, color=CF)
    ax.plot([0, 0], [-RS - 4, RS - 18], color=CF, lw=2.5, alpha=0.6)
    if eye:
        ax.add_patch(Circle((0, RS - 22), 13, fc="#333", ec="k"))
        ax.add_patch(Circle((3, RS - 19), 4, fc="w", ec="none"))

def hinge_xy(polar):
    return np.array([RS * math.sin(math.radians(polar)), -RS * math.cos(math.radians(polar))])

def stowed_arm(ax, polar, segs, color, side=1):
    """arm stowed flush along the meridian, from the hinge upward, each segment a chord of the sphere."""
    p = polar
    for (L, w, T) in segs:
        Lmm, Tmm = L * 1e3, T * 1e3
        dp = math.degrees(Lmm / RS)
        a0 = hinge_xy(p); a1 = hinge_xy(p + dp)
        a0[0] *= side; a1[0] *= side
        ang = math.atan2(a1[1] - a0[1], a1[0] - a0[0])
        box(ax, a0, ang, math.hypot(*(a1 - a0)), Tmm, color, outward=-side)
        p += dp
    return p

def straight_arm(ax, root, ang, segs, color, outward=1):
    p = np.asarray(root, float)
    for (L, w, T) in segs:
        p = box(ax, p, ang, L * 1e3, T * 1e3, color, outward=outward)
    return p

def leg(ax, hip, side, a, segs, q1, q2, precurl_each, color, toe_curl=10.0):
    """leg in its own vertical plane: root yoke + seg 1 (femur, pin to pin a), then the tibia chain with the knuckle
    toggles at the stow curl, toe up. q1 femur elevation (rad, +up), q2 knee (rad, tibia chord relative to femur)."""
    hip = np.asarray(hip, float)
    ang_f = q1 if side > 0 else math.pi - q1
    d = np.array([math.cos(ang_f), math.sin(ang_f)])
    knee = hip + d * a
    ax.plot(*zip(hip, hip + d * (a - segs[0][0] * 1e3)), color="k", lw=4, solid_capstyle="butt")   # root yoke
    box(ax, hip + d * (a - segs[0][0] * 1e3), ang_f, segs[0][0] * 1e3, segs[0][2] * 1e3, color, outward=side)
    # tibia: chord turned by precurl; first segment starts precurl_total back along the curl
    n_tib = len(segs) - 2 if len(segs) > 4 else len(segs) - 1
    tib = segs[1:1 + n_tib]
    tot_curl = precurl_each * (n_tib - 1)
    ang_c = ang_f + (q2 if side > 0 else -q2)
    # chord direction = first segment direction turned by the chord angle; solve first-seg direction
    xs = ys = 0.0; a_ = 0.0
    for (L, w, T) in tib:
        xs += L * math.cos(a_); ys += L * math.sin(a_); a_ += math.radians(-precurl_each)
    chord_off = math.atan2(ys, xs)
    ang = ang_c - (chord_off if side > 0 else -chord_off)
    p = knee
    for (L, w, T) in tib:
        p = box(ax, p, ang, L * 1e3, T * 1e3, color, outward=side)
        ax.plot(*p, "o", ms=3, color="k")
        ang += math.radians(-precurl_each) * (1 if side > 0 else -1)
    if len(segs) > 1 + n_tib:
        L, w, T = segs[1 + n_tib]
        ta = math.radians(toe_curl) if side > 0 else math.pi - math.radians(toe_curl)    # toe points outward, tipped up
        box(ax, p, ta, L * 1e3, T * 1e3, color, outward=side, alpha=0.5)
    ax.plot(*hip, "o", ms=6, color="k"); ax.plot(*knee, "o", ms=5, color="k")
    return knee, p

def ik_mid(pA, polar, rf, belly, a, b):
    hx, hz = RS * math.sin(math.radians(polar)), -RS * math.cos(math.radians(polar))
    zc = -(RS + belly) + LS.BARREL * 1e3
    s = LS.ik2((rf - hx) / 1e3, (zc - hz) / 1e3, a / 1e3, b / 1e3)
    return (hx, hz), s

# =============================================================== figure 2: top variants, three modes
def fig_top():
    rows = [("Q", "V2-R2 feather-yoke quad (PICK): 4 arms, 2 per rotor"), ("H", "V4-R2 hexapod 3+3 (BACKUP): 6 arms, 3 per rotor")]
    fig, axs = plt.subplots(2, 3, figsize=(20, 10.5))
    for r, (key, title) in enumerate(rows):
        c = J["cand"][key]; d = J["cand_def"][key]
        pA, pB = c["pA"], 75.0
        segA, segB = d["segA"], d["segB"]
        gA, gB = c["geomA"], c["geomB"]
        th = c["h"]["rot"]
        # ---- ball
        ax = axs[r, 0]
        sphere(ax, 50, 100)
        endA = stowed_arm(ax, pA, segA, CA, side=1)
        endB = stowed_arm(ax, pB, segB, CB, side=-1)
        ax.annotate(f"A arm stowed in its meridian slot\nhinge polar {pA} deg, {sum(s[0] for s in segA)*1e3:.0f} mm long\nstow margin {c['stow'][0]:.0f} mm to the mast keep-out",
                    xy=hinge_xy(pA), xytext=(40, -285), fontsize=8.5, arrowprops=dict(arrowstyle="->"))
        hb = hinge_xy(pB); hb[0] *= -1
        ax.annotate(f"B arm (rotated into view)\nhinge polar 75 deg, {sum(s[0] for s in segB)*1e3:.0f} mm\nstow margin {c['stow'][1]:.0f} mm",
                    xy=hb, xytext=(-410, -285), fontsize=8.5, arrowprops=dict(arrowstyle="->"))
        ax.text(0, -RS - 16, "pole foot ring r 50 mm (TPU)", ha="center", fontsize=8)
        ax.set_title(f"{title}\nBALL: rotors parked on the Hirth index, knuckles on curled-end toggles + detents", fontsize=10)
        # ---- propeller
        ax = axs[r, 1]
        sphere(ax, 50, 100, label=False)
        for side in (1, -1):
            for g, pol, segs, col, gg in (("A", pA, segA, CA, gA), ("B", pB, segB, CB, gB)):
                h = hinge_xy(pol); h[0] *= side
                root = np.array([side * gg["r0"] * 1e3, gg["z"] * 1e3])
                ax.plot([h[0], root[0]], [h[1], root[1]], color="k", lw=3)
                straight_arm(ax, root, 0.0 if side > 0 else math.pi, segs, col, outward=1 if side > 0 else -1)
        ax.annotate("", xy=(gA["R"] * 1e3, gA["z"] * 1e3 - 45), xytext=(gA["r0"] * 1e3, gA["z"] * 1e3 - 45),
                    arrowprops=dict(arrowstyle="<->", color=CA))
        ax.text((gA["R"] + gA["r0"]) / 2 * 1e3, gA["z"] * 1e3 - 62, f"rotor A blade r {gA['r0']*1e3:.0f}-{gA['R']*1e3:.0f} mm", ha="center", fontsize=8.5, color=CA)
        ax.annotate("", xy=(-gB["R"] * 1e3, gB["z"] * 1e3 + 40), xytext=(-gB["r0"] * 1e3, gB["z"] * 1e3 + 40),
                    arrowprops=dict(arrowstyle="<->", color=CB))
        ax.text(-(gB["R"] + gB["r0"]) / 2 * 1e3, gB["z"] * 1e3 + 50, f"rotor B blade r {gB['r0']*1e3:.0f}-{gB['R']*1e3:.0f} mm", ha="center", fontsize=8.5, color=CB)
        dz = (gB["z"] - gA["z"]) * 1e3
        ax.annotate("", xy=(gB["R"] * 1e3 - 10, gB["z"] * 1e3), xytext=(gB["R"] * 1e3 - 10, gA["z"] * 1e3),
                    arrowprops=dict(arrowstyle="<->", color="k"))
        ax.text(gB["R"] * 1e3 - 6, (gA["z"] + gB["z"]) / 2 * 1e3, f" planes {dz:.0f} mm\n gap {c['gaps']['hover +6 deg, cone A+1/B-1']:.1f} mm\n at hover +6 deg,\n cone +-1 deg", fontsize=8, va="center")
        ax.text(0, -RS - 150,
                f"A {th['A']['rpm']:.0f} rpm, B {th['B']['rpm']:.0f} rpm (counter-rotating); theta75 {th['A']['theta']:.1f}/{th['B']['theta']:.1f} deg by the feather (hip roll) servo\n"
                f"hover {c['h']['res']['full']['t']:.2f} min on 60 Wh; torque {c['h']['worst']:.2f} of the continuous limit; 2 x MN6007II per rotor on an HTD 3M belt",
                ha="center", fontsize=8.5)
        ax.set_title("PROPELLER: Hirth open, arms straight on the hand3 back stops,\nhip pitch servo holds the cone at about 0.5 deg", fontsize=10)
        # ---- legs
        ax = axs[r, 2]
        L = c["legs"]; rf, belly = L["rf"] * 1e3, L["belly"] * 1e3
        ax.add_patch(Circle((0, belly + RS), RS, fc="#f4f4f4", ec="k", lw=1.2))
        ax.plot([0, 0], [belly - 2, belly + 2 * RS - 18], color=CF, lw=2.5, alpha=0.6)
        ax.add_patch(Circle((0, belly + 2 * RS - 22), 13, fc="#333", ec="k"))
        ax.plot([-420, 420], [0, 0], color="k", lw=2)
        ax.fill_between([-420, 420], [0, 0], [-12, -12], color="#cfc6b8")
        for side, g, pol, segs, col in ((1, "A", pA, segA, CA), (-1, "B", pB, segB, CB)):
            a = d["femur"] * 1e3; b = (d["tibA"] if g == "A" else d["tibB"]) * 1e3
            (hx, hz), s = ik_mid(pA, pol, rf, belly, a, b)
            hip = np.array([side * hx, hz + RS + belly])
            pre = math.degrees(segs[2][0] * 1e3 / RS) if g == "A" else 0.0     # stow curl per distal knuckle = seg length / R [calc]
            if s is None:
                continue
            leg(ax, hip, side, a, segs, s[0], s[1], pre, col)
            rg = L["rng"][g]
            ax.text(side * 300, 170 if g == "A" else 120,
                    f"{g} leg (in its own plane)\nhip pitch {rg['q1'][0]:.0f} to {rg['q1'][1]:.0f} deg\nknee {rg['q2'][0]:.0f} to {rg['q2'][1]:.0f} deg\nhip roll {rg['roll'][0]:.0f} to {rg['roll'][1]:.0f} deg",
                    ha="center", fontsize=8.5, color=col)
        ax.text(0, -45, f"foot circle r {rf:.0f} mm, belly {belly:.0f} mm, static margin {L['margin']:.1f} mm, worst servo {L['worst']:.2f} x rated, {L['speed']:.0f} mm/s",
                ha="center", fontsize=8.5)
        ax.set_title("LEGS: Hirth locked, pogo power; hip roll + hip pitch + knee driven,\nK2/K3 on curled toggles, toe K4 up", fontsize=10)
        for ax in axs[r]:
            ax.set_aspect("equal"); ax.set_xlim(-420, 420); ax.set_ylim(-305, 200)
            ax.set_xticks([]); ax.set_yticks([])
        axs[r, 2].set_ylim(-75, 430)
    fig.text(0.5, 0.005, "Side views, mm, sketch to scale from final_round2.json. Segments are 90 mm wide (into the page), wider than long. "
             "Blue = rotor A arms, orange = rotor B arms. Seams drawn schematically [guessed].", ha="center", fontsize=9)
    fig.tight_layout(rect=(0, 0.02, 1, 1))
    fig.savefig(os.path.join(V2, "fig_top_variants.png"), dpi=110)
    plt.close(fig)

# =============================================================== figure 3: the picked leg and its walk
def crawl_frames(rf, S, beta=0.85, sway_max=0.060):
    """re-run the legs_sweep crawl to recover the best sway amplitude and phase, then the 3-foot frame with the least margin [calc]."""
    az = {"LF": 45, "LH": 135, "RH": 225, "RF": 315}
    off = {"LH": 0.25, "LF": 0.5, "RH": 0.75, "RF": 0.0}
    nom = {k: np.array([rf * math.cos(math.radians(a)), rf * math.sin(math.radians(a))]) for k, a in az.items()}
    best = None
    for A_s in np.linspace(0, sway_max, 10):
        for psi in np.linspace(0, 2 * math.pi, 24, endpoint=False):
            mins = 1e9; tmin = 0
            for t in np.linspace(0, 1, 200, endpoint=False):
                ycg = A_s * math.tanh(3 * math.sin(2 * math.pi * t + psi)) / math.tanh(3)
                feet = [[nom[k][0] + S / 2 - S * ((t - off[k]) % 1) / beta, nom[k][1]] for k in az if (t - off[k]) % 1 < beta]
                m = LS.margin_poly(feet, (0.0, ycg))
                if m < mins:
                    mins, tmin = m, t
            if best is None or mins > best[0]:
                best = (mins, A_s, psi, tmin)
    mins, A_s, psi, tmin = best
    def frame(t):
        ycg = A_s * math.tanh(3 * math.sin(2 * math.pi * t + psi)) / math.tanh(3)
        feet = {}
        for k in az:
            ph = (t - off[k]) % 1
            if ph < beta:
                feet[k] = (nom[k][0] + S / 2 - S * ph / beta, nom[k][1], True)
            else:
                u = (ph - beta) / (1 - beta)
                feet[k] = (nom[k][0] - S / 2 + S * u, nom[k][1], False)
        return feet, ycg
    return dict(margin=mins, A_s=A_s, psi=psi, tmin=tmin, frame=frame, off=off, az=az, beta=beta)

def fig_leg():
    c = J["cand"]["Q"]; d = J["cand_def"]["Q"]; L = c["legs"]; kn = J["knee"]["Q"]
    rf, belly = L["rf"], L["belly"]
    pA = c["pA"]
    fig = plt.figure(figsize=(19, 16))
    gs = fig.add_gridspec(3, 3, width_ratios=[1.3, 1, 1], height_ratios=[1.15, 0.5, 0.6])
    # ---- (a) leg build, A leg at mid stance
    ax = fig.add_subplot(gs[0, 0])
    a, b = d["femur"] * 1e3, d["tibA"] * 1e3
    (hx, hz), s = ik_mid(pA, pA, rf * 1e3, belly * 1e3, a, b)
    ax.add_patch(Circle((0, 0), RS, fc="#f4f4f4", ec="k"))
    zf = -(RS + belly * 1e3)
    ax.plot([-40, 300], [zf, zf], color="k", lw=2); ax.fill_between([-40, 300], [zf, zf], [zf - 8, zf - 8], color="#cfc6b8")
    knee, foot = leg(ax, (hx, hz), 1, a, d["segA"], s[0], s[1], 15.3, CA)
    ax.annotate("hip roll (feather) yoke: STS3215 + printed 3:1,\n51100 thrust + 2 x 6800ZZ; axis along the arm\n= lateral DOF on the ground, blade pitch in flight",
                xy=(hx, hz), xytext=(-150, 10), fontsize=8.5, arrowprops=dict(arrowstyle="->"))
    ax.annotate(f"hip pitch: STS3250 + printed 2.5:1\n(the arm's swing hinge, polar {pA} deg)", xy=(hx + 3, hz - 3), xytext=(-150, -165), fontsize=8.5,
                arrowprops=dict(arrowstyle="->"))
    ax.annotate(f"knee K1: STS3215 in seg 1 (66 x 90 x 30),\nGT2 12T -> 24T belt 2:1, pin {kn['pin']} mm deep,\npalm reliefs {kn['c1']}/{kn['c2']:.0f} mm, curl cap {kn['cap']} deg",
                xy=knee, xytext=(150, 60), fontsize=8.5, arrowprops=dict(arrowstyle="->"))
    ax.annotate("K2, K3: STS3032 each, standing on their\ncurled-end toggles (15.3 deg, the stow curl)\nK4 toe: STS3032, curls up 20-40 deg in swing",
                xy=foot, xytext=(240, -120), fontsize=8.5, arrowprops=dict(arrowstyle="->"))
    ax.text(-150, 150, f"A leg = arm A: seg 1 66 mm (femur, hip pin to knee pin {a:.0f} mm)\n"
                       f"tibia segs 2-4 = 56/40/40 mm, chord {b:.0f} mm (curled 13.5 deg)\n"
                       f"all segments 90 mm wide; thin ones 16.5 mm thick\n"
                       f"B leg = arm B: tibia 56/40/24 mm straight, chord {d['tibB']*1e3:.0f} mm", fontsize=8.5,
            bbox=dict(fc="w", ec="0.6"))
    ax.set_aspect("equal"); ax.set_xlim(-160, 470); ax.set_ylim(zf - 20, 230)
    ax.set_title(f"(a) How the leg is made: A leg at mid-stance, foot circle r {rf*1e3:.0f} mm, belly {belly*1e3:.0f} mm")
    ax.set_xlabel("radial, mm"); ax.set_ylabel("height, mm")
    # ---- (b) ranges and torques
    ax = fig.add_subplot(gs[1, :])
    rows = [("hip roll", "STS3215", "3:1", L["rng"]["A"]["roll"], L["rng"]["B"]["roll"], "flight: feather (blade pitch) -3.9 .. +24", L["roll_srv"], L["srv"]["roll"]),
            ("hip pitch", "STS3250", "2.5:1", L["rng"]["A"]["q1"], L["rng"]["B"]["q1"], "flight: cone 0.5 held; stow: arm up to the slot", L["hip_srv"], L["srv"]["hip"]),
            ("knee K1", "STS3215", "2:1 belt", L["rng"]["A"]["q2"], L["rng"]["B"]["q2"], f"flight: straight on the back stop; curl cap {kn['cap']}", L["knee_srv"], L["srv"]["knee"]),
            ("K2, K3", "STS3032", "1:1 toggle", [15.3, 15.3], [0, 0], "stance, stow: curled toggle; flight: straight", 0.03, 0.19),
            ("K4 toe", "STS3032", "1:1", [20, 40], [20, 40], "toe up in swing; stow 15.3", 0.02, 0.13)]
    ax.axis("off")
    cells = [[r[0], r[1], r[2], f"{r[3][0]:.0f} .. {r[3][1]:.0f}", f"{r[4][0]:.0f} .. {r[4][1]:.0f}", r[5], f"{r[6]:.2f}", f"{r[7]:.2f}"] for r in rows]
    tb = ax.table(cellText=cells, colLabels=["joint", "motor", "drive", "A leg stance deg", "B leg stance deg", "other modes", "peak servo N m", "x rated (stall/3)"],
                  loc="upper left", cellLoc="center", bbox=[0.0, 0.25, 0.62, 0.75],
                  colWidths=[0.07, 0.07, 0.07, 0.08, 0.08, 0.2, 0.07, 0.08])
    tb.auto_set_font_size(False); tb.set_fontsize(9)
    ax.set_title("(b) Joints, stance ranges in the crawl (the 30 mm foot lift adds about 25 deg hip and 25 deg knee), peak servo torque [calc]")
    ax.text(0.64, 0.95, f"Peak foot load {L['fmax']:.1f} N (about W/2). Joint peaks: hip {L['hipJ']:.2f}, knee {L['kneeJ']:.2f}, roll {L['rollJ']:.2f} N m.\n"
                       f"Rated = stall/3 (STS3215 0.98, STS3250 1.63, STS3032 0.147 N m) [criteria].\n"
                       f"Knee bend needed {L['knee_need']:.0f} deg vs cap {kn['cap']} deg (10 deg margin rule).\n"
                       f"Hip yaw: none. The lateral DOF is the hip roll about the arm axis.\n"
                       f"K2/K3 toggles carry the inboard-foot curl load (coupler about 132 N [repo-V2 refine]).",
            transform=ax.transAxes, fontsize=8.8, va="top")
    # ---- (c) support polygon with one leg lifted
    ax = fig.add_subplot(gs[0, 1])
    cr = crawl_frames(rf, 0.060)
    feet, ycg = cr["frame"](cr["tmin"])
    ax.add_patch(Circle((0, 0), RS, fc="#f4f4f4", ec="k", lw=0.8))
    down = [(k, v) for k, v in feet.items() if v[2]]
    P = np.array([[v[0] * 1e3, v[1] * 1e3] for k, v in down])
    cen = P.mean(axis=0); P = P[np.argsort(np.arctan2(P[:, 1] - cen[1], P[:, 0] - cen[0]))]
    ax.add_patch(Polygon(P, closed=True, fc="#cfe8d4", ec=CS, lw=2))
    grp = {"LF": "A", "RH": "A", "LH": "B", "RF": "B"}
    for k, v in feet.items():
        col = CA if grp[k] == "A" else CB
        ax.plot(v[0] * 1e3, v[1] * 1e3, "o" if v[2] else "x", ms=11, color=col, mew=3)
        ax.text(v[0] * 1e3 + 8, v[1] * 1e3 + 8, f"{k} ({grp[k]}){'' if v[2] else ' LIFTED'}", fontsize=9)
    ax.plot(0, ycg * 1e3, "k*", ms=14)
    ax.text(5, ycg * 1e3 - 22, f"CG (sway {ycg*1e3:.0f} mm)", fontsize=9)
    ax.annotate("", xy=(40, 0), xytext=(-40, 0), arrowprops=dict(arrowstyle="->", lw=2))
    ax.text(-38, 8, "walk +x", fontsize=9)
    ax.set_aspect("equal"); ax.set_xlim(-260, 260); ax.set_ylim(-260, 260); ax.grid(alpha=0.3)
    ax.set_title(f"(c) Support polygon at the worst instant, one leg lifted:\nmargin {cr['margin']*1e3:.1f} mm geometric, {L['margin']:.1f} after the 1.5 mm CG error [calc]")
    ax.set_xlabel("x mm"); ax.set_ylabel("y mm")
    # ---- (d) step sequence
    ax = fig.add_subplot(gs[2, :])
    T = L["cycle_s"]
    ts = np.linspace(0, 1, 400)
    for i, k in enumerate(["LH", "LF", "RH", "RF"]):
        st = [((t - cr["off"][k]) % 1) < cr["beta"] for t in ts]
        col = CA if grp[k] == "A" else CB
        for j in range(len(ts) - 1):
            if st[j]:
                ax.add_patch(Rectangle((ts[j] * T, 3 - i - 0.35), (ts[1] - ts[0]) * T, 0.7, fc=col, ec="none", alpha=0.8))
        ax.text(-0.08 * T, 3 - i, f"{k} ({grp[k]})", va="center", ha="right")
    marg = []
    for t in ts:
        f, y = cr["frame"](t)
        pts = [[v[0], v[1]] for v in f.values() if v[2]]
        marg.append(LS.margin_poly(pts, (0.0, y)) * 1e3 - 1.5)
    ax2 = ax.twinx()
    ax2.plot(ts * T, marg, color="k", lw=1.5)
    ax2.plot(ts * T, [cr["frame"](t)[1] * 1e3 for t in ts], color="#8e44ad", lw=1.2, ls="--")
    ax2.set_ylabel("margin mm (black), body sway mm (purple dashed)")
    ax2.axhline(0, color="r", lw=0.8)
    ax.set_xlim(-0.02 * T, T); ax.set_ylim(-1, 4); ax.set_yticks([])
    ax.set_xlabel(f"time in one crawl cycle, s (cycle {T:.2f} s, swing {L['swing_s']:.2f} s, duty 0.85, stride 60 mm, speed {L['speed']:.0f} mm/s)")
    ax.set_title("(d) Step sequence: bars = foot on the ground. Lift order LH, LF, RH, RF. The body sways toward the three stance feet before each lift [calc]")
    # ---- (e) one swing, side view key poses
    ax = fig.add_subplot(gs[0, 2])
    ax.add_patch(Circle((0, 0), RS, fc="#f4f4f4", ec="k", lw=0.8))
    labs = []
    ax.plot([-20, 320], [zf, zf], color="k", lw=2)
    for j, (dx, lift, alpha, lab) in enumerate(((30, 0, 0.35, "1 rear of stride, loaded"), (0, 30, 0.6, "2 lifted 30 mm, toe up"),
                                                 (-30, 0, 0.9, "3 set down at the front"))):
        zc = -(RS + belly * 1e3) + LS.BARREL * 1e3 + lift
        sj = LS.ik2((rf * 1e3 - hx + dx) / 1e3, (zc - hz) / 1e3, a / 1e3, b / 1e3)
        if sj is None:
            continue
        kk, ff = leg(ax, (hx, hz), 1, a, d["segA"], sj[0], sj[1], 15.3, CA, toe_curl=40 if lift else 10)
        ax.text(ff[0], ff[1] + 14, str(j + 1), fontsize=10, fontweight="bold")
        labs.append(f"{lab}: hip pitch {math.degrees(sj[0]):.0f}, knee {math.degrees(sj[1]):.0f} deg")
    ax.text(-20, 105, "\n".join(labs), fontsize=8.5, va="top", bbox=dict(fc="w", ec="0.6"))
    ax.set_aspect("equal"); ax.set_xlim(-30, 330); ax.set_ylim(zf - 20, 115)
    ax.set_title("(e) One swing of the A leg in its plane (radial +-30 mm about rf)")
    fig.tight_layout()
    fig.savefig(os.path.join(V2, "fig_leg_walk.png"), dpi=110)
    plt.close(fig)
    return cr

if __name__ == "__main__":
    fig_variants()
    fig_top()
    cr = fig_leg()
    print(f"wrote fig_variants.png, fig_top_variants.png, fig_leg_walk.png; crawl geometric margin {cr['margin']*1e3:.1f} mm, "
          f"sway {cr['A_s']*1e3:.0f} mm, worst instant t = {cr['tmin']:.3f} of the cycle [calc]")
