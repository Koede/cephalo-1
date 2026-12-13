"""Revolver tool hand: video of the tool-change sim (toolhand_revolver_sim.py), rendered with the project rasterizer (../render.py).
Left: the whole hand on the coupler, slow orbit.  Right top: section on the tool axis (cut at y = 0), close on the chamber, bulkhead
and barrel.  Right bottom: phase, axes and servo loads.  Plays at half the real speed (clock shows real time).

python3 toolhand_revolver_sim_video.py still <t>          one frame at real time t -> sim_still.png
python3 toolhand_revolver_sim_video.py chunk <i> <n>      frames i, i+n, ... -> vframes/
python3 toolhand_revolver_sim_video.py join               -> toolhand_revolver_sim.mp4
"""
import os, sys, math, subprocess
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE); sys.path.insert(0, os.path.dirname(HERE))
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import manifold3d as mf
import render as RD
import toolhand_revolver_cad as C
import toolhand_revolver_sim as SIM

W, H = 1600, 900
LW = 980                         # left view width
RW, RH = W - LW, 560             # section view
SPEED = 0.5                      # video plays at half real speed
FPS = 30
S = 0.01; LIFT = 40.0
OUT = os.path.join(HERE, "vframes")
HI = np.array([0.90, 0.30, 0.16])
AZ0, AZ1, ER, EZ = float(os.environ.get("AZ0", 200)), 30.0, 430.0, 290.0


def rgb(h):
    h = h.lstrip("#"); return np.array([int(h[i:i + 2], 16) / 255.0 for i in (0, 2, 4)])


_REF = {}


def ref():
    if not _REF:
        parts = SIM.ref_parts(); parts.update(SIM.coupler_ref())
        for n, (m, col, g, metal) in parts.items():
            me = m.to_mesh()
            _REF[n] = (m, np.asarray(me.vert_properties)[:, :3].astype(float), np.asarray(me.tri_verts).astype(np.int64), rgb(col), g)
    return _REF


_TL = {}


def timeline():
    if not _TL:
        tl, ch = SIM.demo(); ts = np.arange(0.0, tl.t, SIM.DT); rows = SIM.loads(tl, ts)
        _TL.update(tl=tl, rows=rows, t=np.array([r["t"] for r in rows]))
    return _TL["tl"], _TL["rows"], _TL["t"]


def poses_at(t):
    tl, rows, tt = timeline()
    x, v, a, seg = tl.state(t)
    sel = seg["sel"] if x["s"] > 1e-9 else -1
    return SIM.Poser().poses(x, sel, SIM.cart_turns(tl, t)), x, v, seg


def prims(PZ, hi, cut=None, hide=()):
    out = []; pid = 20
    for n, (m, V, F, col, g) in ref().items():
        if g in hide:
            continue
        M = SIM.pose_of(n, PZ)
        c = HI if (hi is not None and n in ("cart%d" % hi, "tool%d" % hi)) else col
        if cut is not None:
            mm = m.transform(M[:3, :4]) ^ cut
            if mm.is_empty():
                continue
            me = mm.to_mesh(); Vw = np.asarray(me.vert_properties)[:, :3].astype(float); Fw = np.asarray(me.tri_verts).astype(np.int64)
        else:
            Vw = V @ M[:3, :3].T + M[:3, 3]; Fw = F
        if len(Fw) == 0:
            continue
        Vw = Vw.copy(); Vw[:, 2] += LIFT; Vw *= S
        pid += 1; out.append((Vw, Fw, np.tile(c, (len(Fw), 1)), pid))
    return out


def cam(eye, target, fov):
    e = np.asarray(eye, float).copy(); t = np.asarray(target, float).copy(); e[2] += LIFT; t[2] += LIFT
    return RD.Camera(e * S, t * S, fov)


CUT = C.box(-300, 300, -300, 0.0, -100, 400)
try:
    FONT = ImageFont.load_default(size=22); FS = ImageFont.load_default(size=16); FB = ImageFont.load_default(size=26)
except TypeError:
    FONT = FS = FB = ImageFont.load_default()


def bar(d, x, y, w, frac, col, label, val):
    d.text((x, y), label, fill=(225, 225, 225), font=FS)
    d.text((x + w, y), val, fill=(255, 255, 255), font=FS, anchor="ra")
    y += 21; d.rectangle([x, y, x + w, y + 8], fill=(45, 48, 55))
    d.rectangle([x, y, x + int(w * max(0.0, min(1.0, frac))), y + 8], fill=col)


def lcol(f):
    return (224, 75, 57) if f > 0.8 else (224, 163, 58) if f > 0.45 else (57, 160, 224)


def frame(t):
    tl, rows, tt = timeline()
    PZ, x, v, seg = poses_at(t)
    hi = seg["sel"] if seg["sel"] >= 0 else None
    r = rows[int(np.clip(np.searchsorted(tt, t), 0, len(rows) - 1))]
    # left: whole hand, slow orbit
    az = math.radians(AZ0 + AZ1 * t / tl.t)
    eye = [ER * math.cos(az), ER * math.sin(az), EZ]
    imgL = Image.fromarray(RD.render(prims(PZ, hi), cam(eye, [0, 0, 98], 33.0), LW, H, ss=2, fog=(30.0, 90.0)))
    # right: section on the tool axis, from +y
    imgR = Image.fromarray(RD.render(prims(PZ, hi, cut=CUT, hide=("coupler",)), cam([-10, 340, 128], [-6, 0, 122], 34.0), RW, RH, ss=2, fog=(30.0, 90.0)))
    img = Image.new("RGB", (W, H), (21, 23, 27)); img.paste(imgL, (0, 0)); img.paste(imgR, (LW, 0))
    d = ImageDraw.Draw(img)
    d.rectangle([0, 0, LW, 44], fill=(255, 255, 255))
    d.text((14, 10), "Revolver tool hand: select, feed, spin, retract (real CAD, real servo speeds)", fill=(20, 20, 20), font=FONT)
    d.rectangle([LW, 0, W, 34], fill=(240, 240, 240))
    d.text((LW + 10, 7), "Section on the tool axis", fill=(20, 20, 20), font=FS)
    # HUD
    y0 = RH + 8; x0 = LW + 16; wbar = RW - 32
    d.text((x0, y0), seg["label"] if seg["label"] != "settle" else "settle (servo stops, next command)", fill=(240, 194, 122), font=FS)
    tool = SIM.TOOL_SHORT[seg["sel"]] if seg["sel"] >= 0 else "none, parked"
    d.text((x0, y0 + 24), f"tool: {tool}", fill=(230, 230, 230), font=FS)
    d.text((x0, y0 + 46), f"cylinder {x['cyl']:+.0f}°   feed {x['s']:.1f} / {C.STROKE:.0f} mm   barrel {x['spin'] % 360:.0f}°, {v['spin'] / 6:.0f} rpm",
           fill=(230, 230, 230), font=FS)
    k3, kh = SIM.SERVO["STS3032"]["stall"], SIM.SERVO["ST3215-HS"]["stall"]
    f1, f2, f3 = abs(r["tq_sel"]) / k3, abs(r["tq_feed"]) / k3, abs(r["tq_spin"]) / kh
    bar(d, x0, y0 + 76, wbar, f1, lcol(f1), "selector STS3032 torque / stall", f"{abs(r['tq_sel']):.2f} N·m")
    bar(d, x0, y0 + 112, wbar, f2, lcol(f2), "feed STS3032 torque / stall", f"{abs(r['tq_feed']):.2f} N·m")
    bar(d, x0, y0 + 148, wbar, f3, lcol(f3), "spin ST3215-HS torque / stall", f"{abs(r['tq_spin']):.2f} N·m")
    fp = r["I_pin"] / SIM.PIN_LIMIT_A
    bar(d, x0, y0 + 184, wbar, fp, lcol(fp), "12 V pin current / 5.2 A", f"{r['I_pin']:.2f} A")
    wk = f"{r['push']:.0f} N push on the finger" if r["push"] else f"{r['pull']:.0f} N pull on the barrel lip" if r["pull"] else ""
    d.text((x0, y0 + 222), wk, fill=(200, 200, 200), font=FS)
    d.text((x0, y0 + 250), "loads est. (rotor inertia, friction)", fill=(130, 130, 130), font=FS)
    # clock + timeline strip on the left view
    d.rectangle([14, H - 46, LW - 14, H - 14], fill=(30, 32, 37))
    for sg in tl.segs:
        if sg["axis"] is None or sg["label"] == "settle":
            continue
        c = {"cyl": (120, 140, 170), "s": (47, 154, 99), "spin": (61, 134, 214)}[sg["axis"]]
        xa = 14 + (LW - 28) * sg["t0"] / tl.t; xb = 14 + (LW - 28) * (sg["t0"] + sg["T"]) / tl.t
        d.rectangle([xa, H - 40, max(xa + 1, xb), H - 20], fill=c)
    xc = 14 + (LW - 28) * t / tl.t; d.line([xc, H - 50, xc, H - 10], fill=(240, 80, 60), width=3)
    d.text((LW - 16, 54), f"t = {t:5.2f} s (real)   played at {SPEED}x speed", fill=(30, 30, 30), font=FS, anchor="ra")
    d.text((20, H - 70), "grey: selector turns   green: feed   blue: barrel spin", fill=(60, 60, 60), font=FS)
    return img


def times():
    tl, rows, tt = timeline()
    n = int(tl.t / SPEED * FPS)
    return [min(i * SPEED / FPS, tl.t - 1e-6) for i in range(n)]


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "still":
        frame(float(sys.argv[2])).save(os.path.join(HERE, "sim_still.png")); print("sim_still.png")
    elif cmd == "chunk":
        i, n = int(sys.argv[2]), int(sys.argv[3]); os.makedirs(OUT, exist_ok=True)
        T = times()
        for j in range(i, len(T), n):
            p = os.path.join(OUT, "f%05d.png" % j)
            if not os.path.exists(p):
                frame(T[j]).save(p)
        print("chunk", i, "done")
    elif cmd == "join":
        out = os.path.join(HERE, "toolhand_revolver_sim.mp4")
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(FPS), "-i", os.path.join(OUT, "f%05d.png"),
                        "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "22", "-movflags", "+faststart", out], check=True)
        print(out, round(os.path.getsize(out) / 1e6, 2), "MB")
