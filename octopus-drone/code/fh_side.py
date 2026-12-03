import sys, fiddlehead as F, shovel_bench as B, numpy as np, mujoco, mjviz, render
from PIL import Image
def side(D, handle, times, out, dx=0.0, load=None):
    hd = dict(B.HANDLES[handle]); hd["L"] = 0.04; B.HANDLES["_vis"] = hd
    hh0 = hd.get("r", hd.get("b")); xs = D.get("xs", 45) * 1e-3 + dx
    segs0, _ = F.geometry(D)
    h_at = np.interp(xs * 1e3, [g['s'] for g in segs0], [g['h'] for g in segs0]) * 1e-3
    base = np.array([-xs, 0, 2 * hh0 + h_at + D.get('gap', 1.5) * 1e-3])
    xml, hw, hh, segs = F.build("_vis", D, base)
    m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m); ob = m.body("object").id
    ims = []
    for i in range(int(max(times) / m.opt.timestep) + 2):
        t = i * m.opt.timestep; d.ctrl[0] = D["tension"] * min(1, t / D.get("ramp", 0.8))
        if t > 1.3: d.eq_active[0] = 0
        d.xfrc_applied[ob] = 0
        if load and t > 1.7: d.xfrc_applied[ob, load[0]] = load[1] * min(1, (t - 1.7))
        mujoco.mj_step(m, d)
        if any(abs(t - x) < 1e-4 for x in times):
            ims.append(Image.fromarray(render.render(mjviz.mj_scene(m, d).prims, render.Camera((0.0, -0.30, 0.04), (0, 0, 0.03), 30), 420, 300, ss=2)))
    s = Image.new('RGB', (1260, 300 * ((len(ims) + 2) // 3)))
    for i, im in enumerate(ims): s.paste(im, ((i % 3) * 420, (i // 3) * 300))
    s.save(out)
if __name__ == "__main__":
    pass
