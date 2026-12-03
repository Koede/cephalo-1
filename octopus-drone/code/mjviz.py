"""Render a MuJoCo model's own collision geometry (boxes, cylinders, spheres) with render.py: what the sim sees."""
import numpy as np
import mujoco
from geom import box, frustum, sphere, Scene
from render import Camera, render


def mj_scene(m, d, skip_world=True):
    sc = Scene()
    for g in range(m.ngeom):
        if skip_world and m.geom_bodyid[g] == 0:
            continue
        if m.geom_rgba[g][3] == 0:
            continue
        p = d.geom_xpos[g].copy(); R = d.geom_xmat[g].reshape(3, 3).copy(); s = m.geom_size[g]
        col = m.geom_rgba[g][:3]
        nm = m.geom(g).name
        if nm.startswith("d"):
            col = (0.95, 0.75, 0.2)
        t = m.geom_type[g]
        if t == mujoco.mjtGeom.mjGEOM_BOX:
            sc.add(box(p, R, 2 * s, col))
        elif t == mujoco.mjtGeom.mjGEOM_CYLINDER:
            sc.add(frustum(p - R[:, 2] * s[1], p + R[:, 2] * s[1], s[0], s[0], col, n=24))
        elif t == mujoco.mjtGeom.mjGEOM_SPHERE:
            sc.add(sphere(p, s[0], col))
    return sc


def snap(m, d, path, eye, tgt, W=800, H=500, fov=34):
    from PIL import Image
    img = render(mj_scene(m, d).prims, Camera(eye, tgt, fov), W, H, ss=2, fog=(5, 12))
    Image.fromarray(img).save(path)
