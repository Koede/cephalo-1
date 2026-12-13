"""Launch cup and landing bowl as sunken height-field pads in the floor, seen by the three ball spheres only.   python3 pads.py   writes mjcf/cephalo0_phys_cup.xml and mjcf/cephalo0_phys_bowl.xml
cup : spherical dish of radius of curvature 175 mm (R_ball + 25 mm, as the flight study), out to 25 deg polar angle: radius 74 mm, depth 16.4 mm, rim at floor level.   [assumed, flight/cephalo0-flight.md]
bowl: shallow dish of radius of curvature 1500 mm out to 300 mm radius (depth 30 mm) with the 175 mm cup in its centre out to 60 mm radius (10.4 mm more).  Total depth 40.4 mm: the blades clear the floor by 48 mm, so this is about the deepest bowl the geometry allows.   [assumed]
The pads are rigid, with the floor friction.  The three ball spheres collide with the pad only (the pad is the whole floor to 1.5 m, flat outside the dish); the blades and feet see the flat floor plane at z = 0: the pad is smaller than the blade root circle (R 150 mm), so blades and feet never reach it, but the ball sinks by the dish depth and the blades come that much closer to the floor.
Speed: height field against the arm meshes is 6 times slower, so the arms are kept out of it."""
import os, math
import numpy as np
PHYS = os.path.dirname(os.path.abspath(__file__))
N = 241; HALF = 1.5


def profile(kind):
    """depth below the floor (m, >= 0) as a function of radius"""
    def z(r):
        if kind == "cup":
            Rc = 0.175; rm = Rc * math.sin(math.radians(25.0)); r = min(r, rm)
            return Rc - math.sqrt(Rc * Rc - r * r)           # height above the dish bottom
        Rc, rc = 0.175, 0.06; Rb, rb = 1.50, 0.30
        r = min(r, rb)
        if r <= rc: return (Rc - math.sqrt(Rc * Rc - r * r)) + (Rb - math.sqrt(Rb * Rb - rc * rc))
        return Rb - math.sqrt(Rb * Rb - r * r) + (Rc - math.sqrt(Rc * Rc - rc * rc)) * 0.0 + 0.0 + (Rc - math.sqrt(Rc * Rc - rc * rc))
    return z


def make(kind):
    zf = profile(kind)
    xs = np.linspace(-HALF, HALF, N)
    Z = np.array([[zf(math.hypot(x, y)) for x in xs] for y in xs])
    zmax = float(Z.max()); E = Z / zmax                       # bottom 0, rim 1
    src = open(os.path.join(PHYS, "mjcf", "cephalo0_phys.xml")).read()
    asset = f'<hfield name="pad" nrow="{N}" ncol="{N}" size="{HALF} {HALF} {zmax:.6f} 0.05" elevation="' + " ".join(f"{v:.5f}" for v in E.ravel()) + '"/>'
    geom = f'<geom name="floor_pad" type="hfield" hfield="pad" pos="0 0 {-zmax:.6f}" contype="16" conaffinity="0" condim="6" friction="0.6 0.005 0.0005" solref="0.002 1" rgba="0.5 0.5 0.55 1"/>'
    assert "<asset>" in src and '<geom name="floor"' in src
    out = src.replace("<asset>", "<asset>\n    " + asset, 1)
    i = out.index('<geom name="floor"'); j = out.index("/>", i) + 2
    out = out[:j] + "\n    " + geom + out[j:]
    out = out.replace('name="ball_cap" type="sphere" size="0.15" contype="0" conaffinity="8"', 'name="ball_cap" type="sphere" size="0.15" contype="0" conaffinity="16"')
    out = out.replace('name="ball_band" type="sphere" size="0.15" contype="0" conaffinity="8"', 'name="ball_band" type="sphere" size="0.15" contype="0" conaffinity="16"')
    out = out.replace('name="ball_upper" type="sphere" size="0.15" contype="0" conaffinity="8"', 'name="ball_upper" type="sphere" size="0.15" contype="0" conaffinity="16"')
    path = os.path.join(PHYS, "mjcf", f"cephalo0_phys_{kind}.xml")
    open(path, "w").write(out)
    return path, zmax


if __name__ == "__main__":
    import mujoco
    for k in ("cup", "bowl"):
        p, zm = make(k); m = mujoco.MjModel.from_xml_path(p); d = mujoco.MjData(m); mujoco.mj_forward(m, d)
        print(k, p, "depth", round(zm * 1e3, 1), "mm")
