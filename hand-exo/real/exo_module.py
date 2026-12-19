"""Swappable tool modules on the dovetail seat: driver (screwdriver), laser, battery tester; plus the middle-finger dead-man ring."""
from exo_core import *
import exo_core as C
from exo_finger import ZS, SEAT_FLOOR, S0, coupled_s

X0 = -0.9                 # datum rear face of every module
ZC = 22.5                 # tool axis height above the finger centreline
BLOCK_X1 = 21.1
UNDER = ZS + 0.4          # module underside (the detent holds it 0.4 above the seat face)


def rail(x0, x1):
    d = 2.7
    pts = np.array([(-(5.8 + 0.5 * d), UNDER - d), (5.8 + 0.5 * d, UNDER - d), (5.8, UNDER), (-5.8, UNDER)])   # counter-clockwise, or manifold drops it
    pr = M.extrude(CS([pts]), x1 - x0)
    r = pr.rotate((90, 0, 90)).translate((x0, 0, 0))
    assert vol(r) > 1.0, 'empty rail'
    return r


def base_shell(x_end, z_top, rail_end):
    blk = box(X0, BLOCK_X1, -13.2, 8.0, UNDER, 29.4)     # radial side stays clear of the shuttle lane (y > 8.4)
    body = box(BLOCK_X1 - 0.1, x_end, -8.0, 8.0, UNDER, z_top)
    s = blk + body + rail(X0 + 0.4, rail_end)
    # pad pocket in the rear face, plunger bosses
    s = s - box(X0 - 0.1, X0 + 1.4, -7.9, 7.9, 17.2, 20.0)
    for xp in (13.1, 4.6):                                               # two detent plungers, ulnar side only
        s = s + cyl_z(UNDER, 24.0, xp, -9.4, 3.8)
        s = s - cyl_z(UNDER - 0.1, 24.1, xp, -9.4, 2.0)
    return s


def common_hardware():
    out = {}
    out["mod_pad_board"] = box(X0, X0 + 1.0, -7.4, 7.4, 17.6, 19.6)
    out["mod_plunger_a"] = cyl_z(15.9, 23.5, 13.1, -9.4, 1.5) + M.sphere(0.75, 12).translate((13.1, -9.4, 15.9))
    out["mod_plunger_b"] = cyl_z(15.9, 23.5, 4.6, -9.4, 1.5) + M.sphere(0.75, 12).translate((4.6, -9.4, 15.9))
    return out


def driver_module(s):
    out = {}
    sh = base_shell(69.0, 29.4, FT + 2.0)
    pocket = box(0.6, 27.3, -6.6, 6.6, 17.0, 31.0)                       # motor pocket, open on top
    sh = sh - pocket - cyl_x(27.2, 69.1, 0.0, ZC, 2.95)                   # sleeve bearing bore for the hex tube
    out["mod_shell"] = sh
    out["mod_lid"] = box(0.6, 27.3, -6.6, 6.6, 28.0, 29.4)
    out["mod_motor"] = box(1.1, 26.6, -6.0, 6.0, ZC - 5.0, ZC + 5.0)      # Pololu 997 25.5 x 12 x 10
    out["mod_motor_shaft"] = cyl_x(26.6, 35.6, 0.0, ZC, 1.5)
    out["mod_coupler"] = hex_x(26.6, 34.6, 0.0, ZC, 4.0) - cyl_x(26.5, 34.7, 0.0, ZC, 1.5)
    out["mod_hextube"] = hex_x(26.6, 68.5, 0.0, ZC, 4.76) - hex_x(26.5, 68.6, 0.0, ZC, 4.04)
    # parts that move with the stroke s
    out["mod_rod"] = hex_x(35.3 + s, 68.5 + s, 0.0, ZC, 4.0)
    out["mod_shoulder"] = cyl_x(68.5 + s, 69.5 + s, 0.0, ZC, 3.0)
    out["mod_thrust_bearing"] = cyl_x(69.5 + s, 73.0 + s, 0.0, ZC, 4.0) - cyl_x(69.5 + s, 73.0 + s, 0.0, ZC, 1.5)
    out["mod_spindle"] = cyl_x(69.5 + s, 73.0 + s, 0.0, ZC, 1.5)
    out["mod_holder"] = cyl_x(73.0 + s, 80.0 + s, 0.0, ZC, 3.5) - hex_x(74.0 + s, 80.1 + s, 0.0, ZC, 4.0)
    out["mod_bit"] = hex_x(74.0 + s, 85.0 + s, 0.0, ZC, 4.0)
    out["mod_collar"] = (cyl_x(69.5 + s, 73.5 + s, 0.0, ZC, 5.5) - cyl_x(69.5 + s, 73.5 + s, 0.0, ZC, 4.1)) + cyl_y(5.0, 10.4, 71.2 + s, ZC, 1.5)
    out.update(common_hardware())
    return out


def laser_module():
    out = {}
    sh = base_shell(50.0, 25.9, FT + 2.0)
    sh = sh - cyl_x(38.0, 50.1, 0.0, 20.5, 2.65)
    out["laser_shell"] = sh
    out["laser_diode"] = cyl_x(38.0, 50.0, 0.0, 20.5, 2.5)
    out.update(common_hardware())
    return out


def tester_module():
    out = {}
    sh = base_shell(54.0, 26.9, FT + 2.0)
    sh = sh - cyl_x(47.5, 54.1, -3.0, 20.5, 0.9) - cyl_x(47.5, 54.1, 3.0, 20.5, 0.9)
    out["tester_shell"] = sh
    out["tester_probe_l"] = cyl_x(47.75, 54.0 + 2.2, -3.0, 20.5, 0.75)
    out["tester_probe_r"] = cyl_x(47.75, 54.0 + 2.2, 3.0, 20.5, 0.75)
    out.update(common_hardware())
    return out


def module_group(kind, s=0.0):
    d = dict(driver=lambda: driver_module(s), laser=laser_module, tester=tester_module)[kind]()
    out = {}
    for n, m in d.items():
        k = "module" if n.endswith("shell") or n == "mod_lid" else ("motor" if "motor" in n else "tool")
        out[n] = (m, "finger", k)
    return out


def seat_hardware():
    out = {}
    for i, y in enumerate((-6.35, -3.81, -1.27, 1.27, 3.81, 6.35)):
        out[f"pogo{i+1}"] = (cyl_x(-5.4, -1.3, y, 18.6, 0.75) + cyl_x(-1.3, -0.9, y, 18.6, 0.53), "finger", "steel")
    out["pogo_board"] = (box(-7.0, -5.4, -8.0, 8.0, 16.6, 20.6), "finger", "electronics")
    out["pogo_cap"] = (box(-7.9, -7.0, -8.2, 8.2, 16.4, 20.8), "finger", "shell")
    return out


# --------------------------------------------------------------------------------------------- middle-finger dead-man ring
def mid_fp(x):
    seg, f, xa, xb = H._digit_profile("middle")
    xr = float(np.clip(x - H.hp["mcp"]["middle"][0], xa, xb))
    return float(f[0](xr)), float(f[1](xr)), float(f[2](xr))


def rocker_ring():
    x0, x1 = 20.0, 40.0
    mx, my, _, ab = H.hp["mcp"]["middle"]
    xs = np.append(np.arange(x0, x1, 2.0), x1)

    def ringloft(off):
        rr = []
        for x in xs:
            hw, zd, zp = mid_fp(x)
            rr.append(HM.ring(np.array([x, 0.0, 0.0]), np.array([0, 1.0, 0]), np.array([0, 0, 1.0]), hw + off, zd + off, zp + off))
        return HM.to_manifold(HM.loft(rr))

    def place(m):                      # abduction about the middle finger's MCP, then to its y
        return m.translate((-mx, 0, 0)).rotate((0, 0, ab)).translate((mx, my, 0))
    ring = place(ringloft(1.5) - ringloft(0.3) - box(x0 - 1.0, x1 + 1.0, -3.0, 3.0, 0.0, 30.0))      # split on the dorsal side: a 1.2 mm TPU snap ring, clips on from above
    hw, zd, zp = mid_fp(30.0)
    hz0 = -(zp + 1.5)
    yc = my + 5.5
    housing = box(22.0, 38.0, yc - 4.0, yc + 4.0, hz0 - 6.5, hz0)
    sw1 = box(23.0, 29.8, yc - 3.0, yc + 3.0, hz0 - 5.5, hz0 - 0.5)
    sw2 = box(30.2, 37.0, yc - 3.0, yc + 3.0, hz0 - 5.5, hz0 - 0.5)
    out = dict(rocker_ring=ring, rocker_housing=housing - sw1 - sw2)
    out["rocker_switch1"] = sw1
    out["rocker_switch2"] = sw2
    out["rocker_arm"] = box(24.0, 36.0, yc - 2.0, yc + 2.0, hz0 - 7.5, hz0 - 6.6)
    return out


if __name__ == "__main__":
    for k in ("driver", "laser", "tester"):
        g = module_group(k, 0.0)
        print(k, {n: round(vol(m)) for n, (m, _, _) in g.items()})
    print({n: round(vol(m)) for n, m in rocker_ring().items()})
