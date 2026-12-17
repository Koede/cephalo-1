"""roll r4: figure for the roll-drive feasibility note: vertical sections of the CLOSED ball, free space and a candidate central pendulum.  [CAD manifold3d + calc]"""
import sys, os, json
os.environ.setdefault("ZV", "10"); os.environ.setdefault("N1", "40"); os.environ.setdefault("N2", "28")
sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad5")
from z0_lib import *
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.path import Path
from matplotlib.patches import PathPatch
HERE = os.path.dirname(os.path.abspath(__file__)); RES = f"{HERE}/results"; FIG = f"{HERE}/figures"
I = json.load(open(f"{RES}/r1_interior.json")); P = json.load(open(f"{RES}/r2_pendulum_fit.json")); S = json.load(open(f"{RES}/r3_sizing.json"))
geo = dict(GEO_NEW, a_c=30.0); ly = layers(8.61, 9.0)
def defl(C, ds): h = C / 2; return math.sqrt((h + ds / 2) ** 2 - h ** 2)
TENS = dict(s1=(defl(L1_NEW, 0.45 / 2),) * 2, s2=(defl(L2_NEW, 0.45 / 2),) * 2)
ENV = Env3(DP_NEW, geo, ly, tens=TENS, lock=dict(which=("shoulder", "elbow")), label="roll-fig")
k, sol = ENV.sol(0.0)
legs = union([to_world(m, kk) for kk in range(4) for n, (m, g) in sol.items()])
claws = union([claw_pos(ENV.claw0, 0, 0, kk) for kk in range(4)])
rd, ro, rn = build_relief(ENV); dome = ENV.dome - union([rotz(rd, 90.0 * kk) for kk in range(4)])
cav = sphere(R - WALL, NSEG)
def polys(cs): return [np.asarray(p) for p in cs.to_polygons()]
def patch(ax, pl, fc, ec="k", lw=0.4, alpha=1.0, z=2):
    if not pl: return
    verts, codes = [], []
    for p in pl:
        p = np.asarray(p).copy(); p[:, 1] *= -1                           # (x, -z) -> (x, z)
        verts += list(p) + [p[0]]; codes += [Path.MOVETO] + [Path.LINETO] * (len(p) - 1) + [Path.CLOSEPOLY]
    ax.add_patch(PathPatch(Path(verts, codes), fc=fc, ec=ec, lw=lw, alpha=alpha, zorder=z))
def vsec(m, az):                                                          # vertical section through the axis at azimuth az -> polygons in (x', -z)
    r = rotz(m, -az); sl = r ^ box(-400, 400, -0.06, 0.06, -400, 400)
    return [] if sl.is_empty() else polys(sl.rotate([90, 0, 0]).project())
def pend(rp, zp, L, th, az):
    c = mf.Manifold.cylinder(L, rp, rp, 48).translate([0, 0, -L]).rotate([0, th, 0]).translate([0, 0, zp]); return rotz(c, az)
fig, axs = plt.subplots(1, 3, figsize=(19, 7.2), gridspec_kw=dict(width_ratios=[1, 1, 0.95]))
for ax, az, title in ((axs[0], 45.0, "A  leg plane (azimuth 45 deg): legs folded in the lune"), (axs[1], 0.0, "B  seam plane (azimuth 0 deg): the partition walls cut through the middle")):
    th = np.linspace(0, 2 * np.pi, 200); ax.plot(R * np.cos(th), R * np.sin(th), color="#999", lw=0.6, ls=":")
    patch(ax, vsec(cav, az), "#eef3f8", ec="none", z=0)
    patch(ax, vsec(dome, az), "#c3cad4", z=1); patch(ax, vsec(claws, az), "#f2a03d", z=1); patch(ax, vsec(legs, az), "#1f9e89", z=3, alpha=0.95)
    ax.add_patch(plt.Circle((0, 70), 68, fill=False, ls="--", lw=1.2, ec="#c0392b", zorder=5)); ax.plot([0], [70], "o", color="#c0392b", ms=4, zorder=6)
    ax.add_patch(plt.Circle((0, 0), 19, fill=False, ls=":", lw=1.2, ec="#2874a6", zorder=5))
    ax.set_aspect("equal"); ax.set_xlim(-160, 160); ax.set_ylim(-160, 160); ax.set_title(title, fontsize=9); ax.set_xlabel("distance from axis along the plane (mm)"); ax.set_ylabel("z (mm)")
axs[0].annotate("legs come within 17.6 mm\nof the axis (z -130..-2)", (-18, -60), (-150, -110), fontsize=8, arrowprops=dict(arrowstyle="-", lw=0.6))
axs[1].annotate("walls: 4 mm partitions, four\nof them meet ON the axis", (3, -80), (40, -120), fontsize=8, arrowprops=dict(arrowstyle="-", lw=0.6))
axs[1].annotate("dome cavity: 6.6 L, 98 % free", (0, 70), (-135, 120), fontsize=8, arrowprops=dict(arrowstyle="-", lw=0.6))
ax = axs[2]; ax.axis("off")
r4 = {m["mp"]: m for m in S["rows"] if m["M"] == 4.0 and m["l"] == 0.095}
mm = S["moving_mass"]; rr = {(r["axis_deg"], r["rp"]): r for r in P["rows"]}
lines = ["Roll drive for the closed ball, round-3 CAD [CAD + calc]", "",
         f"Inside the ball (cavity R 148): {I['cavity_mm3']/1e6:.1f} L, {100*I['free_mm3']/I['cavity_mm3']:.0f} % free",
         f"  dome cavity above the plate {I['dome_cavity_mm3']/1e6:.1f} L, {100*I['dome_cavity_free_mm3']/I['dome_cavity_mm3']:.0f} % free",
         f"    biggest sphere {I['best_axis_sphere']['r']:.0f} mm radius at z {I['best_axis_sphere']['zc']:.0f}; cylinder {I['axis_cyl_radius']['z4..100']:.0f} mm radius, z 4..100",
         f"  lower region {I['lune_region_mm3']/1e6:.1f} L, {100*I['lune_region_free_mm3']/I['lune_region_mm3']:.0f} % free, but cut into 4 wedges",
         "    by the lune walls; on the axis the free radius is 0", "",
         "Full 360-degree sweep needed (bob turns round the axle):",
         "  blue dotted: axle at the ball centre. Largest clear disc 17-20 mm",
         "    radius (20 mm thick) with the legs alone; 0 mm once the lune walls count",
         "  red dashed: axle in the dome at z 70: disc radius up to 68 mm",
         "    (80 mm thick) clears dome, legs, servos, locks, lunes at any azimuth",
         "  but the arm is then shorter than the axle height (bob must clear",
         "    the 2 mm plate), so the bob never goes below the ball centre", "",
         "Sizing, CENTRAL pendulum only (does not fit) [calc]: 4 kg, lever 95 mm",
         f"  0.53 kg (the pack): CG {r4[0.531]['cg_below_centre_mm']:.0f} mm below the centre, {math.degrees(math.asin(0.866*0.531*0.095/(4*0.15))):.1f} deg slope, {r4[0.531]['a_at_40deg']:.2f} m/s2, hold {r4[0.531]['holding_torque_40deg_Nm']:.2f} N m",
         f"  1.0 kg (+0.47 kg added): CG {r4[1.0]['cg_below_centre_mm']:.0f} mm, {math.degrees(math.asin(0.866*1.0*0.095/(4*0.15))):.1f} deg, {r4[1.0]['a_at_40deg']:.2f} m/s2, hold {r4[1.0]['holding_torque_40deg_Nm']:.2f} N m",
         f"  1.5 kg (+0.97 kg added): CG {r4[1.5]['cg_below_centre_mm']:.0f} mm, {math.degrees(math.asin(0.866*1.5*0.095/(4*0.15))):.1f} deg, {r4[1.5]['a_at_40deg']:.2f} m/s2, hold {r4[1.5]['holding_torque_40deg_Nm']:.2f} N m",
         f"Today's 0.44 kg moving-mass pack, +-30 mm: CG moves only {mm['cg_shift_mm']:.1f} mm", "",
         "Not designed or tested: bob, axle, bearings, slots in the walls,", "motor, control, steering sideways, the ball's real mass and inertia."]
ax.text(0.0, 1.0, "\n".join(lines), va="top", fontsize=8.6, family="monospace")
fig.suptitle("Cephalo-3 closed ball: where an internal roll drive could go [CAD manifold3d, mm]", fontsize=11); fig.tight_layout(rect=[0, 0.02, 1, 0.95])
fig.savefig(f"{FIG}/fig1_roll_space.png", dpi=125); print("fig1 written")
