"""Centaur study, master sheets: where the octopus sits (layout) and the first-pass neck options.
python3 overview_sheets.py -> centaur/sheet_layout.png, centaur/sheet_neck_firstpass.png
"""
import sys, json
sys.path.insert(0, "/home/claude/octodrone")
import numpy as np
import sk3d
import centaur_study as CS

S = CS.study()
C = sk3d.COL


def leg(sc, x, s, front, hip_z=CS.H_HIP):
    hip = np.array([x, s * 0.140, hip_z]); foot = np.array([x, s * CS.Y_FOOT, 0.022])
    k = CS.knee_xz(0.0, hip_z - 0.022, sign=1.0 if front else -1.0)          # horse look: carpus forward, hock back
    knee = np.array([x + k[0], s * 0.155, hip_z + k[1]])
    sc.cyl(hip - [0, 0.020 * s, 0], hip + [0, 0.020 * s, 0], 0.040, C["act"])
    sc.cyl(hip + [0.045 if front else -0.045, -0.045 * s, 0.0] - np.array([0.018, 0, 0]), hip + [0.045 if front else -0.045, -0.045 * s, 0.0] + np.array([0.018, 0, 0]), 0.040, C["act"])
    sc.tube([hip, knee, foot], 0.014, C["horse"]); sc.sphere(foot, 0.022, C["tpu"])


def centaur(sc, x_neck, z_plate=0.534, arms="centaur", bars=0.194, ghost=False):
    b = CS.BODY
    sc.box((-CS.L_HIP / 2, 0, (b["z0"] + b["z1"]) / 2), (b["len"], b["w"], b["z1"] - b["z0"]), fc=C["horse"])
    sc.box((-CS.L_HIP + 0.02, 0, b["z0"] + 0.03), (0.16, 0.11, 0.05), fc=C["pack"])                # packs at the croup (drawn proud)
    sc.ring((-x_neck, 0), 0.100, 0.118, b["z1"], z_plate, C["frame"])
    for x in (0.0, -CS.L_HIP):
        for s in (1, -1):
            leg(sc, x, s, front=(x == 0.0))
    sc.octopus(base=(-x_neck, 0, z_plate), yaw=45, bars=bars, arms=arms)


def sheet_layout():
    fig = sk3d.figure(16, 9, "Centaur layout: where the octopus sits on the horse (leg option G, 21.4 kg)")
    for i, (name, lay) in enumerate(S["layout"].items()):
        sc = sk3d.Scene(fig, [0.005 + 0.33 * i, 0.26, 0.33, 0.66], elev=10, azim=-72)
        sc.ground((-0.72, -0.40), (0.52, 0.40))
        centaur(sc, CS.X_NECK[name])
        xc = -lay["xc"]
        sc.line((xc, -0.30, 0.0), (xc, -0.30, lay["zc"]), color=C["hi"], lw=1.6, ls="--")
        sc.arrow((0.0, -0.30, 0.0), (0, 0, 0.0008 * lay["front_foot_trot"]), color=C["hi"], text=f"{lay['front_foot_trot']:.0f} N")
        sc.arrow((-CS.L_HIP, -0.30, 0.0), (0, 0, 0.0008 * lay["rear_foot_trot"]), color=C["hi"], text=f"{lay['rear_foot_trot']:.0f} N")
        sc.done((-0.72, -0.42, 0.0), (0.52, 0.42, 0.98))
        rec = "   << recommended" if name.startswith("P2") else ""
        sk3d.panel_text(fig, 0.02 + 0.33 * i, 0.27, [
            f"front legs carry {lay['share']*100:.0f} %",
            f"trot, front foot {lay['front_foot_trot']:.0f} N, rear {lay['rear_foot_trot']:.0f} N",
            f"front knee {lay['knee_rms_trot']:.1f} N m rms, {lay['knee_peak_trot']:.1f} peak",
            f"tips forward at {lay['tip_front']:.0f} deg, back at {lay['tip_rear']:.0f} deg",
        ], fs=13, title=name + rec, color=(C["hi"] if rec else "k"))
    sk3d.panel_text(fig, 0.02, 0.065, [
        "Arrows: foot loads in a trot (one diagonal pair down).  Dashed line: centre of mass.  A real horse carries about 60 % on its forelegs.",
        "P1 is the purest centaur outline but overloads the front legs.  P3 balances best but reads as a rider.  P2 keeps the outline and the balance.",
    ], fs=12)
    sk3d.save(fig, "/home/claude/octodrone/centaur/sheet_layout.png")


if __name__ == "__main__":
    sheet_layout()
