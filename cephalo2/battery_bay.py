"""Cephalo-2 flight battery bays: where 6S packs fit in the mantle core, how much capacity that is, where it moves the
centre of gravity, and what it does to full-throttle thrust-to-weight once battery sag is counted.

Ask (Forest, 2026-12-03): more excess thrust-to-weight; picked the battery route (lower-resistance packs, i.e. more
capacity in parallel) and asked to check that 3 to 4 packs (16 to 20 Ah) fit and where they move the CG.

Space (body frame of scabbard.py: origin = centre of the plate underside, +z up, mm; drives from scabbard_drive.py):
  * SECTOR bays: the four guest sectors (az 45 + 90 k) between the elevator ring (r 53) and the turret wall (r 90.4),
    above the guest sockets (z 82) and below the side-camera bezels (z 161).  The sectors at az 225 / 315 also hold the
    elevator / fold servos (z 90-125) and the elevator jackshaft (az 209, r 62), so their bays start above them.
  * CORE column: a square pack standing in the centre, inside the elevator ring's 44 mm bore (the ring slides past it),
    from above the rotor motor (z 35) to under the zenith-camera bridge (z 193).
  * ROOF bay (option): raise the turret roof by H mm and lay a flat pack above the zenith bridge (z 218); the zenith camera
    moves up by H.  Only needed if the core is not enough.
Every bay is a box; `check` intersects it with the cage, plate, shell, motor, latch pins, cameras, both drives, and the
elevator ring over its whole stroke.

Packs are custom-shaped 6S1P/6S2P packs of the same 100C-class pouch cells as today's 6S 5000 mAh bricks
(155 x 50 x 45 mm, 111 Wh, 0.71-0.81 kg).  Capacity and mass scale with bay volume at FILL (cells + wrap + leads, est.);
DC resistance scales as 1 / Ah like power4 (19 mOhm per 5 Ah incl. harness, est.).  Nothing here is measured.

python3 battery_bay.py          fit + capacity + CG + T/W -> battery_bay.json, STLs in battery_bay_stl/
python3 battery_bay.py quick    same without the boolean checks (seconds)
"""
import os, sys, json
import numpy as np
import scabbard_drive as SD          # patches scabbard.py (turret r 92, stow lift 185) and turretcams
import scabbard as S
import turretcams as TC
from scabbard import bx, union

G = 9.81
CLR = 1.5                                  # clearance around every bay (mm)
BRICK = dict(dims=(155.0, 50.0, 45.0), Ah=5.0, Wh=111.0, kg=0.76)    # 6S 5000 100C brick: CNHL 0.811 / Turnigy Rapid 0.713 kg
FILL = 0.85                                # share of a bay box that is cell (est.)
R5 = 0.019                                 # ohm per 5 Ah of 6S (power4.R_PACK, est.)
Z_SOCKET_TOP, Z_BEZEL_BOT = S.GUEST_H, 161.0
Z_MOTOR_TOP, Z_BRIDGE_BOT, Z_BRIDGE_TOP = 35.0, 193.0, 218.0
R_RING_IN = 44.0
ROOF_H = float(os.environ.get("BAY_ROOF_H", "0"))       # turret roof raise for the roof bay (0 = no roof bay)

# robot basis (cephalo2-baseline.md, 2026-11-15): 14.81 kg with 2 x 6S 5000 bricks at 0.81 kg; packs modelled at z 50
M_ROBOT_2PK, M_PACK_OLD, Z_PACK_OLD = 14.81, 0.81, 50.0
# stand on the blade legs (scabbard-dock.md): feet r 176, plate 197 above the floor, tip-over 25.6 deg -> COM 367 mm up
FEET_R, PLATE_UP, TIP0 = 176.0, 197.0, 25.6
H_COM0 = FEET_R / np.tan(np.radians(TIP0))
# thrust (cephalo2-baseline.md): 8 x hand3 low 21.48 N (hand3e/hand3_thrust_cad.json) + belly rotor 54.8 N; ceilings
# scale (V / 22.2)^1.5; full-throttle draw 54.4 A per hand at 22.2 V (I ~ V^0.5), rotor 1.4 kW, 150 W other
T_HAND, T_ROTOR, I_HAND, P_ROTOR, P_OTHER, V_REF = 21.48, 54.8, 54.4, 1400.0, 150.0, 22.2
P_HOVER = 4600.0                            # hands + rotor hover, W (cephalo2-baseline.md)


def pol(r, az):
    a = np.radians(az); return np.array([r * np.cos(a), r * np.sin(a)])


def sector_box(az, z0, z1, obstacles=()):
    """Largest radial x tangential rectangle (aligned to the sector) inside the free floor of guest sector az."""
    from shapely.geometry import Polygon
    from shapely import affinity
    free = SD.sector_free(az, z0, z1, obstacles).buffer(-CLR)
    best = (0, None)
    for w in np.arange(20.0, 60.1, 1.0):
        for r0 in np.arange(54.0, 70.1, 0.5):
            for r1 in np.arange(r0 + 15, 92.0, 0.5):
                rect = affinity.rotate(Polygon([(r0, -w / 2), (r1, -w / 2), (r1, w / 2), (r0, w / 2)]), az, origin=(0, 0))
                if free.contains(rect):
                    if w * (r1 - r0) > best[0]: best = (w * (r1 - r0), (w, r0, r1))
                else:
                    break
    return best[1]


def bays():
    out = {}
    # sectors 45 / 135: free from the socket top to the bezels
    for az in (45.0, 135.0):
        z0, z1 = Z_SOCKET_TOP + CLR, Z_BEZEL_BOT - CLR
        w, r0, r1 = sector_box(az, z0, z1)
        out[f"sector{int(az)}"] = dict(az=az, w=w, r=(r0, r1), z=(z0, z1))
    # sectors 225 / 315: above the servos (top z 125) and the elevator jackshaft pulley (z 126-132), under the bezels
    jx, jy = SD.jack_xy()
    for az, z0 in ((225.0, 132.0 + CLR), (315.0, 125.0 + CLR)):
        z1 = Z_BEZEL_BOT - CLR
        obst = ((jx, jy, 4.0),) if az == 225.0 else ()
        b = sector_box(az, z0, z1, obst)
        if b:
            out[f"sector{int(az)}"] = dict(az=az, w=b[0], r=(b[1], b[2]), z=(z0, z1))
    # core column: square in the ring bore
    s = np.floor(2 * (R_RING_IN - CLR) / np.sqrt(2))
    out["core"] = dict(square=s, z=(Z_MOTOR_TOP + 4.0 + CLR, Z_BRIDGE_BOT - CLR))
    if ROOF_H > 0:
        s_r = np.floor(2 * (S.TURRET_R - 1.6 - 22.0 * 0.3 - CLR) / np.sqrt(2))    # inside the roof fillet
        z0 = Z_BRIDGE_TOP + CLR             # above the zenith bridge and the elevator hangers (z 218 / 215)
        out["roof"] = dict(square=s_r, z=(z0, S.Z_TURRET - 1.6 - CLR + ROOF_H))
    for k, b in out.items():
        if "square" in b:
            h = b["square"] / 2; b["box"] = (-h, h, -h, h, *b["z"])
        b["vol_cm3"] = box_vol(b)
        b["Ah"] = b["vol_cm3"] * FILL / vol_brick() * BRICK["Ah"]
        b["kg"] = b["vol_cm3"] * FILL / vol_brick() * BRICK["kg"]
        b["z_mid"] = float(np.mean(b["z"]))
    return out


def vol_brick():
    a, b, c = BRICK["dims"]; return a * b * c / 1e3


def box_vol(b):
    if "square" in b: return b["square"] ** 2 * (b["z"][1] - b["z"][0]) / 1e3
    return b["w"] * (b["r"][1] - b["r"][0]) * (b["z"][1] - b["z"][0]) / 1e3


def bay_solid(b):
    if "square" in b: return bx(*b["box"])
    w, (r0, r1), (z0, z1) = b["w"], b["r"], b["z"]
    return bx(r0, r1, -w / 2, w / 2, z0, z1).rotate([0, 0, b["az"]])


def check(B):
    statics = {"cage": S.cage_solid(), "plate": S.plate_solid(), "shell": TC.shell_with_windows(), "motor": S.motor_solid(),
               "pins": S.four(S.latch_pin(0.0), 45.0), "cameras": union(list(TC.assembly().values()))}
    statics.update({f"drive {k}": v for k, v in SD.drive_parts().items()})
    if ROOF_H > 0:      # raised roof: the shell and zenith camera move up; cage/bridge stay
        statics["shell"] = TC.shell_with_windows()       # drawn at the old height: the roof bay is checked on the cage only
    moving = {f"elevator u{u:.0f}": S.elevator_solid(u) for u in (0, 14, 50, 100, 150, S.U_STOW)}
    moving.update({f"rods+ring {b:.0f}": (lambda r: r[0] + S.fold_ring(r[1]))(S.rods_solid(b)) for b in (S.BETA_H, 60, S.BETA_F)})
    res = {}
    for k, b in B.items():
        m = bay_solid(b); hits = {}
        for n, o in {**statics, **moving}.items():
            if k == "roof" and n in ("shell", "cameras"): continue
            v = (m ^ o).volume()
            if v > 0.5: hits[n] = round(v, 1)
        res[k] = hits or "clear"
    return res


def sag_tw(m_kg, Ah, soc_v):
    R = R5 * 5.0 / Ah; V = soc_v
    for _ in range(80):
        I = 8 * I_HAND * (V / V_REF) ** 0.5 + (P_ROTOR + P_OTHER) / V
        V = soc_v - R * I
    s = (V / V_REF) ** 1.5
    return dict(V=round(V, 2), A=round(I), tw=round((8 * T_HAND * s + T_ROTOR * s) / (m_kg * G), 3))


def configs(B):
    m_nopack = M_ROBOT_2PK - 2 * M_PACK_OLD
    sets = {"today: 2 x 6S 5000 bricks (z 50, packaging unsolved)": [("brick", 0.81, 5.0, Z_PACK_OLD)] * 2}
    sec2 = [k for k in ("sector45", "sector135") if k in B]
    sec4 = [k for k in B if k.startswith("sector")]
    sets["core only"] = [("core",)]
    sets["core + 2 open sectors"] = [("core",)] + [(k,) for k in sec2]
    sets["core + all 4 sectors"] = [("core",)] + [(k,) for k in sec4]
    if "roof" in B:
        sets[f"core + 2 open sectors + roof (+{ROOF_H:.0f} mm)"] = [("core",)] + [(k,) for k in sec2] + [("roof",)]
        sets[f"core + all 4 sectors + roof (+{ROOF_H:.0f} mm)"] = [("core",)] + [(k,) for k in sec4] + [("roof",)]
    out = {}
    for name, items in sets.items():
        kg = Ah = mz = 0.0
        for it in items:
            if it[0] == "brick": kg += it[1]; Ah += it[2]; mz += it[1] * it[3]
            else:
                b = B[it[0]]; kg += b["kg"]; Ah += b["Ah"]; mz += b["kg"] * b["z_mid"]
        m_sh = 0.0
        if any(it[0] == "roof" for it in items):     # taller turret wall: PETG ring r 92 x 1.6 mm x ROOF_H, pack tray (est.)
            m_sh = 2 * np.pi * S.TURRET_R * 1.6 * ROOF_H * 1.25e-6 + 0.020
        m = m_nopack + kg + m_sh
        # robot COM height above the floor on the blade legs: today's estimate, packs moved from z 50 to their bays
        h = (M_ROBOT_2PK * H_COM0 - 2 * M_PACK_OLD * (PLATE_UP + Z_PACK_OLD) + mz + kg * PLATE_UP
             + m_sh * (PLATE_UP + S.Z_TURRET + ROOF_H / 2)) / m
        out[name] = dict(packs_kg=round(kg, 3), roof_shell_kg=round(m_sh, 3), Ah=round(Ah, 2), Wh=round(Ah * 22.2, 0), robot_kg=round(m, 2),
                         pack_com_z_mm=round(mz / kg, 1), robot_com_up_mm=round(h - H_COM0, 1),
                         tip_over_deg=round(float(np.degrees(np.arctan(FEET_R / h))), 1),
                         hover_min=round(0.8 * Ah * 22.2 / P_HOVER * 60, 1),
                         full=sag_tw(m, Ah, 25.2), half=sag_tw(m, Ah, 6 * 3.84), ideal_tw=round((8 * T_HAND + T_ROTOR) / (m * G), 3),
                         R_mohm=round(R5 * 5.0 / Ah * 1e3, 1))
    return out


def export_stl(B, folder="battery_bay_stl"):
    import trimesh
    os.makedirs(folder, exist_ok=True)
    for k, b in B.items():
        me = bay_solid(b).to_mesh()
        trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3], np.asarray(me.tri_verts)).export(f"{folder}/bay_{k}.stl")


if __name__ == "__main__":
    B = bays()
    res = dict(assumptions=dict(brick=BRICK, fill=FILL, R_per_5Ah_ohm=R5, clearance_mm=CLR, roof_raise_mm=ROOF_H,
                                basis="cephalo2-baseline.md 14.81 kg, 2 x 0.81 kg packs at z 50; hand3 low 21.48 N; rotor 54.8 N"),
               bays={k: {kk: (list(map(float, vv)) if isinstance(vv, tuple) else (round(float(vv), 2) if isinstance(vv, (float, np.floating)) else vv))
                         for kk, vv in b.items()} for k, b in B.items()})
    if "quick" not in sys.argv:
        res["fit"] = check(B)
        export_stl(B)
    res["configs"] = configs(B)
    tag = f"_roof{int(ROOF_H)}" if ROOF_H else ""
    json.dump(res, open(f"battery_bay{tag}.json", "w"), indent=1)
    for k, b in res["bays"].items():
        print(f"{k:10s} {b['vol_cm3']:6.0f} cm3  {b['Ah']:5.2f} Ah  {b['kg']:5.3f} kg  z {b['z']}")
    if "fit" in res: print("fit:", res["fit"])
    for k, c in res["configs"].items():
        print(f"{k:48s} {c['Ah']:5.1f} Ah {c['robot_kg']:6.2f} kg  T/W full {c['full']['tw']:.2f} half {c['half']['tw']:.2f}  "
              f"hover {c['hover_min']:.1f} min  COM {c['robot_com_up_mm']:+.0f} mm  tip {c['tip_over_deg']:.1f} deg")
