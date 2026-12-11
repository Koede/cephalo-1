"""Cephalo-2 with swappable hands (2026-12-03): GLBs for the viewer's per-arm hand picker.

Every arm tip carries the coupler rev B.7 (socket + nose ring + locked collar on the arm, hand base with bullets on the hand), so any
hand can go on any arm.  This script splits the robot so the viewer can choose a hand per arm:
  cephalo2_bare_{stand,flight}.glb   body, turret, cameras, arms WITHOUT hands, coupler on every tip
  cephalo2_hand3.glb                 ONE hand3 S3 at full CAD resolution in its own frame (m), split into what moves on its own:
                                     static / hub (turns with the rotor) / sleeve (slides per grip layout) / root, slider (per finger,
                                     turned to its azimuth; the slider drops with the curl) / finger at each curl step (CURLS)
  cephalo2_toolhand_{parked,out}.glb revolver tool hand O1 (toolhand_revolver/), connector frame, parked / tool 0 fed out 90 mm
  cephalo2_wheelhand.glb             wheel hand (wheelhand.py), connector frame, without its hand base (drawn with the coupler)
  cephalo2_rotor_{stowed,legs,bars,propeller}.glb  the belly rotor in its four modes, with the accepted drive geometry (scabbard_drive.py)
  cephalo2_tips.json                 per pose, per arm: the 4x4 connector frame (m) for the tool / wheel hand, the hand3 static and
                                     rotor frames; plus the hand3 grip layouts (root azimuths, sleeve lift), slider stroke, curl steps
Connector frame (handmount_b.py): z into the arm, z = 0 the socket mouth, the hand hangs toward -z, hand base bottom at z_flange[0].
python3 cephalo2_hands.py   (then python3 cephalo2_viewer.py)
"""
import os, sys, json
os.environ.setdefault("C2_HANDS", "s3"); os.environ.setdefault("C2_COUPLER", "b7")
import numpy as np, trimesh, manifold3d as mf
import scabbard_drive as SD          # accepted belly-rotor drives (2026-11-16): turret r 92, stow lift 185, lead screws, belts, 2 x STS3215; patches scabbard.py first
import cephalo2_model as CM
import hand3_draw_s3 as H3
import xlpod4
import viz4 as V
import cephalo4 as C
from geom import Scene

HERE = os.path.dirname(os.path.abspath(__file__))
MM = CM.MM


def recorded_arms(pose):
    """Arms without hands; records where each hand goes (pod point already shifted by the coupler, tip frame, spin, fan)."""
    P4 = json.load(open("poses4.json"))
    q = np.tile(np.radians(P4[pose]), (8, 1))
    fan = pose == "flight"
    rec = []
    prev = xlpod4.draw
    def rec_pod(S_, pt, Rt, spin, fold, fan_on, warn=False):
        rec.append((pt + Rt[:, 0] * CM.LEN_BASE, Rt.copy(), spin, fan_on))
    xlpod4.draw = rec_pod
    try:
        sc = Scene()
        for i in range(8):
            V.arm_mesh(sc, i, np.zeros(3), np.eye(3), q[i], np.zeros(C.NJ), spin=0.35 * i, fold=0.0 if fan else C.FOLD_STAND, fan_on=fan)
    finally:
        xlpod4.draw = prev
    assert len(rec) == 8, len(rec)
    return CM.scene_groups(sc), q, rec


def tip_frames(q):
    out = []
    for i in range(8):
        segs, (Rt, pt) = C.arm_fk(i, q[i])
        u = Rt[:, 0]
        Rc = np.stack([Rt[:, 1], np.cross(-u, Rt[:, 1]), -u], 1)
        T = np.eye(4); T[:3, :3] = Rc; T[:3, 3] = pt
        out.append(T)
    return out


def build_pose(pose):
    gl = trimesh.Scene()
    for name, (m, ck, grp) in CM.body_parts(pose).items():
        gl.add_geometry(CM.finish(m, CM.COL[ck], 0.45 if ck == "glass" else 1.0), node_name=f"{grp}|{name}", geom_name=f"{grp}|{name}")
    DCOL = dict(servo=(0.22, 0.42, 0.78), belt=(0.12, 0.12, 0.14), pulley=(0.72, 0.74, 0.77), steel=(0.66, 0.68, 0.71), print=(0.30, 0.55, 0.85), brass=(0.80, 0.65, 0.30))
    kind = lambda k: "servo" if k.endswith("_servo") else "belt" if "belt" in k else "pulley" if "pulley" in k or k == "idlers" else "brass" if "miter" in k \
        else "print" if ("bracket" in k or "hanger" in k or "block" in k) else "steel"            # as rotor_video.py
    bins = {}
    for k, man in SD.drive_parts().items():
        bins.setdefault(kind(k), []).append(man)
    for ck, ms in bins.items():
        m = CM.tm(mf.Manifold.batch_boolean(ms, mf.OpType.Add))
        gl.add_geometry(CM.finish(m, DCOL[ck], budget=6000), node_name=f"rotor drives|{ck}", geom_name=f"rotor drives|{ck}")
    groups, q, rec = recorded_arms(pose)
    for k, (c, m) in enumerate(groups.items()):
        gl.add_geometry(CM.finish(m, c, budget=9000), node_name=f"arms|c{k}", geom_name=f"arms|c{k}")
    s, b = CM.bayonets(q)
    for name, m, ck in (("sockets", s, "socket"), ("hand bases", b, "hbase")):
        gl.add_geometry(CM.finish(m, CM.COL[ck], budget=7000), node_name=f"bayonet connectors|{name}", geom_name=f"bayonet connectors|{name}")
    gl.export(f"cephalo2_bare_{pose}.glb")
    # hand3: one full-resolution hand in its own frame (cephalo2_hand3.glb, hand3_unit()); here only where each arm's copy goes.
    # Same placement as hand3_draw_s3.draw: static parts at Rp, rotor parts at Rp @ Rz(spin), Rp = [e1 e2 u] @ Rz(CLOCK).
    h3 = []
    for i, (pt, Rt, spin, fan_on) in enumerate(rec):
        sp = spin if fan_on else np.radians(H3.PARK.get(i, 0.0))
        Rp = np.stack([Rt[:, 1], Rt[:, 2], Rt[:, 0]], 1) @ H3.HC.rot("z", H3.CLOCK)
        Ms, Mr = np.eye(4), np.eye(4); Ms[:3, :3] = Rp; Ms[:3, 3] = pt
        Mr[:3, :3] = Rp @ H3.HC.rot("z", np.degrees(sp)); Mr[:3, 3] = pt
        h3.append(dict(static=Ms.tolist(), rotor=Mr.tolist(), disc=bool(fan_on)))
    print(f"cephalo2_bare_{pose}.glb", round(os.path.getsize(f"cephalo2_bare_{pose}.glb") / 1e6, 2), "MB")
    return dict(tips=[T.tolist() for T in tip_frames(q)], h3=h3)


CURLS = (0.0, 0.15, 0.3, 0.45, 0.6, 0.75)      # 0.75 = the empty-hand limit (curl_range_s3.py: fingertips meet at 0.80 in every layout)


def hand3_unit():
    S3, MD, V3, H, HC = H3.S3, H3.MD, H3.V3, H3.H, H3.HC
    import hand3_cad as C
    bell = C.cyl(17, H.Z["pack1"] + 8.5, H.Z["motor_top"]) + C.cyl(2.5, H.Z["motor_top"], H.Z["shaft_tip"])
    kinds = {
        "static": [(S3.frame_s3(), "frame"), (H3.HB.hardware()["motor_base"], "motor"), (MD.drivers(False), "motor"), (S3.driver9(0.0), "motor"),
                   (S3.lift_ring_s3(), "lift")],
        "hub": [(V3.cage_v3(), "pacf"), (bell, "bell"), (S3.base_disc_s3(), "pacf"), (S3.counterweight(), "brass"), (V3.top_disc(), "pacf"),
                (C.parts()["heel"], "pacf"), (S3.bracket(), "alu"), (S3.screw9(), "steel")],
        "sleeve": [(S3.sleeve(), "sleeve"), (S3.nut9(), "brass")],
        "root": [(S3.root_s3(0.0), "root"), (S3.pin(), "steel"), (MD.screw(), "steel")],
        "slider": [(MD.slider(0.0), "pacf")],
    }
    for c in CURLS:
        fs = []
        for n, m in V3.finger(0.0, tuple(f * c for f in H.FOLD_MAX)).items():
            fs.append((m, "tpu" if n.startswith("pad") else ("band" if n.startswith("band") else ("steel" if n.startswith("dowel") else "finger"))))
        kinds[f"finger{int(round(c * 100)):02d}"] = fs
    gl = trimesh.Scene(); ntri = 0
    for kind, items in kinds.items():
        bins = {}
        for m, ck in items: bins.setdefault(ck, []).append(m)
        for ck, ms in bins.items():
            t = tm_conn(mf.Manifold.batch_boolean(ms, mf.OpType.Add))
            t = CM.finish(t, H3.COL[ck], budget=10 ** 9)                                   # full resolution: no decimation
            ntri += len(t.faces)
            gl.add_geometry(t, node_name=f"{kind}|{ck}", geom_name=f"{kind}|{ck}")
    gl.export("cephalo2_hand3.glb")
    print("hand3 unit", ntri, "triangles", round(os.path.getsize("cephalo2_hand3.glb") / 1e6, 2), "MB")
    lay = [dict(name=n, az=[float(a) for a in S3.theta_at(u)], dz=float(S3.sleeve_dz(u)) * MM) for (n, _), u in zip(S3.LAYOUTS, S3.PRE_U)]
    return dict(layouts=lay, stroke=float(MD.STROKE) * MM, curls=list(CURLS), disc=dict(z=float(HC.ZB) * MM, r=float(H.R_TIP) * MM))


def tm_conn(man):
    me = man.to_mesh()
    return trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3] * MM, np.asarray(me.tri_verts), process=False)


TH_COL = dict(cf_resin=(0.24, 0.25, 0.27), steel=(0.62, 0.63, 0.66), carbon=(0.10, 0.10, 0.11), servo=(0.12, 0.30, 0.55),
              hw=(0.55, 0.57, 0.60), cylinder=(0.85, 0.60, 0.20), carriage=(0.30, 0.55, 0.85), barrel=(0.70, 0.72, 0.76), cart=(0.85, 0.18, 0.12))


def toolhand(state):
    sys.path.insert(0, os.path.join(HERE, "toolhand_revolver"))
    import toolhand_revolver_cad as TR
    ZF = CM.HB.P["z_flange"][0]
    A = TR.assembly(s=TR.STROKE if state == "out" else 0.0)
    fixed = TR.base()["fixed"]
    gl = trimesh.Scene(); bins = {}
    for n, (m, grp) in A.items():
        if grp == "fixed":
            mat = fixed[n][1] if n in fixed else "cf_resin"
            ck = "servo" if "servo" in n else (mat or "hw")
        else:
            ck = "cart" if grp.startswith("cart") else grp
        bins.setdefault(ck, []).append(m)
    for ck, ms in bins.items():
        m = mf.Manifold.batch_boolean(ms, mf.OpType.Add)
        m = m.rotate([0, 0, float(TR.DELTA)]).translate([0, 0, -ZF]).scale([1, 1, -1])      # inverse of the fit script's to_hand()
        gl.add_geometry(CM.finish(tm_conn(m), TH_COL[ck], budget=6000), node_name=f"tool hand|{ck}", geom_name=f"tool hand|{ck}")
    gl.export(f"cephalo2_toolhand_{state}.glb")
    print("toolhand", state, round(os.path.getsize(f"cephalo2_toolhand_{state}.glb") / 1e6, 2), "MB")


WH_COL = dict(housing=(0.24, 0.25, 0.27), motor=(0.12, 0.30, 0.55), wheel_hub=(0.30, 0.31, 0.34), tyre=(0.10, 0.10, 0.11),
              gears=(0.79, 0.64, 0.16), steel=(0.62, 0.63, 0.66))


def wheelhand():
    import wheelhand as WH
    gl = trimesh.Scene(); bins = {}
    for n, m in WH.parts().items():
        if n in ("hand_base", "male_bullets"):
            continue
        ck = n if n in WH_COL else ("steel" if n.startswith(("pins", "shaft", "nut", "brg", "bear")) else "gears")
        bins.setdefault(ck, []).append(m)
    for ck, ms in bins.items():
        m = mf.Manifold.batch_boolean(ms, mf.OpType.Add)
        gl.add_geometry(CM.finish(tm_conn(m), WH_COL[ck], budget=8000), node_name=f"wheel hand|{ck}", geom_name=f"wheel hand|{ck}")
    gl.export("cephalo2_wheelhand.glb")
    print("wheelhand", round(os.path.getsize("cephalo2_wheelhand.glb") / 1e6, 2), "MB")


if __name__ == "__main__":
    tips = {p: build_pose(p) for p in ("stand", "flight")}
    tips["hand3"] = hand3_unit()
    json.dump(tips, open("cephalo2_tips.json", "w"))
    for mode in CM.BLADE_MODES: CM.build_rotor(mode)
    toolhand("parked"); toolhand("out")
    wheelhand()
