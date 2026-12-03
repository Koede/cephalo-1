"""hand3 REV D full build kit (2026-11-14; 9 in rotor, 10 STS3032, middle + tip on one cord): every part file, sorted by how it is made, + BOM + build guide inputs.
python3 hand3_kit.py -> hand3_kit/ (print_resin/, order_metal/, order_nylon/, order_tpu/, BOM.csv, parts.json)

Sources: rev C solids (hand3_cad.py / hand3_finger.py, unchanged), drum v2 + keepers + arm collar (hand3_pack2.py), and the
three new small parts here: spools, TPU series links, Hall index parts.  Units mm.  Masses: CF resin 1.24, resin 1.15,
AlSi10Mg 2.68, PA12 1.01, TPU 1.20 g/cm3 (est.)."""
import os, json, csv
import numpy as np
import hand3_design as H
import hand3_cad as C
import hand3_pack2 as P2
from hand3_finger import cyl, box, rot, T, app, pad, to_trimesh
import hand3_finger as HF
import hand3_ext as EXT


def root_grip():
    """Root grip + the K1 extensor peg (drawn in the phalanx frame, the grip is pitched by PITCH)."""
    return HF.root_grip() + app(EXT.peg(0, "p"), T(rot("x", H.PITCH)))


def phalanx(j):
    """Phalanx j + its extensor pegs: the distal peg of knuckle j and the proximal peg of knuckle j + 1."""
    m = HF.phalanx(j) + EXT.peg(j, "d")
    return m + EXT.peg(j + 1, "p") if j < 2 else m

OUT = "hand3_kit"
RHO = dict(cf_resin=1.24, resin=1.15, alu=2.68, pa12=1.01, tpu=1.20)

# ---------------------------------------------------------------- new small parts
SPLINE_OD = dict(STS3032=5.9, SCS0009=4.8)   # output spline OD: STS3032 is 25T (Futaba-size ~5.9), SCS0009 micro ~4.8: MEASURE both
SPLINE_TRY = (5.6, 5.8, 6.0)   # bores printed for every spool (resin prints ~0.05-0.1 mm tight; 25T spline OD est. 5.9)
SPLINE_FIT = -0.10       # bore = OD + this: the resin bore is pressed onto the spline and screwed (M2 centre screw)


def spool(rs, kind="STS3032", bore=None):
    """Cord drum pressed onto the servo spline (no horn: the drum must sit at r 46.7-50.7, as in the fit checks).
    Axis = z, z 0 = servo end.  z 0-1.8: hub Ø(2rs+2) round the spline bore (the bore cannot sit inside a Ø5 drum);
    z 1.8-3.4: cord drum Ø2rs (2.6 turns of 0.6 cord, travel needs ~0.8); z 3.4-4.0: outer flange.  M2 centre screw clamps it."""
    L = H.PACK["spool_w"]; ro = rs + 1.0; bore = (SPLINE_OD[kind] + SPLINE_FIT) if bore is None else bore; hub = max(ro, bore / 2 + 1.2)
    m = cyl(hub, 0, 1.8) + cyl(rs, 1.8, L - 0.6) + cyl(ro, L - 0.6, L)
    m -= cyl(bore / 2, -1, 1.8, n=48) + cyl(1.1, -1, L + 1, n=24)
    m -= cyl(0.45, -ro - 1, ro + 1, "x", (0, 0, 2.6), n=12)                                    # cord anchor hole
    return m


def tpu_link(side):
    """Series-elastic link inside each claw bar: a side x side bar 12 mm long between two 3 x 3 end blocks with Ø1.0 cord holes."""
    m = box([-6, -side / 2, -side / 2], [6, side / 2, side / 2]) + box([-9, -1.5, -1.5], [-6, 1.5, 1.5]) + box([6, -1.5, -1.5], [9, 1.5, 1.5])
    for x in (-7.5, 7.5):
        m -= cyl(0.5, -3, 3, "y", (x, 0, 0), n=12)
    return m


def hall_holder():
    """Clip for an A3144-class Hall switch (TO-92, 4.1 x 3 x 1.5 mm body) on the cage rim, facing a Ø3 x 2 magnet in the
    lower hub plate (drill Ø3 x 2.2 at r 22 on one finger azimuth): the rotor parks there."""
    m = box([0, -4, 0], [6, 4, 6]) - box([1.5, -2.1, 1.0], [3.1, 2.1, 7])        # body pocket 1.6 x 4.2, open at the top
    m -= box([1.9, -1.8, -1], [2.7, 1.8, 1.1])                                   # legs out through the bottom
    return m


def parts():
    """name -> (solid, qty, process, material, note).  Rev D: 10 channels (4 base, 4 middle = K2 + K3 cord, 2 spread), all STS3032."""
    P = {}; SZ = H.design()["sizing"]; n_role = {r: sum(c["role"] == r for c in H.CHANNELS) for r in ("base", "middle", "spread")}
    # order: metal (AlSi10Mg) and nylon / TPU (MJF)
    P["root_grip"] = (root_grip(), 4, "order_metal", "alu", "ream K1 bushing bores to 4.0 and the lag eye to 5.0")
    P["hub_lower"] = (C.hub_lower(), 1, "order_metal", "alu", "ream lag bores 5.0, shaft 5.2; stop posts as printed")
    P["hub_upper"] = (C.hub_upper(), 1, "order_metal", "alu", "ream lag bores 5.0, shaft 5.2")
    for j in range(3):
        P[f"phalanx{j + 1}"] = (phalanx(j), 4 + 1, "order_nylon", "pa12", "4 + 1 spare; ream bushing bores")
        P[f"pad{j + 1}"] = (pad(j), 4 + 1, "order_tpu", "tpu", "glue into the pad pocket (CA for TPU)")
    P["heel"] = (C.heel(), 1, "order_tpu", "tpu", "push over the prop nut")
    sides = dict(base=SZ["base"]["tpu_side"], middle=SZ["middle"]["tpu_side"], spread=3.0)
    for role in ("base", "middle", "spread"):
        P[f"link_{role}"] = (tpu_link(sides[role]), n_role[role] + 1, "order_tpu", "tpu", f"series-elastic link inside the {role} claw bars ({sides[role]} mm square)")
    # print at home, resin
    P["pack_frame_v2"] = (P2.pack_frame2(), 1, "print_resin", "cf_resin", "CF resin; tilt 30 deg, supports off rails, stops and plate faces")
    P["arm_collar"] = (P2.collar(), 1, "print_resin", "cf_resin", "CF resin; flange down")
    P["servo_keeper"] = (app(P2.keeper(H.CHANNELS[0]), T(rot("z", -H.CHANNELS[0]["az"]))), len(H.CHANNELS) + 2, "print_resin", "resin", "standard resin")
    P["cage"] = (C.cage(), 1, "print_resin", "cf_resin", "follower slots: test-fit a follower before curing fully")
    P["follower"] = (C.follower(), len(H.CHANNELS) + 2, "print_resin", "resin", "standard resin (sliding part)")
    faz = C.follower_az(); done = {}
    for c, a in zip(H.CHANNELS, faz):
        if c["role"] not in done: done[c["role"]] = app(C.claw_bar(c, a), T(rot("z", -c["az"])))
    for k, m in done.items():
        P[f"claw_bar_{k}"] = (m, n_role[k] + 1, "print_resin", "cf_resin", "CF resin; the arm skew differs per type: keep them apart")
    rs = dict(base=SZ["base"]["spool_r"], middle=SZ["middle"]["spool_r"], spread=SZ["spread"]["spool_r"])
    for role in ("base", "middle", "spread"):
        for bore in SPLINE_TRY:                     # spline OD not published: print each bore, keep the one that presses on firmly
            P[f"spool_{role}_d{2 * rs[role]:g}_bore{bore:.1f}"] = (spool(rs[role], bore=bore), n_role[role] + 1, "print_resin", "cf_resin",
                                                             f"{role} channels; bore {bore:.1f}: print all three bores, use the one that is a firm press on the spline")
    P["hall_holder"] = (hall_holder(), 1 + 1, "print_resin", "resin", "glue to the cage rim under one finger")
    # bench finger (CF resin) for the first print
    P["bench_root_grip"] = (root_grip(), 1, "print_resin", "cf_resin", "BENCH ONLY (pull by hand, never spin)")
    for j in range(3):
        P[f"bench_phalanx{j + 1}"] = (phalanx(j), 1, "print_resin", "cf_resin", "BENCH ONLY")
    return P


def flat(m):
    lo = np.array(m.bounding_box()[:3])
    return m.translate([-float(lo[0]), -float(lo[1]), -float(lo[2])])


BOUGHT = [  # (item, qty, note / where)
    ("BrotherHobby SE 2816 810KV motor (6S)", 1, "maker / RC shops"),
    ("ESC 60 A, 6S (BLHeli_32 or AM32 class)", 1, "in the body, like the XL arms' ESCs; 3 phase wires down the arm"),
    ("Feetech STS3032 bus servo", 10, "4 base, 4 middle (K2 + K3 cord), 2 spread; snip the ears"),
    ("Stainless tube 5 mm OD x 1 mm wall", "4 x 12.5 mm", "lag pivots; cut + deburr"),
    ("ISO 8734 hardened dowel 3 x 8", 16, "K1 + K2 (2 per knuckle)"),
    ("ISO 8734 hardened dowel 2 x 6", 8, "K3"),
    ("Brass bushing 4 OD x 3 ID x ~3", 16, "K1 + K2 (cut from 4 x 3 brass tube)"),
    ("Brass bushing 3 OD x 2 ID x ~2.5", 8, "K3 (cut from 3 x 2 brass tube)"),
    ("Dyneema braid 0.6 mm", "4 m", "8 finger cords (base; middle runs on to K3) + 2 spread cords"),
    ("Silicone O-ring 13 x 1 (50-60A)", "4 + 4", "K1 extensor, over the two pegs (hand3_ext.py); spares: also 12 x 1 and 14 x 1 to tune"),
    ("Silicone O-ring 12 x 1 (50-60A)", "4 + 4", "K2 extensor"),
    ("Silicone O-ring 8 x 1.5 (50-60A)", "4 + 4", "K3 extensor: 0.02 N m preload so the middle joint closes first; tune with 7 x 1.5 (stronger) / 9 x 1.5 (weaker)"),
    ("M2 x 6 screws", 20 + 4, "servo keepers"),
    ("M2 x 4 screws", 10, "spool centre screws into the servo shafts (check the servo's own screw)"),
    ("M3 knurled brass inserts (4.0 mm hole)", 3, "spine bottom, epoxied"),
    ("M3 x 10 button head (ISO 7380)", 3, "collar to spine"),
    ("M3 x 20 socket head + M3 nuts", "2 + 2", "collar pinch"),
    ("M3 x 6 screws", 4, "motor to the top plate (check thread depth of the motor)"),
    ("Steel dowel 3 x 40", 1, "collar cross pin (drill the arm tube on assembly)"),
    ("M5 prop nut (motor's own)", 1, "holds the hub plates"),
    ("Hall switch A3144 class (TO-92) + Ø3 x 2 mm N52 magnet", "1 + 1", "rotor index for parking"),
    ("6 V step-down regulator, 5.5 A (Pololu D36V50F6)", 2, "two servo rails of 5 servos (common GND + data): STS3032 is rated 4.8-6 V, so 6 V, not 7.4; 10 servos holding ~4 A, all stalled 12 A"),
    ("Bus servo adapter / hub for Feetech TTL bus", 1, "e.g. Waveshare Bus Servo Adapter; or a small splitter board"),
    ("Servo extension leads / JST cables, silicone wire 14 AWG (phases)", "set", "wiring down the spine"),
    ("Epoxy (5 min + structural), thin CA", "", "inserts, bushings, pads"),
]

if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True); rep = {}
    for name, (m, q, proc, mat, note) in parts().items():
        d = f"{OUT}/{proc}"; os.makedirs(d, exist_ok=True)
        m = flat(m); t = to_trimesh(m)
        t.export(f"{d}/hand3_{name}_x{q}.stl")
        rep[name] = dict(qty=q, process=proc, material=mat, watertight=bool(t.is_watertight), bodies=len(m.decompose()),
                         mass_g=round(m.volume() / 1000 * RHO[mat], 2), size_mm=[round(float(x), 1) for x in t.extents], note=note)
        print(f"{proc:12s} {name:22s} x{q:<3} {rep[name]['mass_g']:6.2f} g  wt {t.is_watertight}  bodies {rep[name]['bodies']}  {rep[name]['size_mm']}")
    json.dump(rep, open(f"{OUT}/parts.json", "w"), indent=1)
    with open(f"{OUT}/BOM.csv", "w", newline="") as f:
        w = csv.writer(f); w.writerow(["section", "item", "qty", "material / process", "note"])
        for name, r in rep.items():
            w.writerow([r["process"], f"hand3_{name}_x{r['qty']}.stl", r["qty"], r["material"], r["note"]])
        for it, q, note in BOUGHT:
            w.writerow(["buy", it, q, "", note])
    flight = sum(r["mass_g"] * (r["qty"] if not r["note"].startswith(("BENCH",)) else 0) for n, r in rep.items())
    print("printed/ordered mass incl. spares (g):", round(flight, 1))
