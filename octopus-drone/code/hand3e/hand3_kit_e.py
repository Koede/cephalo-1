"""hand3 build kit for the final hand (hand3e: rev D 9 in rotor + hub C2 two-ring drive + cord routing + flush return springs
+ strength fix + V30 heel), 2026-11-15.  Reads the design modules in ../hand3e (read only) and writes:
  kit/print_resin/, kit/order_metal/, kit/order_nylon/, kit/order_tpu/, kit/reference/  (STLs, flat on the bed)
  kit/parts.json, kit/BOM.csv
python3 hand3_kit_e.py   (from this folder)"""
import os, sys, json, csv
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
DES = os.path.join(HERE, "..", "hand3e")
sys.path.insert(0, DES)
os.chdir(DES)                       # the design modules read their json files relative to cwd (read only)
import hand3_design as H
import hand3_cad as C
import hand3_hubc as HC
import hand3_springs as SP
from hand3_finger import cyl, box, rot, T, app, to_trimesh

OUT = os.path.join(HERE, "kit")
RHO = dict(cf_resin=1.24, resin=1.15, alu=2.68, pa12=1.01, tpu=1.20, steel=7.9)
SPLINE_TRY = (5.6, 5.8, 6.0)        # STS3215 25T output spline (OD ~5.9, not published): print each bore, keep the firm press fit


def spool(bore):
    """hand3_hubc.spool() with the spline bore as a parameter (two grooves: near and far cord; M3 horn screw through)."""
    y0, y1 = HC.SPOOL_Y; fr, dr = HC.SPOOL_R + 1.5, HC.SPOOL_R - 0.35
    m = cyl(fr, y0, y0 + 0.6, "y") + cyl(dr, y0 + 0.6, y0 + 3.0, "y") + cyl(fr, y0 + 3.0, y0 + 3.6, "y") + cyl(dr, y0 + 3.6, y0 + 5.4, "y") + cyl(fr, y0 + 5.4, y1, "y")
    m -= cyl(bore / 2, y0 - 1, y0 + 2.5, "y", n=48) + cyl(1.7, y0 - 1, y1 + 1, "y", n=24)
    for yc in (HC.Y1, HC.Y2): m -= cyl(0.45, -fr - 1, fr + 1, "z", (0, yc, 0), n=12)
    return m


COLLAR = dict(bore=32.2, od=37.6, L=15.0, flange=4.0, slit=2.0, pin=3.0, ins_r=9.5, ins_az=(90.0, 210.0, 330.0))   # lightened to the 12 g the mass budget allows


def collar():
    """Split clamp on the arm's Ø32 tip tube; the frame's base plate sits on its flange and is held by 3 x M3 countersunk screws
    (down through the frame's countersunk holes at r 9.5) into M3 knurled inserts epoxied in the flange.  Print flange down."""
    D = COLLAR; z0 = -D["flange"] - D["L"]
    m = cyl(D["od"] / 2, z0, 0.0, n=96) - cyl(D["bore"] / 2, z0 - 1, -D["flange"], n=96) - cyl(4.0, -10, 1, n=48)   # Ø8 wire hole (matches the frame)
    m += box([D["od"] / 2 - 2, -6.0, z0], [D["od"] / 2 + 6.0, 6.0, z0 + 14.5])                          # pinch lug
    m -= box([D["bore"] / 2 - 1, -D["slit"] / 2, z0 - 1], [D["od"] / 2 + 7, D["slit"] / 2, -D["flange"] - 0.01])
    for zc in (z0 + 3.5, z0 + 11.0):
        m -= cyl(1.65, -9, 9, "y", (D["od"] / 2 + 2.5, 0, zc), n=24)
        m -= app(cyl(3.2, 0, 3, "y", (0, 0, 0), n=6), T(t=[D["od"] / 2 + 2.5, 4.6, zc]))
    m -= cyl(D["pin"] / 2 + 0.05, -30, 30, "y", (0, 0, z0 + 7.25), n=24)                                   # Ø3 cross pin between the pinch screws (90 deg to them)
    for a in D["ins_az"]:
        p = D["ins_r"] * np.array([np.cos(np.radians(a)), np.sin(np.radians(a))])
        m -= cyl(2.0, -3.9, 0.1, c=(p[0], p[1], 0), n=32)                                                # Ø4.0 x 3.9 blind: M3 knurled insert, epoxied
    return m


def hall_holder():
    """Clip for a US5881 (Adafruit #158) / A3144-class Hall switch, TO-92 body 4.1 x 3 x 1.5 mm, open at the top, legs out below."""
    m = box([0, -4, 0], [6, 4, 6]) - box([1.5, -2.1, 1.0], [3.1, 2.1, 7])
    return m - box([1.9, -1.8, -1], [2.7, 1.8, 1.1])


def parts():
    """name -> (solid, qty, process, material, note).  Quantities per hand incl. spares."""
    P = {}; B = C.parts(); Q = HC.parts()
    q = lambda n: Q[n][0] if isinstance(Q[n], tuple) else Q[n]
    # ---------------- ordered metal (AlSi10Mg SLM)
    P["root_grip"] = (B["root_grip"], 4 + 1, "order_metal", "alu", "one grip fits all four fingers (both lag-spring recesses); ream K1 bushing bores to 4.0, lag eye to 5.0")
    P["hub_lower"] = (B["hub_lower"], 1, "order_metal", "alu", "ream lag bores 5.0, shaft 5.2; the four Ø2 lag-spring pegs are part of it")
    P["hub_upper"] = (B["hub_upper"], 1, "order_metal", "alu", "ream lag bores 5.0, shaft 5.2; tap the four Ø1.6 holes at r 13 M2 (spring-box screws)")
    # ---------------- ordered PA12 (MJF)
    for j in (1, 2, 3):
        P[f"phalanx{j}"] = (B[f"phalanx{j}"], 4 + 1, "order_nylon", "pa12", "return-spring saddle at its knuckle, cord channels inside; ream bushing bores")
    for n in ("spring_tray1_L", "spring_tray2_L", "spring_lid_L", "spring_tray1_R", "spring_tray2_R", "spring_lid_R"):
        P[n] = (B[n], 2 + 1, "order_nylon", "pa12", "spring box (L = fingers 1 and 3, LAG_SIGN -1; R = fingers 2 and 4)")
    # ---------------- ordered TPU (MJF TPU 88-95A, or FDM TPU 95A at home)
    for j in (1, 2, 3):
        P[f"pad{j}"] = (B[f"pad{j}"], 4 + 1, "order_tpu", "tpu", "glue into the pad pocket with flexible CA")
    P["heel"] = (B["heel"], 1 + 1, "order_tpu", "tpu", "V30 saddle heel: grooves along the grip axis; push over the prop nut")
    P["link_base"] = (q("link_base"), 4 + 2, "order_tpu", "tpu", "series link, base cords (27.7 N/mm, 2 mm stretch at peak)")
    P["link_curl"] = (q("link_curl"), 4 + 2, "order_tpu", "tpu", "series link, curl cords (25.2 N/mm)")
    # ---------------- print at home, resin
    for n, note in (("frame", "CF resin; base plate down; supports off the servo bays and the rod sockets"),
                    ("cage", "CF resin; upright; sand the outside where the rings slide"),
                    ("ring_in", "CF resin; flange down; tap the 4 lug holes M2 (trim screws)"),
                    ("ring_out", "CF resin; flange down; tap the 4 hanger-lug holes M2"),
                    ("yoke_out_near", "CF resin; ream the two rod bores 3.05"), ("yoke_out_far", "CF resin; ream the two rod bores 3.05"),
                    ("yoke_in_near", "CF resin; ream the two rod bores 3.05"), ("yoke_in_far", "CF resin; ream the two rod bores 3.05"),
                    ("tie_ring", "CF resin; flat; glue the 8 rod tops into it")):
        P[n] = (q(n), 1, "print_resin", "cf_resin", note)
    for b in SPLINE_TRY:
        P[f"spool_bore{b:.1f}"] = (spool(b), 2, "print_resin", "cf_resin", f"two-groove spool, spline bore {b:.1f}: print all three bores, keep the one that presses on firmly")
    P["arm_collar"] = (collar(), 1, "print_resin", "cf_resin", "flange down; epoxy 3 M3 knurled inserts in the flange")
    P["hall_holder"] = (hall_holder(), 1 + 1, "print_resin", "resin", "standard resin")
    P["bench_root_grip"] = (B["root_grip"], 1, "print_resin", "cf_resin", "BENCH FINGER ONLY (pull by hand, never spin)")
    for j in (1, 2, 3):
        P[f"bench_phalanx{j}"] = (B[f"phalanx{j}"], 1, "print_resin", "cf_resin", "BENCH FINGER ONLY")
    # ---------------- reference only (bought tube, drilled): drilling template
    for k, hand in ((0, "L"), (1, "R")):
        P[f"lag_tube_{hand}_drill_template"] = (HC.lag_tube2(k), 0, "reference", "steel",
                                                f"NOT printed: cut from 5 x 1 stainless tube and drilled, 2 off ({'fingers 1, 3' if hand == 'L' else 'fingers 2, 4'})")
    return P


def flat(m):
    lo = np.array(m.bounding_box()[:3])
    return m.translate([-float(lo[0]), -float(lo[1]), -float(lo[2])])


ROD_L = round(81.5 - 1.0, 1)        # rod from its frame socket (z 1) to the tie ring top (z 81.5)

BOUGHT = [  # (item, qty per hand, note)
    ("BrotherHobby SE 2816 810KV motor (6S)", 1, "motor mounts on the frame's column top, 19 x 19 M3"),
    ("ESC 60 A, 6S (AM32 / BLHeli_32 class)", 1, "in the body; SET THE CURRENT LIMIT TO 55 A (high-thrust estimate would otherwise draw 60 A); 14 AWG phases down the arm, never through the bayonet pins"),
    ("Feetech STS3215 bus servo (12 V)", 2, "base ring and curl ring; on the arm's 12 V servo bus (no extra regulator); horn screw M3 comes with the servo"),
    ("Pultruded carbon rod Ø3.0", f"8 x {ROD_L} mm", "yoke guide rods; glue into the frame sockets and the tie ring (clamped both ends)"),
    ("MR63ZZ ball bearing 3 x 6 x 2.5", "7 + 1 spare", "cord idlers (curl ring 3, base ring 4)"),
    ("ISO 8734 dowel 3 x 6 (hardened)", 7, "idler axles"),
    ("ISO 8734 dowel 3 x 8 (hardened)", 16, "knuckle pins K1 + K2 (2 stubs per knuckle, 4 fingers)"),
    ("ISO 8734 dowel 2 x 6 (hardened)", 8, "knuckle pins K3"),
    ("Brass tube 4 OD x 3 ID", "16 bushings x ~3.5 mm", "K1 + K2 bushings"),
    ("Brass tube 3 OD x 2 ID", "8 bushings x ~2.5 mm", "K3 bushings"),
    ("Stainless tube 5 OD x 1 wall", "4 x 12.5 mm", "lag pivots: blade-plane window + Ø1 side hole (2 left-, 2 right-handed: see BUILD.md, drilling)"),
    ("Dyneema braid 0.6 mm", "5 m", "4 drive cords (spool to yoke halves), 8 finger cords (base + curl), 12 return cords (saddle to spring box)"),
    ("O-ring 3 x 2 NBR 70A", "4 + 4", "K1 return spring (0.020 N m preload); tune with 2.5 x 2 / 3.5 x 2"),
    ("O-ring 3 x 2 silicone", "4 + 4", "K2 return spring (0.004 N m)"),
    ("O-ring 3.5 x 1.5 NBR 70A", "4 + 4", "K3 return spring (0.016 N m); tune with 3 x 1.5 (stronger) / 4 x 1.5 (weaker)"),
    ("O-ring 5.5 x 0.8 silicone", "4 + 4", "lag (spread) return spring, between the hub-plate peg and the grip post"),
    ("O-ring tuning set (2.5 x 2 NBR, 3.5 x 2 NBR, 3 x 1.5 NBR, 4 x 1.5 NBR)", "4 each", "spring tuning"),
    ("Steel dowel 1.5 x 4", "12 + 12 + 4", "12 spring posts; 12 cut to 2 mm as hook pins; spares"),
    ("M2 x 8 screw + M2 hex nut", "8 + 8", "cord length trim on the ring lugs (0.4 mm per turn)"),
    ("M2 x 12 screw", 4, "spring boxes into the upper hub plate"),
    ("M3 x 6 button head", 4, "motor to the frame (from below, before the servos go in)"),
    ("M3 x 10 countersunk", 3, "frame base plate to the arm collar"),
    ("M3 knurled brass insert, 4.0 x 3.8", 3, "in the collar flange (epoxy)"),
    ("M3 x 20 socket head + M3 nut", "2 + 2", "collar pinch screws"),
    ("Steel dowel 3 x 40", 1, "collar cross pin (drill the arm tube on assembly)"),
    ("M5 prop nut (comes with the motor)", 1, "clamps the hub plates"),
    ("Hall switch US5881 (Adafruit #158) + N52 magnet 5 x 3", "1 + 1", "rotor parking index (see BUILD.md: placement to bench-check)"),
    ("Silicone wire 14 AWG, servo extension leads", "set", "motor phase extension and the servo bus down the arm"),
    ("Epoxy (5 min + structural), thin CA, flexible CA for TPU", "", "inserts, bushings, rods, pads"),
]


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True); rep = {}
    for name, (m, q, proc, mat, note) in parts().items():
        d = os.path.join(OUT, proc); os.makedirs(d, exist_ok=True)
        m = flat(m); t = to_trimesh(m)
        fn = f"hand3_{name}_x{q}.stl" if q else f"hand3_{name}.stl"
        t.export(os.path.join(d, fn))
        rep[name] = dict(file=f"{proc}/{fn}", qty=q, process=proc, material=mat, watertight=bool(t.is_watertight), bodies=len(m.decompose()),
                         mass_g=round(m.volume() / 1000 * RHO[mat], 2), size_mm=[round(float(x), 1) for x in t.extents], note=note)
        print(f"{proc:12s} {name:30s} x{q:<2} {rep[name]['mass_g']:7.2f} g  wt {t.is_watertight}  bodies {rep[name]['bodies']}  {rep[name]['size_mm']}")
    json.dump(rep, open(os.path.join(OUT, "parts.json"), "w"), indent=1)
    with open(os.path.join(OUT, "BOM.csv"), "w", newline="") as f:
        w = csv.writer(f); w.writerow(["section", "item", "qty", "material / process", "note"])
        for name, r in rep.items():
            if r["qty"]: w.writerow([r["process"], r["file"], r["qty"], r["material"], r["note"]])
        for it, q, note in BOUGHT: w.writerow(["buy", it, q, "", note])
    print("all watertight single bodies:", all(r["watertight"] and r["bodies"] == 1 for r in rep.values()))
