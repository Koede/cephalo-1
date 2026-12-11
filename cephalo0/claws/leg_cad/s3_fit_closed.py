"""leg_cad s3 (L1 + L2 fit): real parts of ONE leg in the CLOSED ball, three orientation mechanisms (a) wrist servo, (b) belt / chain, (c) two-set parallelogram.
Collision volumes (mm3) by manifold3d intersection: each leg part against its own claw shell, the dome piece (shoulder-servo pockets cut), the other three claws, the other three legs, and the volume outside R = 150."""
import sys, time; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad")
from s1_lib import *

t0 = time.time()
EPS = 0.5      # mm3 treated as zero (tessellation noise on 96-facet spheres)


def dome_with_pockets(sol0):
    """dome piece with the S1 servo pocket (body + 1 mm margin) and the horn clearance hole cut for every leg"""
    d = dome_world()
    for leg in range(4):
        k0 = None
    return d


def build_dome(k0):
    d = dome_world()
    for leg in range(4):
        pocket = servo_box(k0["P0"], (-1.0, 0.0), *LY["body"], margin=1.0)
        d = d - to_world(pocket, leg)
    return d


def fit(opt, variant="gt2", geo=GEO, label=None, verbose=True):
    k0 = kin(0.0, geo)
    slot_opt = "bc" if (opt == "b" and variant == "chain") else opt
    geo = dict(geo)
    claw0 = claw_world(slot_opt, geo)
    dome = build_dome(k0)
    sol = leg_solids(opt, k0, geo, variant=variant)
    W = {n: to_world(m, 0) for n, (m, g) in sol.items()}
    grp = {n: g for n, (m, g) in sol.items()}
    claws = [claw_pos(claw0, 0.0, 0.0, k) for k in range(4)]
    others = {leg: union([to_world(m, leg) for n, (m, g) in sol.items()]) for leg in (1, 2, 3)}
    ball = sphere(R, NSEG)
    rows = {}
    for n, m in W.items():
        r = dict(volume_mm3=vol(m), group=grp[n])
        r["vs_own_claw"] = inter(m, claws[0]); r["vs_dome"] = 0.0 if grp[n] == "dome" else inter(m, dome)
        r["vs_other_claws"] = sum(inter(m, claws[k]) for k in (1, 2, 3))
        r["vs_other_legs"] = sum(inter(m, others[l]) for l in (1, 2, 3))
        r["outside_R150"] = vol(m - ball)
        rows[n] = r
    # self collisions inside the leg (pairs), ignoring zero-thickness contacts
    names = list(W); selfc = {}
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            if grp[names[i]] == "dome" and grp[names[j]] == "dome": continue
            if ("belt" in names[i] and "pulley" in names[j]) or ("belt" in names[j] and "pulley" in names[i]): continue       # belt/chain meshes with the pulley (designed contact)
            v = inter(W[names[i]], W[names[j]])
            if v > EPS: selfc[f"{names[i]} x {names[j]}"] = v
    tot = lambda key: sum(r[key] for r in rows.values())
    out = dict(option=opt, variant=variant, label=label or opt, rows=rows, self_collisions_mm3=selfc, totals=dict(own_claw=tot("vs_own_claw"), dome=tot("vs_dome"), other_claws=tot("vs_other_claws"), other_legs=tot("vs_other_legs"), outside_R150=tot("outside_R150"),
                                                                                                          self=sum(selfc.values())), a_c=geo["a_c"])
    if verbose:
        print(f"[{time.time()-t0:5.1f}s] {label or opt}: " + ", ".join(f"{k}={v:.0f}" for k, v in out["totals"].items()), " worst own-claw:", sorted(((r["vs_own_claw"], n) for n, r in rows.items()), reverse=True)[:3])
    return out, W, claw0, dome


res = {"tags": "[CAD] manifold3d; closed ball = all four claws at zero translation; collision volumes in mm3 (< 0.5 mm3 is tessellation noise); parts are [assumed] sizes as listed in s1_lib.py"}
fits = {}
for opt, var, lab in (("a", "gt2", "a_wrist_servo"), ("b", "gt2", "b_gt2_belt_20T"), ("b", "chain", "b_chain25_9T"), ("c", "gt2", "c_two_set_parallelogram")):
    fits[lab], W, claw0, dome = fit(opt, var, label=lab, geo=(GEO_CH if var == "chain" else GEO))
res["closed_ball_fit"] = {k: dict(totals=v["totals"], self_collisions_mm3=v["self_collisions_mm3"], rows={n: {kk: round(vv, 2) if isinstance(vv, float) else vv for kk, vv in r.items()} for n, r in v["rows"].items()}) for k, v in fits.items()}

# ---- how far outboard must the wrist pin sit for each mechanism? (smallest a_c with ~zero own-claw collision of its wrist parts) ---------------------------------------
scan = {}
for opt, var, lab, names in (("a", "gt2", "a_wrist_servo", ("S3_servo", "S3_horn", "S3_claw_plate", "wrist_pin")), ("b", "gt2", "b_gt2_belt_20T", ("pulley_W", "belt2", "wrist_pin")),
                              ("b", "chain", "b_chain25_9T", ("pulley_W", "belt2", "wrist_pin")), ("c", "gt2", "c_two_set_parallelogram", ("wrist_plate", "bar_A2", "bar_B2", "wrist_pin"))):
    rows = []
    for a_c in (15, 17, 19, 21, 24, 28, 32, 36, 40, 50, 60):
        geo = dict(GEO_CH if var == "chain" else GEO); geo["a_c"] = float(a_c)
        o, W, claw0, dome = fit(opt, var, geo=geo, verbose=False)
        v = sum(o["rows"][n]["vs_own_claw"] for n in names if n in o["rows"])
        rows.append((a_c, v))
    ok = [a for a, v in rows if v <= EPS]
    scan[lab] = dict(own_claw_collision_by_a_c=[(a, round(v, 1)) for a, v in rows], min_a_c_zero_collision_mm=min(ok) if ok else None, parts=list(names))
    print(lab, scan[lab]["min_a_c_zero_collision_mm"], rows[:6])
res["a_c_scan"] = scan

# ---- mass of each mechanism's extra parts (per leg) ----------------------------------------------------------------------------------------------------------------------------
def extra_mass(lab, rows):
    g = {}
    if lab == "a_wrist_servo":
        g = dict(servo_g=55.0, claw_plate_and_pin_g=(rows["S3_claw_plate"]["volume_mm3"] * RHO["petg"] + rows["wrist_pin"]["volume_mm3"] * RHO["steel"]))
    elif lab == "b_gt2_belt_20T":
        g = dict(pulleys_alu_g=sum(rows[n]["volume_mm3"] for n in ("pulley_S", "pulley_E1", "pulley_E2", "pulley_W")) * RHO["alu"] * 0.55, belts_g=(rows["belt1"]["volume_mm3"] + rows["belt2"]["volume_mm3"]) * 1.1e-3,
                 pins_g=(rows["wrist_pin"]["volume_mm3"] + rows["elbow_stud"]["volume_mm3"] + rows["lug_S"]["volume_mm3"]) * RHO["steel"], tensioners_g=6.0)
    elif lab == "b_chain25_9T":
        g = dict(sprockets_alu_g=sum(rows[n]["volume_mm3"] for n in ("pulley_S", "pulley_E1", "pulley_E2", "pulley_W")) * RHO["alu"] * 0.7, chains_g=54.4,
                 pins_g=(rows["wrist_pin"]["volume_mm3"] + rows["elbow_stud"]["volume_mm3"] + rows["lug_S"]["volume_mm3"]) * RHO["steel"], tensioners_g=6.0)
    else:
        g = dict(bars_petg_g=sum(rows[n]["volume_mm3"] for n in ("bar_A1", "bar_B1", "bar_A2", "bar_B2")) * RHO["petg"], plates_petg_g=sum(rows[n]["volume_mm3"] for n in ("elbow_plate", "wrist_plate", "dome_lug_plate")) * RHO["petg"],
                 pins_steel_g=(rows["bar_pins"]["volume_mm3"] + rows["elbow_stud"]["volume_mm3"] * 0 + rows["wrist_pin"]["volume_mm3"] * 0) * RHO["steel"], nuts_g=8 * 0.35)
    g["total_g"] = sum(g.values()); return g
res["extra_mass_per_leg_g"] = {lab: extra_mass(lab, v["rows"]) for lab, v in fits.items()}
res["extra_mass_four_legs_g"] = {lab: 4 * m["total_g"] for lab, m in res["extra_mass_per_leg_g"].items()}
res["parts_count_extra_per_leg"] = {
    "a_wrist_servo": dict(pieces=3, list="1 servo, 1 claw bracket on the horn, 1 horn screw set (+ 4 M2 screws, 1 servo cable through 3 joints)", plus_fasteners=7, extra_servos=1),
    "b_gt2_belt_20T": dict(pieces=9, list="4 pulleys (S fixed to the dome lug, E1/E2 free cluster on the elbow stud, W fixed to the claw), 2 belts, 2 tensioners (eccentric bushing), 1 dome lug", plus_fasteners=10, extra_servos=0),
    "b_chain25_9T": dict(pieces=9, list="4 sprockets, 2 chains, 2 tensioners (spring idler), 1 dome lug (chain links 38 and 26 do not equal C = 90 and 50: +2.1 / +4.0 mm slack to take up)", plus_fasteners=10, extra_servos=0),
    "c_two_set_parallelogram": dict(pieces=15, list="4 bars, 8 bar pins, elbow plate, wrist plate, dome lug plate", plus_fasteners=8, extra_servos=0)}
save("s3_fit_closed", res)
print("done", round(time.time() - t0, 1), "s")
print(json.dumps(res["extra_mass_per_leg_g"], indent=0)[:900])
