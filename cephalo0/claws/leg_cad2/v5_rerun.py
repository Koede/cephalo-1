"""leg_cad2 v5: full re-run of stance + collisions for one configuration (argv[1]).  Raw volumes first (no relief), then the relief that would be needed (union over 41 poses), then residuals after that relief at the 7 named poses
and 12 held-out poses.  Volumes in mm3 [CAD manifold3d, 96-facet spheres, < 0.5 mm3 is tessellation noise].  Usage: python3 v5_rerun.py <config>"""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad2")
from v0_lib import *
import time
t0 = time.time()
v2 = json.load(open(RES2 + "/v2_tensioner.json")); dn = v2["deflections_used_mm"]["new"]; dw = v2["deflections_used_mm"]["worn"]
v4 = json.load(open(RES2 + "/v4_servo.json")); ALPHA = v4["lock_choice_alpha_deg"]
CONFIGS = {
    "old_model":            dict(dp=DP_OLD, geo=GEO_CH, tb=ROLLER_D, tens=None, mg=0.0, lock=None, note="BEFORE: old lengths 90 / 50, old chain band (roller dia 3.3 mm), no tensioner (reproduces leg_cad/s4_poses)"),
    "new_len_old_band":     dict(dp=DP_NEW, geo=GEO_NEW, tb=ROLLER_D, tens=None, mg=0.0, lock=None, note="new lengths 92.0 / 53.9, old chain band, no tensioner: isolates the length change"),
    "final":                dict(dp=DP_NEW, geo=GEO_NEW, tb=PLATE_H, tens=dict(d1=dn[0], d2=dn[1]), mg=0.0, lock=None, note="FINAL: new lengths, plate-height chain envelope (5.84 mm [web]), tensioners at the new-chain deflection"),
    "final_no_tens":        dict(dp=DP_NEW, geo=GEO_NEW, tb=PLATE_H, tens=None, mg=0.0, lock=None, note="new lengths + plate-height envelope, no tensioner (isolates the tensioner)"),
    "final_worn":           dict(dp=DP_NEW, geo=GEO_NEW, tb=PLATE_H, tens=dict(d1=dw[0], d2=dw[1]), mg=0.0, lock=None, note="FINAL with the tensioners at the worn-chain deflection (0.2 percent stretch)"),
    "final_clear0p5":       dict(dp=DP_NEW, geo=GEO_NEW, tb=PLATE_H, tens=dict(d1=dn[0], d2=dn[1]), mg=0.5, lock=None, note="FINAL, every leg part grown by 0.5 mm on each side (clearance variant)"),
    "final_lock":           dict(dp=DP_NEW, geo=GEO_NEW, tb=PLATE_H, tens=dict(d1=dn[0], d2=dn[1]), mg=0.0, lock=ALPHA, note="FINAL plus the shoulder lock tab on link 1 (option iii of the servo choice)"),
    "old_clear0p5":         dict(dp=DP_OLD, geo=GEO_CH, tb=ROLLER_D, tens=None, mg=0.5, lock=None, note="BEFORE with 0.5 mm clearance (reference for the clearance relief)"),
}
name = sys.argv[1]; c = CONFIGS[name]
env = Env(c["dp"], c["geo"], tb=c["tb"], tens=c["tens"], mg=c["mg"], lock=c["lock"], label=name)
st = stance_block(c["geo"], c["dp"], name)
out = dict(config=name, note=c["note"], stance=st, tensioner_deflections_mm=c["tens"], mg=c["mg"], lock_alpha=c["lock"])
# ---- raw
raw = []
for t, lab in NAMED:
    r = collide(env, t); r["label"] = lab; raw.append(r)
out["raw_named_mm3"] = [{k_: (v if k_ != "by_part" else {n: {q: round(x, 1) for q, x in d.items()} for n, d in v.items()}) for k_, v in r.items()} for r in raw]
out["outside_R150_closed_mm3"] = raw[0].get("outside_R150")
print(f"[{time.time()-t0:.0f}s] {name} raw", [(r["t"], round(r["vs_dome"]), round(r["vs_own_claw"]), round(r["vs_other_claws"]), round(r["vs_other_legs"])) for r in raw], flush=True)
# ---- raw at the held-out poses too (so that the raw volumes are not just the 7 named)
rawh = []
for t in HELD:
    r = collide(env, t); rawh.append({k_: v for k_, v in r.items() if k_ != "by_part"})
out["raw_held_out_mm3"] = rawh
# ---- relief needed (union over 41 poses)
RD, RO, RN = build_relief(env, 41)
skin = RD - sphere(R - WALL, NSEG)
out["relief_needed_mm3"] = dict(dome_slot_and_pockets=vol(RD), own_claw_groove=vol(RO), neighbour_claw_windows_each=vol(RN), dome_skin_notch=vol(skin), per_leg_total_dome_plus_own_groove_plus_two_neighbour_windows=vol(RD) + vol(RO) + 2 * vol(RN))
out["relief_bbox_mm"] = dict(dome=box_dims(RD), own_groove=box_dims(RO), neighbour=box_dims(RN), skin_notch=box_dims(skin))
print(f"[{time.time()-t0:.0f}s] relief", out["relief_needed_mm3"], flush=True)
# ---- after relief
in41 = lambda t: bool(np.any(np.isclose(np.linspace(0, 1, 41), t)))
aft = []
for t, lab in NAMED:
    r = collide(env, t, (RD, RO, RN)); aft.append(dict(t=t, label=lab, in_relief_set=in41(t), **{q: r[q] for q in ("vs_dome", "vs_own_claw", "vs_other_claws", "vs_other_legs")}))
out["after_relief_named_mm3"] = aft
held = []
for t in HELD:
    r = collide(env, t, (RD, RO, RN)); held.append(dict(t=t, in_relief_set=in41(t), **{q: r[q] for q in ("vs_dome", "vs_own_claw", "vs_other_claws", "vs_other_legs")}))
out["after_relief_held_out_mm3"] = held
out["held_out_max_mm3"] = max(max(h[q] for q in ("vs_dome", "vs_own_claw", "vs_other_claws", "vs_other_legs")) for h in held)
out["seconds"] = round(time.time() - t0, 1)
save2(f"v5_{name}", out)
print(f"[{time.time()-t0:.0f}s] done {name}: held-out max {out['held_out_max_mm3']:.3f}", flush=True)
