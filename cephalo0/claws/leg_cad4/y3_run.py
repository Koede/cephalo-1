"""leg_cad4 y3 (copy of leg_cad3 x3 on the round-2 parts): full run of one configuration: stance, raw collisions at the 7 named + 12 held-out poses, relief needed (union over 41 poses), residuals after that relief.
usage: python3 x3_run.py <name> <WC> <a_c> <tc> [tens=free|loaded_new|loaded_worn|none] [lock=0|1] [mg]"""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad4")
from y0_lib import *
from y0_lib import collide, build_relief
import time
name = sys.argv[1]; WC = float(sys.argv[2]); a_c = float(sys.argv[3]); tc = float(sys.argv[4])
tmode = sys.argv[5] if len(sys.argv) > 5 else "free"; lockarg = sys.argv[6] if len(sys.argv) > 6 else "0"; mg = float(sys.argv[7]) if len(sys.argv) > 7 else 0.0
t0 = time.time()
def defl(C, ds): h = C / 2; return math.sqrt((h + ds / 2) ** 2 - h ** 2)
C1, C2, L1c, L2c = L1_NEW, L2_NEW, N1 * P_CH, N2 * P_CH
S_new = 0.30 + 0.15; S_worn = S_new + 0.002 * np.array([L1c, L2c])
TENS = dict(none=None,
            free=dict(s1=(defl(C1, S_new / 2), defl(C1, S_new / 2)), s2=(defl(C2, S_new / 2), defl(C2, S_new / 2))),                       # unloaded, spring-balanced, new chain
            free_worn=dict(s1=(defl(C1, S_worn[0] / 2),) * 2, s2=(defl(C2, S_worn[1] / 2),) * 2),
            loaded_new=dict(s1=(defl(C1, S_new), defl(C1, S_new)), s2=(defl(C2, S_new), defl(C2, S_new))),                                 # one strand tight, all slack on the other; both sides drawn bulged (upper bound)
            loaded_worn=dict(s1=(defl(C1, S_worn[0]), defl(C1, S_worn[0])), s2=(defl(C2, S_worn[1]), defl(C2, S_worn[1]))))[tmode]
geo = dict(GEO_NEW, a_c=a_c); ly = layers(WC, tc)
LOCK = {"0": None, "s": dict(which=("shoulder",)), "se": dict(which=("shoulder", "elbow"))}[lockarg]
env = Env3(DP_NEW, geo, ly, tens=TENS, mg=mg, lock=LOCK, label=name)
st = stance_block(geo, DP_NEW, name)
out = dict(config=name, WC=WC, a_c=a_c, tc=tc, tens_mode=tmode, tens=TENS, lock=LOCK, mg=mg, layers={k_: v for k_, v in ly.items()}, stance=st)
raw = []
for t, lab in NAMED:
    r = collide(env, t); r["label"] = lab; raw.append(r)
out["raw_named_mm3"] = [{k_: (v if k_ != "by_part" else {n: {q: round(x, 1) for q, x in d.items()} for n, d in v.items()}) for k_, v in r.items()} for r in raw]
out["outside_R150_closed_mm3"] = raw[0].get("outside_R150")
print(f"[{time.time()-t0:.0f}s] {name} raw", [(r["t"], round(r["vs_dome"]), round(r["vs_own_claw"]), round(r["vs_other_claws"]), round(r["vs_other_legs"])) for r in raw], flush=True)
out["raw_held_out_mm3"] = [{k_: v for k_, v in collide(env, t).items() if k_ != "by_part"} for t in HELD]
RD, RO, RN = build_relief(env, 41)
skin = RD - sphere(R - WALL, NSEG)
out["relief_needed_mm3"] = dict(dome_slot=vol(RD), own_claw_groove=vol(RO), neighbour_claw_windows_each=vol(RN), dome_skin_notch=vol(skin), per_leg_total=vol(RD) + vol(RO) + 2 * vol(RN))
out["relief_bbox_mm"] = dict(dome=box_dims(RD), own_groove=box_dims(RO), neighbour=box_dims(RN), skin_notch=box_dims(skin))
print(f"[{time.time()-t0:.0f}s] relief", out["relief_needed_mm3"], flush=True)
in41 = lambda t: bool(np.any(np.isclose(np.linspace(0, 1, 41), t)))
aft = []
for t, lab in NAMED:
    r = collide(env, t, (RD, RO, RN)); aft.append(dict(t=t, label=lab, **{q: r[q] for q in ("vs_dome", "vs_own_claw", "vs_other_claws", "vs_other_legs")}))
out["after_relief_named_mm3"] = aft
held = []
for t in HELD:
    r = collide(env, t, (RD, RO, RN)); held.append(dict(t=t, **{q: r[q] for q in ("vs_dome", "vs_own_claw", "vs_other_claws", "vs_other_legs")}))
out["after_relief_held_out_mm3"] = held
out["held_out_max_mm3"] = max(max(h[q] for q in ("vs_dome", "vs_own_claw", "vs_other_claws", "vs_other_legs")) for h in held)
# internal unwanted overlaps at 3 poses (designed contacts excluded)
inter_ = {}
for t in (0.0, 0.5, 1.0):
    k, sol = env.sol(t); W = {n: m for n, (m, g) in sol.items()}; row = {}
    names = list(W)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if (a, b) in DESIGNED or (b, a) in DESIGNED: continue
            v = vol(W[a] ^ W[b])
            if v > 0.3: row[f"{a} x {b}"] = round(v, 1)
    inter_[str(t)] = row
out["internal_unwanted_overlaps_mm3"] = inter_
print("internal", json.dumps(inter_)[:600], flush=True)
out["seconds"] = round(time.time() - t0, 1)
# wrist fit: key bar in the keyway, flange against the wall, pin in its bore (standing pose and closed pose)
fit = {}
for t in (0.0, 1.0):
    k, sol = env.sol(t); T = (k["du"], k["dz"]); cw = claw_pos(env.claw0, *T, 0)
    fit[str(t)] = {n: round(vol(to_world(sol[n][0], 0) ^ cw), 2) for n in ("sprocket_W", "wrist_pin")}
out["wrist_fit_overlap_with_claw_mm3"] = fit
save4(f"y3_{name}", out)
print(f"[{time.time()-t0:.0f}s] done {name}: held-out max {out['held_out_max_mm3']:.3f}", flush=True)
