"""What-if scoring on a COPY of scoring_peel.py (c7_scoring_peel_copy.py). Never writes scores_peel.json (main() not called).
Run: python3 -I c7_aero_scorewhatif.py"""
import importlib.util, copy, math, random, os
here = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location("sp", os.path.join(here, "c7_scoring_peel_copy.py"))
sp = importlib.util.module_from_spec(spec); spec.loader.exec_module(sp)
C0 = copy.deepcopy(sp.C)
P0 = dict(fm=1.0, mass=1.0, servo=1.0)

def totals(mod=None, p=P0, w=None):
    sp.C.clear(); sp.C.update(copy.deepcopy(C0))
    if mod: mod(sp.C)
    res, t = sp.run(p, w)
    return res, t

def show(tag, mod=None, p=P0):
    res, t = totals(mod, p)
    r7 = res["C7-slow-wings-belt"]
    rk = sp.rank(t)
    sc = {k: round(r7[k]["score"],1) for k in sp.WEIGHTS}
    print(f"{tag:70s} C7 {t['C7-slow-wings-belt']:.2f} C2 {t['C2-sepfold-coax']:.2f} C4 {t['C4-quad-elbow-pods']:.2f} rank {[k[:2] for k in rk[:4]]} hov {r7['hover']['minutes']:.2f}min {sc}")
    return t

print("baseline reproduces:"); show("base")
# 1 FM
for fm in (0.50, 0.45, 0.40):
    show(f"C7 FM_central {fm}", lambda C, fm=fm: C["C7-slow-wings-belt"].__setitem__("fm_central", fm))
# 2 belt loss 3 % as extra power: emulate by FM*0.97
show("C7 belt loss 3 % (FM x0.97)", lambda C: C["C7-slow-wings-belt"].__setitem__("fm_central", 0.55*0.97))
# 3 mass
for dm in (0.3, 0.5, 0.8):
    show(f"C7 mass +{dm} kg (base override)", lambda C, dm=dm: sp.M_BASE_OVERRIDE.__setitem__("C7-slow-wings-belt", 4.678+dm/1.05))
sp.M_BASE_OVERRIDE["C7-slow-wings-belt"] = 4.678
# 4 hinge: bending couple on 5/8/10/20 mm arms, at hover and at Tmax
W = 4.912*9.81
mom = (W/4)*(2/3*0.5)           # root bending moment per blade 4.2 N m
Fc_h = 190.0
for arm in (0.005, 0.008, 0.012, 0.020):
    for tag, fac in (("hover", 1.0), ("Tmax 1.91", 1.91)):
        Fcen = Fc_h*(fac)           # centrifugal ~ T
        cp = mom*fac/arm
        F = math.hypot(Fcen, cp)
        show(f"C7 hinge F={F:5.0f} N (arm {arm*1000:.0f} mm, {tag})", lambda C, F=F: C["C7-slow-wings-belt"].__setitem__("F", F))
# 5 control: authority 0.5 N m (free-flap / stall-limited), 0.3
for ra in (1.0, 0.5, 0.25):
    show(f"C7 roll authority {ra} N m", lambda C, ra=ra: C["C7-slow-wings-belt"].__setitem__("roll_auth", ra))
# 6 risk bookkeeping: unproven 8, rotfr 2 (rotor index sensors/latch), single 15
def risk(C):
    C["C7-slow-wings-belt"].update(unproven=8, single=15)
show("C7 unproven 5->8, single 12->15", risk)
# 7 walking speed with the script's own 8 s cycle (not the common 3.2 s)
def slowwalk(C): C["C7-slow-wings-belt"]["stride"] = 0.092*3.2/8.0
show("C7 walking speed at own 8 s cycle (11 mm/s)", slowwalk)
# 8 combo realistic
def combo(C):
    c7 = C["C7-slow-wings-belt"]; c7.update(fm_central=0.50*0.97, F=530.0, roll_auth=0.5, unproven=8, single=15)
sp.M_BASE_OVERRIDE["C7-slow-wings-belt"] = 4.678 + 0.3/1.05
show("COMBO: FM .485, +0.3 kg, hinge 530 N, auth 0.5, unproven 8, single 15", combo)
def combo2(C):
    c7 = C["C7-slow-wings-belt"]; c7.update(fm_central=0.45*0.97, F=840.0, roll_auth=0.5, unproven=9, single=15, stride=0.092*3.2/8.0)
sp.M_BASE_OVERRIDE["C7-slow-wings-belt"] = 4.678 + 0.5/1.05
show("HARSH: FM .437, +0.5 kg, hinge 840 N, auth .5, unproven 9, single 15, walk 11mm/s", combo2)
sp.M_BASE_OVERRIDE["C7-slow-wings-belt"] = 4.678

# C7-specific Monte Carlo (others unchanged)
rng = random.Random(7)
N = 3000; first = 0; top3 = 0; below_c2 = 0
for _ in range(N):
    sp.C.clear(); sp.C.update(copy.deepcopy(C0))
    c7 = sp.C["C7-slow-wings-belt"]
    c7["fm_central"] = 0.55 * rng.uniform(0.70, 1.10)          # C7-only FM error
    c7["F"] = rng.choice([290, 290, 450, 600, 850])
    c7["roll_auth"] = rng.choice([2.64, 1.0, 0.5])
    c7["unproven"] = rng.choice([5, 6, 7, 8, 9])
    dm = rng.uniform(0.0, 0.8)
    sp.M_BASE_OVERRIDE["C7-slow-wings-belt"] = 4.678 + dm / 1.05
    # weights vary like the study
    w = {k: v * rng.uniform(0.7, 1.3) for k, v in sp.WEIGHTS.items()}; s = sum(w.values()); w = {k: v/s for k, v in w.items()}
    res, t = sp.run(P0, w); rk = sp.rank(t)
    first += rk[0] == "C7-slow-wings-belt"; top3 += "C7-slow-wings-belt" in rk[:3]
    below_c2 += t["C7-slow-wings-belt"] < t["C2-sepfold-coax"]
sp.M_BASE_OVERRIDE["C7-slow-wings-belt"] = 4.678
print(f"\nC7-only error MC (FM x0.7-1.1, +0-0.8 kg, hinge 290-850 N, authority 0.5-2.6, unproven 5-9, weights +-30%): C7 first {first/N:.0%}, top3 {top3/N:.0%}, C7 below C2 {below_c2/N:.0%}")
