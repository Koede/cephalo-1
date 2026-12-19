import copy, importlib, sys
sys.path.insert(0,'.')
import scoring_peel_copy as S
base=copy.deepcopy(S.C); baseOver=dict(S.M_BASE_OVERRIDE)
def run(label, mod=None, p=None):
    S.C.clear(); S.C.update(copy.deepcopy(base)); S.M_BASE_OVERRIDE.clear(); S.M_BASE_OVERRIDE.update(baseOver)
    if mod: mod()
    res,t=S.run(p or dict(fm=1.0,mass=1.0,servo=1.0))
    rk=S.rank(t)
    r=res['C7-slow-wings-belt']
    print(f"{label:62s} C7 {t['C7-slow-wings-belt']:.2f} C2 {t['C2-sepfold-coax']:.2f} C4 {t['C4-quad-elbow-pods']:.2f} | rank {[k[:2] for k in rk[:4]]} | M {r['M']:.2f} hov {r['hover']['minutes']:.2f} Tmax/W {r['hover']['tmax_w']:.2f}")
    return t
run("base (reproduces 7.50)")
def eighths(): S.M_BASE_OVERRIDE['C7-slow-wings-belt']=4.678+ (0.196*4-0.359)   # repo 175-217 g each -> mid 196 g
run("C7 eighths 196 g each (study sec 1.3 repo figure) +0.43 kg", eighths)
def eighths2(): S.M_BASE_OVERRIDE['C7-slow-wings-belt']=4.678+(0.217*4-0.359)
run("C7 eighths 217 g each", eighths2)
def fm45(): S.C['C7-slow-wings-belt']['fm_central']=0.45
run("C7 FM 0.45 (folded/hinged non-twisted blade, no foil bonus)", fm45)
def fm50(): S.C['C7-slow-wings-belt']['fm_central']=0.50
run("C7 FM 0.50", fm50)
def unp(): S.C['C7-slow-wings-belt']['unproven']+=4
run("C7 +4 unproven (hub/mast stow, groove deploy, azimuth index, blade lock)", unp)
def hing(): S.C['C7-slow-wings-belt']['F']*=2.0
run("C7 hinge load x2 (blade segment 50 g not 25 g)", hing)
def hing3(): S.C['C7-slow-wings-belt']['F']*=3.0
run("C7 hinge load x3", hing3)
def combo():
    eighths(); fm50(); unp(); hing()
run("combo: eighths 196g + FM0.50 + 4 unproven + hinge x2", combo)
def combo2():
    eighths(); fm45(); unp(); hing()
run("combo2: eighths 196g + FM0.45 + 4 unproven + hinge x2", combo2)
def combo3():
    combo2(); S.C['C7-slow-wings-belt']['single']+=4; S.C['C7-slow-wings-belt']['bench']=7; S.C['C7-slow-wings-belt']['em']=4; S.C['C7-slow-wings-belt']['parts']=110
run("combo3: combo2 + 4 single points + build +", combo3)
def c2share():  # same stow penalties to C2 (shares the dome stow)
    S.C['C2-sepfold-coax']['unproven']+=3
run("C2 only: +3 unproven (shared stow)", c2share)
def both(): combo2(); c2share()
run("combo2 + same stow penalty to C2", both)
print("-- walking with spring relief given to C7 (study says it would raise score) --")
def spr(): S.C['C7-slow-wings-belt']['relief']='spring'; S.C['C7-slow-wings-belt']['em']+=1; S.C['C7-slow-wings-belt']['parts']+=8
run("C7 + hip torsion spring (build em+1, parts+8)", spr)
print("-- hover score cap: score = 10*min/5 saturates at 5.0 min --")
for m,fm in ((4.912,0.55),(4.912,0.45),(5.4,0.45)):
    print(m,fm, round(S.E_WH*60/((m*9.81)**1.5/(2*1.2*0.7854)**0.5*1.28/fm/0.83+30),2))
