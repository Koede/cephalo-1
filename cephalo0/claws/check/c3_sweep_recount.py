import sys, os, math, json
sys.dont_write_bytecode = True
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
import pandas as pd, numpy as np
df = pd.read_csv("/home/user/cephalo-1/cephalo0/claws/geom/results/g3_sweep_all.csv")
D = 135.0
df["Eu"] = 150 - (df.L1**2 - df.L2**2 + D**2)/(2*D)
base = (df.Eu >= 12) & (df.hfold <= 40) & (df.dip_max <= 30) & (df["drop"] >= 10) & (df.bend >= 40)
out = dict(n_rows=len(df), n_pass=int(base.sum()))
dp = df[(df.th1 == 15) & (df.ph2 == 80) & (df.L1 == 90) & (df.L2 == 50)]
out["design_point_row"] = dp.round(2).to_dict("records")
b = df[base].sort_values("tip", ascending=False)
out["best_pass_top3"] = b.head(3)[["th1","ph2","L1","L2","rho_f","H","hfold","dip_max","tip"]].round(2).to_dict("records")
rank = int((b.tip > float(dp.tip.iloc[0])).sum()) + 1
out["design_point_rank_among_pass"] = rank
# re-derive stance and tip for 3 random rows independently
def stance(th1, ph2, L1, L2, ac=15.0, M=4.0):
    E = np.array([150 + L1*math.cos(math.radians(th1)), -L1*math.sin(math.radians(th1))]); A = E + L2*np.array([math.cos(math.radians(ph2)), -math.sin(math.radians(ph2))])
    rho = A[0]-ac; H = A[1]*-1 + 150; return rho, H
chk = []
for i in (0, 3000, 9000, 12000):
    r = df.iloc[i]; rho, H = stance(r.th1, r.ph2, r.L1, r.L2)
    chk.append(dict(row=i, rho_csv=float(r.rho_f), rho_mine=rho, H_csv=float(r.H), H_mine=H))
out["spot_checks"] = chk
# what bulge does the tall sketch-like leg need
out["L1=L2=120_bulge_mm"] = math.sqrt(120**2 - (135/2)**2)
# sketch-like: stance with L1=L2=120, th1=15 (assumed), ph2=80
th1, ph2, L1, L2 = 15, 80, 120, 120
rho, H = stance(th1, ph2, L1, L2); out["L1=L2=120_stance_rho_H"] = dict(rho=rho, H=H)
print(json.dumps(out, indent=1))
json.dump(out, open("/home/user/cephalo-1/cephalo0/claws/check/c3_sweep_recount.json", "w"), indent=1)
