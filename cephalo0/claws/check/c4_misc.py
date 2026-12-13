import sys, os, math, json
sys.dont_write_bytecode = True
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
import pandas as pd, numpy as np
df = pd.read_csv("/home/user/cephalo-1/cephalo0/claws/geom/results/g3_sweep_all.csv")
D=135.0; df["Eu"] = 150 - (df.L1**2 - df.L2**2 + D**2)/(2*D)
out={}
for h in (20,30,40):
    c = df[(df.Eu>=12)&(df.hfold<=h)&(df.dip_max<=h)&(df["drop"]>=10)&(df.bend>=40)].sort_values("tip",ascending=False).head(1)
    out[f"best_h{h}"]=c[["th1","ph2","L1","L2","rho_f","H","hfold","tip","hcg"]].round(2).to_dict("records")
# CG re-eval of sweep best entries with the refreshed claw CG (68.6 mm) to compare apples with apples
def cg_height(M,H,drop,zE,zd=45.0,m_claw=0.20003,cgb=68.6,m_links=0.04,m_es=0.055):
    m_leg=m_claw+m_links+m_es; m_dome=M-4*m_leg
    z=(m_dome*zd+4*(m_claw*(-drop-cgb)+m_links*(zE/2-drop/2)+m_es*zE))/M; return H+z
def row_tip(th1,ph2,L1,L2):
    E=np.array([150+L1*math.cos(math.radians(th1)),-L1*math.sin(math.radians(th1))]); A=E+L2*np.array([math.cos(math.radians(ph2)),-math.sin(math.radians(ph2))])
    rho=A[0]-15; H=-A[1]+150; drop=-A[1]; h=cg_height(4.0,H,drop,E[1]); return math.degrees(math.atan2(rho/math.sqrt(2),h))
for nm,p in (("design",(15,80,90,50)),("sketch_like_best",(15,80,110,40)),("low_variant",(-10,70,110,40)),("40mm_bulge_best",(int(out["best_h40"][0]["th1"]),int(out["best_h40"][0]["ph2"]),int(out["best_h40"][0]["L1"]),int(out["best_h40"][0]["L2"])))):
    out[f"tip_refreshed_CG_{nm}"]=row_tip(*p)
print(json.dumps(out,indent=1))
json.dump(out,open("/home/user/cephalo-1/cephalo0/claws/check/c4_misc.json","w"),indent=1)
