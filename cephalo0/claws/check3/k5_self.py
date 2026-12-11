"""check3 k5: shoes / bulged strands versus every other leg part (own build, 8 poses), raw mm3; designed contacts (pad on its own strand, strand on its own sprockets) are excluded and listed separately."""
import sys, os, math, json
sys.dont_write_bytecode = True; os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/check3")
from k2_cad import *
import k3_asym as K3
out = {}
for lab, st1, st2 in (("sym_new", (D1, D1), (D2, D2)), ("single_worn_plus", (K3.D1w, 0.0), (K3.D2w, 0.0)), ("single_worn_minus", (0.0, K3.D1w), (0.0, K3.D2w))):
    out[lab] = {}
    for t in (0.0, 0.08, 0.22, 0.45, 0.65, 0.85, 1.0):
        k = kin(t); P = K3.parts2(k, st1, st2); W = {n: m for n, (m, g) in P.items()}; row = {}
        for a in ("tens1", "tens2", "bulge1", "bulge2"):
            for b in W:
                if b == a or b in ("belt1", "belt2") and a.startswith("tens") is False and False: continue
                if a.startswith("tens") and b.startswith(("tens", "bulge")) and (a[-1] == b[-1] or True): continue
                if a.startswith("bulge") and b.startswith(("tens", "bulge")): continue
                if (a == "bulge1" and b in ("E1", "S", "lugS", "belt1")) or (a == "bulge2" and b in ("E2", "W", "belt2")): continue
                v = vol(W[a] ^ W[b])
                if v > 0.3: row[f"{a} x {b}"] = round(v, 1)
        # shoe vs the chain of the OTHER stage and vs its own chain plates (pad contact is designed): report separately
        row["_designed_pad_vs_own_belt"] = dict(tens1_belt1=round(vol(W["tens1"] ^ W["belt1"]), 1), tens2_belt2=round(vol(W["tens2"] ^ W["belt2"]), 1))
        out[lab][str(t)] = row
    print(lab, json.dumps(out[lab]), flush=True)
json.dump(out, open("/home/user/cephalo-1/cephalo0/claws/check3/k5_results.json", "w"), indent=1)
