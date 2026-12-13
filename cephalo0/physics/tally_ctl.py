"""stage 6: pass/fail tally of the written checks per controller set.   python3 tally_ctl.py ref,prop,mid   -> prints and writes out/ctl_tally.json"""
import os, sys, json, glob
PHYS = os.path.dirname(os.path.abspath(__file__))
def checks(x, acc):
    if isinstance(x, dict):
        if "label" in x and "ok" in x: acc.append(x)
        else:
            for v in x.values(): checks(v, acc)
    elif isinstance(x, list):
        for v in x: checks(v, acc)
sets = sys.argv[1].split(",") if len(sys.argv) > 1 else ["ref", "prop"]
res = {}
for s in sets:
    acc = []; seen = set(); rows = []
    for f in sorted(glob.glob(os.path.join(PHYS, "out", "ctl", s, "S[45]_*.json"))):
        a = []; checks(json.load(open(f)), a)
        for c in a:
            k = (os.path.basename(f), c["label"])
            if k in seen: continue
            seen.add(k); rows.append(dict(file=os.path.basename(f), label=c["label"], ok=bool(c["ok"]), detail=str(c.get("detail", ""))[:240]))
    res[s] = dict(n=len(rows), n_pass=sum(r["ok"] for r in rows), fails=[r for r in rows if not r["ok"]])
    print(f"{s:8s} {res[s]['n_pass']}/{res[s]['n']} pass")
    for r in res[s]["fails"]: print(f"     FAIL {r['file']:24s} {r['label'][:100]} | {r['detail'][:120]}")
json.dump(res, open(os.path.join(PHYS, "out", "ctl_tally.json"), "w"), indent=1)
