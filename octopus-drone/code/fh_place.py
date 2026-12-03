"""Per-handle wrap placement search: nominal xs (mm from the tentacle base to the handle centre) that passes the most
load cases over the +-6 mm placement error.  python3 fh_place.py <handle> ... -> fhplace_<handle>.json"""
import sys, json
import fiddlehead as F
XS = [16, 19, 22, 25, 28, 31]
for hn in sys.argv[1:]:
    res = []
    for xs in XS:
        D = dict(F.BASE); D.update(F.DESIGNS["fh3"]); D.pop("xs_k"); D.update(xs=xs)
        rows, n = F.campaign("p", D=D, verbose=False, handles=[hn])
        res.append(dict(xs=xs, n=n, fails=[(int(r["dx"] * 1e3), r["case"], r["move_mm"], r["turn_deg"]) for r in rows if not r["ok"]]))
        print(hn, xs, n, flush=True)
    json.dump(res, open(f"fhplace_{hn}.json", "w"), indent=1, default=float)
