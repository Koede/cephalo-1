"""Scenario helpers: a criteria table written BEFORE the run (each scenario file lists CRITERIA at the top), evaluated after, written to traces/<name>.json, verdict PASS only if
every non-informational criterion passes.  A criterion changed after a result is seen goes in `Scn.changed` with a reason, as a separate labelled line."""
import os, sys, json, time
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
TR = os.path.join(HERE, "traces"); FG = os.path.join(HERE, "figs")
os.makedirs(TR, exist_ok=True); os.makedirs(FG, exist_ok=True)

class Scn:
    def __init__(self, name, title, criteria):
        """criteria: list of (id, text, info_only) fixed before the run"""
        self.name = name; self.title = title; self.defs = {c[0]: c for c in criteria}; self.res = {}; self.data = {}; self.notes = []; self.changed = []; self.t0 = time.time()
    def check(self, cid, value, ok, detail=""):
        assert cid in self.defs, cid
        self.res[cid] = dict(id=cid, text=self.defs[cid][1], info=bool(self.defs[cid][2]), value=value if isinstance(value, (int, float, str, bool, type(None))) else str(value), ok=bool(ok), detail=detail)
    def note(self, s): self.notes.append(s); print("  note:", s, flush=True)
    def verdict(self):
        miss = [c for c in self.defs if c not in self.res]
        bad = [r for r in self.res.values() if not r["ok"] and not r["info"]]
        return "INCOMPLETE" if miss else ("PASS" if not bad else "FAIL")
    def write(self):
        out = dict(name=self.name, title=self.title, verdict=self.verdict(), criteria=list(self.res.values()), data=self.data, notes=self.notes, changed=self.changed, wall_s=time.time() - self.t0)
        p = os.path.join(TR, self.name + ".json"); json.dump(out, open(p, "w"), indent=1, default=float)
        print(f"== {self.name}: {out['verdict']}")
        for r in self.res.values(): print(f"   {'ok ' if r['ok'] else ('inf' if r['info'] else 'BAD')} {r['id']:5s} {r['text'][:70]:70s} -> {r['value']}  {r['detail']}")
        return out
