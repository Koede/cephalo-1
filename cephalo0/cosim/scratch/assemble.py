"""assemble cephalo0-cosim.md from the head (already in the file, with @@ markers), scratch/make_doc.py output, scratch/doc_tail.md and the texts below.  python3 scratch/assemble.py"""
import os, json, subprocess, sys
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); TR = os.path.join(HERE, "traces")
def J(n):
    p = os.path.join(TR, n + ".json"); return json.load(open(p)) if os.path.exists(p) else None
head = open(os.path.join(HERE, "scratch", "doc_head.md")).read()
tail = open(os.path.join(HERE, "scratch", "doc_tail.md")).read()
scen = subprocess.run([sys.executable, os.path.join(HERE, "scratch", "make_doc.py")], capture_output=True, text=True).stdout
_i4 = scen.find("\n### 4.4  C4 fault cases")
if _i4 >= 0:
    _c4 = scen[_i4:]; scen = scen[:_i4]; _i5 = scen.find("\n### 4.5  C5 timing")
    scen = scen[:_i5] + _c4 + "\n" + scen[_i5:] if _i5 >= 0 else scen + _c4
texts = {}
for k in ("SUMMARY", "C4TEXT", "SPEED", "RANKED", "UNPROVEN", "SCENNOTE"):
    p = os.path.join(HERE, "scratch", f"txt_{k}.md"); texts[k] = open(p).read() if os.path.exists(p) else f"(missing {k})"
doc = head.replace("@@SUMMARY@@", texts["SUMMARY"])
doc = doc.replace("@@SCENARIOS@@", "## 3  Scenarios and verdicts\n\nCommand scripts and pass criteria are written at the top of each scenario file before the run (`scen/c1_boot.py` ... `scen/c6_repro.py`, `scen/c4_*.py`, `scen/x1_circuit.py`).  A verdict is PASS only if every non-informational criterion passes.\n\n" + texts["SCENNOTE"] + "\n\n## 4  Results\n\n" + scen)
t = tail.replace("@@C4TEXT@@", texts["C4TEXT"]).replace("@@SPEED@@", texts["SPEED"]).replace("@@RANKED@@", texts["RANKED"]).replace("@@UNPROVEN@@", texts["UNPROVEN"])
open(os.path.join(HERE, "cephalo0-cosim.md"), "w").write(doc + "\n" + t)
print("written", len(doc) + len(t), "chars")
