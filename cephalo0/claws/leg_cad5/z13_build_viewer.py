"""leg_cad5 z13: embed the baked model JSON (z12_export3d.py) into viewer/viewer_template.html -> a single-file three.js page.
Run:  python3 z13_build_viewer.py <model3d.json> <out.html>"""
import sys, json
src, out = sys.argv[1], sys.argv[2]
tpl = open(__file__.replace("z13_build_viewer.py", "viewer/viewer_template.html")).read()
data = open(src).read(); assert "</script" not in data.lower()
assert tpl.count("__DATA__") == 1
open(out, "w").write(tpl.replace("__DATA__", data))
print("wrote", out, round(len(tpl) / 1e3 + len(data) / 1e3), "KB")
