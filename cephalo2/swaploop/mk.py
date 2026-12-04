"""mk.py <name> <json-patch>: candidate = builds/current.json + patch (numbers ending in 'd' keys are added)."""
import json, sys
b = json.load(open("builds/current.json")); p = json.loads(sys.argv[2])
for k, v in p.items():
    if k.startswith("+"):
        k = k[1:]; b[k] = round(b.get(k, 0.0) + v, 5)
    elif k == "swaps": b.setdefault("swaps", []).extend(v)
    elif isinstance(v, dict) and isinstance(b.get(k), dict): b[k].update(v)
    else: b[k] = v
json.dump(b, open(f"builds/{sys.argv[1]}.json", "w"), indent=1); print(json.dumps(b))
