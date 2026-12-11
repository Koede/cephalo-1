import os, sys
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
stage, script = sys.argv[1], os.path.abspath(sys.argv[2]); log = sys.argv[3] if len(sys.argv) > 3 else os.path.join(HERE, "traces", os.path.splitext(os.path.basename(script))[0] + ".log")
tag = sys.argv[4] if len(sys.argv) > 4 else ""
with open(os.path.join(HERE, "traces", f"cp_{stage}{('_' + tag) if tag else ''}.fifo"), "w") as f: f.write(f"{script} {log}\n")
print("sent", script, "->", log)
