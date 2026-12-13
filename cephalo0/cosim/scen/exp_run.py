"""send hover experiments to the checkpoint server and print their results.  python3 scen/exp_run.py E1 '{"clean_acc": true}' [E2 '{...}' ...]  (at most two run at the same time: the caller waits)"""
import sys, os, json, subprocess, time
HERE = os.path.dirname(os.path.abspath(__file__)); TR = os.path.join(os.path.dirname(HERE), "traces")
args = sys.argv[1:]; jobs = [(args[i], json.loads(args[i + 1])) for i in range(0, len(args), 2)]
for nm, ex in jobs:
    ex = dict(ex); ex["name"] = nm; ex.setdefault("T", 12.0)
    path = os.path.join(HERE, "exp", nm + ".py")
    open(path, "w").write("EX = %r\nexec(open('/home/user/cephalo-1/cephalo0/cosim/scen/h_hold.py').read())\n" % ex)
    subprocess.run([sys.executable, os.path.join(HERE, "cp_run.py"), os.environ.get("EXP_STAGE", "hover"), path, os.path.join(TR, "h_%s.log" % nm)], check=True, capture_output=True)
for nm, ex in jobs:
    log = os.path.join(TR, "h_%s.log" % nm)
    for _ in range(600):
        time.sleep(2)
        if os.path.exists(log) and "CHILD DONE" in open(log).read(): break
    print([l for l in open(log).read().splitlines() if l.startswith("RESULT") or "Error" in l][-2:], flush=True)
