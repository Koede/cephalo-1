"""send every in-flight fault case to the checkpoint server, one after the other (the server forks a child per case).   python3 scen/c4_run.py [case ...]"""
import os, sys, time, subprocess
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEPLOY = ["winch_dead", "crank_dead", "sel_dead", "no_latch", "servo_silent", "ring_cut_deploy", "ring_ber1e-3_deploy"]
CASES = ["none", "ring_ber1e-4", "ring_ber1e-3", "ring_A_cut", "ring_cut_100ms", "can_A_drop", "faultn_estop", "batt_27V", "bms_uv_trip", "ntc_fet_125", "ntc_fet_135", "imu_fail", "range_dead", "watchdog"]
tag = os.environ.get("FWTAG", "p2"); sel = sys.argv[1:] or CASES; npar = int(os.environ.get("NPAR", "1"))
os.makedirs(os.path.join(HERE, "scratch", "c4"), exist_ok=True)
pend = []
for c in sel:
    f = os.path.join(HERE, "scratch", "c4", f"{c}.py"); dep = c in DEPLOY; src = "c4_deploy_fault.py" if dep else "c4_hover_fault.py"
    open(f, "w").write(f'CASE = "{c}"\nexec(compile(open(r"{os.path.join(HERE, "scen", src)}").read(), "{src}", "exec"))\n')
    log = os.path.join(HERE, "traces", f"C4_{c}.log")
    if os.path.exists(os.path.join(HERE, "traces", f"C4_{c}.json")): os.remove(os.path.join(HERE, "traces", f"C4_{c}.json"))
    subprocess.run([sys.executable, os.path.join(HERE, "scen", "cp_run.py"), "armed" if dep else "hover", f, log, tag]); pend.append(c)
    t0 = time.time()
    def running(x):
        lg = os.path.join(HERE, "traces", f"C4_{x}.log")
        return not os.path.exists(os.path.join(HERE, "traces", f"C4_{x}.json")) and (not os.path.exists(lg) or "CHILD DONE" not in open(lg).read())
    while len([x for x in pend if running(x)]) >= npar and time.time() - t0 < 900: time.sleep(3)
print("sent", sel)
