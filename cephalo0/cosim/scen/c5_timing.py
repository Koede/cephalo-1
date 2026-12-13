"""C5  timing: the real cost of the firmware as execution delay and jitter, and the latencies of the links.     python3 scen/c5_timing.py     (about 6 min wall, two jobs at a time)

COST NUMBERS.  Instruction counts of the compiled firmware measured on QEMU by the firmware author [repo firmware/cephalo0-firmware.md section 10.1, table ESC STM32G431]: esc_task_fast (FOC, run state) 487
instructions = 5.73 us at CPI 2.0 [assumed there] and 170 MHz [recall there], esc_task_comm 44 instructions = 0.52 us, esc_task_telem 268 instructions = 3.15 us.  Not in those numbers: register access, interrupt entry,
flash wait states.  The harness uses them as: the new duty is written (execution time of the FOC task) after the ADC sample, in addition to the 50 us of the timer update; jitter = the other tasks that can
run first: uniform 0 to (0.52 + 3.15) us at CPI 2, scaled with CPI.
PART A  ESC variants, each a full deploy spool 0 -> 200 rpm through the firmware (aero off, 5.26 kg, seed 1, window 10.0 to 13.0 s, rotor speed steady between 12.0 and 13.0 s):
  A0 baseline of every other scenario: encoder latency 10 us, apply 50 us, exec 0       A1 real cost CPI 2: exec 5.73 us + jitter 3.7 us
  A2 CPI 4: exec 11.5 us + jitter 7.3 us                        A3 encoder latency 50 us                A4 encoder latency 100 us (one whole loop period)
  A5 apply delay 100 us (the duty takes effect one loop later)   A6 worst: encoder 100, exec 11.5 + jitter 7.3, apply 100
PART B  ring latency: BALL then CMD_LEGS for 6 s (the ring carries servo moves and 50 Hz status), one-way propagation delay added on both rings: 1, 50, 100, 150, 200 us
CRITERIA (fixed before the run)
  C5-1  A1 (the real cost at CPI 2) leaves the current loop as before: iq rms ripple in steady state within 20 percent of A0, no ESC fault bit, speed within 8 rpm of 200 at the end
  C5-2  A2 (CPI 4) the same as C5-1
  C5-3  A3 and A4 (encoder latency up to a whole loop): no ESC fault, rotor reaches 200 +-8 rpm; report iq ripple (a 100 us latency at 200 rpm is 0.7 electrical degree: expected harmless; at 1700 rpm 6 degrees)
  C5-4  A6 (worst case) no ESC fault and rotor reaches 200 +-8 rpm
  C5-5  ring: with up to 100 us one-way delay (first reply byte at 110 + 2 x 100 = 310 us, inside the 400 us master timeout) no retry and no failed transaction
  C5-6  ring: report the one-way delay at which the first retry appears and at which the link goes down (RING_LINK) -- information
"""
import sys, os, json, subprocess, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
import numpy as np
CR = [("C5-1", "real cost CPI 2: loop unchanged", 0), ("C5-2", "CPI 4: loop unchanged", 0), ("C5-3", "encoder latency 50 / 100 us: no fault, reaches 200 rpm", 0), ("C5-4", "worst case: no fault, reaches 200 rpm", 0),
      ("C5-5", "ring up to 100 us one-way: no retry", 0), ("C5-6", "ring delay of first retry / link down (info)", 1)]
VARS = {"A0": {}, "A1": dict(esc_exec_us=5.73, esc_jitter_us=3.7), "A2": dict(esc_exec_us=11.5, esc_jitter_us=7.3), "A3": dict(enc_latency_us=50.0), "A4": dict(enc_latency_us=100.0),
        "A5": dict(apply_delay_us=100.0), "A6": dict(enc_latency_us=100.0, esc_exec_us=11.5, esc_jitter_us=7.3, apply_delay_us=100.0)}

def part_a(name):
    from cs import world, fw
    w = world.World(aero=False, extra_mass_kg=0.25, seed=1, record_every_us=1000, **VARS[name]); w.extra["iqA"] = lambda w: w.drive[0].st[1]; w.extra["idA"] = lambda w: w.drive[0].st[0]; w.extra["iqB"] = lambda w: w.drive[1].st[1]
    w.run(1.5); w.operator("CMD_ARM"); w.run(0.5); w.operator("CMD_PROP"); w.run(11.0)           # to 13.0 s
    A = w.array(); C = w.cols(); t = A[:, 0]; col = lambda n: A[:, C.index(n)]; m = (t >= 12.0) & (t <= 13.0)
    rpmA = np.abs(col("wA")) * 30 / np.pi; rpmB = np.abs(col("wB")) * 30 / np.pi
    es = [e.telemetry() for e in w.esc]
    reached = np.where((rpmA > 192) & (rpmB > 192))[0]
    return dict(name=name, state=fw.STATES[w.fstate()], rpmA=float(np.mean(rpmA[m])), rpmB=float(np.mean(rpmB[m])), rpm_ripple_A=float(np.std(rpmA[m])), iq_rms_ripple_A=float(np.std(col("iqA")[m])), iq_mean_A=float(np.mean(col("iqA")[m])),
                iq_rms_ripple_B=float(np.std(col("iqB")[m])), id_mean_A=float(np.mean(col("idA")[m])), id_std_A=float(np.std(col("idA")[m])), esc_fault_bits=[int(e[8]) for e in es], esc_state=[fw.ESC_STATES[int(e[0])] for e in es],
                t_reach_s=float(t[reached[0]]) if len(reached) else None, peak_iq=float(np.max(np.abs(col("iqA")))), trace_hash=w.trace_hash())

def part_b(delay):
    from cs import world, fw
    w = world.World(aero=False, extra_mass_kg=0.25, seed=1, ring_delay_us=float(delay)); w.run(1.5); w.operator("CMD_ARM"); w.run(0.5); w.operator("CMD_LEGS"); w.run(4.0)
    inf = w.fl.info(); tr = [l.transactions() for l in w.ring]
    return dict(delay=delay, state=fw.STATES[w.fstate()], n=[len(x) for x in tr], fail=[sum(1 for y in x if not y["ok"]) for x in tr], retry=[inf[10], inf[13]], nfail=[inf[11], inf[14]], link=[inf[15], inf[16]],
                lat_first=[max([y["lat_first"] for y in x if y["ok"]] or [0]) for x in tr], lat_last=[max([y["lat_last"] for y in x if y["ok"]] or [0]) for x in tr], faults=int(inf[0]))

def main():
    if len(sys.argv) > 2 and sys.argv[1] == "--a": print("RESULT", json.dumps(part_a(sys.argv[2]))); return
    if len(sys.argv) > 2 and sys.argv[1] == "--b": print("RESULT", json.dumps(part_b(sys.argv[2]))); return
    S = Scn("C5_timing", "execution delay, jitter and link latency", CR); me = os.path.abspath(__file__)
    jobs = [("--a", n) for n in VARS] + [("--b", d) for d in (1, 50, 100, 150, 200)]; res = {}; running = []
    def reap(block):
        while running and (block or len(running) >= 2):
            for p, key in list(running):
                if p.poll() is not None:
                    out = p.stdout.read(); line = [l for l in out.splitlines() if l.startswith("RESULT")]
                    res[key] = json.loads(line[0][7:]) if line else dict(error=out[-300:]); running.remove((p, key)); print("done", key, flush=True)
            time.sleep(1)
    for flag, arg in jobs:
        reap(False); running.append((subprocess.Popen([sys.executable, me, flag, str(arg)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True), (flag, str(arg))))
    reap(True)
    A = {k[1]: v for k, v in res.items() if k[0] == "--a"}; B = {k[1]: v for k, v in res.items() if k[0] == "--b"}; S.data = dict(A=A, B=B, cost_source="firmware/cephalo0-firmware.md 10.1: esc_task_fast 487 instr = 5.73 us at CPI 2.0 [assumed], 170 MHz [recall]")
    a0 = A["A0"]; ok_run = lambda r: all(b == 0 for b in r["esc_fault_bits"]) and abs(r["rpmA"] - 200) < 8 and abs(r["rpmB"] - 200) < 8
    for cid, nm in (("C5-1", "A1"), ("C5-2", "A2")):
        r = A[nm]; S.check(cid, r["iq_rms_ripple_A"], ok_run(r) and r["iq_rms_ripple_A"] <= 1.2 * a0["iq_rms_ripple_A"] + 1e-9, f"{nm}: iq ripple {r['iq_rms_ripple_A']:.3f} A (A0 {a0['iq_rms_ripple_A']:.3f}), rpm {r['rpmA']:.1f}/{r['rpmB']:.1f}, faults {r['esc_fault_bits']}, state {r['state']}")
    S.check("C5-3", A["A4"]["iq_rms_ripple_A"], ok_run(A["A3"]) and ok_run(A["A4"]), f"A3 ripple {A['A3']['iq_rms_ripple_A']:.3f} A, A4 {A['A4']['iq_rms_ripple_A']:.3f} A (A0 {a0['iq_rms_ripple_A']:.3f}); rpm A4 {A['A4']['rpmA']:.1f}; id std A0/A3/A4 {a0['id_std_A']:.2f}/{A['A3']['id_std_A']:.2f}/{A['A4']['id_std_A']:.2f}")
    S.check("C5-4", A["A6"]["iq_rms_ripple_A"], ok_run(A["A6"]), f"A6 ripple {A['A6']['iq_rms_ripple_A']:.3f} A, rpm {A['A6']['rpmA']:.1f}, faults {A['A6']['esc_fault_bits']}; A5 (apply 100 us): ripple {A['A5']['iq_rms_ripple_A']:.3f}")
    dl = sorted(B, key=float); r100 = [B[d] for d in dl if float(d) <= 100]
    S.check("C5-5", max(sum(r["retry"]) for r in r100), all(sum(r["retry"]) == 0 and sum(r["fail"]) == 0 for r in r100), str({d: (B[d]["retry"], B[d]["fail"], B[d]["lat_first"]) for d in dl}))
    first_retry = next((float(d) for d in dl if sum(B[d]["retry"]) > 0), None); down = next((float(d) for d in dl if min(B[d]["link"]) < 1 or B[d]["state"] == "HOLD_FAULT"), None)
    S.check("C5-6", first_retry, True, f"first retry at {first_retry} us one-way, link down / fault at {down} us; states {({d: B[d]['state'] for d in dl})}")
    S.write()
if __name__ == "__main__": main()
