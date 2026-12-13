"""Full-inertia spin-up of one rotor (J = 0.02 kg m^2, propeller torque KQ*w^2) with the AVERAGED inverter model.

Same pack, same BLDC model, same propeller law as cosim/run_spinup.py.  The inverter is INV3_AVG (no switching ripple, no dead time, no
six-step floating phase), so the drive is sinusoidal from the rotor angle: duty_k = 0.5 + m*sin(P*theta - k*120 deg + phase advance).
Python plays the speed loop (PI + feed-forward) and a software torque limit on the peak phase current.  Rotor angle is read directly
(an encoder; the Hall-based six-step firmware is exercised in run_spinup.py).

Run:  python3 cosim/run_spinup_avg.py [--tstop 5.0]     (about 1 minute for 5 s of simulated time)
"""
import argparse, csv, json, math, os, sys, time
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "examples"))
from cosim.ngspice_bridge import NgSim
from cosim.firmware import FwConfig, adc_code, code_to_volts
import rotor_drive_circuit as rdc

P = int(rdc.MOTOR["P"])


def run(tstop=5.0, window=200e-6, out_dir=None, i_limit=30.0, ramp=2.0):
    models = "".join(open(os.path.join(ROOT, "lib", "models", f)).read() for f in ("battery.lib", "motors.lib"))
    m = rdc.MOTOR
    net = ("* averaged spin-up, full inertia\n" + models
           + "XPACK vbat 0 soc LIPACK NS=6 NP=1 CAPAH=3.0 SOC0=0.9 R0=0.012 R1=0.008 C1=1500 IMAXC=15\n"
           + "XI vbat 0 a b c da db dc INV3_AVG RON=5m\nVda da 0 DC 0 external\nVdb db 0 DC 0 external\nVdc dc 0 DC 0 external\n"
           + f"XM a b c w th BLDC R={m['R']} L={m['L']} KE={m['KE']} P={P} J={m['J']} B={m['B']} TC={m['TC']} SHAPE=0\nIload w 0 DC 0 external\n")
    outs = ["v(w)", "v(th)", "v(vbat)", "v(soc)", "i(v.xm.vsa)", "i(v.xm.vsb)", "i(v.xm.vsc)"]
    s = NgSim(net, outs, {"vda": 0.5, "vdb": 0.5, "vdc": 0.5, "iload": 0}, tmax=50e-6, tstep=1e-6)
    s.stall_timeout = 120.0
    cfg = FwConfig()
    rows, integ, lim, t0w = [], 0.0, 1.0, time.time()
    ramp = ramp
    last = {o: 0.0 for o in outs}
    try:
        while s.t < tstop - 1e-12:
            w, th, vb = last["v(w)"], last["v(th)"], max(last["v(vbat)"], 8.0)
            ipk = max(abs(last["i(v.xm.vsa)"]), abs(last["i(v.xm.vsb)"]), abs(last["i(v.xm.vsc)"]))
            w_ref = cfg.w_ref_final * min(1.0, s.t / ramp)
            err = w_ref - w
            integ = max(-0.3, min(0.9, integ + 0.2 * err * window)) if lim >= 0.999 else integ     # anti-windup while limited
            m_cmd = max(0.0, min(0.95, 2.0 * cfg.ke_ff * w_ref / vb + 0.004 * err + integ + 0.05))
            lim = max(0.1, min(1.0, 1.0 - 2.0 * (ipk / i_limit - 1.0)))       # memoryless current limit: back off the voltage above i_limit
            mod = m_cmd * lim * 0.5
            inp = {f"vd{x}": 0.5 + mod * math.sin(P * th - j * 2.0943951 + 0.05) for j, x in enumerate("abc")}
            inp["iload"] = rdc.KQ * w * abs(w)
            o = s.advance(window, inp)
            last = {k: o[k] for k in outs}
            rows.append([s.t, w_ref, last["v(w)"], last["v(vbat)"], last["v(soc)"], ipk, m_cmd * lim, inp["iload"]])
        wall = time.time() - t0w
        stats = dict(sim_s=s.t, wall_s=wall, sim_per_wall=s.t / wall, w_final=last["v(w)"], w_hover=rdc.W_HOVER, vbat_final=last["v(vbat)"],
                     soc_final=last["v(soc)"], windows=len(rows), points=s.npoints)
    finally:
        s.close()
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
        with open(os.path.join(out_dir, "cosim_spinup_avg.csv"), "w", newline="") as f:
            wr = csv.writer(f); wr.writerow(["t", "w_ref", "w", "vbat", "soc", "ipk", "mod", "q_load"]); wr.writerows(rows)
        json.dump(stats, open(os.path.join(out_dir, "cosim_spinup_avg_stats.json"), "w"), indent=1)
    print(json.dumps(stats, indent=1))
    return rows, stats


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--tstop", type=float, default=5.0)
    ap.add_argument("--out", default=os.path.join(ROOT, "examples", "out")); a = ap.parse_args()
    run(a.tstop, out_dir=a.out)
