"""Worked co-simulation: firmware (Python state machine, cosim/firmware.py) drives the real board netlist through libngspice.

What is in the SPICE circuit: pack (6S Li-ion model with sag and soc), fuse, precharge resistor, P-MOSFET main switch with its gate network,
bulk capacitors, 3 half-bridge gate drivers with bootstrap, 6 MOSFETs with dead time, shunt + current-sense amplifier, bus divider,
12 V and 3.3 V rails, MCU timer (centre-aligned PWM generator), BLDC motor electrical model with rotor inertia J.
What is in Python: the firmware (Hall decode, six-step table, PI speed loop, ADC quantization, precharge/bootstrap/start sequence)
and the propeller load torque Q = KQ*w^2, fed back as a current source on the speed node.

Run:  python3 cosim/run_spinup.py [--tstop 0.065] [--jscale 0.02] [--fsw 20e3] [--out examples/out]
Wall time: about 4000 s per simulated second while the stage switches, so the default 65 ms run takes about 2.5 minutes.
J is scaled (--jscale) because a full-inertia spin-up (about 3 s) would need hours at this speed."""
import argparse, csv, json, math, os, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "examples"))

from cosim.ngspice_bridge import NgSim
from cosim.firmware import SixStepFirmware, FwConfig, adc_code, hall_bits
import rotor_drive_circuit as rdc

OUTS = ["v(vbus)", "v(vbat_in)", "v(isense)", "v(vsense)", "v(w)", "v(th)", "v(soc)", "i(vpa)", "i(vpb)", "i(vpc)", "v(ph_a)", "v(ph_b)", "v(ph_c)", "v(gh_a)", "v(gl_a)", "v(gh_b)", "v(gl_b)", "v(gh_c)", "v(gl_c)"]


def build_netlist(jscale=0.1, fsw=20e3, tdead_mcu=0.0):
    c = rdc.build()
    motor = dict(rdc.MOTOR)
    motor["J"] = rdc.MOTOR["J"] * jscale
    tb = rdc.testbench_lines(motor=motor, fsw=fsw, tdmcu=tdead_mcu)
    tb.append(".ic v(vbus)=0")          # bus capacitors start empty, so that the precharge through R1 is part of the run
    return c.spice_netlist(extra=tb, extra_libs=rdc.TB_LIBS, title="Cephalo-0 rotor drive co-simulation"), motor


def run(tstop=0.065, jscale=0.02, fsw=20e3, out_dir=None, quiet=False, hall_err_deg=0.0):
    net, motor = build_netlist(jscale, fsw)
    fw = SixStepFirmware(FwConfig(pole_pairs=int(motor["P"]), hall_align_err_deg=hall_err_deg, ramp_time=0.025))
    inputs = {"vda": 0, "vdb": 0, "vdc": 0, "vea": 0, "veb": 0, "vec": 0, "ven": 0, "iload": 0}
    sim = NgSim(net, OUTS, inputs, tmax=2e-6, tstep=1e-7, trace=True)
    rows = []
    tper = 1.0 / fsw
    t_wall0 = time.time()
    t = 0.0
    last = {o: 0.0 for o in OUTS}
    try:
        while t < tstop - 1e-12:
            # windows: 200 us while the stage is idle (precharge), one PWM period when it switches
            dt = 200e-6 if fw.state in (fw.PRE, fw.SW) else tper
            hall = hall_bits(last["v(th)"], int(motor["P"]), hall_err_deg)
            cmd = fw.step(dt, hall, adc_code(last["v(isense)"]), adc_code(last["v(vsense)"]))
            w = last["v(w)"]
            q_load = rdc.KQ * w * abs(w)                      # propeller torque law, N m
            o = sim.advance(dt, {"vda": cmd["duty"][0], "vdb": cmd["duty"][1], "vdc": cmd["duty"][2],
                                 "vea": cmd["en"][0] * 1.0, "veb": cmd["en"][1] * 1.0, "vec": cmd["en"][2] * 1.0,
                                 "ven": 3.3 * cmd["en_pwr"], "iload": q_load})
            t = sim.t
            last = {k: o[k] for k in OUTS}
            rows.append([t, fw.state, cmd["en_pwr"]] + [cmd["duty"][0], cmd["duty"][1], cmd["duty"][2]] + [last[k] for k in OUTS] +
                        [fw.w_est, fw.i_code, q_load])
            if fw.state == fw.FAULT:
                break
        stats = dict(sim_s=t, wall_s=time.time() - t_wall0, points=sim.npoints, state=fw.state, fault=fw.fault_reason,
                     w_final=last["v(w)"], vbus_final=last["v(vbus)"], soc=last["v(soc)"], jscale=jscale, fsw=fsw)
        stats["sim_per_wall"] = stats["sim_s"] / stats["wall_s"]
        hist = {k: list(v) for k, v in sim.history.items()}
    finally:
        sim.close()
    hdr = ["t", "fw_state", "en_pwr", "duty_a", "duty_b", "duty_c"] + OUTS + ["w_est", "isense_code", "q_load"]
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
        with open(os.path.join(out_dir, "cosim_spinup.csv"), "w", newline="") as f:
            wr = csv.writer(f)
            wr.writerow(hdr)
            wr.writerows(rows)
        # full-resolution waveforms of the last 120 us (gate, phase, current) for the switching zoom plot
        import numpy as np
        tt = np.array(hist["time"])
        sel = tt > tt[-1] - 120e-6
        # the active (PWM-switching) phase = the one whose phase node moves most among those carrying current
        cand = []
        for x in "abc":
            if np.abs(np.array(hist[f"i(vp{x})"])[sel]).mean() > 1.0:
                cand.append((np.std(np.array(hist[f"v(ph_{x})"])[sel]), x))
        ph = max(cand)[1] if cand else "a"
        keys = ["time", f"v(gh_{ph})", f"v(gl_{ph})", f"v(ph_{ph})", "v(vbus)", f"i(vp{ph})", "v(isense)"]
        with open(os.path.join(out_dir, "cosim_zoom.csv"), "w", newline="") as f:
            wr = csv.writer(f)
            wr.writerow(keys)
            wr.writerows(zip(*[np.array(hist[k])[sel] for k in keys]))
        with open(os.path.join(out_dir, "cosim_spinup_stats.json"), "w") as f:
            json.dump(stats, f, indent=1)
    if not quiet:
        print(json.dumps(stats, indent=1))
    return hdr, rows, stats


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--tstop", type=float, default=0.065)
    ap.add_argument("--jscale", type=float, default=0.02)
    ap.add_argument("--fsw", type=float, default=20e3)
    ap.add_argument("--out", default=os.path.join(ROOT, "examples", "out"))
    ap.add_argument("--hall-err", type=float, default=0.0)
    a = ap.parse_args()
    run(a.tstop, a.jscale, a.fsw, a.out, hall_err_deg=a.hall_err)
