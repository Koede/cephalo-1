"""Co-simulation speed benchmark: simulated seconds per wall-clock second, 3-phase inverter + BLDC motor.

Cases (all through libngspice, Python advances the simulation window by window and writes the inputs like firmware would):
  switching_board_50us   the full 54-part rotor drive board (6 MOSFETs, 3 gate drivers, bootstrap, shunt, pack ...), 20 kHz PWM,
                         six-step drive, Python called every 50 us (one PWM period)
  switching_board_200us  same circuit, Python called every 200 us (4 PWM periods per call)
  switching_board_batch  same circuit, plain ngspice batch process (no Python in the loop) = pure solver cost
  averaged_100us         pack + averaged inverter (INV3_AVG) + BLDC (trapezoidal EMF, sinusoidal duty), Python called every 100 us
Run:  python3 cosim/bench.py            (about 3 minutes; writes examples/out/bench.json)
Machine: whatever runs it; the result is printed with the CPU model so the number is not mistaken for a general one."""
import json, math, os, platform, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "examples"))
from cosim.ngspice_bridge import NgSim
from cosim.firmware import commissioning_table, hall_bits
import rotor_drive_circuit as rdc
from lib.circuit import Circuit

P = int(rdc.MOTOR["P"])
OUT_DIR = os.path.join(ROOT, "examples", "out")


def cpu_model():
    try:
        for ln in open("/proc/cpuinfo"):
            if ln.startswith("model name"):
                return ln.split(":", 1)[1].strip()
    except OSError:
        pass
    return platform.processor() or "unknown"


def switching_netlist(jscale=0.02):
    c = rdc.build()
    m = dict(rdc.MOTOR); m["J"] *= jscale
    return c.spice_netlist(extra=rdc.testbench_lines(motor=m, fsw=20e3), extra_libs=rdc.TB_LIBS, title="bench switching board")


def bench_switching(window, n_windows, warm=4):
    table = commissioning_table()
    outs = ["v(vbus)", "v(w)", "v(th)", "i(vpa)"]
    s = NgSim(switching_netlist(), outs, {"vda": 0, "vdb": 0, "vdc": 0, "vea": 0, "veb": 0, "vec": 0, "ven": 3.3, "iload": 0}, tmax=2e-6, tstep=1e-7)
    try:
        last = {o: 0.0 for o in outs}
        w0 = None
        for k in range(warm + n_windows):
            if k == warm:
                w0, p0, t0 = time.time(), s.npoints, s.t
            hb = hall_bits(last["v(th)"], P)
            hi, lo = table[hb]
            inp = {"vda": 0, "vdb": 0, "vdc": 0, "vea": 0, "veb": 0, "vec": 0, "ven": 3.3, "iload": rdc.KQ * last["v(w)"] ** 2}
            inp[f"vd{'abc'[hi]}"] = 0.3
            inp[f"ve{'abc'[hi]}"] = 1.0
            inp[f"ve{'abc'[lo]}"] = 1.0
            o = s.advance(window, inp)
            last = {x: o[x] for x in outs}
        wall, sim, pts = time.time() - w0, s.t - t0, s.npoints - p0
        return dict(window_s=window, windows=n_windows, sim_s=sim, wall_s=wall, points=pts, points_per_window=pts / n_windows,
                    wall_ms_per_window=1e3 * wall / n_windows, sim_per_wall=sim / wall, w_end=last["v(w)"], i_a_end=last["i(vpa)"])
    finally:
        s.close()


def bench_batch(tstop=3e-3):
    """Plain ngspice batch, fixed-pattern six-step sector (phase A high, B low) with PWM from MCU_TIM3 via PWL duty."""
    net = switching_netlist().replace("Vda da 0 DC 0 external", "Vda da 0 DC 0.3").replace("Vea ea 0 DC 0 external", "Vea ea 0 DC 1")
    net = net.replace("Veb eb 0 DC 0 external", "Veb eb 0 DC 1").replace("Ven EN_PWR 0 DC 0 external", "Ven EN_PWR 0 DC 3.3")
    net = net.replace("Vdb db 0 DC 0 external", "Vdb db 0 DC 0").replace("Vdc dc 0 DC 0 external", "Vdc dc 0 DC 0").replace("Vec ec 0 DC 0 external", "Vec ec 0 DC 0")
    net = net.replace("Iload w 0 DC 0 external", "Iload w 0 DC 0")
    from lib.simrun import run_tran
    t0 = time.time()
    r = run_tran(net, tstop, 1e-7, ["v(w)", "v(vbus)"], tmax=2e-6, timeout=280, options=".options method=gear")
    wall = time.time() - t0
    return dict(tstop=tstop, wall_s=wall, sim_per_wall=tstop / wall, points=int(len(r["time"])), w_end=float(r["v(w)"][-1]))


def bench_averaged(window=100e-6, n_windows=300):
    net = ("* bench averaged\n" + open(os.path.join(ROOT, "lib", "models", "battery.lib")).read() + open(os.path.join(ROOT, "lib", "models", "motors.lib")).read()
           + "XPACK vbat 0 soc LIPACK NS=6 NP=1 CAPAH=3.0 SOC0=0.9 R0=0.012 R1=0.008 C1=1500 IMAXC=15\n"
           + "XI vbat 0 a b c da db dc INV3_AVG RON=5m\nVda da 0 DC 0 external\nVdb db 0 DC 0 external\nVdc dc 0 DC 0 external\n"
           + f"XM a b c w th BLDC R=0.03 L=60u KE=0.064 P={P} J=0.02 B=2e-3 TC=0.02 SHAPE=0\nIload w 0 DC 0 external\n")
    outs = ["v(w)", "v(th)", "v(vbat)"]
    s = NgSim(net, outs, {"vda": 0.5, "vdb": 0.5, "vdc": 0.5, "iload": 0}, tmax=20e-6, tstep=1e-6)
    s.stall_timeout = 120.0
    try:
        last = {o: 0.0 for o in outs}
        t_wall = time.time(); pts0 = s.npoints
        for k in range(n_windows):
            th = last["v(th)"]
            m = 0.15
            inp = {f"vd{x}": 0.5 + m * math.sin(P * th - j * 2.0943951 + 0.05) for j, x in enumerate("abc")}   # 0.5 + ...: the external sources are "DC 0 external" so Python supplies the whole value
            inp["iload"] = rdc.KQ * last["v(w)"] ** 2
            o = s.advance(window, inp)
            last = {x: o[x] for x in outs}
        wall = time.time() - t_wall
        return dict(window_s=window, windows=n_windows, sim_s=s.t, wall_s=wall, points=s.npoints - pts0, sim_per_wall=s.t / wall, w_end=last["v(w)"],
                    vbat_end=last["v(vbat)"])
    finally:
        s.close()


if __name__ == "__main__":
    os.makedirs(OUT_DIR, exist_ok=True)
    which = sys.argv[1:] or ["sw50", "sw200", "batch", "avg"]
    res = dict(cpu=cpu_model(), cores=os.cpu_count(), python=platform.python_version(), note="measured while another co-simulation may be running on the same box")
    if "sw50" in which:
        res["switching_board_50us"] = bench_switching(50e-6, 60)
    if "sw200" in which:
        res["switching_board_200us"] = bench_switching(200e-6, 15)
    if "batch" in which:
        res["switching_board_batch"] = bench_batch()
    if "avg" in which:
        res["averaged_100us"] = bench_averaged()
    print(json.dumps(res, indent=1))
    name = "bench.json" if len(which) == 4 else "bench_" + "_".join(which) + ".json"
    with open(os.path.join(OUT_DIR, name), "w") as f:
        json.dump(res, f, indent=1)
