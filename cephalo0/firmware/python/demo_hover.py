#!/usr/bin/env python3
"""Demo: boot, self test, arm, deploy the propeller arms, spool, lift, hover, land, spin down, park.  All five MCU instances run their real firmware at their real task rates.
Run:  python3 python/demo_hover.py [--fast]       (about 1 to 2 minutes of wall time for the full run)
The spool time of the controller is shortened from the real 7.0 s to 2.5 s so that the demo finishes quickly: this is stated in the output."""
import sys, os, hashlib, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cosim

def run(verbose=True, hover_s=6.0, t_spool=2.5):
    sim = cosim.Sim(t_spool=t_spool)
    names = cosim.STATES; seen = []
    def note(label):
        seen.append((sim.t_us * 1e-6, label))
        if verbose: print("  t=%7.3f s  %-14s state=%-12s z=%.3f m  wA=%.1f wB=%.1f" % (sim.t_us * 1e-6, label, names[sim.state()], sim.z, sim.pa.w, sim.pb.w))
    note("start")
    ok = sim.run(1.0, until=lambda s: s.state() == 1); note("self test passed" if ok else "SELF TEST FAILED")
    assert ok, "no DISARMED state"
    sim.run(0.5)                                          # ring status and ESC telemetry settle
    sim.flight_event("CMD_ARM"); sim.run(0.2); note("arm"); assert sim.state() == 2, "not in BALL"
    sim.flight_event("CMD_PROP"); note("deploy command")
    ok = sim.run(25.0, until=lambda s: s.state() == 4); note("arms deployed" if ok else "DEPLOY TIMEOUT"); assert ok
    sim.run(0.5)
    sim.flight_event("CMD_TAKEOFF"); note("takeoff command")
    ok = sim.run(4.0, until=lambda s: s.state() == 6); note("spool done, flying" if ok else "SPOOL TIMEOUT"); assert ok
    ok = sim.run(40.0, until=lambda s: s.z > 0.5); note("airborne z>0.5 m" if ok else "NO LIFT"); assert ok
    n0 = len(sim.log); sim.run(hover_s); note("hover")
    z_hover = sim.z
    zs = [r[2] for r in sim.log[n0 + int(0.5 * len(sim.log[n0:]) ):]]                       # second half of the hover window
    if verbose: print("  hover window %.1f s: z in the second half  min %.3f  max %.3f m" % (hover_s, min(zs), max(zs)))
    sim.flight_event("CMD_LAND"); note("land command")
    ok = sim.run(30.0, until=lambda s: s.state() == 8); note("touchdown, spindown" if ok else "LAND TIMEOUT"); assert ok
    ok = sim.run(20.0, until=lambda s: s.state() == 9); note("spun down, park" if ok else "SPINDOWN TIMEOUT"); assert ok
    ok = sim.run(20.0, until=lambda s: s.state() == 4); note("parked, ready" if ok else "PARK TIMEOUT"); assert ok
    return sim, seen, z_hover

if __name__ == "__main__":
    print("co-simulation demo (controller T_SPOOL shortened from 7.0 s to 2.5 s)")
    sim, seen, zh = run()
    h = hashlib.sha256(json.dumps([[round(x, 6) if isinstance(x, float) else x for x in row] for row in sim.log]).encode()).hexdigest()
    print("trace sha256 %s (%d samples at 100 Hz)" % (h[:16], len(sim.log)))
    os.makedirs(os.path.join(cosim.ROOT, "figures"), exist_ok=True)
    with open(os.path.join(cosim.ROOT, "figures", "cosim_trace.csv"), "w") as f:
        f.write("t_s,fsm_state,z_m,wA,wB,ctrl_mode,pack_v,vz,cmd_wA,cmd_wB\n")
        for r in sim.log: f.write(",".join("%.6g" % x for x in r) + "\n")
    print("peak z %.3f m, hover z %.3f m" % (max(r[2] for r in sim.log), zh))
