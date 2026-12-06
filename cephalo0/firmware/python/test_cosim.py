#!/usr/bin/env python3
"""Co-simulation checks (run: python3 python/test_cosim.py, about 2 minutes).  Each scenario starts from boot and flies the real firmware on the stub plant of cosim.py.
 1  determinism: two full runs give the same trace hash
 2  low battery in flight (BMS stack below 27.5 V): the state machine lands, it does not kill
 3  e-stop opened in flight: KILLED, FAULT_N low, both ESC bridges off within 5 ms
 4  radio loss in flight (a radio that was seen goes silent): lands
 5  ESC A telemetry lost in flight (CAN node A stops answering): KILLED (matrix row ESC_LINK / PROP_FLY)"""
import sys, os, hashlib, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cosim
from demo_hover import run

fails = 0
def check(c, msg):
    global fails
    print(("  ok   " if c else "  FAIL ") + msg)
    if not c: fails += 1

def to_flight(t_spool=1.5):
    sim = cosim.Sim(t_spool=t_spool)
    assert sim.run(1.0, until=lambda s: s.state() == 1); sim.run(0.5)
    sim.flight_event("CMD_ARM"); sim.run(0.2); sim.flight_event("CMD_PROP"); assert sim.run(25, until=lambda s: s.state() == 4); sim.run(0.3)
    sim.flight_event("CMD_TAKEOFF"); assert sim.run(5, until=lambda s: s.state() == 6)
    assert sim.run(40, until=lambda s: s.z > 0.4); return sim

def hsh(sim): return hashlib.sha256(json.dumps([[round(x, 6) if isinstance(x, float) else x for x in r] for r in sim.log]).encode()).hexdigest()

print("1 determinism")
a, _, _ = run(verbose=False, hover_s=1.0, t_spool=1.5); b, _, _ = run(verbose=False, hover_s=1.0, t_spool=1.5)
check(hsh(a) == hsh(b), "two runs, same trace hash %s" % hsh(a)[:16])

print("2 low battery in flight")
s = to_flight(); s.pack_v = 26.5; ok = s.run(3.0, until=lambda x: x.state() in (7, 8, 15))
check(ok and s.state() in (7, 8), "state after the pack falls to 26.5 V: %s" % cosim.STATES[s.state()])
ok = s.run(30, until=lambda x: x.state() == 8); check(ok, "touchdown reached after the battery fault, z = %.3f m" % s.z)

print("3a e-stop opened in flight (hardware loop: FAULT_N falls at once, firmware reads it back)")
s = to_flight(); t0 = s.t_us; s.estop_hw = 0; s.fl.gpio_in("FC_ESTOP_RD", 0)
for _ in range(400):
    s.tick()
    if not s.pa.en and not s.pb.en: break
dt_off = (s.t_us - t0) * 1e-3
tk = None
for _ in range(1000):
    s.tick()
    if s.state() == 15: tk = (s.t_us - t0) * 1e-3; break
check(not s.pa.en and not s.pb.en and dt_off < 0.5, "both bridges off %.2f ms after the e-stop opens (hardware path only, no firmware involved)" % dt_off)
check(tk is not None and tk <= 12.0, "FSM state KILLED after %s ms (fault task period 10 ms)" % ("%.2f" % tk if tk else "never"))
check(s.fl.gpio_out("FC_KILL_REQ") == 1, "KILL_REQ asserted by the firmware")

print("3b firmware-only kill: the readback says e-stop open but the loop is closed (a stuck readback)")
s = to_flight(); t0 = s.t_us; s.fl.gpio_in("FC_ESTOP_RD", 0)
for _ in range(1000):
    s.tick()
    if not s.pa.en and not s.pb.en: break
dt_fw = (s.t_us - t0) * 1e-3
check(s.state() == 15 and dt_fw <= 12.0, "bridges off after %.2f ms through KILL_REQ, state %s" % (dt_fw, cosim.STATES[s.state()]))

print("4 radio loss in flight")
s = to_flight(); ch = [992] * 16; ch[4] = 1800
for k in range(30): s.fl.uart_push(3, cosim.radio_frame(ch)); s.run(0.01)
check(s.state() == 6, "radio seen for 0.3 s, still PROP_FLY")
t0 = s.t_us; ok = s.run(1.5, until=lambda x: x.state() == 7)
check(ok, "radio silent: PROP_LAND after %.3f s (timeout 0.5 s plus the 10 ms fault task)" % ((s.t_us - t0) * 1e-6))
ok = s.run(30, until=lambda x: x.state() == 8); check(ok, "touchdown after the radio loss")

print("5 ESC A silent in flight")
s = to_flight(); s.fl.can_pop_cache = [[], []]; t0 = s.t_us
s.ea.can_pop = lambda: []                              # node A stops transmitting telemetry
ok = s.run(1.0, until=lambda x: x.state() == 15)
dt_ms = (s.t_us - t0) * 1e-3
check(ok and dt_ms <= 35.0, "state %s after %.1f ms of silence (matrix: ESC_LINK in PROP_FLY = KILL; timeout 20 ms [repo] plus the 10 ms task, bound 35 ms)" % (cosim.STATES[s.state()], dt_ms))
print("6 slow boot: ESC B answers only after 1.2 s")
s = cosim.Sim(t_spool=1.5); real_pop = s.eb.can_pop; s.eb.can_pop = lambda: []
s.run(1.2); check(s.state() == 0, "still BOOT at 1.2 s (self test retrying), state %s" % cosim.STATES[s.state()])
s.eb.can_pop = real_pop; ok = s.run(1.0, until=lambda x: x.state() == 1)
check(ok, "DISARMED %.2f s after boot, not KILLED" % (s.t_us * 1e-6))

print("RESULT", "FAIL" if fails else "PASS", "failed=%d" % fails)
sys.exit(1 if fails else 0)
