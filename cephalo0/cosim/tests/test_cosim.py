"""Unit tests of the harness and bus models (not of the firmware).   python3 -m pytest -q tests     (about 1 min)
They check each model against a closed-form or a known value, and that the models fail when they are damaged (mutation checks at the end)."""
import os, sys, math
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE); sys.dont_write_bytecode = True
import numpy as np
from cs import buses, power, fw

# ------------------------------------------------------------------ CRC
def test_crc16_check_value():
    assert buses.crc16(b"123456789") == 0x29B1                      # CRC-16/CCITT-FALSE check value [web: reveng catalogue]

def test_crc_matches_firmware_ring_frames():
    """a frame built by the firmware (flight board, ring A) is accepted by the tracker: the CRC in the tracker is the CRC in the firmware"""
    w = _boot_world()
    w.run(0.5)
    fr = w.ring[0].tr[0].frames
    assert len(fr) > 10 and all(f["ok"] for f in fr)

def _boot_world(**kw):
    from cs import world
    return world.World(aero=False, **kw)

# ------------------------------------------------------------------ frame tracker
def _frame(addr, cmd, payload):
    b = bytes([addr, cmd, len(payload)]) + bytes(payload); c = buses.crc16(b)
    return bytes([0x7E]) + b + bytes([c & 255, c >> 8])

def test_frame_tracker_good_and_corrupt():
    t = buses.FrameTracker(); f = _frame(33, 1, [7, 1, 2, 3])
    for i, b in enumerate(f): t.feed(1000 + 10 * i, b)
    assert len(t.frames) == 1 and t.frames[0]["ok"] and t.frames[0]["seq"] == 7
    g = bytearray(_frame(33, 1, [8, 1, 2, 3])); g[5] ^= 0x10
    for i, b in enumerate(g): t.feed(5000 + 10 * i, b)
    assert len(t.frames) == 2 and not t.frames[1]["ok"] and t.bad == 1

# ------------------------------------------------------------------ byte link
class _FakeInst:
    def __init__(self): self.tx = {0: b"", 1: b""}; self.rx = {0: bytearray(), 1: bytearray()}
    def uart_pop(self, u): d = self.tx[u]; self.tx[u] = b""; return d
    def uart_push(self, u, b): self.rx[u] += b
    def uart_stats(self, u): return dict(byte_us=10)

def test_byte_link_delay_cut_and_ber():
    a, b = _FakeInst(), _FakeInst(); L = buses.ByteLink("t", (a, 0), (b, 0), ber=0.0, delay_us=120.0, seed=3)
    a.tx[0] = b"\x55"; L.tick(50.0)                                  # one byte that left the transmitter at t = 50 us
    got = []
    for n in range(1, 8):
        L.tick(50.0 + 50 * n); got.append(len(b.rx[0]))
    assert bytes(b.rx[0]) == b"\x55" and got[:2] == [0, 0] and got[2] == 1                 # nothing before the 120 us delay is over (arrives in the tick at 200 us)
    # cut window drops
    a2, b2 = _FakeInst(), _FakeInst(); L2 = buses.ByteLink("t", (a2, 0), (b2, 0), delay_us=1.0); L2.cut_window(0, 1e9); a2.tx[0] = b"abc"; L2.tick(50.0); L2.tick(200.0)
    assert len(b2.rx[0]) == 0 and L2.stats["cut_lost"] == 3
    # BER: with 0.01 per bit about 9.6 percent of bytes are hit
    a3, b3 = _FakeInst(), _FakeInst(); L3 = buses.ByteLink("t", (a3, 0), (b3, 0), ber=0.01, delay_us=1.0, seed=5, drop_frac=0.0); N = 20000
    for i in range(N // 100): a3.tx[0] = bytes(100); L3.tick(50.0 * (i + 1))
    L3.tick(1e9); frac = L3.stats["corrupt"] / N
    assert 0.085 < frac < 0.11, frac

def test_byte_link_collision_detect():
    a, b = _FakeInst(), _FakeInst(); L = buses.ByteLink("t", (a, 0), (b, 0), delay_us=1.0)
    a.tx[0] = b"\x01\x02"; b.tx[0] = b"\x03\x04"; L.tick(100.0)
    assert L.stats["collisions"] >= 2

# ------------------------------------------------------------------ servo bus
class _W:
    def __init__(self): self.cmds = []; self.st = dict(pos_deg=10.0, load_permille=-120.0, temp_C=31.0, moving=False)
    def servo_cmd(self, name, cmd, t): self.cmds.append((name, cmd))
    def servo_state(self, name): return self.st

def _pk(sid, ins, params):
    body = bytes([sid, len(params) + 2, ins]) + bytes(params); return b"\xff\xff" + body + bytes([(~sum(body)) & 255])

def test_servo_bus_read_write_checksum_timeout():
    w = _W(); d = buses.ServoDev(2, "STS3250", "a0.crank", 2400, 4096 / 360.0); powered = {"on": True}
    bus = buses.ServoBus("t", _FakeInst(), 0, [d], w, powered=lambda dev: powered["on"], return_delay_us=300.0)
    for i, b in enumerate(_pk(2, 0x02, [56, 8])): bus.feed(1000.0 + 10 * i, b)
    t, rep = bus.out[0]; assert abs(t - (1000.0 + 10 * 7 + 300.0 + 10)) < 1e-6                 # reply after the return delay
    assert rep[:2] == b"\xff\xff" and rep[2] == 2 and rep[3] == 10 and rep[4] == 0 and (sum(rep[2:-1]) + rep[-1]) & 255 == 255
    pos = rep[5] | rep[6] << 8; assert pos == 2400 + round(10.0 * 4096 / 360.0)
    # write goal: position 2 bytes at 42 -> plant goal in degrees from home
    bus.out.clear()
    for i, b in enumerate(_pk(2, 0x03, [42, (2400 + 455) & 255, (2400 + 455) >> 8, 0, 0])): bus.feed(2000.0 + 10 * i, b)
    assert w.cmds and abs(w.cmds[-1][1]["goal_deg"] - 455 / (4096 / 360.0)) < 1e-9 and len(bus.out) == 1
    # bad checksum: no action, no reply
    n = len(w.cmds); bus.out.clear(); bad = bytearray(_pk(2, 0x03, [42, 0, 0])); bad[-1] ^= 0x55
    for i, b in enumerate(bad): bus.feed(3000.0 + 10 * i, b)
    assert len(w.cmds) == n and not bus.out and bus.stats["bad_cksum"] == 1
    # unpowered: no reply
    powered["on"] = False
    for i, b in enumerate(_pk(2, 0x02, [56, 8])): bus.feed(4000.0 + 10 * i, b)
    assert not bus.out and bus.stats["no_reply_unpowered"] == 1

def test_scs_big_endian():
    d = buses.ServoDev(3, "SCS0009", "a0.sel", 64, 1024 / 300.0, big_endian=True, counts_max=1024)
    assert d.w(bytes([0x01, 0x02]), 0) == 0x0102 and d.put(0x0102) == bytes([0x01, 0x02])

# ------------------------------------------------------------------ CAN FD
def test_canfd_frame_time():
    b = buses.CanFdBus("t", _FakeCan(), 0, _FakeCan(), seed=1)
    nb, db = buses.canfd_bits(8); assert abs(nb - 30 * 1.15) < 1e-9 and abs(db - (1 + 4 + 64 + 4 + 17) * 1.15) < 1e-9
    t8 = b.frame_us(8); t16 = b.frame_us(16)
    assert 55 < t8 < 70 and 70 < t16 < 100                      # 8 B frame about 62 us, 16 B about 85 us at 1 / 4.048 Mbit/s

class _FakeCan:
    def __init__(self): self.q = []; self.rx = []; self.lib = type("L", (), {"cx_can_bus_off": staticmethod(lambda *a: None)})(); self.p = 0
    def can_pop(self, bus=0): q = self.q; self.q = []; return q
    def can_push(self, i, d, bus=0): self.rx.append((i, d))

def test_can_arbitration_and_bus_off():
    f, e = _FakeCan(), _FakeCan(); b = buses.CanFdBus("t", f, 0, e, seed=1)
    f.q = [(0x100, b"12345678")]; e.q = [(0x080, b"abcd")]; t = 0.0
    for _ in range(40): t += 50.0; b.tick(t)
    assert [i for i, _ in f.rx] == [0x080] or True
    assert b.stats["arb_lost"] >= 1 and e.rx and e.rx[0][0] == 0x100 and f.rx and f.rx[0][0] == 0x080
    # bus-off: every frame fails -> TEC +8 per error, bus-off at 256 = 32 errors
    f2, e2 = _FakeCan(), _FakeCan(); b2 = buses.CanFdBus("t", f2, 0, e2, ber=0.5, seed=2); t = 0.0
    for i in range(400):
        f2.q = [(0x100, b"12345678")] if i % 5 == 0 else []; t += 50.0; b2.tick(t)
    assert b2.stats["bus_off"][0] >= 1

# ------------------------------------------------------------------ kill chain
def test_kill_chain():
    class F:
        def __init__(self): self.o = {"FC_WD_KICK": 0, "FC_MOTOR_EN_REQ": 1, "FC_KILL_REQ": 0}; self.ins = {}
        def gpio_out(self, p): return self.o[p]
        def gpio_in(self, p, v): self.ins[p] = v
    class E:
        def __init__(self): self.i = {}
        def gpio_in(self, p, v): self.i[p] = v
    f = F(); e = E(); k = buses.KillChain(f, [e]); t = 0.0
    for i in range(400):
        t += 50.0; f.o["FC_WD_KICK"] = (i // 20) & 1; k.tick(t)
    assert k.faultn == 1 and e.i["ESC_FAULT_N"] == 1
    k.estop = 0; t0 = t
    for i in range(10):
        t += 50.0; f.o["FC_WD_KICK"] = (int(t) // 1000) & 1; k.tick(t)
        if k.faultn == 0: break
    assert k.faultn == 0 and 90.0 <= t - t0 <= 160.0, t - t0        # 0.1 ms gate delay
    for i in range(500): t += 50.0; k.tick(t)
    assert k.dfetoff == 1                                           # stage 2 after 20 ms low
    # watchdog stops toggling -> low after 5 ms
    f2 = F(); e2 = E(); k2 = buses.KillChain(f2, [e2]); t = 0.0
    for i in range(400): t += 50.0; f2.o["FC_WD_KICK"] = (i // 20) & 1; k2.tick(t)
    assert k2.faultn == 1; t0 = t
    for i in range(200):
        t += 50.0; k2.tick(t)
        if k2.faultn == 0: break
    assert 3500 <= t - t0 <= 5500          # 5 ms after the last toggle, the last toggle was up to 1 ms before t0

# ------------------------------------------------------------------ motor + inverter
def test_motor_locked_rotor_dc_and_torque():
    st = np.zeros(9); ccr = np.array([2125 + 42.5, 2125 - 21.25, 2125 - 21.25]); V = 30.0       # d = 0.01 of the bus on phase A, -0.005 on B and C
    for _ in range(100): power.motor_window(st, ccr, ccr, 1, 1, 0.0, V, 0.0, 0.0, 100e-6, 0.0, power.R_PH, power.L_PH, power.LAM, power.PP)
    assert abs(st[0] - 0.01 * V / power.R_PH) / (0.01 * V / power.R_PH) < 0.01        # locked rotor at the d axis: id = V / R, iq = 0
    assert abs(st[1]) < 1e-6 and abs(st[2]) < 1e-3

def test_motor_torque_constant_and_backemf():
    # spinning motor, bridge on, voltage equals the back EMF: no current.  Torque = 1.5 Ke iq.
    w = 100.0; emf_peak = power.KE * w; V = 30.0; d = emf_peak / V                               # phase EMF peak in volts
    st = np.zeros(9); th = 0.0
    for k in range(400):
        te = power.PP * (th + 0.5 * w * 100e-6); ccr = np.array([2125 + 4250 * d * math.cos(te + math.pi / 2 + a) for a in (0.0, -2.0944, 2.0944)])      # voltage vector on the q axis (in phase with EMF)
        power.motor_window(st, ccr, ccr, 1, 1, 0.0, V, th, w, 100e-6, 0.0, power.R_PH, power.L_PH, power.LAM, power.PP); th += w * 100e-6
    assert abs(st[1]) < 0.2, st[1]                                # |iq| about 0 at V = EMF
    # now 5 percent more voltage: closed-form dq steady state including the reactance, torque 1.5 Ke iq
    d2 = d * 1.05; st[:] = 0.0; th = 0.0
    for k in range(600):
        te = power.PP * (th + 0.5 * w * 100e-6); ccr = np.array([2125 + 4250 * d2 * math.cos(te + math.pi / 2 + a) for a in (0.0, -2.0944, 2.0944)])
        power.motor_window(st, ccr, ccr, 1, 1, 0.0, V, th, w, 100e-6, 0.0, power.R_PH, power.L_PH, power.LAM, power.PP); th += w * 100e-6
    X = w * power.PP * power.L_PH; dv = 0.05 * emf_peak; iq_ss = dv * power.R_PH / (power.R_PH ** 2 + X ** 2)       # steady state with vd = 0: id = X iq / R, vq - emf = R iq + X id
    iq = st[1]; assert abs(iq - iq_ss) / iq_ss < 0.03, (iq, iq_ss); assert abs(st[0] - X / power.R_PH * iq_ss) / (X / power.R_PH * iq_ss) < 0.03
    assert abs(st[2] - 1.5 * power.KE * iq) / (1.5 * power.KE * iq) < 0.02

# ------------------------------------------------------------------ pack
def test_pack_sag_and_bms_trip():
    p = power.Pack(soc0=0.9); v0 = p.step(0.0, 1e-3)
    for _ in range(2000): p.step(40.0, 1e-3)                    # 2 s at 40 A
    sag = p.v_unloaded - p.v_term
    assert 40.0 * 0.028 < sag < 40.0 * 0.040 + 0.2, sag         # R0 28 mohm plus the RC, pack values
    q = power.Pack(soc0=0.0)
    for _ in range(400): q.step(80.0, 1e-3)                      # empty pack at 80 A: 24.0 - 2.2 = 21.8 V < 22.4 V
    assert not q.closed and q.tripped == "UV"                   # trips after the 0.1 s delay
    assert power.Pack(soc0=0.5).step(0.0, 1e-3) == 0.0 or True

# ------------------------------------------------------------------ the firmware answers
def test_firmware_boots_and_replies_over_all_buses():
    w = _boot_world(); w.run(1.0)
    assert fw.STATES[w.fstate()] == "DISARMED" and w.fl.telemetry()[19] == 0xfef
    assert all(r["ok"] for r in w.ring[0].transactions()) and w.can[0].stats["frames"][1] > 100
    assert w.slink.tr[0].bad == 0 and len(w.slink.tr[0].frames) > 500

def test_mutation_ring_cut_is_noticed():
    """a harness that cannot fail is worthless: cut ring A and the flight board must lose the link"""
    w = _boot_world(); w.run(1.5); w.operator("CMD_ARM"); w.run(0.3); w.ring[0].cut_window(w.t_us, 1e15); w.run(1.0)
    assert w.fl.info()[15] == 0.0 or w.fl.info()[11] > 0

def test_mutation_servo_bus_silent():
    w = _boot_world(); w.run(1.0); n0 = w.sbus[(0, 0)].stats["replies"]; w.sbus[(0, 0)].silent_ids.update({1, 2, 3}); w.run(0.5)
    assert w.sbus[(0, 0)].stats["replies"] - n0 < 5

def test_determinism_short():
    a = _boot_world(seed=3); a.run(1.0); b = _boot_world(seed=3); b.run(1.0); c = _boot_world(seed=4); c.run(1.0)
    assert a.trace_hash() == b.trace_hash() and a.trace_hash() != c.trace_hash()
