#!/usr/bin/env python3
"""Co-simulation harness: loads the three firmware shared libraries (flight, ESC x2, rotor x2) through ctypes, connects them with the real wire protocols, and drives them with a stub plant.

Stub plant fidelity (what it is and is not):
  - ESC plant: permanent-magnet motor in the dq frame, one-tick voltage delay, averaged inverter, 2 sub-steps per 100 us tick, aero load kQ w^2.  No dead time, no ripple, no cogging.
  - Body: vertical motion only.  Thrust = kT (wA^2 + wB^2) with kT chosen so that hover speeds [repo body_spec] carry 5.26 kg [calc].  No attitude dynamics, no ground effect, no drag.
  - Servos: position slews at the commanded speed, Feetech packets answered after 150 us.  No load, no backlash.
  - Lock sensors: derived from servo positions against the firmware's own final waypoints (so they test sequencing and guards, not the tables).
  - Wires: ideal byte pipes (the HAL paces the bytes at the baud rate).
Deterministic: no random numbers, fixed step order, fixed time base of 50 us.
"""
import ctypes as C, math, os, re, sys, hashlib

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

def libdir():
    for d in (os.path.join(ROOT, "build", "host", "lib"), os.path.join(ROOT, "build", "lib")):
        if os.path.exists(os.path.join(d, "libcx_flight.so")):
            return d
    raise SystemExit("build the host libraries first: cd build/host && cmake ../.. && make")

def load(role):
    lib = C.CDLL(os.path.join(libdir(), "libcx_%s.so" % role))
    lib.cx_size.restype = C.c_size_t
    lib.cx_init.argtypes = [C.c_void_p, C.c_int]
    lib.cx_step.argtypes = [C.c_void_p, C.c_uint32]
    lib.cx_time_us.argtypes = [C.c_void_p]; lib.cx_time_us.restype = C.c_uint32
    lib.cx_gpio_in.argtypes = [C.c_void_p, C.c_int, C.c_int]
    lib.cx_gpio_out.argtypes = [C.c_void_p, C.c_int]; lib.cx_gpio_out.restype = C.c_int
    lib.cx_adc.argtypes = [C.c_void_p, C.c_int, C.c_int]
    lib.cx_uart_tx_pop.argtypes = [C.c_void_p, C.c_int, C.c_char_p, C.c_uint32]; lib.cx_uart_tx_pop.restype = C.c_uint32
    lib.cx_uart_rx_push.argtypes = [C.c_void_p, C.c_int, C.c_char_p, C.c_uint32]; lib.cx_uart_rx_push.restype = C.c_uint32
    lib.cx_can_tx_pop.argtypes = [C.c_void_p, C.c_int, C.POINTER(C.c_uint32), C.c_char_p, C.POINTER(C.c_uint8)]; lib.cx_can_tx_pop.restype = C.c_int
    lib.cx_can_rx_push.argtypes = [C.c_void_p, C.c_int, C.c_uint32, C.c_char_p, C.c_uint8]; lib.cx_can_rx_push.restype = C.c_int
    lib.cx_imu_set.argtypes = [C.c_void_p, C.POINTER(C.c_float), C.POINTER(C.c_float), C.c_float]
    lib.cx_bms_set.argtypes = [C.c_void_p, C.c_float, C.c_float]
    lib.cx_esc_set_raw.argtypes = [C.c_void_p] + [C.c_int] * 7
    lib.cx_pwm_get.argtypes = [C.c_void_p, C.POINTER(C.c_uint16)]; lib.cx_pwm_get.restype = C.c_int
    lib.cx_telemetry.argtypes = [C.c_void_p, C.POINTER(C.c_float), C.c_int]; lib.cx_telemetry.restype = C.c_int
    lib.cx_flight_event.argtypes = [C.c_void_p, C.c_int]
    lib.cx_aq_final.argtypes = [C.c_int] * 4; lib.cx_aq_final.restype = C.c_int
    lib.cx_log_read.argtypes = [C.c_void_p, C.c_int, C.POINTER(C.c_uint32), C.POINTER(C.c_uint16), C.POINTER(C.c_uint16)]; lib.cx_log_read.restype = C.c_int
    lib.cx_set_param.argtypes = [C.c_void_p, C.c_int, C.c_float]
    return lib

def parse_enum(header, prefix):
    txt = open(os.path.join(ROOT, "include", "cx", header)).read()
    return {m.group(1)[len(prefix):]: int(m.group(2)) for m in re.finditer(r"\b(%s\w*) = (\d+)" % prefix, txt)}

PIN = parse_enum("pins_gen.h", "CXP_")
STATES = ["BOOT", "DISARMED", "BALL", "DEPLOY_PROP", "PROP_READY", "PROP_SPOOL", "PROP_FLY", "PROP_LAND", "SPINDOWN", "PARK", "STOW_PROP", "DEPLOY_LEGS", "LEGS", "STOW_LEGS", "HOLD_FAULT", "KILLED"]
EVENTS = {n: i for i, n in enumerate(["CMD_ARM", "CMD_DISARM", "CMD_PROP", "CMD_TAKEOFF", "CMD_LAND", "CMD_STOW", "CMD_LEGS", "CMD_KILL", "SELFTEST_OK", "SELFTEST_FAIL", "STEP_DONE", "SPOOL_READY", "TOUCHDOWN", "SPUN_DOWN", "PARKED", "STOWED", "FAULT_LAND", "FAULT_HOLD", "FAULT_KILL", "ACK_FAULT"])}

class Inst:
    def __init__(self, lib, variant=0):
        self.lib = lib; self.mem = C.create_string_buffer(lib.cx_size() + 64); self.p = C.cast(self.mem, C.c_void_p)
        lib.cx_init(self.p, variant); self.buf = C.create_string_buffer(2048); self.tel = (C.c_float * 32)()
    def step(self, dt): self.lib.cx_step(self.p, dt)
    def gpio_in(self, pin, v): self.lib.cx_gpio_in(self.p, PIN[pin] if isinstance(pin, str) else pin, int(v))
    def gpio_out(self, pin): return self.lib.cx_gpio_out(self.p, PIN[pin] if isinstance(pin, str) else pin)
    def adc(self, ch, code): self.lib.cx_adc(self.p, PIN[ch] if isinstance(ch, str) else ch, int(code))
    def uart_pop(self, u):
        n = self.lib.cx_uart_tx_pop(self.p, u, self.buf, 2048); return self.buf.raw[:n] if n else b""
    def uart_push(self, u, b):
        if b: self.lib.cx_uart_rx_push(self.p, u, b, len(b))
    def can_pop(self, bus=0):
        i = C.c_uint32(); d = C.create_string_buffer(64); n = C.c_uint8(); out = []
        while self.lib.cx_can_tx_pop(self.p, bus, C.byref(i), d, C.byref(n)): out.append((i.value, d.raw[:n.value]))
        return out
    def can_push(self, id_, data, bus=0): return self.lib.cx_can_rx_push(self.p, bus, id_, data, len(data))
    def log(self):
        out = []; t = C.c_uint32(); c = C.c_uint16(); a = C.c_uint16(); i = 0
        while self.lib.cx_log_read(self.p, i, C.byref(t), C.byref(c), C.byref(a)): out.append((t.value, c.value, a.value)); i += 1
        return out
    def telemetry(self): n = self.lib.cx_telemetry(self.p, self.tel, 32); return list(self.tel[:n])
    def t_us(self): return self.lib.cx_time_us(self.p)

# ---------------------------------------------------------------- stub plants
class EscPlant:
    """PMSM dq plant, one tick of voltage delay, same constants as the firmware config [repo body_spec motor, assumed R and L]."""
    def __init__(self, esc, vbus, J):
        self.e = esc; self.vbus = vbus; self.R = 0.060; self.L = 51.5e-6; self.pp = 21.0; self.lam = 0.0525 / 21.0; self.J = J; self.kq = 9.22e-5
        self.id = self.iq = 0.0; self.th_acc = 0.0; self.w = 0.0; self.ccr = (0, 0, 0); self.en = False; self.idx_pending = False
        self.set_temps(35.0, 45.0)
        esc.adc("ESC_ADC_V12", 12.0 / 0.00322265625)
    def set_temps(self, t_fet, t_wind):
        code = lambda t: int(4096 * (10000 * math.exp(3380.0 * (1 / (t + 273.15) - 1 / 298.15))) / (10000 * math.exp(3380.0 * (1 / (t + 273.15) - 1 / 298.15)) + 10000) + 0.5)
        self.e.adc("ESC_ADC_NTC", code(t_fet)); self.e.adc(90, code(t_wind))        # 90 = CX_ADC_ESC_NTC_WINDING (virtual channel: no pin exists)
    def sample_and_step(self, dt=100e-6):
        th_e = math.fmod(self.th_acc * self.pp, 2 * math.pi); s, c = math.sin(th_e), math.cos(th_e)
        ia = self.id * c - self.iq * s; ib_ = self.id * s + self.iq * c; ib = (math.sqrt(3) * ib_ - ia) * 0.5; ic = -ia - ib
        q = lambda a: int(min(4095, max(0, a / 0.040283203125 + 2048.5)))
        ang = int((th_e % (2 * math.pi)) / (2 * math.pi) * 16384) & 0x3FFF
        self.e.lib.cx_esc_set_raw(self.e.p, q(ia), q(ib), q(ic), int(self.vbus / 0.0088623046875 + 0.5), ang, 1 if self.idx_pending else 0, 0); self.idx_pending = False
        self.e.step(100)
        # voltages decided one tick earlier act now
        vd = vq = 0.0
        if self.en:
            va, vb, vc = [(x / 4250.0 - 0.5) * self.vbus for x in self.ccr]
            al = (2.0 / 3.0) * (va - 0.5 * vb - 0.5 * vc); be = (vb - vc) / math.sqrt(3)
            vd = c * al + s * be; vq = -s * al + c * be
        h = dt / 2
        for _ in range(2):
            we = self.w * self.pp
            if self.en:
                self.id += (vd - self.R * self.id + we * self.L * self.iq) / self.L * h; self.iq += (vq - self.R * self.iq - we * self.L * self.id - we * self.lam) / self.L * h
            else:
                self.id = self.iq = 0.0
            te = 1.5 * self.pp * self.lam * self.iq; tl = self.kq * self.w * abs(self.w)
            self.w += (te - tl) / self.J * h
            prev = self.th_acc; self.th_acc += self.w * h
            if math.floor(prev / (2 * math.pi)) != math.floor(self.th_acc / (2 * math.pi)): self.idx_pending = True
        ccr = (C.c_uint16 * 3)(); self.en = bool(self.e.lib.cx_pwm_get(self.e.p, ccr)); self.ccr = tuple(ccr)

class PyServo:
    """Feetech servo stub on one bus: register writes of the firmware (goal block at 42 or the 7 byte block at ACC 41, torque limit 48, torque enable 40), the 8 byte state read, a position that moves at the
    commanded speed.  Firmware 0.2: the servos start at the homes of the sequence tables (crank, winch, selector) and report a load of 15 percent while moving, 1 percent at rest."""
    def __init__(self, sid, big_endian, home=2048):
        self.id = sid; self.be = big_endian; self.pos = float(home); self.goal = int(home); self.speed = 2000.0; self.st = 0; self.buf = []; self.reply = None; self.reply_at = 0; self.torque = True; self.moves = 0
        self.acc_reg = 0; self.tlim = 1000; self.writes = []
    def word(self, a, b): return (a << 8 | b) if self.be else (b << 8 | a)
    def put(self, v): return bytes([(v >> 8) & 255, v & 255]) if self.be else bytes([v & 255, (v >> 8) & 255])
    def feed(self, byte, now_us):
        b = self.buf
        if not b and byte != 0xFF: return
        b.append(byte)
        if len(b) == 2 and b[1] != 0xFF: b.clear(); return
        if len(b) >= 4:
            n = b[3]
            if len(b) == 4 + n:
                body = b[2:]; self.buf = []
                if (~sum(body[:-1]) & 255) != body[-1] or body[0] != self.id: return
                ins = body[2]; pr = body[3:-1]
                if ins == 2 and pr[0] == 56 and pr[1] == 8:
                    mv = int(self.pos) != self.goal
                    d = self.put(int(self.pos)) + self.put(0x0100 if mv else 0) + self.put(150 if mv else 10) + bytes([120, 35]); self.reply = self.pack(d); self.reply_at = now_us + 150
                elif ins == 3 and pr[0] == 42 and len(pr) >= 7:
                    self.goal = self.word(pr[1], pr[2]); sp = self.word(pr[5], pr[6]); self.speed = float(sp) if sp else self.speed; self.moves += 1
                elif ins == 3 and pr[0] == 41 and len(pr) >= 8:                                      # ACC, goal, time, speed in one write (STS series)
                    self.acc_reg = pr[1]; self.goal = self.word(pr[2], pr[3]); sp = self.word(pr[6], pr[7]); self.speed = float(sp) if sp else self.speed; self.moves += 1
                elif ins == 3 and pr[0] == 48 and len(pr) >= 3: self.tlim = self.word(pr[1], pr[2])
                elif ins == 3 and pr[0] == 40: self.torque = pr[1] != 0
    def pack(self, d):
        body = bytes([self.id, len(d) + 2, 0]) + d; return b"\xff\xff" + body + bytes([~sum(body) & 255])
    def tick(self, dt_us, powered):
        if powered and self.torque and int(self.pos) != self.goal:
            step = self.speed * dt_us * 1e-6; self.pos = min(self.pos + step, self.goal) if self.goal > self.pos else max(self.pos - step, self.goal)

class RotorBoard:
    def __init__(self, lib, flight_lib, variant, bits):
        self.inst = Inst(lib, variant); self.b = variant; self.flight_lib = flight_lib
        # homes: the final positions of the return sequence (stowed pose) and the defaults of the table [assumed homes, see seq_tables_gen.h]
        fin = lambda t, bus, sid: flight_lib.cx_aq_final(variant, t, bus, sid)
        self.home = {1: 300, 2: 2400, 3: fin(1, 0, 3)}
        self.servos = [[PyServo(1, False, self.home[1]), PyServo(2, False, self.home[2]), PyServo(3, True, self.home[3])] for _ in range(2)]
        self.inst.adc("RO_ADC_VIN", 25.0 / 0.008862)
        for n in ("RO_FLT_12A", "RO_FLT_12B", "RO_FLT_6A", "RO_FLT_6B"): self.inst.gpio_in(n, 1)
        self.fin = {(t, bus, sid): fin(t, bus, sid) for t in (1, 2, 3) for bus in (0, 1) for sid in (1, 2, 3)}
    def powered(self, bus, sid):
        return self.inst.gpio_out(("RO_EN_12A", "RO_EN_12B")[bus] if sid < 3 else ("RO_EN_6A", "RO_EN_6B")[bus])
    def pose_ok(self, bus, t):
        """The lock sense bit of an arm slot: set when the arm stands where the last move of sequence t leaves it.  The arm angle is the crank where the sequence moves it, else the winch payout;
        the selector must stand where the sequence leaves it.  (Same model as the stub plant of tests/test_seq.c.)"""
        wn, cr, sel = self.servos[bus]
        fs, fw, fsel = self.fin[(t, bus, 2)], self.fin[(t, bus, 1)], self.fin[(t, bus, 3)]
        if fsel < 0: fsel = self.home[3]
        if abs(sel.pos - fsel) > 4: return False
        if fs >= 0: return abs(cr.pos - fs) <= 25
        return abs(wn.pos - (fw if fw >= 0 else self.home[1])) <= 25
    def locks(self):
        m = 0
        for bus in (0, 1):
            for t in (1, 2, 3):
                if self.pose_ok(bus, t): m |= 1 << (3 * bus + t - 1)
        return m
    def step(self, dt, now):
        i = self.inst; i.step(dt)
        for bus in (0, 1):
            data = i.uart_pop(1 + bus)
            for byte in data:
                for s in self.servos[bus]:
                    if self.powered(bus, s.id): s.feed(byte, now)
            for s in self.servos[bus]:
                s.tick(dt, self.powered(bus, s.id))
                if s.reply is not None and now >= s.reply_at: i.uart_push(1 + bus, s.reply); s.reply = None
        lm = self.locks()
        for k in range(6): i.gpio_in("RO_LOCK%d" % (k + 1), (lm >> k) & 1)

class Sim:
    TICK = 50
    def __init__(self, t_spool=2.5, mass=5.26, log=None):
        self.fl = Inst(load("flight")); esc_lib = load("esc"); rot_lib = load("rotor")
        self.fl.lib.cx_set_param(self.fl.p, 0, t_spool)
        self.ea = Inst(esc_lib, 0); self.eb = Inst(esc_lib, 1)
        self.vbus = 33.0
        self.pa = EscPlant(self.ea, self.vbus, 0.02779); self.pb = EscPlant(self.eb, self.vbus, 0.02425)
        self.ra = RotorBoard(rot_lib, self.fl.lib, 0, None); self.rb = RotorBoard(rot_lib, self.fl.lib, 1, None)
        self.m = mass; self.z = 0.0; self.vz = 0.0
        self.kT = mass * 9.81 / (173.68 ** 2 + 198.97 ** 2)
        self.t_us = 0; self.k = 0; self.sf = 9.81; self.log = log if log is not None else []
        self.last_wd = 0; self.wd_level = 0; self.wd_ok_until = 10 ** 9
        for n in ("FC_ESTOP_RD", "FC_ARMSW_RD"): self.fl.gpio_in(n, 1)
        self.fl.gpio_in("FC_BMS_ALERT", 0)
        self.pack_v = 33.0
        self.faultn = 0; self.estop_hw = 1; self.armsw_hw = 1
        self.gyro_bias = (0.004, -0.003, 0.0)
        self.events = []; self.fl.can_pop_cache = [[], []]; self.lcg = 12345        # one list per CAN bus: bus 0 = ESC A, bus 1 = ESC B
    def noise(self, scale):
        self.lcg = (self.lcg * 1664525 + 1013904223) & 0xFFFFFFFF; return ((self.lcg >> 8) / 8388608.0 - 1.0) * scale      # deterministic dither: a real IMU never repeats a sample exactly
    def state(self): return int(self.fl.telemetry()[0])
    def flight_event(self, name): self.fl.lib.cx_flight_event(self.fl.p, EVENTS[name]); self.events.append((self.t_us, "CMD " + name))
    def tick(self):
        dt = self.TICK; now = self.t_us; k = self.k
        # flight MCU
        self.fl.step(dt)
        # hardware chain: FAULT_N high only if MOTOR_EN, no KILL, estop, armsw and the watchdog toggles
        wd = self.fl.gpio_out("FC_WD_KICK")
        if wd != self.wd_level: self.wd_level = wd; self.last_wd = now
        healthy = (now - self.last_wd) < 5000
        self.faultn = 1 if (self.fl.gpio_out("FC_MOTOR_EN_REQ") and not self.fl.gpio_out("FC_KILL_REQ") and healthy and now > 1000 and self.estop_hw and self.armsw_hw) else 0
        self.fl.gpio_in("FC_ESCA_FLT_RD", self.faultn); self.fl.gpio_in("FC_ESCB_FLT_RD", self.faultn)
        # rings: flight uart 0/1 <-> rotor uart 0
        for u, rb in ((0, self.ra), (1, self.rb)):
            d = self.fl.uart_pop(u)
            if d: rb.inst.uart_push(0, d)
            d = rb.inst.uart_pop(0)
            if d: self.fl.uart_push(u, d)
            rb.step(dt, now)
        # ESCs every second tick (100 us)
        if k % 2 == 0:
            for bus, (e, p) in enumerate(((self.ea, self.pa), (self.eb, self.pb))):
                e.gpio_in("ESC_FAULT_N", self.faultn); e.gpio_in("ESC_FAULT_BRK", self.faultn); p.vbus = self.vbus
                for fid, data in self.fl.can_pop_cache[bus]: e.can_push(fid, data)
                p.sample_and_step()
            self.fl.can_pop_cache = [[], []]
            for bus, e in enumerate((self.ea, self.eb)):
                for fid, data in e.can_pop(): self.fl.can_push(fid, data, bus)
        # body and sensors every 1 ms
        if k % 20 == 0:
            T = self.kT * (self.pa.w ** 2 + self.pb.w ** 2)
            acc = T / self.m - 9.81
            if self.z <= 0.0 and acc <= 0.0: self.z = 0.0; self.vz = 0.0; self.sf = 9.81
            else:
                self.vz += acc * 0.001; self.z = max(0.0, self.z + self.vz * 0.001); self.sf = T / self.m
                if self.z == 0.0 and self.vz < 0: self.vz = 0.0
            a = (C.c_float * 3)(self.noise(0.02), self.noise(0.02), self.sf + self.noise(0.02)); g = (C.c_float * 3)(*[b + self.noise(0.002) for b in self.gyro_bias])
            self.fl.lib.cx_imu_set(self.fl.p, a, g, 30.0)
            self.fl.lib.cx_bms_set(self.fl.p, self.pack_v, 5.0)
            self.fl.adc("FC_ADC_VBUS", self.pack_v / 0.0088623046875)
            from struct import pack
            body = pack("<3f3f2fBfBI", *self.gyro_bias, 0.0, 0.0, self.sf, 0.0, 0.0, 255, self.z, 0x0F, now & 0xFFFFFFFF)
            frame = ring_encode(0x31, 0x10, b"\x00" + body); self.fl.uart_push(2, frame)
        # telemetry log at 100 Hz
        if k % 200 == 0:
            tl = self.fl.telemetry(); self.log.append((now * 1e-6, int(tl[0]), self.z, self.pa.w, self.pb.w, int(tl[2]), tl[8], self.vz, tl[3], tl[4]))
        # CAN frames from the flight go to both ESCs; collect them here
        for bus in (0, 1): self.fl.can_pop_cache[bus] += self.fl.can_pop(bus)
        self.t_us += dt; self.k += 1
    def run(self, seconds, until=None):
        n = int(seconds * 1e6 / self.TICK)
        for _ in range(n):
            self.tick()
            if until and until(self): return True
        return False

def crc8_d5(data):
    c = 0
    for b in data:
        c ^= b
        for _ in range(8): c = ((c << 1) ^ 0xD5) & 255 if c & 0x80 else (c << 1) & 255
    return c
def radio_frame(ch):
    acc = 0; bits = 0; out = bytearray()
    for v in ch:
        acc |= (v & 0x7FF) << bits; bits += 11
        while bits >= 8: out.append(acc & 255); acc >>= 8; bits -= 8
    if bits: out.append(acc & 255)
    body = bytes([0x16]) + bytes(out)
    return bytes([0xC8, 24]) + body + bytes([crc8_d5(body)])
def crc16(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8): crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc
def ring_encode(addr, cmd, payload):
    body = bytes([addr, cmd, len(payload)]) + payload; c = crc16(body); return b"\x7e" + body + bytes([c & 255, c >> 8])

if __name__ == "__main__":
    print("use demo_hover.py")
