"""Bus and wire models between the firmware instances and the world.  All at byte or frame level, with the timing of the real link where the 50 us world tick allows.

  ByteLink   RS-485 ring (flight <-> rotor board through the slip rings) and the sensor board link: byte stream, 10 us per byte at 1 Mbit/s 8N1, propagation, bit error rate, cut windows,
             collision of two drivers, frame tracker (CRC-16/CCITT-FALSE, sequence numbers) that measures request-to-reply latency.  Time resolution: bytes carry the time at which the transmitter
             released them (reconstructed inside the 50 us tick, 10 us apart); delivery is rounded up to the next 50 us tick.
  ServoBus   Feetech STS / SCS half-duplex bus of one rotor board (or the steering bus): parses the firmware's real packets (PING, READ, WRITE, SYNC WRITE), checksum, status packets with the error
             byte, return delay, no reply when the servo is unpowered; the register file of each servo maps onto the plant servo goals (goal, speed, acceleration, torque limit, enable) and
             back (position, speed, load, voltage, temperature).
  CanFdBus   one CAN FD bus (flight <-> one ESC): frame time from the bit counts (1 Mbit/s nominal, 4 Mbit/s data), arbitration by identifier, bit error rate, error frame and retransmission,
             TEC and bus-off, bus load.
  KillChain  FAULT_N, ESTOP_OK, ARMSW_OK, watchdog and DFETOFF as electrical levels with delays.
"""
import math, heapq, hashlib
import numpy as np
from . import fw

def crc16(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8): crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc

# ------------------------------------------------------------------------------------------------ byte link
class FrameTracker:
    """follows one direction of a ring: frames 0x7E addr cmd len payload crc16"""
    def __init__(self): self.buf = []; self.t0 = 0; self.frames = []; self.last_t = 0; self.bad = 0
    def feed(self, t, b):
        if self.buf and t - self.last_t > 300: self.buf = []; self.bad += 1
        self.last_t = t
        if not self.buf:
            if b != 0x7E: return
            self.t0 = t
        self.buf.append(b)
        if len(self.buf) >= 4 and self.buf[3] > 64: self.buf = []; self.bad += 1; return
        if len(self.buf) >= 4 and len(self.buf) == self.buf[3] + 6:
            ok = crc16(self.buf[1:-2]) == (self.buf[-2] | self.buf[-1] << 8)
            self.frames.append(dict(t0=self.t0, t1=t, addr=self.buf[1], cmd=self.buf[2], len=self.buf[3], seq=self.buf[4] if self.buf[3] else -1, ok=ok, n=len(self.buf)))
            if not ok: self.bad += 1
            self.buf = []

class ByteLink:
    def __init__(self, name, a, b, ber=0.0, delay_us=1.0, seed=7, one_way=False, drop_frac=0.2):
        """a, b = (Inst, uart index).  one_way: only a -> b."""
        self.name = name; self.ends = [a, b]; self.ber = ber; self.delay = delay_us; self.rng = np.random.default_rng(seed); self.one_way = one_way; self.drop_frac = drop_frac
        self.q = []; self.cnt = 0; self.cut = []; self.noise = []
        self.tr = [FrameTracker(), FrameTracker()]
        self.stats = dict(bytes=[0, 0], corrupt=0, dropped=0, collisions=0, cut_lost=0)
        self.last_tx = [-1e9, -1e9]; self.busy_us = 0.0; self.byte_us = 10.0; self.t_start = None; self.hash = hashlib.blake2b(digest_size=8); self.recent = [[], []]
    def set_ber(self, ber): self.ber = ber
    def cut_window(self, t0, t1): self.cut.append((t0, t1))
    def tick(self, now):
        if self.t_start is None: self.t_start = now
        for s in (0, 1):
            if s == 1 and self.one_way: continue
            inst, u = self.ends[s]
            data = inst.uart_pop(u)
            if not data: continue
            n = len(data); bu = inst.uart_stats(u)["byte_us"] or 10
            self.byte_us = bu
            for j, byte in enumerate(data):
                t = now - (n - 1 - j) * bu
                self.stats["bytes"][s] += 1; self.busy_us += bu
                # collision: the other driver transmitted within one byte time
                self.recent[1 - s] = [x for x in self.recent[1 - s] if t - x < 200.0]
                if not self.one_way and any(abs(t - x) < bu for x in self.recent[1 - s]): self.stats["collisions"] += 1; byte ^= 0xFF
                self.recent[s].append(t); self.last_tx[s] = t
                if any(a <= t < b for a, b in self.cut): self.stats["cut_lost"] += 1; continue
                p_byte = 1.0 - (1.0 - self.ber) ** 10
                if p_byte > 0 and self.rng.random() < p_byte:
                    if self.rng.random() < self.drop_frac: self.stats["dropped"] += 1; continue
                    byte ^= 1 << int(self.rng.integers(0, 8)); self.stats["corrupt"] += 1
                self.tr[s].feed(t, byte)
                self.cnt += 1; heapq.heappush(self.q, (t + self.delay, self.cnt, 1 - s, byte))
        # deliver every byte whose time has come, grouped per destination
        out = {0: bytearray(), 1: bytearray()}
        while self.q and self.q[0][0] <= now:
            _, _, d, byte = heapq.heappop(self.q); out[d].append(byte)
        for d in (0, 1):
            if out[d]: inst, u = self.ends[d]; inst.uart_push(u, out[d]); self.hash.update(bytes([d]) + int(now).to_bytes(5, "little") + bytes(out[d]))
    def transactions(self):
        """request -> reply latency (end of request to first and last byte of the reply), and failures, for master-initiated frames"""
        req, rep = self.tr[0].frames, self.tr[1].frames
        out = []; j = 0
        for r in req:
            if r["cmd"] & 0x80: continue
            m = None
            for k in range(j, len(rep)):
                f = rep[k]
                if f["t0"] >= r["t1"] and f["cmd"] == (r["cmd"] | 0x80) and f["seq"] == r["seq"] and f["addr"] == r["addr"] and f["ok"]: m = f; j = k; break
                if f["t0"] > r["t1"] + 3000: break
            out.append(dict(t=r["t0"], cmd=r["cmd"], seq=r["seq"], ok=m is not None, lat_first=(m["t0"] - r["t1"]) if m else None, lat_last=(m["t1"] - r["t1"]) if m else None))
        return out
    def load(self, now):
        return self.busy_us / max(1.0, now - (self.t_start or 0))

# ------------------------------------------------------------------------------------------------ servo bus
def _cksum(b): return (~sum(b)) & 0xFF

class ServoDev:
    """one Feetech servo on a bus.  Registers as the firmware writes them [recall: STS map in cx_feetech.h].  `plant_name` = plant servo; `kind` = STS3215, STS3250, SCS0009."""
    def __init__(self, sid, kind, plant_name, home_cnt, cpd, big_endian=False, counts_max=4096):
        self.id = sid; self.kind = kind; self.name = plant_name; self.home = home_cnt; self.cpd = cpd; self.be = big_endian
        self.torque_en = True; self.acc = 0; self.goal = None; self.speed_reg = 0; self.tlim = 1000; self.n_writes = 0; self.n_reads = 0; self.err = 0; self.last_goal_t = None; self.counts_max = counts_max
        self.lock = 1
    def w(self, b, i): return (b[i] << 8 | b[i + 1]) if self.be else (b[i + 1] << 8 | b[i])
    def put(self, v): v &= 0xFFFF; return bytes([v >> 8, v & 255]) if self.be else bytes([v & 255, v >> 8])
    def deg_of(self, cnt): return (cnt - self.home) / self.cpd
    def cnt_of(self, deg): return int(round(self.home + deg * self.cpd))

class ServoBus:
    """connects the UART of one MCU (rotor board bus A or B, or the steering bus of the flight board) to its servos and to the plant commands.
    The servo bus is single wire: the HAL of the firmware echoes the master's own bytes (CX_UART_ECHO) so this model only adds the replies."""
    def __init__(self, name, inst, uart, devs, world, powered=None, return_delay_us=300.0, ber=0.0, seed=11):
        self.name = name; self.inst = inst; self.uart = uart; self.devs = {d.id: d for d in devs}; self.world = world; self.powered = powered or (lambda d: True)
        self.rd = return_delay_us; self.ber = ber; self.rng = np.random.default_rng(seed); self.buf = []; self.out = []; self.sent = []; self.stats = dict(pkts=0, bad_cksum=0, replies=0, no_reply_unpowered=0, writes=0, reads=0, sync=0, pings=0, other=0)
        self.silent_ids = set(); self.log = []; self.t_last_byte = 0; self.busy_us = 0.0; self.t_start = None; self.hash = hashlib.blake2b(digest_size=8)
    def load(self, now): return self.busy_us / max(1.0, now - (self.t_start or 0))
    def tick(self, now):
        if self.t_start is None: self.t_start = now
        data = self.inst.uart_pop(self.uart)
        if data:
            n = len(data); bu = self.inst.uart_stats(self.uart)["byte_us"] or 10; self.busy_us += n * bu
            for j, b in enumerate(data):
                t = now - (n - 1 - j) * bu
                if self.ber and self.rng.random() < 1.0 - (1.0 - self.ber) ** 10: b ^= 1 << int(self.rng.integers(0, 8))
                self.feed(t, b)
        # deliver replies that are due
        rep = bytearray()
        while self.out and self.out[0][0] <= now:
            rep += self.out.pop(0)[1]
        if rep: self.inst.uart_push(self.uart, rep); self.hash.update(int(now).to_bytes(5, 'little') + bytes(rep))
    def feed(self, t, b):
        if self.buf and t - self.t_last_byte > 2000: self.buf = []
        self.t_last_byte = t
        bf = self.buf
        if not bf and b != 0xFF: return
        bf.append(b)
        if len(bf) == 2 and b != 0xFF: bf.clear(); return
        if len(bf) >= 4:
            if bf[3] < 2 or bf[3] > 40: bf.clear(); return
            if len(bf) == 4 + bf[3]:
                pk = bytes(bf[2:]); bf.clear()
                if _cksum(pk[:-1]) != pk[-1]: self.stats["bad_cksum"] += 1; return
                self.stats["pkts"] += 1; self.handle(t, pk[0], pk[2], pk[3:-1])
    def reply(self, t, d, data, err=0):
        body = bytes([d.id, len(data) + 2, err]) + data
        pk = b"\xff\xff" + body + bytes([_cksum(body)])
        self.out.append((t + self.rd + 10, pk)); self.out.sort(key=lambda x: x[0]); self.stats["replies"] += 1; self.busy_us += 10.0 * len(pk)
    def handle(self, t, sid, ins, pr):
        w = self.world
        if ins == 0x83:                                    # sync write: addr, datalen, then (id, data) x n
            self.stats["sync"] += 1; addr, ln = pr[0], pr[1]; k = 2
            while k + 1 + ln <= len(pr):
                d = self.devs.get(pr[k])
                if d is not None and self.powered(d): self.write(t, d, addr, pr[k + 1:k + 1 + ln])
                k += 1 + ln
            return
        d = self.devs.get(sid)
        if d is None: self.stats["other"] += 1; return
        if not self.powered(d): self.stats["no_reply_unpowered"] += 1; return
        if sid in self.silent_ids: return
        if ins == 0x01: self.stats["pings"] += 1; self.reply(t, d, b"")
        elif ins == 0x02:
            self.stats["reads"] += 1; d.n_reads += 1; addr, n = pr[0], pr[1]; self.reply(t, d, self.read(d, addr, n))
        elif ins == 0x03:
            self.stats["writes"] += 1; self.write(t, d, pr[0], pr[1:]); self.reply(t, d, b"")
        else: self.stats["other"] += 1
    def write(self, t, d, addr, data):
        w = self.world; d.n_writes += 1; cmd = {}
        i = 0; a = addr
        regs = {}
        # registers touched by this write
        if a <= 40 < a + len(data): d.torque_en = data[40 - a] != 0; cmd["enable"] = d.torque_en
        if a <= 41 < a + len(data) and a + len(data) >= 48: d.acc = data[41 - a]; regs["acc"] = d.acc
        if a <= 42 < a + len(data) and 42 - a + 2 <= len(data): d.goal = d.w(data, 42 - a); regs["goal"] = d.goal
        if a <= 46 < a + len(data) and 46 - a + 2 <= len(data): d.speed_reg = d.w(data, 46 - a); regs["speed"] = d.speed_reg
        if a <= 48 < a + len(data) and 48 - a + 2 <= len(data): d.tlim = d.w(data, 48 - a); cmd["torque_frac"] = d.tlim / 1000.0
        if "goal" in regs:
            cmd["goal_deg"] = d.deg_of(d.goal); d.last_goal_t = t
            cmd["speed_dps"] = (d.speed_reg / d.cpd) if d.speed_reg else 1e6                          # speed 0 = maximum in the Feetech register map [recall]
            cmd["acc_dps2"] = (d.acc * 100.0 / d.cpd) if d.acc else 1e6                                # ACC unit 100 counts/s2 [recall]; 0 = no profile
            if "enable" not in cmd and d.torque_en: cmd["enable"] = True
        elif "speed" in regs: cmd["speed_dps"] = (d.speed_reg / d.cpd) if d.speed_reg else 1e6
        if cmd: w.servo_cmd(d.name, cmd, t)
        self.log.append((t, d.id, addr, bytes(data)))
    def read(self, d, addr, n):
        w = self.world; st = w.servo_state(d.name)
        pos = d.cnt_of(st["pos_deg"]) if st else d.home
        pos = max(0, min(d.counts_max - 1, pos))
        spd = 0
        if st and st.get("moving"): spd = int(min(3400, (d.speed_reg or 2000)))
        ld = int(max(-1000, min(1000, round(st.get("load_permille", 0.0)))) if st else 0)
        ldw = (abs(ld) & 0x3FF) | (0x400 if ld < 0 else 0)
        data = d.put(pos) + d.put(spd) + d.put(ldw) + bytes([120, int(min(255, st.get("temp_C", 30.0))) if st else 30])
        if addr == 56 and n <= 8: return data[:n]
        return bytes(n)

# ------------------------------------------------------------------------------------------------ CAN FD
def canfd_bits(dlc_bytes, stuff=1.15):
    """(nominal bits, data-phase bits) of a CAN FD frame with 11-bit id, BRS on.  Nominal: SOF, ID 11, RRS, IDE, FDF, res, BRS = 17 bits; after the data phase CRC delimiter, ACK 2, EOF 7, IFS 3 = 13 bits.
    Data phase: BRS-to-CRC delimiter: ESI, DLC 4, data, stuff count 4, CRC 17 (up to 16 bytes) or 21.  Stuffing +15 percent on the whole [assumed average, worst case is 20 percent]"""
    crc = 17 if dlc_bytes <= 16 else 21
    nom = 17 + 13; dat = 1 + 4 + 8 * dlc_bytes + 4 + crc
    return nom * stuff, dat * stuff

class CanFdBus:
    """nodes: 0 = flight (its CAN bus index `fbus`), 1 = ESC (bus 0 of the ESC instance)."""
    def __init__(self, name, flight, fbus, esc, nom_bps=1e6, data_bps=4.048e6, ber=0.0, seed=5, tx_fifo=3):
        self.name = name; self.nodes = [(flight, fbus), (esc, 0)]; self.nom = nom_bps; self.dat = data_bps; self.ber = ber; self.rng = np.random.default_rng(seed)
        self.pend = [[], []]; self.busy_until = 0.0; self.cur = None; self.tec = [0, 0]; self.bus_off_until = [0.0, 0.0]; self.cut = []
        self.stats = dict(frames=[0, 0], err_frames=0, bus_off=[0, 0], dropped_cut=0, overflow=[0, 0], busy_us=0.0, lat=[[], []], arb_lost=0, retrans=0)
        self.t_start = None; self.tx_fifo = tx_fifo; self.log = []; self.hash = hashlib.blake2b(digest_size=8)
    def frame_us(self, n): nb, db = canfd_bits(n); return nb / self.nom * 1e6 + db / self.dat * 1e6
    def cut_window(self, t0, t1): self.cut.append((t0, t1))
    def tick(self, now):
        if self.t_start is None: self.t_start = now
        for k, (inst, bus) in enumerate(self.nodes):
            for fid, data in inst.can_pop(bus):
                if now < self.bus_off_until[k]: continue
                if len(self.pend[k]) >= self.tx_fifo: self.stats["overflow"][k] += 1; self.pend[k].pop(0)       # the oldest queued frame is replaced: stale commands are worse than new ones [assumed FIFO of 3]
                self.pend[k].append([fid, bytes(data), now])
        for k in (0, 1):
            if self.bus_off_until[k] and now >= self.bus_off_until[k]:
                self.bus_off_until[k] = 0.0; self.tec[k] = 0; self.nodes[k][0].lib.cx_can_bus_off(self.nodes[k][0].p, self.nodes[k][1], 0)
        # complete the frame on the wire
        if self.cur is not None and now >= self.busy_until:
            k, fid, data, t_ready, err = self.cur; self.cur = None
            cut = any(a <= now < b for a, b in self.cut)
            if cut: self.stats["dropped_cut"] += 1
            elif err:
                self.tec[k] += 8; self.stats["err_frames"] += 1; self.stats["retrans"] += 1
                if self.tec[k] >= 256:
                    self.stats["bus_off"][k] += 1; self.bus_off_until[k] = now + 128 * 11 / self.nom * 1e6; self.pend[k].clear()
                    self.nodes[k][0].lib.cx_can_bus_off(self.nodes[k][0].p, self.nodes[k][1], 1)
                else: self.pend[k].insert(0, [fid, data, t_ready])
            else:
                self.tec[k] = max(0, self.tec[k] - 1); o = 1 - k; inst, bus = self.nodes[o]
                if now >= self.bus_off_until[o]: inst.can_push(fid, data, bus); self.hash.update(bytes([k]) + int(now).to_bytes(5, 'little') + fid.to_bytes(4, 'little') + bytes(data))
                self.stats["frames"][k] += 1; self.stats["lat"][k].append(now - t_ready)
        if self.cur is None:
            cands = [(self.pend[k][0][0], k) for k in (0, 1) if self.pend[k]]
            if cands:
                cands.sort(); fid, k = cands[0]
                if len(cands) > 1: self.stats["arb_lost"] += 1
                f = self.pend[k].pop(0); dur = self.frame_us(len(f[1]))
                nb, db = canfd_bits(len(f[1])); bits = nb + db
                err = self.ber > 0 and self.rng.random() < 1.0 - (1.0 - self.ber) ** bits
                if err: dur += 23 / self.nom * 1e6                                   # error flag + delimiter
                start = max(now, self.busy_until)
                self.cur = (k, f[0], f[1], f[2], err); self.busy_until = start + dur; self.stats["busy_us"] += dur
    def load(self, now): return self.stats["busy_us"] / max(1.0, now - (self.t_start or 0))

# ------------------------------------------------------------------------------------------------ kill chain
class KillChain:
    """FAULT_N net (push-pull from the flight board, 10 k pull-down on each ESC board), ESTOP_OK, ARMSW_OK, external watchdog, BMS DFETOFF stage 2.  [repo hw_interface.json kill_and_arm]
    Delays: gate logic 0.1 ms from a source to FAULT_N low [measured in the stage 3 avionics S-A4 sim: 0.10 ms], watchdog timeout 5 ms [assumed], stage 2 after 20 ms of FAULT_N low [assumed in the interface]."""
    def __init__(self, flight, escs, gate_delay_us=100.0, wd_timeout_us=5000.0, stage2_us=20000.0):
        self.fl = flight; self.escs = escs; self.gd = gate_delay_us; self.wdt = wd_timeout_us; self.s2 = stage2_us
        self.estop = 1; self.armsw = 1; self.wd_level = 0; self.last_wd = 0.0; self.faultn = 0; self.low_since = None; self.dfetoff = 0; self.want = 0; self.want_since = 0.0
        self.log = []; self.fc_dead = False; self.t_low_events = []
    def tick(self, now):
        fl = self.fl
        if not self.fc_dead:
            wd = fl.gpio_out("FC_WD_KICK")
            if wd != self.wd_level: self.wd_level = wd; self.last_wd = now
            healthy = (now - self.last_wd) < self.wdt and now > 1000
            en = fl.gpio_out("FC_MOTOR_EN_REQ") and not fl.gpio_out("FC_KILL_REQ") and healthy
        else:
            en = False                                         # dead or unpowered flight board: pull-down wins
        want = 1 if (en and self.estop and self.armsw) else 0
        if want != self.want: self.want = want; self.want_since = now
        new = self.want if (now - self.want_since) >= (self.gd if want == 0 else 0.0) else self.faultn
        if new != self.faultn:
            self.log.append((now, "FAULT_N", new)); self.faultn = new
            if new == 0: self.low_since = now; self.t_low_events.append(now)
            else: self.low_since = None
        if self.faultn == 0 and self.low_since is not None and now - self.low_since >= self.s2: self.dfetoff = 1
        for e in self.escs:
            e.gpio_in("ESC_FAULT_N", self.faultn); e.gpio_in("ESC_FAULT_BRK", self.faultn)
        if not self.fc_dead:
            fl.gpio_in("FC_ESCA_FLT_RD", self.faultn); fl.gpio_in("FC_ESCB_FLT_RD", self.faultn)
            fl.gpio_in("FC_ESTOP_RD", self.estop); fl.gpio_in("FC_ARMSW_RD", self.armsw)
