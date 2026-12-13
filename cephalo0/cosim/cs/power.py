"""Electrical side: PM motor + averaged inverter (dq, numba), ADC and encoder, pack + BMS + bus (reduced Python model), optional circuit-level ngspice back end.

Fidelity (stated in cephalo0-cosim.md section 3):
  Motor:    star PM machine in the dq frame, sine EMF, R 0.0425 ohm, L 60 uH, Ke 0.0525 V s/rad (peak phase), 14 pole pairs [repo body_spec.json, R and L assumed there].
            No cogging, saturation, iron loss, temperature.  Integrated with 12.5 us sub-steps.
  Inverter: averaged (duty x bus voltage per phase), 50 us half-period timing of the duty update, dead-time voltage error sign(i) x Vbus x t_dead x f_pwm (0.5 us, 20 kHz [assumed in the firmware]).
            No switching ripple.  The switching-level board is in electronics/design/sims/switching.py.
  ADC:      12 bit, 0.0403 A per code, zero at 2048, per-channel offset and noise [assumed], taken at the START of the 100 us loop window (the injected trigger is at the PWM centre).
  Encoder:  14 bit per electrical turn, read `enc_latency_us` before the ADC sample (default 10 us [assumed]; the HAL header says "read by DMA in the previous cycle" = 100 us: sweep in C5).
  Pack:     8S, OCV table, R0 + one RC pair per cell (3.5 + 1.5 mohm, C1 1500 F, 2.7 Ah) [assumed, electronics/design/common.py PACK_CELL], quasi-static bus (the harness L and the bus
            capacitors form a 14 kHz LC that this model does not have; the ngspice back end does).
"""
import math
import numpy as np
from numba import njit

# ---------------------------------------------------------------------------------------------- motor
KE, PP, R_PH, L_PH = 0.05250751384969449, 21.0, 0.060, 51.5e-6
LAM = KE / PP
A_PER_LSB = 0.040283203125
V_PER_LSB = 0.0088623046875
TWO_PI = 2.0 * math.pi
PER = 4250.0

@njit(cache=True)
def motor_window(st, ccr_old, ccr_new, en_old, en_new, t_apply, vbus, th0, w, dt, t_dead_fpwm, R, L, lam, pp):
    """advance the dq currents over dt.  Duty `ccr_old` acts until t_apply, `ccr_new` after (averaged inverter).  th0 = motor-frame mechanical angle at the start, w = its speed (const over dt).
    st = [id, iq, tq_acc, ibus_acc, vd_acc, vq_acc, ia, ib, ic]  returns the window-mean torque and bus current in st[2], st[3] (already divided by dt)."""
    n = 8
    h = dt / n
    id_ = st[0]; iq = st[1]; tq = 0.0; ib_acc = 0.0
    for k in range(n):
        tm = (k + 0.5) * h
        th = th0 + w * tm
        te = pp * th
        s = math.sin(te); c = math.cos(te)
        if tm < t_apply: cc = ccr_old; en = en_old
        else: cc = ccr_new; en = en_new
        # phase currents from the dq state (for the dead-time sign and the bus current)
        ial = c * id_ - s * iq; ibe = s * id_ + c * iq
        ia = ial; ib = -0.5 * ial + 0.8660254037844386 * ibe; ic = -ia - ib
        if en > 0:
            da = cc[0] / PER; db = cc[1] / PER; dc = cc[2] / PER
            va = (da - 0.5) * vbus; vb = (db - 0.5) * vbus; vc = (dc - 0.5) * vbus
            ve = vbus * t_dead_fpwm
            va -= ve * (1.0 if ia > 0.0 else -1.0 if ia < 0.0 else 0.0); vb -= ve * (1.0 if ib > 0.0 else -1.0 if ib < 0.0 else 0.0); vc -= ve * (1.0 if ic > 0.0 else -1.0 if ic < 0.0 else 0.0)
            al = (2.0 / 3.0) * (va - 0.5 * vb - 0.5 * vc); be = (vb - vc) / 1.7320508075688772
            vd = c * al + s * be; vq = -s * al + c * be
            ibus = da * ia + db * ib + dc * ic
        else:
            vd = 0.0; vq = 0.0; ibus = 0.0
        we = w * pp
        if en > 0:
            did = (vd - R * id_ + we * L * iq) / L
            diq = (vq - R * iq - we * L * id_ - we * lam) / L
            id_ += did * h; iq += diq * h
        else:
            # bridge off.  The body diodes conduct only if the line-line EMF peak exceeds the bus voltage plus two diode drops (a rough rectifier model: the q current relaxes in 20 us to the
            # value (EMF_ll - Vbus - 1.4) / (2 sqrt(3) R), against the rotation; regeneration current goes to the bus).  Otherwise the winding current is zero.
            emf_ll = 1.7320508075688772 * KE * abs(w)
            if emf_ll > vbus + 1.4:
                iq_t = (emf_ll - vbus - 1.4) / (1.7320508075688772 * 2.0 * R) * (-1.0 if w > 0 else 1.0)
                iq += (iq_t - iq) * min(1.0, h / 20e-6); id_ += (0.0 - id_) * min(1.0, h / 20e-6)
                ibus = -abs(1.5 * iq * KE * abs(w)) / max(vbus, 1.0)
            else:
                id_ = 0.0; iq = 0.0
        tq += 1.5 * pp * lam * iq
        ib_acc += ibus
    st[0] = id_; st[1] = iq; st[2] = tq / n; st[3] = ib_acc / n
    te = pp * (th0 + w * dt)
    s = math.sin(te); c = math.cos(te)
    ial = c * id_ - s * iq; ibe = s * id_ + c * iq
    st[6] = ial; st[7] = -0.5 * ial + 0.8660254037844386 * ibe; st[8] = -st[6] - st[7]


class Drive:
    """One ESC power stage and motor.  Python side: ADC codes, encoder word, index, timing of the duty update."""
    def __init__(self, esc, sign, seed=1, apply_delay_us=50.0, enc_latency_us=10.0, t_dead_us=0.5, f_pwm=20000.0, adc_offset_a=(0.0, 0.0, 0.0), adc_noise_lsb=0.7, enc_noise_codes=0.0):
        self.esc = esc; self.sign = sign; self.rng = np.random.default_rng(seed)
        self.st = np.zeros(9); self.ccr = np.zeros(3); self.en = 0
        self.apply_us = apply_delay_us; self.enc_lat = enc_latency_us; self.tdf = t_dead_us * 1e-6 * f_pwm
        self.off = adc_offset_a; self.nlsb = adc_noise_lsb; self.enc_noise = enc_noise_codes
        self.torque = 0.0; self.ibus = 0.0; self.idx_prev = None; self.vd_i = 0.0
        self.th_m = 0.0; self.w_m = 0.0
        self.exec_delay_us = 0.0; self.exec_jitter_us = 0.0           # extra delay between the sample and the new duty (C5): fixed part and uniform jitter 0..jitter
        self.torque_acc = 0.0; self.ibus_acc = 0.0; self.acc_n = 0
    def sample(self, vbus, th_m, w_m, enc_error=0, fault_n=1):
        """ADC and encoder as the firmware sees them at the start of the window.  th_m, w_m: motor-frame mechanical angle and speed."""
        st = self.st; r = self.rng
        q = lambda a, o: int(min(4095, max(0, round(a / A_PER_LSB + 2048.0 + o / A_PER_LSB + (r.normal(0, self.nlsb) if self.nlsb else 0.0)))))
        ia, ib, ic = st[6], st[7], st[8]
        thl = th_m - w_m * self.enc_lat * 1e-6
        ang = int(((thl * PP) % TWO_PI) / TWO_PI * 16384.0 + (r.normal(0, self.enc_noise) if self.enc_noise else 0.0)) & 0x3FFF
        # index pellet: once per mechanical turn at hinge angle 0 (park notch).  The plant puts it at hinge angle 0; motor-frame angle = sign x hinge angle, so the crossing is the same event.
        turn = math.floor(th_m / TWO_PI)
        idx = 1 if (self.idx_prev is not None and turn != self.idx_prev) else 0
        self.idx_prev = turn
        self.esc.set_raw(q(ia, self.off[0]), q(ib, self.off[1]), q(ic, self.off[2]), int(min(4095, max(0, vbus / V_PER_LSB + 0.5))), ang, idx, enc_error)
    def advance(self, dt_us, vbus, th_m0, w_m, new_en, new_ccr):
        """run the 100 us window.  The firmware has just computed new_ccr from the samples at the window start; it takes effect after apply_delay + exec_delay."""
        t_apply = (self.apply_us + self.exec_delay_us + (self.rng.uniform(0.0, self.exec_jitter_us) if self.exec_jitter_us else 0.0)) * 1e-6
        motor_window(self.st, self.ccr, np.asarray(new_ccr, dtype=np.float64), self.en, 1 if new_en else 0, t_apply, vbus, th_m0, w_m, dt_us * 1e-6, self.tdf, R_PH, L_PH, LAM, PP)
        self.ccr = np.asarray(new_ccr, dtype=np.float64); self.en = 1 if new_en else 0
        self.torque = self.st[2]; self.ibus = self.st[3]
        return self.torque, self.ibus

# ---------------------------------------------------------------------------------------------- pack, BMS, bus
OCV = [(0.0, 3.00), (0.02, 3.30), (0.10, 3.52), (0.25, 3.65), (0.50, 3.80), (0.75, 3.98), (0.90, 4.10), (1.0, 4.20)]
def ocv_cell(s):
    s = max(0.0, min(1.0, s))
    for (a, va), (b, vb) in zip(OCV[:-1], OCV[1:]):
        if s <= b: return va + (vb - va) * (s - a) / (b - a)
    return OCV[-1][1]

class Pack:
    """8S pack with R0 + RC pair, the BMS (undervoltage / overcurrent trip, DFETOFF) and the ESC bus.  Quasi-static terminal voltage.
    BMS UV trip: loaded pack voltage below uv_trip_v (2.8 V per cell loaded = 22.4 V [assumed, design2 power2 note]) for uv_delay_s (0.1 s [assumed]) -> open (pack disconnect)."""
    def __init__(self, soc0=0.9, r0=0.028, r1=0.012, c1=12000.0 / 8, cap_ah=2.7, ns=8, uv_trip_v=22.4, uv_delay_s=0.1, r_harness=0.002, i_trip_a=90.0, i_trip_s=0.05):
        self.ns = ns; self.soc = soc0; self.r0 = r0; self.r1 = r1; self.c1 = c1; self.cap = cap_ah * 3600.0; self.vrc = 0.0
        self.uv = uv_trip_v; self.uv_delay = uv_delay_s; self.uv_t = 0.0; self.closed = True; self.tripped = None; self.rh = r_harness
        self.i = 0.0; self.v_term = ns * ocv_cell(soc0); self.dfetoff = False; self.i_trip = i_trip_a; self.oc_t = 0.0; self.i_trip_s = i_trip_s
        self.v_unloaded = self.v_term; self.t = 0.0; self.t_open = None
    def step(self, i_load, dt):
        """i_load: total current drawn from the pack (A, positive = discharge).  Returns the terminal voltage at the pack/BMS output (before the harness)."""
        self.t += dt
        if not self.closed or self.dfetoff:
            if self.closed and self.dfetoff: self.closed = False; self.tripped = self.tripped or "DFETOFF"; self.t_open = self.t
            i_load = 0.0
            self.i = 0.0
            self.vrc *= math.exp(-dt / (self.r1 * self.c1))
            self.v_term = 0.0
            self.soc_v = self.ns * ocv_cell(self.soc) - self.vrc
            return 0.0
        i = i_load
        self.i = i
        self.soc -= i * dt / self.cap
        a = math.exp(-dt / (self.r1 * self.c1)); self.vrc = self.vrc * a + i * self.r1 * (1.0 - a)
        v = self.ns * ocv_cell(self.soc) - self.vrc - i * self.r0          # r0, r1 are PACK values (28 + 12 mohm = 8 x (3.5 + 1.5) mohm per cell [assumed, design/common.py])
        self.v_term = v; self.v_unloaded = self.ns * ocv_cell(self.soc)
        # BMS: loaded undervoltage trip with delay, overcurrent trip
        if v < self.uv: self.uv_t += dt
        else: self.uv_t = max(0.0, self.uv_t - dt)
        if abs(i) > self.i_trip: self.oc_t += dt
        else: self.oc_t = max(0.0, self.oc_t - dt)
        if self.uv_t >= self.uv_delay: self.closed = False; self.tripped = "UV"; self.t_open = self.t
        if self.oc_t >= self.i_trip_s: self.closed = False; self.tripped = "OC"; self.t_open = self.t
        return v
    def bus(self, i_branch):
        """voltage at one ESC bus after the harness (and the bus caps, quasi-static)"""
        return max(0.0, self.v_term - self.rh * i_branch) if self.closed else 0.0
