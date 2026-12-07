"""Reusable electrical plant of the Cephalo-0 power train, with the mechanics OUTSIDE.

    pt = PowerTrain(n_esc=2, bms=True, soc0=0.9)
    out = pt.advance(100e-6, {"w": [w1, w2], "th": [th1, th2], "duty": [(da, db, dc), ...], "en": [1, 1], "dfetoff": 0})

`advance(dt, inputs)` is the clean entry point.  Inputs are held constant over the window (zero order hold).  The motor model BLDC_EXT takes the shaft speed and
angle from Python (so inertia, propeller torque and stops live on the mechanical side, as on the real rotor) and returns the electromagnetic torque.
What is simulated at circuit level: pack (stage 1 LIPACK with the assumed cell resistance), the BMS board (netlist built from boards/bms/circuit.py), the ESC board
(netlist built from boards/esc/circuit.py, averaged-inverter variant, so the bus bank, TVS, harness and the 12 V / 3.3 V buck regulators are the real board parts),
harness resistance and inductance, motors.  Fidelity: averaged inverter (no PWM ripple, no dead time).  The switching-level board is in sims/switching.py.

Also here: Rotor (mechanics), Encoder (14 bit per electrical revolution), Adc (12 bit), FocFirmware (the control law that would run on the MCU), and System (closed loop of all four).
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
DESIGN = os.path.dirname(HERE)
if DESIGN not in sys.path:
    sys.path.insert(0, DESIGN)
sys.path.insert(0, os.path.join(DESIGN, "boards"))
import common as K
from cosim.ngspice_bridge import NgSim
from lib.circuit import Circuit

MODEL_DIR = os.path.join(DESIGN, "lib", "models")


def models_text(libs):
    seen, txt = [], []
    for lb in libs:
        if lb not in seen:
            seen.append(lb)
            txt.append(open(os.path.join(MODEL_DIR, lb)).read())
    return "\n".join(txt)


def localise_hu_diode(etext):
    """Solver workaround (design2 v3, stage 7).  The hold-up diode D7 of the ESC uses the global model D_SCHOTTKY_HU (devices.lib).  With the same parameters written as a model local to the
    subcircuit, ngspice completes S1 at pack SOC 100 percent; with the global model it stops with 'timestep too small' at 40.9 ms (node of the BMS bus capacitor), in every solver setting tried.
    The change is the placement of the .model line only: the parameters are copied from devices.lib, not edited.  This is a numerical fragility of the behavioural models, not a circuit effect;
    it is listed in README.md under Gotchas."""
    import re
    m = re.search(r"^\.model D_SCHOTTKY_HU (D\(.*\))\s*$", open(os.path.join(MODEL_DIR, "devices.lib")).read(), re.M)
    if not m or "D_SCHOTTKY_HU" not in etext:
        return etext
    out = []
    for ln in etext.splitlines():
        if ln.startswith("D") and "D_SCHOTTKY_HU" in ln.split():
            ln = ln.replace("D_SCHOTTKY_HU", "D_SCHOTTKY_HU_L")
        out.append(ln)
    txt = "\n".join(out)
    return txt.replace(".ends ESC_AVG", f".model D_SCHOTTKY_HU_L {m.group(1)}\n.ends ESC_AVG") if ".ends ESC_AVG" in txt else txt


def board(name, **kw):
    """Import boards/<name>/circuit.py and call build()."""
    import importlib.util
    path = os.path.join(DESIGN, "boards", name, "circuit.py")
    spec = importlib.util.spec_from_file_location(f"circ_{name}", path)
    mod = importlib.util.module_from_spec(spec)
    sys.path.insert(0, os.path.join(DESIGN, "boards"))
    spec.loader.exec_module(mod)
    return mod, mod.build(**kw)


# Solver options found by trial: with the ngspice defaults the stiff behavioural models (buck, BMS latches, big bus caps) make the time step collapse at start-up or at the
# BMS switch closing.  These options passed the whole power-up; they loosen the tolerances (reltol 0.002, abstol 1e-10 A) and are stated in the fidelity notes.
SOLVER_OPTIONS = ".options chgtol=1e-11 trtol=30 gmin=1e-10 reltol=0.002 itl4=100 abstol=1e-10"
ESC_PORTS = ["VBUS", "PH_A", "PH_B", "PH_C", "DUTY_A", "DUTY_B", "DUTY_C", "EN_PWR"]


# =====================================================================================================================
# electrical plant
# =====================================================================================================================
class PowerTrain:
    def __init__(self, n_esc=2, bms=True, soc0=0.9, pack=None, r_harness=1.0e-3, l_harness=300e-9, with_motors=True, tmax=20e-6, extra_lines=(), trace=False,
                 lite=False, p_aux=1.6, p_aux_off=0.27, extra_outputs=(), esc_motor_params=None, bms_params=None):
        self.n_esc = n_esc
        self.bms = bms
        self.lite = lite
        lines = ["* Cephalo-0 power train (pack, BMS board, ESC boards averaged, motors)"]
        libs = ["battery.lib", "passives.lib", "devices.lib", "drivers.lib", "motors.lib", "sensing.lib", "comms.lib", "converters.lib", "power_ext.lib"]
        pk = dict(K.PACK_CELL)
        if pack:
            pk.update(pack)
        self.pack_par = pk
        minus = "cell0" if bms else "0"
        lines.append(K.pack_line("XPACK", "pk_p", minus, "soc", soc0, **pack_over(pk)))
        lines.append("Vibat pk_p pk_x 0")
        if bms:
            bm, (bc, bsec) = board("bms")
            ports = ["CELL8", "CELL0", "PACKP", "DFETOFF", "ALERT", "SCL", "SDA", "TEMP_FET", "V3V3B"] + [f"CELL{i}" for i in range(1, 8)]
            text, bl = bc.spice_subckt("BMS_BOARD", ports)
            if bms_params:
                import re
                for k, v in bms_params.items():          # change a CELL_MON parameter in the embedded subckt text
                    text = re.sub(rf"\b{k}=[^ \n]+", f"{k}={v}", text)
            libs += bl
            lines += ["Vdfo dfetoff 0 DC 0 external", "Vreg v3v3b 0 DC 3.3", "Rtemp temp_fet 0 10k", "Ral alert 0 1e6", "Rscl scl 0 1e6", "Rsda sda 0 1e6"]
            lines += [f"Bt{k} cell{k} 0 V = V(cell0)+(V(pk_x)-V(cell0))*{k}/8" for k in range(1, 8)]
            lines.append("XBMS pk_x cell0 packp dfetoff alert scl sda temp_fet v3v3b " + " ".join(f"cell{i}" for i in range(1, 8)) + " BMS_BOARD")
            bms_text = text
        else:
            lines.append("Vbus_short packp pk_x 0")
            bms_text = ""
        esc_c, _sec = board("esc", avg=True, lite=lite)[1]
        etext, el = esc_c.spice_subckt("ESC_AVG", ESC_PORTS)
        etext = localise_hu_diode(etext)
        libs += el
        self.inputs0 = {}
        for k in range(1, n_esc + 1):
            lines.append(f"Rh{k} packp hx{k} {r_harness}")
            lines.append(f"Lh{k} hx{k} vb{k} {l_harness}")
            lines.append(f"XE{k} vb{k} pa{k} pb{k} pc{k} da{k} db{k} dc{k} en{k} ESC_AVG")
            if lite:      # constant-power logic load of the ESC: p_aux_off while the power stage is disabled (0.27 W, measured in S1 on the full board), p_aux when enabled (1.6 W [calc sizing.py])
                lines.append(f"Baux{k} vb{k} 0 I = ({p_aux_off}+({p_aux}-{p_aux_off})*V(en{k}))/max(V(vb{k}),8)*min(1,V(vb{k})/12)")
            for nm in (f"da{k}", f"db{k}", f"dc{k}", f"en{k}"):
                lines.append(f"V{nm} {nm} 0 DC 0 external")
                self.inputs0[f"v{nm}"] = 0.0
            if with_motors:
                m = dict(R=K.R_PH, L=K.L_PH, KE=K.KE, P=K.P_POLES, SHAPE=1)
                if esc_motor_params:
                    m.update(esc_motor_params)
                lines.append(f"XM{k} pa{k} pb{k} pc{k} w{k} th{k} te{k} BLDC_EXT " + " ".join(f"{a}={b}" for a, b in m.items()))
                lines += [f"Vw{k} w{k} 0 DC 0 external", f"Vth{k} th{k} 0 DC 0 external"]
                self.inputs0[f"vw{k}"] = 0.0
                self.inputs0[f"vth{k}"] = 0.0
            else:
                lines.append(f"Rpa{k} pa{k} 0 1e8")
                lines.append(f"Rpb{k} pb{k} 0 1e8")
                lines.append(f"Rpc{k} pc{k} 0 1e8")
        lines.append(SOLVER_OPTIONS)
        lines += list(extra_lines)
        self.inputs0["vdfo"] = 0.0
        text = "\n".join(lines)
        deck = models_text(libs) + "\n" + etext + "\n" + bms_text + "\n" + text
        self.outputs = ["v(pk_p)", "v(pk_x)", "v(packp)", "v(soc)", "i(vibat)"]
        for k in range(1, n_esc + 1):
            self.outputs += [f"v(vb{k})"] + ([] if lite else [f"v(xe{k}.v12)", f"v(xe{k}.v3v3)"])
            if with_motors:
                self.outputs += [f"v(te{k})", f"i(v.xm{k}.vsa)", f"i(v.xm{k}.vsb)", f"i(v.xm{k}.vsc)"]
        if bms:
            self.outputs += ["v(xbms.cs)", "v(xbms.xu1.en)", "v(xbms.xu1.lu)", "v(xbms.xu1.lo)", "v(xbms.xu1.ls)", "v(xbms.xu1.pdn)", "v(xbms.xu1.lc)", "v(xbms.xu1.chgf)", "v(alert)"]
        self.outputs += list(extra_outputs)
        self.sim = NgSim(deck, self.outputs, self.inputs0, tmax=tmax, tstep=1e-7, trace=trace)
        self.sim.stall_timeout = 300.0
        self.deck = deck
        self.t = 0.0
        self.last = {o: 0.0 for o in self.outputs}

    def advance(self, dt, inputs):
        """inputs: w, th (lists, per ESC), duty (list of (da,db,dc)), en (list), dfetoff.  Returns dict of outputs at the end of the window."""
        v = {}
        for k in range(1, self.n_esc + 1):
            if "duty" in inputs:
                d = inputs["duty"][k - 1]
                v[f"vda{k}"], v[f"vdb{k}"], v[f"vdc{k}"] = d
            if "en" in inputs:
                v[f"ven{k}"] = float(inputs["en"][k - 1])
            if "w" in inputs:
                v[f"vw{k}"] = float(inputs["w"][k - 1])
                v[f"vth{k}"] = float(inputs["th"][k - 1])
        if "dfetoff" in inputs:
            v["vdfo"] = 3.3 * float(inputs["dfetoff"])
        for kk, vv in inputs.items():
            if kk.startswith("v") and kk not in v and kk in self.sim.inputs:
                v[kk] = vv
        out = self.sim.advance(dt, v)
        self.t = self.sim.t
        self.last = {o: out[o] for o in self.outputs}
        return self.last

    def close(self):
        self.sim.close()


def pack_over(pk):
    return {k: v for k, v in pk.items()}


# =====================================================================================================================
# mechanical side
# =====================================================================================================================
class Rotor:
    """Rigid rotor: J dw/dt = Te - Kq w|w| - B w - T_ext.  Rotor A and B have their own J and Kq (repo body_spec.json)."""

    def __init__(self, which="B", w0=0.0, b=1e-4, kq_scale=1.0):
        self.J = K.J_A if which == "A" else K.J_B
        self.Kq = (K.KQ_A if which == "A" else K.KQ_B) * kq_scale
        self.B = b
        self.w = w0
        self.th = 0.0
        self.q_load = 0.0

    def step(self, te, dt, t_ext=0.0):
        self.q_load = self.Kq * self.w * abs(self.w) + self.B * self.w + t_ext
        self.w += (te - self.q_load) / self.J * dt
        self.th += self.w * dt
        return self.w, self.th


class Encoder:
    """14-bit absolute code per ELECTRICAL revolution (28-pole ring: one code span = one pole pair).  Offset error in codes."""

    def __init__(self, bits=14, offset_codes=0.0, p=K.P_POLES):
        self.n = 1 << bits
        self.off = offset_codes
        self.p = p

    def code(self, th_mech):
        e = (self.p * th_mech) % (2 * math.pi)
        return int(e / (2 * math.pi) * self.n + self.off) % self.n


class Adc:
    """12-bit ADC: lsb_a amperes per code for the current channels (shunt 1 mohm, gain 20, 3.3 V ref, half scale at zero current)."""

    def __init__(self, vref=3.3, bits=12, v_per_a=0.02, noise_lsb=0.7, seed=1):
        import random
        self.lsb = vref / (1 << bits) / v_per_a
        self.noise = noise_lsb
        self.rnd = random.Random(seed)
        self.fs = vref / v_per_a / 2

    def amps(self, i):
        i = max(-self.fs, min(self.fs - self.lsb, i))
        q = round(i / self.lsb + self.rnd.gauss(0, self.noise))
        return q * self.lsb


# =====================================================================================================================
# firmware (what the MCU would run), plain Python with integer-style inputs
# =====================================================================================================================
class FocFirmware:
    """FOC with Id = 0.  Current loops in the rotating frame (q along the back-EMF), PI with feed-forward decoupling, voltage vector limit Vbus/sqrt(3),
    centred (min-max) modulation = space-vector PWM.  Speed loop PI -> Iq reference, current limit and bus-current-aware derating, bus under-voltage ramp-down."""

    def __init__(self, dt, rotor_J, bw_i=2 * math.pi * 400, bw_w=2 * math.pi * 6.0, i_max=45.0, ke=K.KE, r=K.R_PH, l=K.L_PH, p=K.P_POLES, m_max=0.96,
                 vbus_derate_lo=27.0, vbus_derate_hi=24.0, i_bus_max=None, v_ov_brake=35.0, v_ov_coast=38.0, delay_samples=1.5):
        self.dt, self.p = dt, p
        self.delay_samples = delay_samples
        self.kp_i, self.ki_i = l * bw_i, r * bw_i
        self.kt = 1.5 * ke
        self.kp_w = rotor_J * bw_w / self.kt
        self.ki_w = self.kp_w * bw_w / 4.0
        self.i_max = i_max
        self.ke, self.l = ke, l
        self.m_max = m_max
        self.int_d = self.int_q = self.int_w = 0.0
        self.w_est = 0.0
        self.code_prev = None
        self.lo, self.hi = vbus_derate_lo, vbus_derate_hi
        self.mod = 0.0
        self.vq_sat = False
        self.iq_cmd = 0.0
        self.iq, self.id = 0.0, 0.0
        self.th_e = 0.0
        self.v_ov_brake, self.v_ov_coast = v_ov_brake, v_ov_coast
        self.coast = False

    def step(self, code, ia, ib, vbus, w_ref=None, iq_ref=None, enable=True, n_code=1 << 14):
        dt = self.dt
        # speed estimate from the encoder code (electrical), low-pass 300 Hz
        if self.code_prev is None:
            self.code_prev = code
        dc = (code - self.code_prev + n_code / 2) % n_code - n_code / 2
        self.code_prev = code
        we = dc / n_code * 2 * math.pi / dt
        a = dt / (dt + 1 / (2 * math.pi * 300))
        self.w_est += a * (we / self.p - self.w_est)
        w = self.w_est
        th_s = (code + 0.5) / n_code * 2 * math.pi                    # electrical angle at the sample instant (currents are transformed with this one)
        th = th_s + self.delay_samples * self.p * w * dt                              # angle for the output voltage: compensates 1.5 samples (zero order hold + computation delay)
        self.th_e = th
        # currents to rotating frame (ic = -ia-ib)
        ic = -ia - ib
        ang_s = [th_s, th_s - 2.0943951, th_s - 4.1887902]
        ang = [th, th - 2.0943951, th - 4.1887902]
        i_d = 2.0 / 3.0 * (ia * math.cos(ang_s[0]) + ib * math.cos(ang_s[1]) + ic * math.cos(ang_s[2]))
        i_q = 2.0 / 3.0 * (ia * math.sin(ang_s[0]) + ib * math.sin(ang_s[1]) + ic * math.sin(ang_s[2]))
        self.id, self.iq = i_d, i_q
        # bus over-voltage protection (regeneration into an open or full pack): stop braking above v_ov_brake, coast (all FETs off) above v_ov_coast, resume 2.5 V lower
        if vbus > self.v_ov_coast:
            self.coast = True
        elif vbus < self.v_ov_coast - 2.5:
            self.coast = False
        if self.coast:
            enable = False
        if not enable:
            self.int_d = self.int_q = self.int_w = 0.0
            return (0.5, 0.5, 0.5), 0.0, dict(i_d=i_d, i_q=i_q, w=w, mod=0.0, iq_ref=0.0, sat=False, en=False, coast=self.coast)
        # bus under-voltage derate of the current limit (flight cutoff 26.4 V in the pack spec): linear 1 -> 0.3 between lo and hi
        der = 1.0 if vbus >= self.lo else max(0.3, 1.0 - 0.7 * (self.lo - vbus) / max(self.lo - self.hi, 1e-6))
        imax = self.i_max * der
        if iq_ref is None:
            e = (w_ref - w)
            iq_un = self.kp_w * e + self.int_w
            iq_ref = max(-imax, min(imax, iq_un))
            if abs(iq_un) < imax or (iq_un > 0) != (e > 0):
                self.int_w += self.ki_w * e * dt
        iq_ref = max(-imax, min(imax, iq_ref))
        if vbus > self.v_ov_brake and w > 0:
            iq_ref = max(iq_ref, 0.0)
        self.iq_cmd = iq_ref
        # current PI + decoupling
        we_e = self.p * w
        e_d, e_q = 0.0 - i_d, iq_ref - i_q
        vlim = self.m_max * vbus / math.sqrt(3.0)
        ud = self.kp_i * e_d + self.int_d
        uq = self.kp_i * e_q + self.int_q
        vd = ud - we_e * self.l * i_q
        vq = uq + we_e * self.l * i_d + self.ke * w
        mag = math.hypot(vd, vq)
        self.vq_sat = mag > vlim
        if self.vq_sat:
            s = vlim / mag
            vd_o, vq_o = vd * s, vq * s
        else:
            vd_o, vq_o = vd, vq
        # integrators with back calculation
        self.int_d += (self.ki_i * e_d + 0.5 * (vd_o - vd) / dt * dt * 0.0) * dt + 0.2 * (vd_o - vd)
        self.int_q += (self.ki_i * e_q) * dt + 0.2 * (vq_o - vq)
        va = [vd_o * math.cos(a_) + vq_o * math.sin(a_) for a_ in ang]
        vc = 0.5 * (max(va) + min(va))
        d = [min(1.0, max(0.0, 0.5 + (v - vc) / max(vbus, 5.0))) for v in va]
        self.mod = mag / max(vbus / math.sqrt(3.0), 1e-6)
        return tuple(d), iq_ref, dict(i_d=i_d, i_q=i_q, w=w, mod=self.mod, iq_ref=iq_ref, sat=self.vq_sat, en=True, coast=False)


# =====================================================================================================================
# closed loop: firmware + encoder + ADC + rotor + electrical plant
# =====================================================================================================================
class System:
    def __init__(self, n_esc=2, bms=True, soc0=0.9, dt=100e-6, which=("B", "A"), pack=None, kq_scale=(1.0, 1.0), trace=False, **kw):
        self.dt = dt
        self.n = n_esc
        self.pt = PowerTrain(n_esc=n_esc, bms=bms, soc0=soc0, pack=pack, trace=trace, **kw)
        self.rotors = [Rotor(which[k], kq_scale=kq_scale[k]) for k in range(n_esc)]
        self.enc = [Encoder() for _ in range(n_esc)]
        self.adc = [Adc(seed=k + 1) for k in range(n_esc)]
        self.fw = [FocFirmware(dt, self.rotors[k].J) for k in range(n_esc)]
        # Supervision of the ESC logic supply (only when the full ESC board with its own 12 V and 3.3 V rails is simulated): below 2.7 V on the 3.3 V rail (MCU brown-out reset)
        # or below 8 V on the 12 V rail (gate driver UVLO) the MCU is reset (firmware state lost) and the bridge is off.  After the rails return the MCU boots for 10 ms [assumed]
        # and then estimates the speed with the bridge off for 5 ms [assumed] (flying start) before it enables the bridge again.
        self.supervise = not kw.get("lite", False)
        self.boot_s, self.fly_s = 10e-3, 5e-3
        self.reset_until = [0.0] * n_esc
        self.resets = [0] * n_esc
        self.t_reset = [[] for _ in range(n_esc)]
        self.t = 0.0
        self.out = {}
        self.duty = [(0.5, 0.5, 0.5)] * n_esc
        self.en = [0] * n_esc
        self.log = []

    def step(self, cmd):
        """cmd: list of dicts per ESC {w_ref, enable}; returns the dict of plant outputs and per-ESC firmware state."""
        pt = self.pt
        inp = dict(w=[r.w for r in self.rotors], th=[r.th for r in self.rotors], duty=self.duty, en=self.en, dfetoff=cmd[0].get("dfetoff", 0) if cmd else 0)
        o = pt.advance(self.dt, inp)
        self.t = pt.t
        fws = []
        for k in range(self.n):
            kk = k + 1
            ia, ib = self.adc[k].amps(o[f"i(v.xm{kk}.vsa)"]), self.adc[k].amps(o[f"i(v.xm{kk}.vsb)"])
            code = self.enc[k].code(self.rotors[k].th)
            vb = o[f"v(vb{kk})"]
            c = cmd[k]
            en_cmd = bool(c.get("enable", True))
            if self.supervise:
                v12, v33 = o[f"v(xe{kk}.v12)"], o[f"v(xe{kk}.v3v3)"]
                if v33 < 2.7 or v12 < 8.0:
                    if self.reset_until[k] <= self.t:                                  # a new reset event
                        self.resets[k] += 1
                        self.t_reset[k].append(self.t)
                    self.fw[k] = FocFirmware(self.dt, self.rotors[k].J)
                    self.reset_until[k] = self.t + self.boot_s + self.fly_s
                if self.t < self.reset_until[k] - self.fly_s:         # MCU booting or down: no code runs, the bridge is off
                    self.duty[k] = (0.5, 0.5, 0.5)
                    self.en[k] = 0
                    self.rotors[k].step(o[f"v(te{kk})"], self.dt, t_ext=c.get("t_ext", 0.0))
                    fws.append(dict(i_d=0.0, i_q=0.0, w=0.0, mod=0.0, iq_ref=0.0, sat=False, en=False, coast=False, te=o[f"v(te{kk})"], w_true=self.rotors[k].w, down=True))
                    continue
                if self.t < self.reset_until[k]:                      # flying start: speed estimate with the bridge off
                    en_cmd = False
            d, iqr, st = self.fw[k].step(code, ia, ib, max(vb, 5.0), w_ref=c.get("w_ref"), iq_ref=c.get("iq_ref"), enable=en_cmd)
            self.duty[k] = d
            self.en[k] = 1 if st["en"] else 0
            self.rotors[k].step(o[f"v(te{kk})"], self.dt, t_ext=c.get("t_ext", 0.0))
            st["te"] = o[f"v(te{kk})"]
            st["w_true"] = self.rotors[k].w
            fws.append(st)
        self.out = o
        return o, fws

    def close(self):
        self.pt.close()
