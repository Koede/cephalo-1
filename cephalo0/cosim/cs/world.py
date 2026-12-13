"""The world: five (six) firmware instances + bus models + motor / pack models + the MuJoCo plant, all ticked at the real rates, deterministic.

Time:  base tick 50 us (flight MCU, rotor MCUs, sensor board MCU and every bus are stepped at 50 us); ESC firmware every 100 us (10 kHz loop); plant physics 200 us (as the plant tests);
       plant servos 1 ms, aero 1 ms (inside the plant).  One "superstep" = 200 us = 4 base ticks = 2 ESC loop windows = 1 physics step.
Order inside a superstep: the MCUs and buses run for 4 x 50 us; the two ESC windows are computed with the rotor angle extrapolated from the last physics state; the mean motor torque of the two
windows is then applied to the MuJoCo rotor hinge for the 200 us physics step.  Torque therefore leads the physics by nothing and lags the firmware sample by 100 us at most.
Nothing sets a joint angle.  The plant receives: servo register values (through the bus models), selector goals, the motor torque (from the firmware's PWM through the motor model), park pin
commands (from the flight GPIO), supply rail voltages, and test faults.
"""
import os, sys, math, json, time, hashlib
import numpy as np
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PHYS = os.path.join(os.path.dirname(HERE), "physics")      # stage 7: the live physics/ plant (rev 6 arms, 16 deg blades); stage 6 used the frozen copy snap/physics (rev 5, 18 deg)
if PHYS not in sys.path: sys.path.insert(0, PHYS)
import mujoco
import plant as PL
from . import fw, buses, power

G = 9.81
CPD = 4096.0 / 360.0

class CPlant(PL.RobotPlant):
    """the snapshot plant with one extra method: a single physics step with the rotor torque given from outside (the plant's own ESC model is bypassed).  Nothing else changed."""
    aero_on = True
    def phys(self, tau):
        """one physics step (200 us) with the rotor torque given from outside.  Same body as RobotPlant.step() (servo tick every 5th step, stage 6 stow detents, external force, aero every `aero_every` steps), minus the plant's own ESC."""
        d, m = self.d, self.m
        if self.nstep % 5 == 0: self._servo_tick(5 * self.dt)
        for g in "AB":
            r = self.rotor[g]; d.ctrl[r["act"]] = tau[g] * self.faults["esc_gain"][g]; self.last_tau[g] = tau[g]
        d.xfrc_applied[self.bF, :3] = self.ext_force; d.xfrc_applied[self.bF, 3:] = self.ext_torque
        for (da_, qa_, Th_, qs_, qe_, k_, j_) in self.detent_dofs:
            q_ = float(d.qpos[qa_]); aq = abs(q_)
            d.qfrc_applied[da_] = -Th_ * q_ / qs_ if aq <= qs_ else (-Th_ * math.copysign(1.0, q_) * (qe_ - aq) / (qe_ - qs_) if aq < qe_ else 0.0)
        if self.aero is not None and self.aero_on and self.nstep % self.aero_every == 0:
            self.aero_out = self.aero.apply(d, d.qvel[self.d_adr("hingeA")], d.qvel[self.d_adr("hingeB")], self.wind, dt=self.aero_every * self.dt, z_floor=0.0)
        mujoco.mj_step(m, d); self.t += self.dt; self.nstep += 1

CPlant.foot_cache = (-1, None)
def _foot_forces(self):
    if self.foot_cache[0] == self.nstep: return self.foot_cache[1]
    d = self.d; ff = [0.0] * 4; f6 = np.zeros(6)
    for i in range(d.ncon):
        c = d.contact[i]
        for gg in (c.geom1, c.geom2):
            if gg in self.foot_geoms:
                nm = mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_GEOM, gg); k = int(nm.split("_")[0][1:])
                mujoco.mj_contactForce(self.m, d, i, f6); ff[k] += float(f6[0])
    self.foot_cache = (self.nstep, ff); return ff
CPlant.foot_forces = _foot_forces
def _foot_contact(self, k):
    d = self.d; f6 = np.zeros(6); best = (0.0, -1, 0.0, 0.0)
    for i in range(d.ncon):
        c = d.contact[i]
        for gg in (c.geom1, c.geom2):
            if gg in self.foot_geoms:
                nm = mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_GEOM, gg)
                if int(nm.split("_")[0][1:]) != k: continue
                mujoco.mj_contactForce(self.m, d, i, f6)
                if f6[0] > best[0]: best = (float(f6[0]), gg, float(c.pos[0]), float(c.pos[1]))
    return best
CPlant.foot_contact = _foot_contact
CPlant.foot_force = lambda self, k: self.foot_forces()[k]

ARMS_OF = [[0, 2], [1, 3]]           # rotor board A carries arms 0 and 2, board B arms 1 and 3; bus 0 = first arm, bus 1 = second
SWING_J = {"A": 2, "B": 0}           # joint index of the swing hinge in the plant (a<k>_j2 for group A, a<k>_j0 for group B; as s2_standup.py jl)

class World:
    # Hall bolt-in switch: the plant `in_jaw` flag (x < 0.4 mm) is a lock-sense threshold of the physics folder and reads NOT in at x = 0.4 to 0.6 mm of bolt play under hover load (stage 7 finding, D2b).  A Hall switch with an
    # operate distance of about 3 mm [body3 pose_sense.json, assumed] and a magnet in the bolt tail reads 'in' over the first part of the 8 to 9 mm travel: operate below 1.2 mm, release above 1.8 mm [assumed, bench value].
    HALL_IN_MM = 1.2; HALL_OUT_MM = 1.8
    def __init__(self, seed=1, soc0=0.9, aero=True, mu=0.6, xml=None, incidence_deg=-1.0, scs_res="web", ring_ber=0.0, sensor_ber=0.0, can_ber=0.0, servo_ber=0.0,
                 enc_latency_us=10.0, apply_delay_us=50.0, esc_exec_us=0.0, esc_jitter_us=0.0, ring_delay_us=1.0, adc_offset_a=0.1, pack_kw=None, t_spool=7.0, gyro_bias=None, servo_return_us=300.0, flow_rad_per_count_true=None, flow_rad_per_count_fw=None, flow_window_n=None,
                 fw_tag="", flow_min_m=0.08, flow_delay_n=None, sensor_opts=None, record_every_us=2000, start_aero_off=True, hover_z=None, logic_power_w=6.0, extra_mass_kg=0.0, dead_time_us=0.5):
        self.seed = seed; self.rng = np.random.default_rng(seed); self.hall_state = {}
        kw = dict(aero=aero, mu=mu, incidence_deg=incidence_deg)
        if xml: kw["xml"] = xml
        if gyro_bias is not None: kw["gyro_bias"] = gyro_bias
        if extra_mass_kg: kw["extra_mass_kg"] = extra_mass_kg
        so = dict(flow_min_m=flow_min_m)
        if flow_delay_n is not None: so["flow_delay_n"] = flow_delay_n
        so.update(sensor_opts or {}); kw["sensor_opts"] = so
        self.p = CPlant(**kw); self.p.reset(seed, mu=mu)
        self.p.aero_on = not (aero and start_aero_off)
        self.aero_enabled = aero
        self.fl = fw.Inst("flight", tag=fw_tag); self.sb = fw.Inst("sboard", tag=fw_tag)
        self.esc = [fw.Inst("esc", 0, tag=fw_tag), fw.Inst("esc", 1, tag=fw_tag)]; self.ro = [fw.Inst("rotor", 0, tag=fw_tag), fw.Inst("rotor", 1, tag=fw_tag)]
        self.fl.lib.cx_set_param(self.fl.p, 0, t_spool)
        if hover_z is not None: self.fl.lib.cx_set_param(self.fl.p, 1, hover_z)
        self.drive = [power.Drive(self.esc[k], (1.0, -1.0)[k], seed=seed * 10 + k, enc_latency_us=enc_latency_us, apply_delay_us=apply_delay_us, t_dead_us=dead_time_us,
                                  adc_offset_a=tuple(self.rng.normal(0, adc_offset_a, 3)) if adc_offset_a else (0, 0, 0)) for k in range(2)]
        for d in self.drive: d.exec_delay_us = esc_exec_us; d.exec_jitter_us = esc_jitter_us
        self.pack = power.Pack(soc0=soc0, **(pack_kw or {}))
        self.t_us = 0.0; self.k = 0; self.t_sim = 0.0
        self.kill = buses.KillChain(self.fl, self.esc)
        # ---- buses
        self.ring = [buses.ByteLink("ringA", (self.fl, 0), (self.ro[0], 0), ber=ring_ber, seed=seed + 1, delay_us=ring_delay_us),
                     buses.ByteLink("ringB", (self.fl, 1), (self.ro[1], 0), ber=ring_ber, seed=seed + 2, delay_us=ring_delay_us)]
        self.slink = buses.ByteLink("sensor", (self.sb, 0), (self.fl, 2), ber=sensor_ber, seed=seed + 3, one_way=True)
        self.can = [buses.CanFdBus("canA", self.fl, 0, self.esc[0], ber=can_ber, seed=seed + 4), buses.CanFdBus("canB", self.fl, 1, self.esc[1], ber=can_ber, seed=seed + 5)]
        self.scs_res = scs_res
        self.sel_cpd, self.sel_home = ((1024.0 / 300.0, 64.0) if scs_res == "web" else (CPD, 256.0))
        self.sbus = {}; self.devs = {}
        for r in (0, 1):
            for b in (0, 1):
                arm = ARMS_OF[r][b]
                devs = [buses.ServoDev(1, "STS3215", f"a{arm}.winch", 300, CPD), buses.ServoDev(2, "STS3250", f"a{arm}.crank", 2400, CPD),
                        buses.ServoDev(3, "SCS0009", f"a{arm}.sel", self.sel_home, self.sel_cpd, big_endian=True, counts_max=1024 if scs_res == "web" else 4096)]
                for d in devs: self.devs[d.name] = (r, b, d)
                self.sbus[(r, b)] = buses.ServoBus(f"rotor{'AB'[r]}.bus{b}", self.ro[r], 1 + b, devs, self, powered=(lambda d, r=r, b=b: self.servo_powered(r, b, d)), return_delay_us=servo_return_us, seed=seed + 20 + 2 * r + b)
        sdev = [buses.ServoDev(1, "STS3215", "steer.x", 2048, CPD), buses.ServoDev(2, "STS3215", "steer.y", 2048, CPD)]
        for d in sdev: self.devs[d.name] = ("fc", 0, d)
        self.steer_bus = buses.ServoBus("steer", self.fl, 5, sdev, self, return_delay_us=servo_return_us, seed=seed + 30)
        # ---- plant command buffer and state
        self.cmds = {}; self.servo_en_last = {}; self.pending_servo = {}
        self.sens = self.p.sensors(); self.torque = {"A": 0.0, "B": 0.0}; self.tq_acc = [0.0, 0.0]; self.tq_n = 0
        self.pin_cmd = {"A": 0, "B": 0}; self.lockb_pulse_t = None; self.park_b_state = 0.0
        self.pack_i = 0.0; self.v12 = 12.0
        self.esc_reset_until = [0.0, 0.0]; self.esc_resets = [0, 0]
        self.temp = [dict(Tw=25.0, Ts=25.0), dict(Tw=25.0, Ts=25.0)]
        self.flow_k_fw = flow_rad_per_count_fw or 0.0209; self.flow_k_true = flow_rad_per_count_true or self.flow_k_fw; self.flow_res = [0.0, 0.0]
        self.sb.lib.cx_sb_cfg_set(self.sb.p, 0, self.flow_k_fw)
        if flow_window_n is not None: self.sb.lib.cx_sb_cfg_set(self.sb.p, 1, flow_window_n)
        self.imu2_rng = np.random.default_rng(seed + 40)
        self.events = []; self.rec = []; self.rec_every = record_every_us; self.next_rec = 0.0
        self.mass = float(self.p.m.body_subtreemass[0]) + 0.0
        self.fl.gpio_in("FC_BMS_ALERT", 0)
        for k in range(2):
            self.esc[k].adc("ESC_ADC_V12", 12.0 / 0.00322265625); self._ntc(k)
            self.ro[k].adc("RO_ADC_VIN", 29.6 / 0.008862)
            for n in ("RO_FLT_12A", "RO_FLT_12B", "RO_FLT_6A", "RO_FLT_6B"): self.ro[k].gpio_in(n, 1)
        self.fl.lib.cx_flow_set(self.sb.p, 0, 0, 0, 1); self.sb.lib.cx_tof_set(self.sb.p, 0, 0, 1)
        self.sb.lib.cx_flow_set(self.sb.p, 0, 0, 100, 1)
        self.sb.lib.cx_tof_set(self.sb.p, 0, 0, 1)
        self.logic_w = logic_power_w
        self.radio_on = False; self.radio_ch = [992] * 16; self.next_radio = 0.0
        self.faults = {}
        self.tof_fail = False
        self.imu_t = -1.0; self.sb_imu_t = -1.0
        self.wall = 0.0
        self.ring_extra = []
        self.esc_rec = None
        self.iwdg = [0, 0.0]; self.iwdg_us = 100000.0; self.n_fc_resets = 0; self.t_spool_val = t_spool
        self.extra = {}                     # name -> fn(world) recorded with every sample (columns after REC_COLS)
        self.sync_inputs(first=True)

    # ------------------------------------------------------------------ helpers
    temp_offset = [0.0, 0.0]
    def _ntc(self, k, t_fet=35.0):
        code = lambda t: int(4096 * (10000 * math.exp(3380.0 * (1 / (t + 273.15) - 1 / 298.15))) / (10000 * math.exp(3380.0 * (1 / (t + 273.15) - 1 / 298.15)) + 10000) + 0.5)
        self.esc[k].adc("ESC_ADC_NTC", code(t_fet)); self.esc[k].adc(90, code(self.temp[k]["Tw"]))
    def servo_powered(self, r, b, d):
        pin = ("RO_EN_12A", "RO_EN_12B")[b] if d.id < 3 else ("RO_EN_6A", "RO_EN_6B")[b]
        return bool(self.ro[r].gpio_out(pin)) and self.pack.closed and self.v12 > 8.0
    def servo_cmd(self, name, cmd, t):
        """a register write reached a servo: becomes a plant command at the next physics step"""
        r, b, d = self.devs[name]
        c = dict(cmd)
        if "enable" in c:
            c["enable"] = bool(c["enable"])
        self.pending_servo.setdefault(name, {}).update(c)
    def servo_state(self, name):
        s = self.sens["servo"].get(name)
        if s is None: return None
        return s
    def operator(self, name):
        self.fl.event(name); self.events.append((self.t_us * 1e-6, "CMD " + name))
    def fstate(self): return int(self.fl.telemetry()[0])
    def truth(self): return self.sens["truth"]

    # ------------------------------------------------------------------ plant <-> firmware inputs, once per physics step
    def sync_inputs(self, first=False):
        s = self.sens; tr = s["truth"]; t = self.t_us
        # IMU 1 (flight, SPI) and IMU 2 (sensor board): the plant sample, 2 kHz clock of the plant
        im = s["imu"]
        if self.p.t - self.imu_t >= 0.5e-3 - 1e-9 or first:
            self.imu_t = self.p.t
            self.fl.imu_set(im["accel"], im["gyro"], 30.0)
            self.sb.imu_set(im["accel"] + self.imu2_rng.normal(0, 0.1, 3), im["gyro"] + self.imu2_rng.normal(0, 0.003, 3), 30.0)
        # flow and range into the sensor board mocks
        h = max(tr["pos"][2] - PL.R_BALL, 0.02)
        fl = s["flow"]; k = self.flow_k_true; dt = 2e-4
        gx, gy = im["gyro"][0], im["gyro"][1]
        if fl["valid"]:
            vx, vy = fl["v_body"]
            self.flow_res[0] += (vx / h + gy) * dt / k; self.flow_res[1] += (vy / h - gx) * dt / k
            ix, iy = int(self.flow_res[0]), int(self.flow_res[1])
            self.flow_res[0] -= ix; self.flow_res[1] -= iy
            self.sb.lib.cx_flow_add(self.sb.p, ix, iy); sq = 100
        else: sq = 0
        self.sb.lib.cx_flow_set(self.sb.p, int(self.sb.lib.cx_flow_set.__defaults__ is not None) * 0, 0, 0, 1) if False else None
        self._sq = sq
        rg = s["range"]["m"]
        self.sb.lib.cx_tof_set(self.sb.p, int(min(4000, max(0, rg * 1000.0))), 4 if self.tof_fail else (0 if (0.0 < rg < 3.9) else 255), 1)      # tof_fail: the sensor answers with a range status other than 0 (test hook)
        # battery monitor (I2C 0x08) and bus voltage ADC of the flight board
        if first or int(t / 1000) != int((t - 200) / 1000):
            self.fl.lib.cx_bms_set(self.fl.p, float(self.pack.v_term if self.pack.closed else 0.0), float(self.pack_i))
            self.fl.adc("FC_ADC_VBUS", (self.pack.v_term if self.pack.closed else 0.0) / 0.0088623046875)
        # rotor board inputs: VIN, locks
        r_ring = 0.06
        for r in (0, 1):
            vin = max(0.0, (self.pack.v_term - r_ring * self.pack_i * 0.25) if self.pack.closed else 0.0)
            self.ro[r].adc("RO_ADC_VIN", vin / 0.008862)
        self.v12 = min(12.0, max(0.0, (self.pack.v_term - 1.0))) if self.pack.closed else 0.0
        if int(t / 1000) != int((t - 200) / 1000):
            lm = self.hall_bits()                                  # open drain, active low: the pin is LOW when the bolt is in the jaw (body3)
            for r in (0, 1):
                for kk in range(6): self.ro[r].gpio_in("RO_LOCK%d" % (kk + 1), 0 if (lm[r] >> kk) & 1 else 1)
            for g, nm in (("A", "A"), ("B", "B")):
                pin_in = s["rotor"][g]["pin_in"]
                self.fl.gpio_in("FC_PARK_%s_IN" % nm, pin_in); self.fl.gpio_in("FC_PARK_%s_OUT" % nm, not pin_in)
    def hall_bits(self):
        """the Hall bolt-in switches, one per bolt, as the rotor board pins LOCK1..6 carry them [body3 pose_sense.json]: bit i = 1 when the bolt is in the jaw (the plant bolt position sensor, x below 0.4 mm).
        Rotor A: arm slot 0 L2 on LOCK1 (bit 0), slot 1 L2 on LOCK4 (bit 3).  Rotor B: L0 L0n L1 of slot 0 on bits 0..2, of slot 1 on bits 3..5.  The pose bits are NOT made here any more: the rotor
        firmware computes them from these inputs and the servo positions (stage 7, D2; the harness definition of stage 6 is gone)."""
        out = [0, 0]; lk = self.sens["lock"]
        for r in (0, 1):
            m = 0
            for b in (0, 1):
                k = ARMS_OF[r][b]
                names = ("L2",) if r == 0 else ("L0", "L0n", "L1")
                for n_i, nm in enumerate(names):
                    key = (k, nm); x = lk[f"a{k}.{nm}"]["x_mm"]; was = self.hall_state.get(key, x < self.HALL_IN_MM)
                    now = (x < self.HALL_OUT_MM) if was else (x < self.HALL_IN_MM)             # hysteresis: operate below HALL_IN_MM, release above HALL_OUT_MM
                    self.hall_state[key] = now
                    if now: m |= 1 << (3 * b + n_i)
            out[r] = m
        return out
    def lock_bits(self):
        """the six pose bits per rotor board as the rotor FIRMWARE has them (debounced, lock_db), for the traces; the flight computer reads the same bits over the ring"""
        return [int(self.ro[r].telemetry()[2]) for r in (0, 1)]

    # ------------------------------------------------------------------ one ESC window (100 us)
    def esc_window(self, k, now_us):
        e = self.esc[k]; dr = self.drive[k]; g = "AB"[k]; sg = dr.sign; p = self.p
        tr_th = float(p.d.qpos[p.q_adr(p.rotor[g]["joint"])]); tr_w = float(p.d.qvel[p.d_adr(p.rotor[g]["joint"])])
        dt_ext = (now_us - self.t_phys_us) * 1e-6
        th_m = sg * (tr_th + tr_w * dt_ext); w_m = sg * tr_w
        vb = self.pack.bus(self.i_branch[k]) if self.pack.closed else 0.0
        # logic supply: below 8 V on the 12 V rail the MCU is in reset
        if vb < 8.0 and now_us >= self.esc_reset_until[k] - 15000.0:
            if now_us >= self.esc_reset_until[k]:
                self.esc_resets[k] += 1; self.events.append((now_us * 1e-6, f"ESC{g} reset (bus {vb:.1f} V)"))
                e.reinit(keep_flash=True); e.adc("ESC_ADC_V12", 12.0 / 0.00322265625); self._ntc(k)
                e.gpio_in("ESC_FAULT_N", self.kill.faultn); e.gpio_in("ESC_FAULT_BRK", self.kill.faultn)
            self.esc_reset_until[k] = now_us + 15000.0
        if now_us < self.esc_reset_until[k] - 5000.0:
            # MCU down: bridge off (gate drivers have no supply); motor coasts
            tq, ib = dr.advance(100, vb, th_m, w_m, False, (0, 0, 0)); return tq * sg, 0.0
        dr.sample(vb, th_m, w_m)
        e.adc("ESC_ADC_V12", min(12.0, max(0.0, vb - 1.0)) / 0.00322265625)
        e.step(100)
        en, ccr = e.pwm()
        en = en and self.kill.faultn == 1                       # TIM1 break is hardware: FAULT_N low switches the outputs off at once
        tq, ib = dr.advance(100, vb, th_m, w_m, en, ccr)
        # copper loss -> winding temperature (two node model of physics/esc.py, R12 0.25 K/W [assumed])
        pcu = 1.5 * power.R_PH * (dr.st[0] ** 2 + dr.st[1] ** 2); T = self.temp[k]
        T["Tw"] += 100e-6 * (pcu - (T["Tw"] - T["Ts"]) / 0.25) / 86.0; T["Ts"] += 100e-6 * ((T["Tw"] - T["Ts"]) / 0.25 - (T["Ts"] - 25.0) / 4.0) / 106.0
        aux = 1.6 / max(vb, 5.0) if vb > 8 else 0.0
        self.i_branch[k] = ib + aux
        if self.esc_rec is not None: self.esc_rec.append((now_us, k, th_m, w_m, vb, ccr[0], ccr[1], ccr[2], float(en), tq, ib, dr.st[0], dr.st[1]))
        return tq * sg, ib

    # ------------------------------------------------------------------ one superstep (200 us)
    def superstep(self):
        t0 = self.t_us; self.t_phys_us = t0
        self.i_branch = getattr(self, "i_branch", [0.0, 0.0])
        tq_sum = [0.0, 0.0]
        for sub in range(4):
            now = t0 + 50.0 * sub
            self.fl.step(50); self.sb.step(50); self.ro[0].step(50); self.ro[1].step(50)
            tn = now + 50.0
            self.kill.tick(tn)
            self.ring[0].tick(tn); self.ring[1].tick(tn); self.slink.tick(tn)
            for b in self.sbus.values(): b.tick(tn)
            self.steer_bus.tick(tn)
            self.can[0].tick(tn); self.can[1].tick(tn)
            if sub in (0, 2):
                for k in (0, 1):
                    tq, ib = self.esc_window(k, now); tq_sum[k] += tq
        self.t_us = t0 + 200.0
        tau = {"A": tq_sum[0] / 2.0, "B": tq_sum[1] / 2.0}
        self.torque = tau
        # pack
        i_servo = self.sens["power"]["iservo_12V"] * 12.0 / (0.88 * max(self.pack.v_term, 5.0)) + self.sens["power"]["iservo_6V"] * 6.0 / (0.85 * max(self.pack.v_term, 5.0))
        i_tot = self.i_branch[0] + self.i_branch[1] + i_servo + self.logic_w / max(self.pack.v_term, 5.0)
        self.pack_i = i_tot
        self.pack.step(i_tot, 200e-6)
        if self.kill.dfetoff: self.pack.dfetoff = True
        # plant commands (servo registers latched by the buses, park pins from the flight GPIO)
        c = {}
        if self.pending_servo:
            c["servo"] = {}
            for nm, cm in self.pending_servo.items():
                r, b, d = self.devs[nm]
                c["servo"][nm] = {kk: vv for kk, vv in cm.items() if kk != "enable"}
                if "enable" in cm: self.servo_en_last[nm] = cm["enable"]
            self.pending_servo = {}
        # servo power gating: enable = torque register AND the rail is up
        for nm, (r, b, d) in self.devs.items():
            if r == "fc": pw = self.pack.closed; 
            else: pw = self.servo_powered(r, b, d)
            want = bool(self.servo_en_last.get(nm, True)) and pw
            if self.servo_en_last.get(("pw", nm)) != want:
                self.servo_en_last[("pw", nm)] = want; c.setdefault("servo", {}).setdefault(nm, {})["enable"] = want
        c["supply"] = dict(v12=self.v12, v6=min(6.0, self.v12), vbus=self.pack.v_term)
        # park pins: A solenoid held while EN_SOL is high; B servo pulse 2000 us = retract (travel time 0.3 s [assumed hobby servo])
        a_pull = 1 if self.fl.gpio_out("FC_EN_SOL") and self.pack.closed else 0
        pw = self.fl.lib.cx_servo_us(self.fl.p, 0); b_want = 1 if (pw > 1500 and self.fl.gpio_out("FC_EN_LOCKB") and self.pack.closed) else 0
        if b_want != self.pin_cmd["B"]:
            if self.lockb_pulse_t is None or self.lockb_pulse_t[0] != b_want: self.lockb_pulse_t = (b_want, self.t_us)
            if self.t_us - self.lockb_pulse_t[1] >= 300e3: self.pin_cmd["B"] = b_want; self.lockb_pulse_t = None
        else: self.lockb_pulse_t = None
        if a_pull != self.pin_cmd["A"]: self.pin_cmd["A"] = a_pull
        c["pin"] = dict(self.pin_cmd)
        if c: self.p._apply_commands(c)
        for k in (0, 1):
            pass
        if self.aero_enabled and not self.p.aero_on and self.k % 25 == 0:
            tr = self.sens["truth"]
            if abs(tr["wA"]) > 0.5 or abs(tr["wB"]) > 0.5: self.p.aero_on = True; self.events.append((self.t_us * 1e-6, "aero on (rotor spinning)"))
        if self.k % 25 == 0:                                        # independent watchdog of the flight MCU (IWDG 100 ms [repo hal_stm32.c, assumed there]): no kick for 100 ms -> reset, flash kept, reset cause 1
            kk = self.fl.hal_stats()[3]
            if kk != self.iwdg[0]: self.iwdg = [kk, self.t_us]
            elif self.t_us - self.iwdg[1] > self.iwdg_us:
                self.fl.reinit(keep_flash=True); self.fl.lib.cx_set_reset_cause(self.fl.p, 1); self.fl.lib.cx_set_param(self.fl.p, 0, self.t_spool_val)
                self.iwdg = [0, self.t_us]; self.n_fc_resets += 1; self.events.append((self.t_us * 1e-6, "flight MCU reset by IWDG"))
        if self.k % 250 == 0:                                       # every 50 ms: NTC channels of the ESCs follow the thermal model (FET: heat sink node + 10 K [assumed], winding: copper node)
            for kk in (0, 1): self._ntc(kk, self.temp[kk]["Ts"] + 10.0 + self.temp_offset[kk])
        self.p.phys(tau)
        self.t_sim = self.p.t
        self.sens = self.p.sensors()
        self.sync_inputs()
        self.k += 1
        if self.t_us >= self.next_rec: self.record(); self.next_rec += self.rec_every
    def record(self):
        tr = self.sens["truth"]; ft = self.fl.telemetry(); R = tr["R"]
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2]))))
        self.rec.append((self.t_us * 1e-6, ft[0], tr["pos"][0], tr["pos"][1], tr["pos"][2], tr["v_world"][2], tilt, tr["wA"], tr["wB"], self.pack.v_term, self.pack_i, self.pack.soc,
                         self.drive[0].st[1], self.drive[1].st[1], self.torque["A"], self.torque["B"], math.degrees(math.atan2(R[1, 0], R[0, 0])), tr["w_body"][2]) + tuple(float(f(self)) for f in self.extra.values()))
    REC_COLS = ["t", "state", "x", "y", "z", "vz", "tilt_deg", "wA", "wB", "v_pack", "i_pack", "soc", "iqA", "iqB", "tqA", "tqB", "yaw_deg", "wz"]
    def run(self, seconds, until=None, every=None, on_step=None):
        n = int(round(seconds * 1e6 / 200.0)); w0 = time.time()
        for i in range(n):
            self.superstep()
            if on_step: on_step(self)
            if until is not None and until(self): self.wall += time.time() - w0; return True
        self.wall += time.time() - w0
        return False
    def run_until_state(self, name, timeout, **kw):
        return self.run(timeout, until=lambda w: w.fstate() == fw.SI[name], **kw)
    def array(self): return np.array(self.rec, dtype=float)
    def cols(self): return self.REC_COLS + list(self.extra.keys())
    def col(self, name): return self.array()[:, self.cols().index(name)]
    def swing_deg(self, k):
        p = self.p; g = "A" if k in (0, 2) else "B"
        return math.degrees(p.d.qpos[p.q_adr(f"a{k}_j{SWING_J[g]}")])
    def add_arm_extras(self):
        p = self.p
        for k in range(4):
            self.extra[f"sw{k}"] = (lambda w, k=k: w.swing_deg(k))
            self.extra[f"crank{k}"] = (lambda w, k=k: w.sens["servo"][f"a{k}.crank"]["pos_deg"])
            self.extra[f"crankL{k}"] = (lambda w, k=k: w.sens["servo"][f"a{k}.crank"]["load_permille"])
            self.extra[f"winchL{k}"] = (lambda w, k=k: w.sens["servo"][f"a{k}.winch"]["load_permille"])
            self.extra[f"foot{k}"] = (lambda w, k=k: w.p.foot_force(k))
            self.extra[f"cpl{k}"] = (lambda w, k=k: w.p.coupler_force(k))
    def add_contact_extras(self):
        for k in range(4):
            for j, nm in enumerate(("cF", "cg", "cx", "cy")):
                self.extra[f"{nm}{k}"] = (lambda w, k=k, j=j: w.p.foot_contact(k)[j])
    def trace_hash(self):
        """SHA-256 of the float32 trace and of every byte / frame that crossed a bus (ring A and B, sensor link, CAN A and B, the five servo buses), with its time stamp"""
        a = np.array(self.rec, dtype=np.float32); h = hashlib.sha256(a.tobytes())
        for b in list(self.ring) + [self.slink] + list(self.can) + list(self.sbus.values()) + [self.steer_bus]: h.update(b.hash.digest())
        return h.hexdigest()[:16]
    def save(self, name):
        a = self.array(); p = os.path.join(HERE, "traces", name + ".npz")
        np.savez_compressed(p, a=a, cols=np.array(self.cols()), events=np.array([f"{t:.3f} {s}" for t, s in self.events]))
        return p
