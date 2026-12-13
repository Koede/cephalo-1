"""Behavioural model of one ESC + RO80-class motor (FOC, Id = 0), as the plant sees it.  Not a circuit model: the circuit-level ESC is in electronics/design.
This model is what the CAN frame CMD of electronics/design/avionics/hw_interface.json talks to:  mode, omega_cmd, torque_limit, arm.
  mode 0 coast   : no torque (phase high impedance)                     [repo hw_interface.json]
  mode 1 speed   : PI speed loop at 2 kHz -> iq_ref, current loop first order  [repo loop_rates: speed 2 kHz, current 20 kHz]
  mode 2 brake   : speed loop to zero, regenerative, torque limit as commanded
  mode 3 creep   : park creep: speed loop at the commanded (small) speed with torque_limit
  mode 4 arm     : bridge enabled, zero torque
Torque = KT * iq.  iq is limited by the current limit, the commanded torque limit and the voltage headroom  (Vmax - Ke w) / R.  [calc]
Constants: body2/body_params.py MOTOR and PACK (RO80 KV105 class, R, L, pole pairs ASSUMED, KV and ratings from a store listing [web]).
Bus current = (T w + 1.5 R iq^2 + P_esc_loss) / Vbus, negative in regeneration.  ESC loss: 8.2 W at hover torque, scaled with iq^2 [repo power design].
Winding temperature: two-node model of body2 (stator 86 J/K, sleeve 106 J/K, R12 0.25 K/W, R2a 4 K/W, all [assumed]).
Encoder: 14-bit absolute magnetic angle, one index pellet per turn at hinge angle 0 (= park notch) [repo body_spec.json park].
"""
import math
import numpy as np

KE = 0.05250751384969449        # V s/rad, phase peak, sine EMF [calc from KV 105 rpm/V, body2 body_params]
KT = 0.07876127077454173        # N m per A phase peak (q axis) [calc]
R_PH = 0.060                   # ohm [web, 120 mohm line to line; rev 7 real-part swap]
L_PH = 51.5e-6                  # H [web, 103 uH line to line]
I_PEAK = 50.0                   # A [web, store listing, peak]
T_PEAK = 3.9                    # N m  (= KT * 50 A rounded down)
ENC_LSB = 2 * math.pi / 16384
ESC_LOSS_REF_W, IQ_REF_A = 8.2, 35.3     # [repo power design] at hover iq
TAU_I = 0.15e-3                 # s current loop closed-loop time constant, 20 kHz loop [assumed 0.15 ms]
KP_W, KI_W = 1.0, 25.0          # N m/(rad/s), N m/rad: speed loop tuned on this plant.  The flight study values 5.0 / 150 [repo controller_spec.md] chatter between +-3.6 N m on the free body: the rotor speed is measured
                                # relative to the body, and the body yaw inertia (0.0100 kg m2) couples the two rotors, so the loop gain seen by the PI is 6.7 times the single-rotor value (see cephalo0-physics.md)
C1, C2, R12, R2A = 86.0, 106.0, 0.25, 4.0


class ESC:
    def __init__(self, name, J_axis=0.026, spin_sign=1.0):
        self.name = name; self.J = J_axis; self.s = spin_sign
        self.reset()

    def reset(self):
        self.iq = 0.0; self.iq_ref = 0.0; self.integ = 0.0; self.mode = 0; self.armed = False
        self.torque = 0.0; self.i_bus = 0.0; self.p_cu = 0.0; self.vbus = 29.6
        self.T_w = 25.0; self.T_s = 25.0; self.fault = 0; self.t_speed = 0.0; self._acc = 0.0
        self.w_cmd = 0.0; self.t_lim = T_PEAK; self.omega_f = 0.0; self.seq = 0; self.last_cmd_t = 0.0
        self.state = 0

    # ---- commanded by the CAN frame (500 Hz)
    def command(self, t, mode=0, omega_cmd=0.0, torque_limit=T_PEAK, arm=False):
        self.mode = int(mode); self.w_cmd = float(omega_cmd) * self.s       # omega_cmd positive = the rotor's own turning direction
        self.t_lim = min(abs(float(torque_limit)), T_PEAK); self.armed = bool(arm) or self.mode == 4
        self.last_cmd_t = t; self.seq = (self.seq + 1) & 0xFF

    def step(self, t, dt, omega, vbus, coast_kill=False):
        """omega: rotor speed about +z relative to the fixed body (rad/s, signed).  Returns the motor torque (N m) on the rotor, signed about +z."""
        self.vbus = vbus
        wd = (t - self.last_cmd_t) > 0.020                                     # CMD watchdog 20 ms [repo hw_interface.json]
        if wd and self.last_cmd_t > 0: self.fault |= 1
        active = (not coast_kill) and self.armed and self.mode in (1, 2, 3) and not (self.fault & 1) and not (self.fault & 2) and vbus > 12.0
        # speed loop at 2 kHz
        self._acc += dt
        if self._acc >= 0.5e-3 - 1e-9:
            h = self._acc; self._acc = 0.0
            if active:
                e = self.w_cmd - omega
                lim = min(self.t_lim, T_PEAK)
                u = KP_W * e + self.integ
                us = max(-lim, min(lim, u))
                if us == u or e * u < 0: self.integ = max(-lim, min(lim, self.integ + KI_W * e * h))
                self.iq_ref = us / KT
            else:
                self.iq_ref = 0.0; self.integ = 0.0
        # voltage headroom: Vq = R iq + Ke w <= 0.95 Vbus / sqrt 3  (steady state, current loop in its linear range)
        vmax = 0.95 * vbus / math.sqrt(3.0)
        iq_hi = (vmax - KE * omega) / R_PH; iq_lo = (-vmax - KE * omega) / R_PH
        iq_t = max(max(-I_PEAK, iq_lo), min(min(I_PEAK, iq_hi), self.iq_ref))
        if not active: iq_t = 0.0
        a = 1.0 - math.exp(-dt / TAU_I)
        self.iq += (iq_t - self.iq) * a
        self.torque = KT * self.iq
        # electrical power
        self.p_cu = 1.5 * R_PH * self.iq ** 2
        p_loss_esc = ESC_LOSS_REF_W * (self.iq / IQ_REF_A) ** 2 + (1.2 if self.armed else 0.3)
        p_mech = self.torque * omega
        self.i_bus = (p_mech + self.p_cu + p_loss_esc) / max(vbus, 1.0) if (self.armed or abs(self.iq) > 1e-3) else 0.1 / max(vbus, 1.0)
        # winding temperature
        q_cu = self.p_cu
        self.T_w += dt * (q_cu - (self.T_w - self.T_s) / R12) / C1
        self.T_s += dt * ((self.T_w - self.T_s) / R12 - (self.T_s - 25.0) / R2A) / C2
        if self.T_w > 130.0: self.fault |= 2                                    # firmware NTC abort at 130 C [repo body2]
        return self.torque

    def telem(self, angle):
        """CAN TELEM content: omega is reported by the plant (measured), angle 14 bit"""
        return dict(angle_raw=int(round((angle % (2 * math.pi)) / ENC_LSB)) & 0x3FFF, iq_A=self.iq, vbus_V=self.vbus, ibus_A=self.i_bus,
                    temp_C=self.T_w, state=self.mode, seq_echo=self.seq, fault_bits=self.fault)
