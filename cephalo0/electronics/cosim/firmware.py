"""Firmware-like control for one BLDC rotor drive, written as a plain state machine with integer-style inputs and outputs only.

It sees only what the real MCU would see:
  * 3 Hall sensor bits (here derived from the rotor angle with a Hall alignment error),
  * ADC codes (12 bit, 3.3 V) of the current-sense amplifier output and of the bus divider,
  * its own clock.
It writes only what the real MCU writes: timer duty (0..1) and enable flag per channel, and the precharge-switch GPIO.
It never reads the motor speed or angle directly.  Speed is estimated from the time between Hall edges.

This is Python, not C: it is a stand-in for the firmware loop (same structure, same sample times), not the firmware itself.
Language and timing effects (interrupt latency, fixed point, ADC conversion time) are NOT modeled.
"""
import math
from dataclasses import dataclass, field

VREF = 3.3
ADC_BITS = 12


def adc_code(v: float, vref: float = VREF, bits: int = ADC_BITS) -> int:
    """12 bit ADC, floor quantizer, clamped (same law as the SPICE ADC_SAR model, tested against it)."""
    return max(0, min((1 << bits) - 1, int(math.floor(v / vref * (1 << bits)))))


def code_to_volts(code: int, vref: float = VREF, bits: int = ADC_BITS) -> float:
    return (code + 0.5) / (1 << bits) * vref


HALL_PLACEMENT_DEG = -30.0     # sensors are mounted so that a Hall edge falls where the 120 degree flat tops of two phases overlap


def hall_bits(theta_mech: float, pole_pairs: int, align_err_deg: float = 0.0):
    """Three Hall sensors 120 electrical degrees apart.  Bit k is 1 while the electrical angle (plus placement offset and
    alignment error) is inside the 180 degree window of sensor k.  Hall edges are at physical electrical angles 30 + 60 n degrees."""
    te = (pole_pairs * theta_mech + math.radians(HALL_PLACEMENT_DEG + align_err_deg)) % (2 * math.pi)
    return tuple(1 if ((te - k * 2 * math.pi / 3) % (2 * math.pi)) < math.pi else 0 for k in range(3))


def _clip(x):
    return max(-1.0, min(1.0, x))


def commissioning_table():
    """Six-step table: Hall code -> (high phase, low phase), found the way a commissioning script would find it:
    for each Hall code, take the phase pair whose back-EMF shapes stay flat (|f| = 1) over the whole 60 degree Hall sector.
    Uses the SAME back-EMF shape as the motor model (clipped sine, 120 degree flat top).  Returns {hall_tuple: (hi, lo)}."""
    table = {}
    for s in range(6):
        # Hall sectors are bounded by the Hall edges: sensor k edges at electrical angle k*120 deg and k*120+180 deg.
        lo_deg, hi_deg = 30 + 60 * s, 90 + 60 * s            # physical electrical angle of this Hall sector
        mid = math.radians(0.5 * (lo_deg + hi_deg))
        hb = hall_bits(mid / 7.0, 7)         # Hall code at the sector centre (pole pairs cancel)
        best = None
        for hi in range(3):
            for lo in range(3):
                if hi == lo:
                    continue
                worst = min(_clip(2 * math.sin(math.radians(a) - hi * 2.0943951)) - _clip(2 * math.sin(math.radians(a) - lo * 2.0943951))
                            for a in [lo_deg + 0.5 + k * 59.0 / 20 for k in range(21)])
                if best is None or worst > best[0] + 1e-9:
                    best = (worst, hi, lo)
        table[hb] = (best[1], best[2])
    return table


@dataclass
class FwConfig:
    pole_pairs: int = 7
    t_precharge_min: float = 12e-3      # s, minimum time with the switch off
    dv_settle: float = 0.05             # V, bus change over 1 ms below which precharge counts as finished
    v_min_bus: float = 10.0             # V, do not close the switch below this bus voltage
    t_bootstrap: float = 0.6e-3         # s, low sides on to charge the bootstrap capacitors
    t_switch_settle: float = 0.5e-3
    div_ratio: float = 13.0 / (100.0 + 13.0)   # R12/(R11+R12) of the board, real divider value
    shunt: float = 1e-3
    csa_gain: float = 20.0
    csa_bias: float = 1.65
    i_limit: float = 30.0               # A phase current limit (software)
    w_ref_final: float = 144.3          # rad/s (1378 rpm hover speed of one rotor)
    ramp_time: float = 0.05             # s, speed reference ramp
    ke_ff: float = 0.064                # V per rad/s, phase peak back-EMF constant of the motor (datasheet value in real life, [assumed] here)
    r_ff: float = 0.07                  # ohm, line-to-line resistance incl. FETs and shunt used in the feed-forward
    kp: float = 0.004                   # duty per rad/s
    ki: float = 0.3                     # duty per rad/s per s
    duty_min_start: float = 0.12        # open-loop start duty
    hall_align_err_deg: float = 0.0
    cl_start_w: float = 6.0             # rad/s assumed before the first Hall edge pair (kick) when stationary


class SixStepFirmware:
    PRE, BOOT, SW, RUN, FAULT = "PRECHARGE", "BOOTSTRAP", "SWITCH", "RUN", "FAULT"

    def __init__(self, cfg: FwConfig = FwConfig()):
        self.cfg = cfg
        self.table = commissioning_table()
        self.state = self.PRE
        self.t_state = 0.0
        self.t = 0.0
        self.en_pwr = 0
        self.duty = [0.0, 0.0, 0.0]
        self.en = [0, 0, 0]
        self.integ = 0.0
        self.duty_cmd = 0.0
        self.last_hall = None
        self.t_last_edge = None
        self.w_est = 0.0
        self.i_lim_scale = 1.0
        self.log = []
        self._t_pre_mark, self._v_pre_mark = 0.0, 0.0
        self.i_code = 0
        self.fault_reason = ""
        self.edges_seen = 0

    # --- what the MCU computes from ADC codes -----------------------------------------------------------------
    def current_from_code(self, code):
        return (code_to_volts(code) - self.cfg.csa_bias) / (self.cfg.csa_gain * self.cfg.shunt)

    def vbus_from_code(self, code):
        return code_to_volts(code) / self.cfg.div_ratio

    def _goto(self, s):
        self.state, self.t_state = s, 0.0
        self._t_pre_mark, self._v_pre_mark = 0.0, 0.0

    def step(self, dt, hall, isense_code, vsense_code):
        """One firmware tick.  Returns dict(en_pwr, duty[3], en[3])."""
        c = self.cfg
        self.t += dt
        self.t_state += dt
        vbus = self.vbus_from_code(vsense_code)
        iph = self.current_from_code(isense_code)
        self.i_code = isense_code
        if self.state != self.FAULT and iph > 1.5 * c.i_limit:
            self.state, self.fault_reason = self.FAULT, f"overcurrent {iph:.1f} A at t={self.t * 1e3:.2f} ms"
        if self.state == self.PRE:
            self.en_pwr, self.en, self.duty = 0, [0, 0, 0], [0.0, 0.0, 0.0]
            # The board has no pack-voltage divider, so "precharge done" is decided from the bus reading alone: the bus has
            # stopped rising (change over the last 1 ms below dv_settle) after the minimum precharge time.
            if self.t_state - self._t_pre_mark >= 1e-3:
                settled = abs(vbus - self._v_pre_mark) < c.dv_settle
                self._v_pre_mark, self._t_pre_mark = vbus, self.t_state
                if settled and self.t_state >= c.t_precharge_min and vbus > c.v_min_bus:
                    self._goto(self.SW)
        elif self.state == self.SW:
            self.en_pwr = 1
            if self.t_state >= c.t_switch_settle:
                self._goto(self.BOOT)
        elif self.state == self.BOOT:
            self.en_pwr, self.en, self.duty = 1, [1, 1, 1], [0.0, 0.0, 0.0]       # low side FETs on, high side off
            if self.t_state >= c.t_bootstrap:
                self._goto(self.RUN)
                self.last_hall, self.t_last_edge = hall, self.t
        elif self.state == self.RUN:
            self._run(dt, hall, iph, vbus)
        elif self.state == self.FAULT:
            self.en_pwr, self.en, self.duty = 1, [0, 0, 0], [0.0, 0.0, 0.0]
        return dict(en_pwr=self.en_pwr, duty=list(self.duty), en=list(self.en))

    def _run(self, dt, hall, iph, vbus):
        c = self.cfg
        # Hall edge -> speed estimate (60 electrical degrees per edge)
        if hall != self.last_hall:
            if self.edges_seen >= 1 and self.t > self.t_last_edge:       # the first edge only starts the timer
                self.w_est = (math.pi / 3.0 / c.pole_pairs) / (self.t - self.t_last_edge)
            self.edges_seen += 1
            self.last_hall, self.t_last_edge = hall, self.t
        elif self.t_last_edge is not None and self.t - self.t_last_edge > 5e-3:
            self.w_est = 0.0                      # no edge for 5 ms: treat as stalled
        w_ref = c.w_ref_final * min(1.0, self.t_state / c.ramp_time)
        err = w_ref - self.w_est
        self.integ = max(0.0, min(0.98, self.integ + c.ki * err * dt))
        d_ff = (2.0 * c.ke_ff * w_ref + c.r_ff * max(0.0, iph)) / max(vbus, 5.0)       # feed-forward: back-EMF plus resistive drop
        d = max(c.duty_min_start, min(0.98, d_ff + c.kp * err + self.integ))
        # software current limit: scale duty down proportionally above the limit
        if iph > c.i_limit:
            self.i_lim_scale = max(0.05, self.i_lim_scale - 0.02 * (iph / c.i_limit - 1.0) * 10)
        else:
            self.i_lim_scale = min(1.0, self.i_lim_scale + 0.001)
        self.duty_cmd = d * self.i_lim_scale
        pair = self.table.get(hall)
        self.en, self.duty = [0, 0, 0], [0.0, 0.0, 0.0]
        if pair is not None:
            hi, lo = pair
            self.en[hi] = self.en[lo] = 1
            self.duty[hi] = self.duty_cmd
            self.duty[lo] = 0.0
