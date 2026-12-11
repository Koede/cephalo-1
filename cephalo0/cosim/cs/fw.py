"""ctypes wrapper of the firmware shared libraries built by ../build.py (libcs_<role>.so).  One Inst = one MCU with its own memory block.  The firmware code is the shipped C, unchanged;
only the HAL is the host HAL of the firmware (src/hal_host.c), which the harness fills (ADC codes, bytes, frames, GPIO levels) and drains (bytes, frames, GPIO outputs)."""
import ctypes as C, os, re
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
INC = os.path.join(os.path.dirname(HERE), "firmware", "include", "cx")      # stage 7: the live firmware/ (stage 6 used the frozen copy snap/firmware)

def parse_enum(header, prefix):
    txt = open(os.path.join(INC, header)).read()
    return {m.group(1)[len(prefix):]: int(m.group(2)) for m in re.finditer(r"\b(%s\w*) = (\d+)" % prefix, txt)}
PIN = parse_enum("pins_gen.h", "CXP_")
STATES = ["BOOT", "DISARMED", "BALL", "DEPLOY_PROP", "PROP_READY", "PROP_SPOOL", "PROP_FLY", "PROP_LAND", "SPINDOWN", "PARK", "STOW_PROP", "DEPLOY_LEGS", "LEGS", "STOW_LEGS", "HOLD_FAULT", "KILLED"]
SI = {n: i for i, n in enumerate(STATES)}
EVENTS = {n: i for i, n in enumerate(["CMD_ARM", "CMD_DISARM", "CMD_PROP", "CMD_TAKEOFF", "CMD_LAND", "CMD_STOW", "CMD_LEGS", "CMD_KILL", "SELFTEST_OK", "SELFTEST_FAIL", "STEP_DONE", "SPOOL_READY",
                                          "TOUCHDOWN", "SPUN_DOWN", "PARKED", "STOWED", "FAULT_LAND", "FAULT_HOLD", "FAULT_KILL", "ACK_FAULT"])}
FAULTS = ["BATT_WARN", "BATT_CRIT", "BMS_ALERT", "ESC_LINK", "ESC_FAULT", "ESC_WINDING", "IMU_FAIL", "TILT", "RING_LINK", "LOCK_MISMATCH", "RADIO_LOSS", "COMPUTE_LOSS", "FC_TEMP", "SERVO_FAULT",
          "RANGE_LOSS", "FLOW_LOSS", "BARO_FAIL", "KILL_LINE", "WDG_RESET"]
ESC_STATES = ["INIT", "WAIT_ARM", "RUN", "BRAKE", "CREEP", "PARKED", "COAST", "FAULT", "BREAK_HELD"]
SEQ_FAIL = ["NONE", "LOCK", "LOAD", "DEAD", "TEMP", "VIN", "VOLT", "WINDING", "RPM", "TIMEOUT", "LINK", "SHED", "PARK", "REFUSED", "NO_STATUS", "ESC"]
_libs = {}

def load(role, tag=""):
    key = role + tag
    if key in _libs: return _libs[key]
    lib = C.CDLL(os.path.join(HERE, "build", "libcs_%s%s.so" % (role, ("_" + tag) if tag else "")))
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
    lib.cx_set_param.argtypes = [C.c_void_p, C.c_int, C.c_float]
    lib.cx_log_read.argtypes = [C.c_void_p, C.c_int, C.POINTER(C.c_uint32), C.POINTER(C.c_uint16), C.POINTER(C.c_uint16)]; lib.cx_log_read.restype = C.c_int
    lib.cx_aq_final.argtypes = [C.c_int] * 4; lib.cx_aq_final.restype = C.c_int
    lib.cx_flow_set.argtypes = [C.c_void_p] + [C.c_int] * 4; lib.cx_flow_add.argtypes = [C.c_void_p, C.c_int, C.c_int]
    lib.cx_tof_set.argtypes = [C.c_void_p] + [C.c_int] * 3
    lib.cx_baro_set.argtypes = [C.c_void_p, C.c_uint, C.c_uint, C.c_int]
    lib.cx_present_set.argtypes = [C.c_void_p, C.c_int, C.c_int]
    lib.cx_hang.argtypes = [C.c_void_p, C.c_int]
    lib.cx_can_bus_off.argtypes = [C.c_void_p, C.c_int, C.c_int]
    lib.cx_uart_stats.argtypes = [C.c_void_p, C.c_int, C.POINTER(C.c_uint32)]
    lib.cx_servo_us.argtypes = [C.c_void_p, C.c_int]; lib.cx_servo_us.restype = C.c_int
    lib.cx_hal_stats.argtypes = [C.c_void_p, C.POINTER(C.c_uint32)]
    lib.cx_flash_get.argtypes = [C.c_void_p, C.c_char_p, C.c_int]; lib.cx_flash_get.restype = C.c_int
    lib.cx_flash_put.argtypes = [C.c_void_p, C.c_char_p, C.c_int]
    lib.cx_set_reset_cause.argtypes = [C.c_void_p, C.c_int]
    if role == "sboard": lib.cx_sb_cfg_set.argtypes = [C.c_void_p, C.c_int, C.c_float]
    if role == "flight": lib.cx_flight_info.argtypes = [C.c_void_p, C.POINTER(C.c_float)]
    _libs[key] = lib
    return lib

class Inst:
    def __init__(self, role, variant=0, tag=""):
        self.role = role; self.variant = variant; self.lib = load(role, tag)
        self.mem = C.create_string_buffer(self.lib.cx_size() + 64); self.p = C.cast(self.mem, C.c_void_p)
        self.lib.cx_init(self.p, variant)
        self._buf = C.create_string_buffer(2048); self._tel = (C.c_float * 32)(); self._ccr = (C.c_uint16 * 3)(); self._info = (C.c_float * 32)(); self._u32 = (C.c_uint32 * 8)()
        self.can_n = 0
    def reinit(self, keep_flash=True):
        """power cycle: new memory, same flash image (a reset keeps flash, loses RAM)"""
        fl = None
        if keep_flash:
            fl = C.create_string_buffer(32768); self.lib.cx_flash_get(self.p, fl, 32768)
        self.mem = C.create_string_buffer(self.lib.cx_size() + 64); self.p = C.cast(self.mem, C.c_void_p); self.lib.cx_init(self.p, self.variant)
        if fl is not None: self.lib.cx_flash_put(self.p, fl, 32768)
    def step(self, dt): self.lib.cx_step(self.p, dt)
    def t_us(self): return self.lib.cx_time_us(self.p)
    def gpio_in(self, pin, v): self.lib.cx_gpio_in(self.p, PIN[pin] if isinstance(pin, str) else pin, int(v))
    def gpio_out(self, pin): return self.lib.cx_gpio_out(self.p, PIN[pin] if isinstance(pin, str) else pin)
    def adc(self, ch, code): self.lib.cx_adc(self.p, PIN[ch] if isinstance(ch, str) else ch, int(code))
    def uart_pop(self, u):
        n = self.lib.cx_uart_tx_pop(self.p, u, self._buf, 2048); return self._buf.raw[:n] if n else b""
    def uart_push(self, u, b):
        if b: return self.lib.cx_uart_rx_push(self.p, u, bytes(b), len(b))
        return 0
    def uart_stats(self, u):
        self.lib.cx_uart_stats(self.p, u, self._u32); return dict(tx_bytes=self._u32[0], dropped_no_de=self._u32[1], dropped_full=self._u32[2], rx_overrun=self._u32[3], byte_us=self._u32[4], dir_tx=self._u32[5])
    def can_pop(self, bus=0):
        i = C.c_uint32(); d = C.create_string_buffer(64); n = C.c_uint8(); out = []
        while self.lib.cx_can_tx_pop(self.p, bus, C.byref(i), d, C.byref(n)): out.append((i.value, d.raw[:n.value]))
        return out
    def can_push(self, id_, data, bus=0): return self.lib.cx_can_rx_push(self.p, bus, id_, bytes(data), len(data))
    def log(self):
        out = []; t = C.c_uint32(); c = C.c_uint16(); a = C.c_uint16(); i = 0
        while self.lib.cx_log_read(self.p, i, C.byref(t), C.byref(c), C.byref(a)): out.append((t.value, c.value, a.value)); i += 1
        return out
    def telemetry(self): n = self.lib.cx_telemetry(self.p, self._tel, 32); return list(self._tel[:n])
    def info(self): self.lib.cx_flight_info(self.p, self._info); return list(self._info[:25])
    def sb_dbg(self):
        if not hasattr(self, '_sdbg'): self._sdbg = (C.c_float * 16)(); self.lib.cx_sb_dbg.argtypes = [C.c_void_p, C.POINTER(C.c_float)]
        self.lib.cx_sb_dbg(self.p, self._sdbg); return list(self._sdbg[:8])
    def ctrl_dbg(self):
        if not hasattr(self, '_dbg'): self._dbg = (C.c_float * 32)(); self.lib.cx_ctrl_dbg.argtypes = [C.c_void_p, C.POINTER(C.c_float)]
        self.lib.cx_ctrl_dbg(self.p, self._dbg); return list(self._dbg[:29])
    def pwm(self): en = self.lib.cx_pwm_get(self.p, self._ccr); return en, (self._ccr[0], self._ccr[1], self._ccr[2])
    def hal_stats(self): self.lib.cx_hal_stats(self.p, self._u32); return list(self._u32[:8])
    def set_raw(self, ia, ib, ic, vbus, ang, idx, err): self.lib.cx_esc_set_raw(self.p, ia, ib, ic, vbus, ang, idx, err)
    def imu_set(self, acc, gyr, temp):
        a = (C.c_float * 3)(*acc); g = (C.c_float * 3)(*gyr); self.lib.cx_imu_set(self.p, a, g, temp)
    def event(self, name): self.lib.cx_flight_event(self.p, EVENTS[name])
