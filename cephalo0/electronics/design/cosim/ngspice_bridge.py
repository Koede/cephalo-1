"""Co-simulation bridge between ngspice (libngspice, shared library) and Python.

What it gives you:

    sim = NgSim(netlist_text, outputs=["v(vbus)", "i(vsense)"], inputs={"vduty_a": 0.0})
    out = sim.advance(50e-6, {"vduty_a": 0.4})      # dict of outputs at the end of the 50 us window
    sim.close()

How it works (the callback route, not windowed runs):
  * The netlist holds a normal `.tran`.  It is started with `bg_run`, so ngspice runs in its own thread.
  * External sources: a source written `Vname n+ n- dc 0 external` (or `Iname ... external`) asks Python for
    its value through GetVSRCData / GetISRCData each time ngspice evaluates it.  Python answers with the
    value in `inputs`, held constant during one advance() window (zero order hold).
  * Stepping: GetSyncData is called by ngspice before each time step.  It caps the step so that the
    solver lands exactly on the end of the window, and then blocks the ngspice thread until the next
    advance() call.  So the circuit state (inductor currents, capacitor voltages, MOSFET states) simply
    carries on; nothing is re-initialised between windows.
  * Outputs: SendData is called by ngspice at every accepted time point with the values of all saved
    vectors.  The bridge keeps the latest values of the vectors you asked for.  advance() returns them
    at the end of the window.  `trace=True` also keeps every accepted point (for plots).

Limits (honest):
  * libngspice is a process-wide singleton.  Only one NgSim can be open at a time per process.
    close() frees the circuit so the next NgSim can start in the same process.
  * Inputs are zero order hold within a window.  A window must be short compared with the fastest thing
    the input changes (for a duty command: one PWM period or less).
  * Speed is set by ngspice (about 1e5 to 1e6 time points per wall second for a small circuit) plus the
    Python callbacks (about 10 to 30 microseconds per time point).
"""
from __future__ import annotations

import ctypes as C
import ctypes.util
import threading
import time as _time
from typing import Dict, Iterable, List, Optional

_LIB = None


def _load():
    global _LIB
    if _LIB is None:
        for name in ("libngspice.so.0", "libngspice.so", ctypes.util.find_library("ngspice")):
            if not name:
                continue
            try:
                _LIB = C.CDLL(name)
                break
            except OSError:
                continue
        if _LIB is None:
            raise RuntimeError("libngspice not found (install libngspice0)")
    return _LIB


class _VecValues(C.Structure):
    _fields_ = [("name", C.c_char_p), ("creal", C.c_double), ("cimag", C.c_double),
                ("is_scale", C.c_bool), ("is_complex", C.c_bool)]


class _VecValuesAll(C.Structure):
    _fields_ = [("veccount", C.c_int), ("vecindex", C.c_int), ("vecsa", C.POINTER(C.POINTER(_VecValues)))]


SendChar = C.CFUNCTYPE(C.c_int, C.c_char_p, C.c_int, C.c_void_p)
SendStat = C.CFUNCTYPE(C.c_int, C.c_char_p, C.c_int, C.c_void_p)
ControlledExit = C.CFUNCTYPE(C.c_int, C.c_int, C.c_bool, C.c_bool, C.c_int, C.c_void_p)
SendData = C.CFUNCTYPE(C.c_int, C.POINTER(_VecValuesAll), C.c_int, C.c_int, C.c_void_p)
SendInitData = C.CFUNCTYPE(C.c_int, C.c_void_p, C.c_int, C.c_void_p)
BGThreadRunning = C.CFUNCTYPE(C.c_int, C.c_bool, C.c_int, C.c_void_p)
GetVSRCData = C.CFUNCTYPE(C.c_int, C.POINTER(C.c_double), C.c_double, C.c_char_p, C.c_int, C.c_void_p)
GetISRCData = C.CFUNCTYPE(C.c_int, C.POINTER(C.c_double), C.c_double, C.c_char_p, C.c_int, C.c_void_p)
GetSyncData = C.CFUNCTYPE(C.c_int, C.c_double, C.POINTER(C.c_double), C.c_double, C.c_int, C.c_int, C.c_int, C.c_void_p)

_ACTIVE: Optional["NgSim"] = None
# A window ends when the solver is within this many seconds of the target.  It stops ngspice from taking steps of
# 1e-20 s between our target and its own breakpoints (PULSE edges) that differ by rounding.
_ARRIVE_TOL = 2e-9


def _vec_name(user: str) -> str:
    """'v(out)' -> 'out', 'i(vsense)' -> 'vsense#branch'; anything else is passed through (lower case)."""
    u = user.strip().lower()
    if u.startswith("v(") and u.endswith(")"):
        return u[2:-1]
    if u.startswith("i(") and u.endswith(")"):
        return u[2:-1] + "#branch"
    return u


class NgSim:
    def __init__(self, netlist: str, outputs: Iterable[str], inputs: Optional[Dict[str, float]] = None,
                 tmax: float = 1e-6, tstep: float = 1e-7, tstop: float = 1e4, trace: bool = False,
                 log_lines: bool = False, use_breakpoints: bool = True, method: str = "gear"):
        """netlist: full SPICE text WITHOUT .tran / .end (they are added here).
        outputs: vector names as ngspice prints them, e.g. 'v(vbus)', 'i(vsens)', '@m1[id]'.
        inputs: initial values of the external sources (names without case, e.g. 'vduty_a')."""
        global _ACTIVE
        if _ACTIVE is not None:
            raise RuntimeError("another NgSim is still open in this process; call close() first")
        self.lib = _load()
        self.outputs = [o.lower() for o in outputs]          # user names, e.g. 'v(out)'
        self._vnames = [_vec_name(o) for o in self.outputs]  # names in the ngspice vector list
        self.inputs: Dict[str, float] = {k.lower(): float(v) for k, v in (inputs or {}).items()}
        self.t = 0.0
        self.trace = trace
        self.history: Dict[str, List[float]] = {"time": []}
        for o in self.outputs:
            self.history[o] = []
        self.latest: Dict[str, float] = {o: 0.0 for o in self.outputs}
        self.latest_time = 0.0
        self.npoints = 0
        self.ncallbacks = 0
        self._log: List[str] = []
        self._log_lines = log_lines
        self._idx: Optional[Dict[str, int]] = None
        self._target = 0.0
        self._go = threading.Event()
        self._arrived = threading.Event()
        self._closing = False
        self.stall_timeout = 600.0         # s of wall time without reaching the window end before advance() raises
        self._use_bkpt = use_breakpoints   # land on window ends with ngspice's own breakpoint list (else cap delta in the sync callback)
        self._finished = False
        self._lock = threading.Lock()
        self._bg_flags: List[bool] = []

        # keep references to the ctypes callbacks (garbage collection would crash ngspice)
        self._cb_print = SendChar(self._on_print)
        self._cb_stat = SendStat(lambda s, i, u: 0)
        self._cb_exit = ControlledExit(lambda a, b, c, d, u: 0)
        self._cb_data = SendData(self._on_data)
        self._cb_init = SendInitData(lambda p, i, u: 0)
        self._cb_bg = BGThreadRunning(self._on_bg)
        self._cb_vsrc = GetVSRCData(self._on_vsrc)
        self._cb_isrc = GetISRCData(self._on_isrc)
        self._cb_sync = GetSyncData(self._on_sync)
        L = self.lib
        L.ngSpice_Init.restype = C.c_int
        L.ngSpice_Init(self._cb_print, self._cb_stat, self._cb_exit, self._cb_data, self._cb_init, self._cb_bg, None)
        self._ident = C.c_int(0)
        L.ngSpice_Init_Sync(self._cb_vsrc, self._cb_isrc, self._cb_sync, C.byref(self._ident), None)

        lines = [ln for ln in netlist.splitlines()]
        # first line of a SPICE deck is the title
        save = " ".join(["time"] + self.outputs)
        # Gear integration: with trapezoidal integration (ngspice default) a switching stage with inductors rings numerically and
        # some windows need thousands of tiny steps (measured: 4 of 50 windows, 100x slower).  Gear damps that.
        if method and not any(l.lower().startswith(".options") and "method" in l.lower() for l in lines):
            lines.append(f".options method={method}")
        lines += [".save " + " ".join(self.outputs),
                  f".tran {tstep:.6g} {tstop:.6g} 0 {tmax:.6g}",
                  ".end"]
        arr = (C.c_char_p * (len(lines) + 1))()
        for i, ln in enumerate(lines):
            arr[i] = ln.encode()
        arr[len(lines)] = None
        self._arr = arr
        L.ngSpice_Circ.argtypes = [C.POINTER(C.c_char_p)]
        rc = L.ngSpice_Circ(arr)
        if rc != 0:
            raise RuntimeError("ngSpice_Circ failed:\n" + "\n".join(self._log[-20:]))
        _ACTIVE = self
        self._bg_running = False
        L.ngSpice_Command.argtypes = [C.c_char_p]
        L.ngSpice_SetBkpt.argtypes = [C.c_double]
        L.ngSpice_SetBkpt.restype = C.c_bool
        L.ngSpice_Command(b"bg_run")
        # wait until the solver has done the operating point and stops at t = 0 for our first window
        self.lib.ngSpice_running.restype = C.c_bool
        self._wait_arrival(60.0)
        self._arrived.clear()

    # ---- callbacks (run in the ngspice thread) -------------------------------------------------
    def _on_print(self, s, _n, _u):
        if self._log_lines and s:
            self._log.append(s.decode(errors="replace"))
        elif s:
            txt = s.decode(errors="replace")
            if "rror" in txt or "arning" in txt:
                self._log.append(txt)
        return 0

    def _on_bg(self, flag, _ident, _u):
        # The header says the flag is 'running', in practice libngspice passes 'not running'.  Only log it;
        # the end of the run is detected with ngSpice_running() in advance().
        self._bg_flags.append(bool(flag))
        return 0

    def _on_vsrc(self, pval, _t, name, _ident, _u):
        pval[0] = self.inputs.get(name.decode().lower(), 0.0)
        return 0

    def _on_isrc(self, pval, _t, name, _ident, _u):
        pval[0] = self.inputs.get(name.decode().lower(), 0.0)
        return 0

    def _on_sync(self, ckttime, pdelta, olddelta, redo, _ident, loc, _u):
        # called before each time step; cap delta so we land on the window end, then wait there
        self.ncallbacks += 1
        if self._closing:
            return 0
        tgt = self._target
        # Order per step: sync(loc 1) -> SendData(point t_n) -> sync(loc 0) -> step.  Block at loc 0, so the
        # data of the window-end point has already been delivered.
        if loc == 0 and ckttime >= tgt - _ARRIVE_TOL and not redo:
            # at the window end: hand over to Python and wait for the next advance()
            self._arrived.set()
            self._go.wait()
            self._go.clear()
            if self._closing:
                return 0
            tgt = self._target
        if not self._use_bkpt:
            rem = tgt - ckttime
            if rem > _ARRIVE_TOL and pdelta[0] > rem:
                pdelta[0] = rem
        return 0

    def _on_data(self, pall, _n, _ident, _u):
        a = pall.contents
        if self._idx is None:
            idx = {}
            for i in range(a.veccount):
                nm = a.vecsa[i].contents.name.decode().lower()
                idx[nm] = i
            self._idx = idx
            missing = [o for o in self._vnames if o not in idx]
            if missing:
                self._log.append("missing outputs: %s ; available: %s" % (missing, list(idx)[:40]))
        vs = a.vecsa
        idx = self._idx
        t = vs[idx["time"]].contents.creal if "time" in idx else self.latest_time
        self.latest_time = t
        self.npoints += 1
        for o, vn in zip(self.outputs, self._vnames):
            i = idx.get(vn)
            if i is not None:
                self.latest[o] = vs[i].contents.creal
        if self.trace:
            self.history["time"].append(t)
            for o in self.outputs:
                self.history[o].append(self.latest[o])
        return 0

    # ---- user API ---------------------------------------------------------------------------
    def advance(self, dt: float, inputs: Optional[Dict[str, float]] = None) -> Dict[str, float]:
        """Hold `inputs` constant, run the circuit for dt seconds, return the outputs at the end."""
        if inputs:
            for k, v in inputs.items():
                self.inputs[k.lower()] = float(v)
        self.t += dt
        self._target = self.t
        if self._use_bkpt:
            self.lib.ngSpice_SetBkpt(self.t)
        self._arrived.clear()
        self._go.set()
        self._wait_arrival(self.stall_timeout)
        out = dict(self.latest)
        out["time"] = self.latest_time
        return out

    def _wait_arrival(self, timeout: float):
        t_end = _time.time() + timeout
        while not self._arrived.wait(timeout=0.05):
            if not self.lib.ngSpice_running():
                # the solver thread has ended without reaching our window end
                if self._arrived.wait(timeout=0.05):
                    break
                self._finished = True
                raise RuntimeError("ngspice stopped early (convergence or tstop) at t=%g:\n%s"
                                   % (self.latest_time, "\n".join(self._log[-30:])))
            if _time.time() > t_end:
                raise RuntimeError("ngspice stalled at t=%g (no window end within %g s; typical cause: DC operating point or a time step "
                                   "that does not converge).  ngspice log tail:\n%s" % (self.latest_time, timeout, "\n".join(self._log[-30:])))

    def close(self):
        global _ACTIVE
        if _ACTIVE is not self:
            return
        self._closing = True
        self._go.set()
        L = self.lib
        L.ngSpice_Command(b"bg_halt")
        for _ in range(200):
            if not L.ngSpice_running():
                break
            _time.sleep(0.01)
        L.ngSpice_Command(b"remcirc")
        L.ngSpice_Command(b"destroy all")
        _ACTIVE = None

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.close()


def run_batch(netlist: str, outputs: Iterable[str], tstop: float, tstep: float = 1e-7, tmax: float = 1e-6,
              inputs: Optional[Dict[str, float]] = None, window: Optional[float] = None) -> Dict[str, List[float]]:
    """Convenience: one advance over the whole run (or windows of `window`) with constant inputs, returns the trace."""
    sim = NgSim(netlist, outputs, inputs, tmax=tmax, tstep=tstep, trace=True)
    try:
        w = window or tstop
        n = max(1, int(round(tstop / w)))
        for _ in range(n):
            sim.advance(w)
        return sim.history
    finally:
        sim.close()
