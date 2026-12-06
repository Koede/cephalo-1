"""Test bench for the rotor board v2 (design2) (S5 servo stall, S6 ring dropout, S8 short circuit).  Batch ngspice (no Python in the loop).

design2 changes: the board has its own 3.3 V buck from VIN_P, hardware shedding (comparator VIN_OK, 22 V rising / 20 V falling, ANDed with the 12 V eFuse enables), ROT_EN and I12_HI.
shed=True: the board is used as designed (hardware shed active).  shed=False: the bench forces VIN_OK to 3.3 V, which is the v1 behaviour without any shedding.
The rotor MCU is still not simulated: ROT_EN and the eFuse enables are PWL sources.

Bench: pack and harness behind an ideal source (29.6 V behind 40 mohm + 5 mohm), three V+ rings and three GND rings (15 mohm per ring, one series switch per ring so that a dropout
can open any set of rings), the rotor board netlist (boards/rotor/circuit.py, lumped bank variant) as a subcircuit, servo loads.

Servo loads are RESISTORS that connect at a given time (a stalled DC motor is a resistor: R = supply voltage / stall current), plus a small constant holding current.  An earlier version used
constant-current sinks; those turn a falling rail into a collapse that a real motor would not cause.  Mechanics, thermal behaviour and the servo's own overload protection are not modelled.

Fidelity: contact resistance 15 mohm per ring [assumed, stage 1 placeholder 30 mohm per brush, 2 brushes], no contact noise here (S7 has it), eFuse, buck and hot-swap are the behavioural
models of lib/models/power_ext.lib (no thermal shutdown, no hiccup).  The rotor MCU is not simulated: its outputs (enables) are PWL sources, its load-shedding reaction is an optional
comparator with 100 us delay (shed=True).
"""
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from plant import board, models_text, SOLVER_OPTIONS, K      # noqa: E402
from lib.simrun import run_tran                             # noqa: E402

ROTOR_PORTS = ["VRING", "RS_A", "RS_B", "BUS_A", "BUS_B", "S12A", "S12B", "S6A", "S6B", "EN_12A", "EN_12B", "EN_6A", "EN_6B", "FLT_12A", "FLT_12B", "FLT_6A", "FLT_6B",
               "BUSA_TX", "BUSA_RX", "BUSB_TX", "BUSB_RX", "RS485_TX", "RS485_DE", "RS485_RX", "ROT_EN", "I12_HI", "VIN_OK", "V12", "V6", "V3V3", "VIN_P"]
HOLD = {"S12A": 0.12, "S12B": 0.12, "S6A": 0.02, "S6B": 0.02}          # A, torque enabled and stationary [assumed 0.06 A per STS, 0.02 A per SCS, sizing.py]


def pwl(points):
    return "PWL(" + " ".join(f"{t:.9g} {v:.9g}" for t, v in points) + ")"


def stall_r(net):
    """stall resistance of the servo group that sits on this rail: STS3215 12 V 2.7 A, STS3250 12 V 4.2 A, SCS0009 6 V 0.9 A [repo arms/actuators.json]"""
    return {"W": 12.0 / 2.7, "SL": 12.0 / 4.2, "LK": 6.0 / 0.9}[net]


class Bench:
    def __init__(self, vsup=29.6, r_source=0.045, r_ring=0.015, n_vp=3, n_gnd=3, drops=(), stalls=(), shorts=(), en_t=8e-3, hotswap_ilim=None, shed=True, shed_v=None,
                 lite_bank=True, extra="", probes=(), t_ramp=5e-3, stall_L=0.5e-3, short_L=1e-6, ring_feed=None):
        """drops: list of (t_start, t_len, rings) with rings a tuple of V+ ring indices (1..n_vp) to open (GND rings are never opened).
        stalls: list of (net, kind, t_on, t_off) with kind in {'W','SL','LK'}: a stalled servo as a resistor on net (S12A, S12B, S6A, S6B).
        stall_L: winding inductance in series with each stalled servo [assumed 0.5 mH; the real value is not in the repo], so that the stall current rises with L/R (0.1 to 0.2 ms) as in a real locked rotor; 0 = ideal hard step.
        ring_feed: None, or dict(en_t=..., ilim=10, dvdt=3000, ron=0.015): the power board ring-feed eFuse (EFUSE_DV, as boards/power U10) between the pack and the rings; the source is then a stiff
        pack that is already up (1 ms ramp) and the ring ramps by dV/dt after EN_RING goes high at en_t.
        short_L: inductance of the shorted wiring [assumed 1 uH, about 1 m of harness]; 0 = ideal.
        shorts: list of (net, t_on, t_off, r): a short of resistance r on a rail (S12A..., or 'V12', 'V6', 'V3V3')."""
        mod, (circ, _s) = board("rotor", lite_bank=lite_bank)
        text, libs = circ.spice_subckt("ROTOR_BOARD", ROTOR_PORTS)
        if hotswap_ilim is not None:
            text = re.sub(r"(XU1 [^\n]*? EFUSE(?:_DV)? [^\n]*?)ILIM=[0-9.e+-]+", lambda m: m.group(1) + f"ILIM={hotswap_ilim}", text, count=1)
        # the GND rings are in series with the supply leg (the board GND is node 0): supply seen by the board = vsup - I (r_source + r_ring / n_gnd + r_ring / n_vp)
        if ring_feed:
            rf = dict(en_t=2e-3, ilim=10.0, dvdt=3000.0, ron=0.015)
            rf.update(ring_feed)
            L = ["* rotor board bench with the power-board ring feed", f"Vsup sp 0 PWL(0 0 1e-3 {vsup})", f"Rsrc sp spin {r_source + r_ring / n_gnd}",
                 f"Vfen RING_EN 0 {pwl([(0, 0), (rf['en_t'], 0), (rf['en_t'] + 1e-6, 3.3)])}", f"XFEED spin spx RING_EN 0 FLT_FEED EFUSE_DV ILIM={rf['ilim']} RON={rf['ron']} DVDT={rf['dvdt']}",
                 "Rflt FLT_FEED 0 1e6", ".model SWRING SW(Vt=0.5 Vh=0.05 Ron=1m Roff=1e8)"]
        else:
            L = ["* rotor board bench", f"Vsup sp 0 PWL(0 0 {t_ramp} {vsup})", f"Rsrc sp spx {r_source + r_ring / n_gnd}", ".model SWRING SW(Vt=0.5 Vh=0.05 Ron=1m Roff=1e8)"]
        for i in range(1, n_vp + 1):
            L += [f"Sv{i} spx rv{i} dc{i} 0 SWRING", f"Rcv{i} rv{i} VRING {r_ring - 1e-3}"]
            ev = [d for d in drops if i in d[2]]
            if ev:
                pts = [(0, 1)]
                for (t0, tl, _r) in sorted(ev):
                    pts += [(t0, 1), (t0 + 5e-6, 0), (t0 + tl, 0), (t0 + tl + 5e-6, 1)]
                L.append(f"Vdc{i} dc{i} 0 {pwl(pts)}")
            else:
                L.append(f"Vdc{i} dc{i} 0 DC 1")
        # servo loads
        for nm, a in HOLD.items():
            L.append(f"Bhold{nm} {nm} 0 I = {a}*min(1,max(0,V({nm})/4))")
        for k, (net, kind, t_on, t_off) in enumerate(stalls):
            L += [f".model SWL{k} SW(Vt=0.5 Vh=0.05 Ron=1m Roff=1e9)", f"Vls{k} cs{k} 0 {pwl([(0, 0), (t_on, 0), (t_on + 1e-7, 1), (t_off, 1), (t_off + 1e-7, 0)])}", f"Sls{k} {net} ls{k} cs{k} 0 SWL{k}",
                  (f"Lls{k} ls{k} lm{k} {stall_L}" if stall_L > 0 else f"Vlm{k} ls{k} lm{k} 0"), f"Rls{k} lm{k} 0 {stall_r(kind)}"]
        for k, (net, t_on, t_off, r) in enumerate(shorts):
            L += [f".model SWS{k} SW(Vt=0.5 Vh=0.05 Ron=1m Roff=1e9)", f"Vss{k} ss{k} 0 {pwl([(0, 0), (t_on, 0), (t_on + 1e-7, 1), (t_off, 1), (t_off + 1e-7, 0)])}", f"Sss{k} {net} sh{k} ss{k} 0 SWS{k}",
                  (f"Lss{k} sh{k} sm{k} {short_L}" if short_L > 0 else f"Vsm{k} sh{k} sm{k} 0"), f"Rss{k} sm{k} 0 {r}"]
        # MCU enables: come on at en_t (ROT_EN first).  The hardware shed (VIN_OK AND enable) is part of the board.  shed=False forces VIN_OK high (no shedding, the v1 behaviour).
        L.append(f"Vrot ROT_EN 0 {pwl([(0, 0), (en_t - 1e-3, 0), (en_t - 1e-3 + 1e-5, 3.3)])}")
        for nm in ("EN_12A", "EN_12B", "EN_6A", "EN_6B"):
            L.append(f"Ven{nm} {nm} 0 {pwl([(0, 0), (en_t, 0), (en_t + 1e-5, 3.3)])}")
        if not shed:
            L.append("Vforce_vinok VIN_OK 0 DC 3.3")
        for nm in ("FLT_12A", "FLT_12B", "FLT_6A", "FLT_6B", "BUSA_RX", "BUSB_RX", "RS485_RX", "I12_HI"):
            L.append(f"Rld{nm} {nm} 0 1e6")
        for nm, v in (("BUSA_TX", 3.3), ("BUSB_TX", 3.3), ("RS485_TX", 3.3), ("RS485_DE", 0.0)):
            L.append(f"Vi{nm} {nm} 0 DC {v}")
        L += ["Rb1 BUS_A 0 1e6", "Rb2 BUS_B 0 1e6", "Rrsa RS_A 0 1e6", "Rrsb RS_B 0 1e6"]
        L.append("XR " + " ".join(ROTOR_PORTS) + " ROTOR_BOARD")
        L.append(extra)
        self.deck = models_text(list(libs) + (["power2.lib"] if ring_feed else [])) + "\n" + text + "\n" + "\n".join(L)
        self.options = SOLVER_OPTIONS
        self.outputs = ["v(vring)", "v(vin_p)", "v(v12)", "v(v6)", "v(v3v3)", "v(s12a)", "v(s12b)", "v(s6a)", "v(s6b)", "i(vsup)", "v(flt_12a)", "v(flt_12b)", "v(flt_6a)", "v(flt_6b)",
                        "v(en_12a)", "v(xr.v12_b)"] + list(probes)

    def run(self, t_end, tstep=1e-6, tmax=2e-6, timeout=280.0):
        """Runs the deck.  ngspice's step control is chaotic with these stiff behavioural models: the same circuit can end with 'timestep too small' at one tmax and run on at another.  A run that stops
        before t_end is therefore repeated with other step limits (and the Gear method); the attempt that completed is returned in r['_attempt'] so that nothing is hidden."""
        attempts = [(tmax, "", "as requested"), (20e-6, "", "tmax 20 us"), (20e-6, ".options method=gear itl4=500", "tmax 20 us, Gear"), (tstep / 4, "", "tstep/4"),
                    (50e-6, ".options method=gear itl4=500", "tmax 50 us, Gear")]
        last = None
        for tm, extra, label in attempts:
            try:
                r = run_tran(self.deck, t_end, tstep, self.outputs, tmax=tm, options=self.options + "\n" + extra, timeout=timeout, uic=True)
            except RuntimeError as e:
                last = str(e)[-300:]
                continue
            if r["time"][-1] >= 0.999 * t_end:
                r["_attempt"] = label
                return r
            last = f"stopped at t = {r['time'][-1]:.6g} s ({label})"
        raise RuntimeError("rotor bench did not complete in any attempt: " + str(last))
