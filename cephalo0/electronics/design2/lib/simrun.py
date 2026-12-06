"""Run ngspice in batch mode (separate process) and return vectors as numpy arrays.  Used by the tests."""
from __future__ import annotations
import os, subprocess, tempfile
from typing import Dict, Iterable, List, Optional
import numpy as np


def run_tran(deck_body: str, tstop: float, tstep: float, save: Iterable[str], tmax: Optional[float] = None,
             uic: bool = False, timeout: float = 280.0, extra_ctl: str = "", options: str = "") -> Dict[str, np.ndarray]:
    """deck_body: SPICE text WITHOUT .tran/.end.  save: vector names like 'v(out)', 'i(vsrc)'.
    Returns {'time': array, name: array ...} (all on the simulator's own time points)."""
    save = list(save)
    with tempfile.TemporaryDirectory() as td:
        out = os.path.join(td, "out.txt")
        deck = os.path.join(td, "deck.cir")
        tm = f" {tmax:.6g}" if tmax else ""
        cards = [deck_body.rstrip("\n"), options,
                 f".tran {tstep:.6g} {tstop:.6g} 0{tm}" + (" uic" if uic else ""),
                 ".control", "set filetype=ascii", "set wr_vecnames", "option numdgt=9",
                 extra_ctl, "run", "wrdata " + out + " " + " ".join(save), "quit", ".endc", ".end"]
        with open(deck, "w") as f:
            f.write("\n".join(cards) + "\n")
        r = subprocess.run(["ngspice", "-b", deck], capture_output=True, text=True, timeout=timeout)
        if not os.path.exists(out):
            raise RuntimeError("ngspice failed:\n" + r.stdout[-3000:] + r.stderr[-3000:])
        with open(out) as f:
            hdr = f.readline().split()
            data = np.loadtxt(f, ndmin=2)
    res = {"time": data[:, 0]}
    for i, nm in enumerate(save):
        res[nm.lower()] = data[:, 2 * i + 1]
    return res


def run_op(deck_body: str, save: Iterable[str], timeout: float = 120.0) -> Dict[str, float]:
    save = list(save)
    with tempfile.TemporaryDirectory() as td:
        out = os.path.join(td, "out.txt")
        deck = os.path.join(td, "deck.cir")
        cards = [deck_body.rstrip("\n"), ".control", "set filetype=ascii", "set wr_vecnames", "option numdgt=9", "op",
                 "wrdata " + out + " " + " ".join(save), "quit", ".endc", ".end"]
        with open(deck, "w") as f:
            f.write("\n".join(cards) + "\n")
        r = subprocess.run(["ngspice", "-b", deck], capture_output=True, text=True, timeout=timeout)
        if not os.path.exists(out):
            raise RuntimeError("ngspice failed:\n" + r.stdout[-3000:] + r.stderr[-3000:])
        with open(out) as f:
            f.readline()
            data = np.loadtxt(f, ndmin=2)
    return {nm.lower(): float(data[0, 2 * i + 1]) for i, nm in enumerate(save)}


def interp(res: Dict[str, np.ndarray], name: str, t) -> np.ndarray:
    return np.interp(t, res["time"], res[name.lower()])


def window(res: Dict[str, np.ndarray], name: str, t0: float, t1: float) -> np.ndarray:
    m = (res["time"] >= t0) & (res["time"] <= t1)
    return res[name.lower()][m]
