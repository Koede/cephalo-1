"""Shared helpers for the avionics sims: paths, flight and sensor board decks built from the same circuit.py that makes the KiCad schematic, pass/fail record, plot style."""
import csv
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
# design2 copy: the flight and sensor boards, lib and models are the UNCHANGED stage 3/4 avionics folder (read only); the power board netlist is the design2 one; results go to this folder's out/
AV = os.path.abspath(os.path.join(HERE, "..", "..", "design", "avionics"))
DESIGN2 = os.path.dirname(HERE)
sys.path.insert(0, AV)
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from lib.simrun import run_tran, run_op        # noqa: E402,F401

OUT = os.path.join(HERE, "out")
os.makedirs(OUT, exist_ok=True)
MODELS = os.path.join(AV, "lib", "models")


def board(name):
    """Return the Circuit object of 'flight' or 'sensor' (the one the KiCad schematic is generated from)."""
    import importlib.util
    spec = importlib.util.spec_from_file_location(f"circ_{name}", os.path.join(AV, "boards", name, "circuit.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.build()[0]


def models(*names):
    return "\n".join(open(os.path.join(MODELS, n)).read() for n in names)


def write_csv(name, header, rows):
    p = os.path.join(OUT, name)
    with open(p, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)
    return p


def record(name, question, criteria, results, notes=""):
    obj = dict(sim=name, question=question, criteria=[dict(text=t, ok=bool(ok)) for t, ok in criteria], results=results,
               passed=bool(all(ok for _, ok in criteria)), notes=notes)
    json.dump(obj, open(os.path.join(OUT, f"{name}.json"), "w"), indent=1, default=float)
    print(f"[{name}] {'PASS' if obj['passed'] else 'FAIL'}")
    for t, ok in criteria:
        print(f"   {'ok  ' if ok else 'FAIL'} {t}")
    for k, v in results.items():
        print(f"   {k} = {v}")
    return obj


def style():
    plt.rcParams.update({"figure.dpi": 110, "axes.grid": True, "grid.alpha": 0.3, "axes.titlesize": 9, "axes.labelsize": 8, "font.size": 8, "legend.fontsize": 7})


def first_cross(t, v, level, rising=True, t0=0.0):
    """First time after t0 at which v crosses level (linear interpolation); nan if never."""
    m = t >= t0
    tt, vv = t[m], v[m]
    s = vv > level if rising else vv < level
    idx = np.where(s[1:] & ~s[:-1])[0] if True else None
    if not rising:
        idx = np.where(s[1:] & ~s[:-1])[0]
    if len(idx) == 0:
        return float("nan")
    k = idx[0]
    return float(tt[k] + (level - vv[k]) * (tt[k + 1] - tt[k]) / (vv[k + 1] - vv[k]))


def merge_models(deck_text, lib_names):
    """Append the blocks (.subckt ... .ends, .model lines) of the given model files to a deck that already has some of them; blocks whose name is already in the deck are skipped."""
    import re
    have = {m.group(1).lower() for m in re.finditer(r"^\.(?:subckt|model)\s+(\S+)", deck_text, re.M | re.I)}
    add = []
    for lb in lib_names:
        txt = open(os.path.join(MODELS, lb)).read()
        cur, buf = None, []
        for ln in txt.splitlines():
            m = re.match(r"^\.(subckt|model)\s+(\S+)", ln, re.I)
            if cur is None and m:
                if m.group(1).lower() == "model":
                    if m.group(2).lower() not in have:
                        add.append(ln)
                        have.add(m.group(2).lower())
                else:
                    cur = m.group(2).lower()
                    buf = [ln]
                continue
            if cur is not None:
                buf.append(ln)
                if re.match(r"^\.ends", ln, re.I):
                    if cur not in have:
                        add += buf
                        have.add(cur)
                    cur, buf = None, []
    return deck_text + "\n* ---- models merged from the avionics folder ----\n" + "\n".join(add) + "\n"


def power_board_deck():
    """The generated SPICE netlist of the power board from the design folder (read only)."""
    p = os.path.join(DESIGN2, "boards", "power", "power_board_only.cir")
    return open(p).read()


def run_ac(deck_body, fstart, fstop, pts_per_dec, save, timeout=120.0):
    """ngspice .ac sweep.  Returns {'freq': array, name: complex array}."""
    import subprocess
    import tempfile
    save = list(save)
    with tempfile.TemporaryDirectory() as td:
        out = os.path.join(td, "out.txt")
        deck = os.path.join(td, "deck.cir")
        cards = [deck_body.rstrip("\n"), f".ac dec {pts_per_dec} {fstart} {fstop}", ".control", "set filetype=ascii", "set wr_vecnames", "option numdgt=9", "run",
                 "wrdata " + out + " " + " ".join(save), "quit", ".endc", ".end"]
        open(deck, "w").write("\n".join(cards) + "\n")
        r = subprocess.run(["ngspice", "-b", deck], capture_output=True, text=True, timeout=timeout)
        if not os.path.exists(out):
            raise RuntimeError("ngspice failed:\n" + r.stdout[-3000:] + r.stderr[-3000:])
        with open(out) as f:
            f.readline()
            data = np.loadtxt(f, ndmin=2)
    res = {"freq": data[:, 0]}
    for i, nm in enumerate(save):
        res[nm.lower()] = data[:, 3 * i + 1] + 1j * data[:, 3 * i + 2] if data.shape[1] >= 3 * len(save) else data[:, 2 * i + 1]
    return res
