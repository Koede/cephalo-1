"""Shared helpers for the sims/ scripts: output folder, csv writer, plot style, pass/fail record."""
import csv
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
DESIGN = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, DESIGN)
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

OUT = os.path.join(HERE, "out")
os.makedirs(OUT, exist_ok=True)


def write_csv(name, header, rows):
    p = os.path.join(OUT, name)
    with open(p, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)
    return p


def record(name, question, criteria, results, passed, notes=""):
    """results: dict of numbers; criteria: list of (text, bool).  Writes out/<name>.json and prints a summary."""
    obj = dict(sim=name, question=question, criteria=[dict(text=t, ok=bool(ok)) for t, ok in criteria], results=results, passed=bool(all(ok for _, ok in criteria)), notes=notes)
    json.dump(obj, open(os.path.join(OUT, f"{name}.json"), "w"), indent=1, default=float)
    print(f"[{name}] {'PASS' if obj['passed'] else 'FAIL'}")
    for t, ok in criteria:
        print(f"   {'ok  ' if ok else 'FAIL'} {t}")
    for k, v in results.items():
        print(f"   {k} = {v}")
    return obj


def style():
    plt.rcParams.update({"figure.dpi": 110, "axes.grid": True, "grid.alpha": 0.3, "axes.titlesize": 9, "axes.labelsize": 8, "font.size": 8, "legend.fontsize": 7})
