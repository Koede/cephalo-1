import os
import numpy as np
from lib.simrun import run_tran, run_op, window
MODEL_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "lib", "models")


def lib(*names):
    return "\n".join(open(os.path.join(MODEL_DIR, n)).read() for n in names)


def deck(title, libs, body):
    return f"* {title}\n" + lib(*libs) + "\n" + body + "\n"


def at(res, name, t):
    return float(np.interp(t, res["time"], res[name.lower()]))


def rel(a, b):
    return abs(a - b) / max(abs(b), 1e-30)
