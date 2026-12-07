"""Time from the 27.04 V hardware under-voltage warning to the 22.4 V BMS trip at constant hover power (reviewer).
Own constant-power pack model with the repo cell OCV table; varies pack resistance, capacity, cold pack (resistance x2, capacity x0.9 [assumed]),
and the load (1255 W body2, 1363 W body3).  Compares with design2 (31, 42, 58, 76 s for 30, 40, 50, 60 mohm).
Run: python3 rev_uv_warning.py"""
import numpy as np, json
from rev_hover_time import ocv
def t_warn_to_trip(P, R, capf=1.0, Vw=27.04, Vt=22.4, ns=8, dt=0.02):
    soc = 1.0; Q = 2.7 * 3600 * capf; t = 0; tw = None
    while t < 900:
        v = ns * ocv(soc); disc = v * v - 4 * R * P
        if disc <= 0: return tw, t, "collapse"
        I = (v - np.sqrt(disc)) / (2 * R); vt = v - I * R
        if tw is None and vt <= Vw: tw = t
        if vt <= Vt: return tw, t, "trip"
        soc -= I * dt / Q; t += dt
    return tw, t, "none"
rows = []
for P in (1255, 1363):
    for capf, lab in ((1.0, "new"), (0.85, "85 pct capacity")):
        for R in (0.030, 0.040, 0.050, 0.060, 0.080):
            tw, tt, how = t_warn_to_trip(P, R, capf)
            gap = None if tw is None else tt - tw
            rows.append(dict(P=P, cap=capf, R=R, t_warn=tw, t_trip=tt, gap=gap, how=how))
            print(f"P {P} W, {lab:16s}, R {R*1e3:3.0f} mohm: warn at {tw if tw is None else round(tw):>4} s, trip at {round(tt):>4} s ({how}); warning to trip {gap if gap is None else round(gap)} s")
json.dump(rows, open("rev_uv_warning.json", "w"), indent=1, default=float)
