"""Independent hover-endurance check of the Cephalo-0 8S 2.7 Ah pack (reviewer).  Constant bus power, cell OCV table of the repo,
pack resistance R, usable capacity fraction, landing when the loaded pack voltage falls to V_land.
Compares: engineer's 1255 W (body2) / 1363 W (body3) against vendor RO80 motor numbers (R_LL 120 mohm, Kt 0.087 [web]) and a hot winding.
Run: python3 rev_hover_time.py"""
import numpy as np, json
OCV = [(0.0, 3.00), (0.02, 3.30), (0.10, 3.52), (0.25, 3.65), (0.50, 3.80), (0.75, 3.98), (0.90, 4.10), (1.0, 4.20)]
def ocv(s):
    s = min(max(s, 0), 1)
    for (a, va), (b, vb) in zip(OCV[:-1], OCV[1:]):
        if s <= b: return va + (vb - va) * (s - a) / (b - a)
def flight(P, R, cap_ah=2.7, frac=1.0, soc0=1.0, V_land=27.0, dt=0.05, ns=8):
    soc = soc0; t = 0.0; Q = cap_ah * 3600 * frac
    while t < 600:
        v = ns * ocv(soc)
        # constant power P at the pack terminals: solve I from v*I - R I^2 = P
        disc = v * v - 4 * R * P
        if disc <= 0: return t, soc, np.nan
        I = (v - np.sqrt(disc)) / (2 * R)
        vt = v - I * R
        if vt < V_land: return t, soc, vt
        soc -= I * dt / Q; t += dt
    return t, soc, vt
# engineer's value check: body2 P = 1255 W, R 40 mohm, usable 80 percent? the notes use 63.9 Wh usable = 80 percent of 79.9 Wh
rows = []
def run(label, P, R, frac, soc0=1.0, vland=27.0):
    t, soc, v = flight(P, R, frac=1.0, soc0=soc0, V_land=vland)
    rows.append(dict(case=label, P=P, R=R, cap_frac=frac, soc0=soc0, V_land=vland, t_min=t / 60, soc_end=soc, v_end=v))
    print(f"{label:70s} P {P:6.0f} W R {R*1e3:3.0f} mohm cap {frac:4.2f} -> {t/60:5.2f} min  (end SOC {soc:.2f}, V {v:.1f})")
# capacity fraction handled by shrinking Q
def run2(label, P, R, frac, vland=27.0):
    t, soc, v = flight(P, R, cap_ah=2.7 * frac, V_land=vland)
    rows.append(dict(case=label, P=P, R=R, cap_frac=frac, V_land=vland, t_min=t / 60, soc_end=soc, v_end=v))
    print(f"{label:70s} P {P:6.0f} W R {R*1e3:3.0f} mohm cap {frac:4.2f} -> {t/60:5.2f} min (end SOC {soc:.2f}, V {v:.1f})")
run2("body2 numbers, land at 27 V, full 2.7 Ah", 1255, 0.040, 1.0)
run2("body2 numbers, 85 percent of rated capacity", 1255, 0.040, 0.85)
run2("body2 numbers, pack 60 mohm", 1255, 0.060, 1.0)
run2("body2 numbers, pack 60 mohm, 85 percent", 1255, 0.060, 0.85)
# vendor motor copper
for T in (2.74, 2.83):
    for Kt in (0.0788, 0.087):
        for Rph, lab in ((0.0425, "design 42.5 mohm"), (0.060, "vendor 60 mohm (R_LL 120 /2)"), (0.060 * (1 + 0.00393 * 75), "vendor, winding 100 C")):
            Pcu = 1.5 * Rph * (T / Kt) ** 2
            print(f"  T {T} N m Kt {Kt}: {lab:32s} copper per motor {Pcu:6.1f} W")
# effect on bus power: add (vendor - design) copper for two motors, at body2 T = 2.74, Kt 0.0788 (the design's own Kt)
for Rph in (0.060, 0.060 * (1 + 0.00393 * 75)):
    d = 2 * 1.5 * (Rph - 0.0425) * (2.74 / 0.0788) ** 2
    run2(f"body2 + extra copper {d:.0f} W (R_ph {Rph*1e3:.0f} mohm), pack 40 mohm", 1255 + d / 0.95, 0.040, 1.0)
    run2(f"body2 + extra copper {d:.0f} W, pack 60 mohm, 85 percent", 1255 + d / 0.95, 0.060, 0.85)
json.dump(rows, open("/home/user/cephalo-1/cephalo0/review_mech_elec/rev_hover_time.json", "w"), indent=1, default=float)
