"""roll r3: size an internal pendulum roll drive for the closed Cephalo-3 ball.  [calc]  planar, rolling without slipping, flat floor or slope.
Ball: shell + everything fixed to it (mass M - mp, inertia k (M - mp) R^2 about the centre, k = 0.4 .. 0.67), pendulum bob mp at lever l below the centre, motor torque between shell and pendulum.
Quasi-static: sin(alpha_max) = mp l / (M R) (pendulum horizontal).  Quasi-static flat-floor acceleration with the pendulum held at absolute angle phi: a = g mp l sin(phi) / (R ((k+1)(M-mp) + mp))."""
import numpy as np, json, os, math
g = 9.81; R = 0.150
def accel_peak(M, mp, l, phi_deg, k):
    """quasi-static acceleration with the pendulum held at absolute angle phi from the vertical (the motor counter-rotates it against the shell).
    Torque about the contact point = mp g l sin(phi); inertia about the contact point = (M - mp)(1 + k) R^2 + mp R^2 (the bob only translates with the centre)."""
    p = math.radians(phi_deg); Ms = M - mp
    return mp * g * l * math.sin(p) / (R * (Ms * (1 + k) + mp))                                   # a [m/s2]
rows = []
for M in (3.0, 4.0, 5.0):
    for mp in (0.531, 1.0, 1.5):
        for l in (0.07, 0.095):
            s = mp * l / (M * R); amax = max(accel_peak(M, mp, l, ph, 0.5) for ph in range(5, 90))
            rows.append(dict(M=M, mp=mp, l=l, cg_below_centre_mm=1e3 * mp * l / M, slope_max_deg=math.degrees(math.asin(min(1, s))), a_peak_flat_mps2=amax,
                             a_at_40deg=accel_peak(M, mp, l, 40, 0.5), a_k04=accel_peak(M, mp, l, 40, 0.4), a_k067=accel_peak(M, mp, l, 40, 0.67),
                             holding_torque_40deg_Nm=mp * g * l * math.sin(math.radians(40)), holding_torque_90deg_Nm=mp * g * l,
                             extra_mass_if_added_kg=max(0.0, mp - 0.531)))
for r in rows: print({k_: round(v, 3) if isinstance(v, float) else v for k_, v in r.items()})
# the existing 0.44 kg moving-mass pack, +-30 mm, as a roll drive [repo: flight/cephalo0-flight.md]
mm = dict(m=0.44, travel=0.030, M=4.0); mm["cg_shift_mm"] = 1e3 * mm["m"] * mm["travel"] / mm["M"]; mm["tilt_deg_if_cg_30mm_below"] = math.degrees(math.atan(mm["cg_shift_mm"] / 30.0))
print("moving-mass pack:", mm)
os.makedirs(os.path.dirname(os.path.abspath(__file__)) + "/results", exist_ok=True)
json.dump(dict(rows=rows, moving_mass=mm), open(os.path.dirname(os.path.abspath(__file__)) + "/results/r3_sizing.json", "w"), indent=1)
