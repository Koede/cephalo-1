"""Wrap mechanism (R3b): 2.2 g servo -> crank + rod -> one moving TPU petal (radial) that presses the finger against a fixed ulnar TPU wall.
mm, N, N*m.  python3 -I wrap_calc.py     Tags: L looked up, C calc, G guess."""
import numpy as np
rng = np.random.default_rng(2)
# --- servo: L HobbyKing 2.2 g single chip digital, 0.095 kg*cm at 3.7 V (bom_verified.md S6; no maker datasheet found)
M_servo = 0.095 * 9.80665 * 0.01
print("servo stall torque %.4f N*m (%.2f N at a 10 mm arm); supply 3.7 V" % (M_servo, M_servo / 0.010))
# --- petal: TPU 95A cantilever, width b along x = contact length, thickness t along y, beam length Lp along z.  Modulus is a guess.
E_tpu, b, t, Lp = 26.0, 14.0, 1.8, 10.0
k_p = 3 * E_tpu * (b * t ** 3 / 12) / Lp ** 3                    # N/mm at the free end
arm_pad, arm_link = 5.0, 6.0                                      # mm above the petal root: pad centre, link pin
k_t = 0.028 * 150 / 6.0                                           # fingertip tissue, C from hand_data.md (28 kPa, 150 mm2, 6 mm)
k_eff = k_p * k_t / (k_p + k_t)
print("petal %gx%gx%g TPU: k_p %.2f N/mm (E %g MPa, G); tissue %.2f N/mm (C); series %.2f N/mm" % (b, t, Lp, k_p, E_tpu, k_t, k_eff))
# --- crank: servo shaft S = (y, z) with the horn pointing up (+z) at mid travel, so the rod (nearly along y) is perpendicular to the horn arm.
r_h, l, Sy, Sz = 8.0, 7.0, 17.7, -8.0
S = np.array([Sy, Sz]); Pz = 0.0
g0, F_t = 1.5, 1.0
flex, tis = F_t / k_p, F_t / k_t
stroke = g0 + flex
P_open_y = 12.4
print("target %.1f N: open gap %.1f + petal flex %.1f = pin stroke %.1f mm; tissue compresses %.1f mm" % (F_t, g0, flex, stroke, tis))
def pin_y(psi):                                   # horn angle psi from +z toward -y (deg) -> petal pin y
    T = S + r_h * np.array([-np.sin(np.radians(psi)), np.cos(np.radians(psi))])
    return T[0] - np.sqrt(l ** 2 - (T[1] - Pz) ** 2), T
psis = np.linspace(-40, 40, 8001)
ys = np.array([pin_y(p)[0] for p in psis])
p_open = psis[np.argmin(abs(ys - P_open_y))]; p_closed = psis[np.argmin(abs(ys - (P_open_y - stroke)))]
print("crank: servo shaft y %.1f z %.1f, horn r %.0f, rod %.0f; horn %.1f deg (open) -> %.1f deg (closed): sweep %.1f deg" % (Sy, Sz, r_h, l, p_open, p_closed, abs(p_closed - p_open)))
y1, T1 = pin_y(p_closed); Pc = np.array([y1, Pz])
rod = (T1 - Pc) / np.linalg.norm(T1 - Pc); arm = T1 - S
lever = abs(arm[0] * rod[1] - arm[1] * rod[0])
eta = 0.8
F_rod = eta * M_servo / (lever / 1000); F_y = F_rod * abs(rod[0]); F_pad = F_y * arm_link / arm_pad
print("servo stall at the closed end: rod lever %.1f mm -> rod force %.2f N, y component %.2f N, pad force %.2f N (eta %.1f guess; arm ratio %g/%g)" % (lever, F_rod, F_y, F_pad, eta, arm_link, arm_pad))
N = 20000
dw = rng.normal(0, 0.3, N); dang = rng.normal(0, 2.0, N); kk = rng.normal(1, 0.15, N)
pin_err = np.radians(dang) * r_h * 0.9
Fv = np.minimum(k_eff * kk * (flex + tis - dw + pin_err), F_pad)
print("commanded for %.1f N; width +-0.3 mm, horn +-2 deg, k +-15%%: mean %.2f p5 %.2f p95 %.2f N; inside 0.8..1.6 N: %.0f %%" % (F_t, Fv.mean(), np.percentile(Fv, 5), np.percentile(Fv, 95), 100 * np.mean((Fv >= .8) & (Fv <= 1.6))))
print("finger 1.0 mm wider than set (swelling, G): force %.2f N, capped by the servo at %.2f N" % (min(k_eff * (flex + tis + 1.0), F_pad), F_pad))
print("back-drive: petal return force %.2f N on lever %.1f mm = %.4f N*m vs servo gear friction (unknown; if 20 %% of stall = %.4f N*m): bench-test" % (F_t, lever, F_t * lever / 1000, 0.2 * M_servo))
A_p = 14 * 10
print("pad pressure at %.1f N on %d mm2: %.1f kPa (8 kPa project limit has no source; capillary 4.3 kPa, G)" % (F_t, A_p, F_t / A_p * 1e3))
for mu_s in (0.4, 0.8):
    print("hand pull-out, power dead, petal closed: %.1f N x skin friction %.1f x 2 faces = %.1f N (G friction)" % (F_t, mu_s, 2 * F_t * mu_s))
print("FSR 400: active 5.08 mm, 0.2 N actuation, to 20 N family range (L, Interlink FSR 400 series via search summary); 10 k to 3.3 V divider; trigger at 3 N pad force")
