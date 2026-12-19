"""Module lock, pogo block, tolerance stack (R3b).  Frame mm, N.  python3 -I lock_calc.py
Every input is tagged: L = looked up (source in mech_iface_spec.md), C = calc, G = guess."""
import numpy as np
rng = np.random.default_rng(1)

# ---- dovetail (from handexo_cad.py, C): slot half width 6.15 at the face z=15.5, 7.65 at the floor z=12.5, 3 mm deep
slope = 1.5 / 3.0                       # run per height
flank_from_vertical = np.degrees(np.arctan(slope))
sin_f = np.sin(np.arctan(slope))        # vertical component of a flank normal

# ---- ball plungers in the module, vertical, pressing on spine lands (2x M3, ball 1.5)
F1, F2, stroke = 1.5, 3.0, 0.8          # TE-CO 69301X01 M3x0.5 L9 standard: 0.34 lb (1.5 N) initial, 0.67 lb (3.0 N) final (L, Zoro listing via search summary); stroke 0.8 (G)
# alternative Madler M3 type R 3.0 / 4.5 N (L, Bernard Sanders listing) gives a pull 3 N higher at the same ramp: not used
p_free = 0.9                            # ball protrusion below the module underside before touching land (G, set by thread depth)
lift = 0.4                              # module underside floats 0.4 above the land (undercut contact) (C from CAD dovetail)
groove_d = 0.35                         # detent groove depth in the land (design)
n_pl = 2

def plunger_force(c):                   # c = compression of the plunger (mm)
    return np.where(c <= 0, 0.0, F1 + (F2 - F1) * np.clip(c, 0, stroke) / stroke)

def release_force(phi_deg, N=20000, g_pogo=None):
    """Pull force with the gate pressed (extraction) and push force to insert, Monte Carlo over tolerances."""
    phi = np.radians(phi_deg)
    p = rng.normal(p_free, 0.08, N)                         # protrusion tol (G)
    lf = rng.normal(lift, 0.08, N)                          # lift tol (G)
    kscale = rng.normal(1.0, 0.15, N)                       # plunger force tol +-15 % sigma (G)
    d = rng.normal(groove_d, 0.05, N)
    mu_b = rng.uniform(0.15, 0.40, N)                       # ball on PETG land (G)
    mu_d = rng.uniform(0.15, 0.40, N)                       # PETG on PETG dovetail (G)
    c_flat = p - lf
    Nv = n_pl * plunger_force(c_flat) * kscale              # vertical load of both plungers at the groove lip
    ramp = (np.tan(phi) + mu_b) / (1 - mu_b * np.tan(phi))
    F_det = Nv * ramp
    N_flank_total = Nv / sin_f                              # sum of both flank normals (vertical preload carried by wedge flanks)
    F_dove = mu_d * N_flank_total
    # pogo eject force (forward), see pogo_block()
    F_pg = pogo_total(rng, N)
    pull = F_det + F_dove - F_pg                            # gate pressed, pulling the module forward off
    push = F_det + F_dove + F_pg                            # installing (pushing rearward)
    return pull, push, Nv, F_det, F_dove, F_pg

# ---- pogo block: 6 axial pogos in the rear stop block, pads on the module rear face
# Mill-Max 0906-3: 25 g initial, 60 g at working travel 0.71 mm, max stroke 1.40 mm (L, distributor/search summaries)
Fi, Fw, tw, smax = 0.245, 0.589, 0.711, 1.397
pad_depth = dict(GND=0.0, V3=0.15, ID=0.15, DET=0.15, Mp=0.3, Mm=0.3)     # pad surface depth behind the module datum face (design)
free_prot = 1.40                                         # free tip protrusion beyond the stop face (G = stroke)
gap_nom, gap_sd = 0.40, 0.10                             # module datum face to stop face: nominal, sigma (C from stack below)

def pogo_force(c):
    c = np.asarray(c)
    return np.where(c <= 0, 0.0, Fi + (Fw - Fi) * np.minimum(c, smax) / tw)

def pogo_total(rng_, N):
    g = rng_.normal(gap_nom, gap_sd, N)
    sc = rng_.normal(1.0, 0.15, N)
    tot = 0
    for k, P in pad_depth.items():
        tot = tot + pogo_force(free_prot - g - P) * sc
    return tot

if __name__ == "__main__":
    print("dovetail flank %.1f deg from vertical; vertical share of a flank normal %.3f" % (flank_from_vertical, sin_f))
    print("\n== pogo geometry at nominal gap %.2f mm ==" % gap_nom)
    for k, P in pad_depth.items():
        c = free_prot - gap_nom - P
        print("  %-4s pad depth %.1f  compression %.2f mm (gap 0: %.2f, gap 0.75: %.2f)  force %.2f N" % (k, P, c, free_prot - 0 - P, free_prot - 0.75 - P, float(pogo_force(c))))
    tot = sum(float(pogo_force(free_prot - gap_nom - P)) for P in pad_depth.values())
    print("  total eject force at nominal gap %.2f N" % tot)
    # stack of the gap (rear stop face to module datum face), worst case and RSS
    tols = dict(rear_block_face_to_groove=0.10, module_rear_face_to_plunger_bore=0.10, groove_position=0.05, equilibrium_shift=0.05)
    wc = sum(tols.values()); rss = np.sqrt(sum(v * v for v in tols.values()))
    print("\n== gap stack: worst case +-%.2f, RSS %.3f mm (pogo sigma used %.2f) ==" % (wc, rss, gap_sd))
    print("  worst-case gap range %.2f .. %.2f -> pogo compression min %.2f (M+/M-), max %.2f (GND) of %.2f mm stroke" %
          (max(gap_nom - wc, 0), gap_nom + wc, free_prot - (gap_nom + wc) - pad_depth['Mp'], free_prot - max(gap_nom - wc, 0) - pad_depth['GND'], smax))
    print("\n== release force vs ramp angle (gate pressed; target pull 3..10 N) ==")
    for phi in (15, 20, 25, 30, 35, 40):
        pull, push, Nv, Fd, Fdv, Fp = release_force(phi)
        ok = np.mean((pull >= 3) & (pull <= 10))
        print("  phi %2d deg: pull mean %.1f (p5 %.1f, p95 %.1f) N, in 3..10 N: %3.0f %%;  insert push mean %.1f p95 %.1f N;  detent %.1f dovetail %.1f pogo %.1f N" %
              (phi, pull.mean(), np.percentile(pull, 5), np.percentile(pull, 95), 100 * ok, push.mean(), np.percentile(push, 95), Fd.mean(), Fdv.mean(), Fp.mean()))
    PHI = 35
    pull, push, Nv, Fd, Fdv, Fp = release_force(PHI)
    hold = (Fd + Fdv) / Fp
    print("\nstatic hold without the gate: (detent + dovetail friction) / pogo eject: mean %.2f, p1 %.2f, fraction below 1.0: %.2f %%" % (hold.mean(), np.percentile(hold, 1), 100 * np.mean(hold < 1)))
    print("chosen ramp %d deg: vertical plunger load both %.1f N; groove half width at the lip %.2f mm" % (PHI, Nv.mean(), groove_d / np.tan(np.radians(PHI))))
    # ---- stop and gate loads
    rear_area = 77.0      # mm2 contact on the rear stop face (module face minus the pad pocket), C from the part description
    print("\nrear stop bearing at 90 N: %.2f MPa (PETG Z design 13.4 MPa, L bom_verified S19 V5.2)" % (90 / rear_area))
    gate_area = 4.0 * 1.8
    for F in (40, 90):
        print("gate tooth bearing at %d N on %.1f mm2: %.1f MPa" % (F, gate_area, F / gate_area))
    # tooth shear: stainless strip 2.0 x 4.0 section, cantilever 1.8 high load at 40 N
    b, h, L = 4.0, 2.0, 1.8
    print("tooth bending stress at 40 N, arm 1.8 mm: %.0f MPa (stainless yield ~200+ MPa, G)" % (6 * 40 * L / (b * h * h)))
    # ---- electrical on the pogo block
    print("\n== pins ==")
    Rc = 0.040 + 0.005          # 0906-1 sheet 40 mOhm max (L search summary) + pad 5 mOhm (G)
    pins = [("P1 GND", 0.10, "return of 3V3 loads (laser 35 mA + logic)"), ("P2 3V3", 0.10, "laser 10-35 mA, module logic"), ("P3 ID 1-wire", 0.005, "signal"),
            ("P4 DET", 0.005, "signal"), ("P5 M+", 1.10, "motor, 1.1 A cap; 1.35 A chop; 1.6 A stall"), ("P6 M-", 1.10, "motor return")]
    for n, I, note in pins:
        print("  %-13s %.3f A nominal -> drop %.1f mV, heat %.0f mW  (%s)" % (n, I, I * Rc * 1e3, I * I * Rc * 1e3, note))
    for I in (1.35, 1.6):
        print("  motor pin at %.2f A: drop %.0f mV per pin, pair %.0f mV, %.0f mW per pin; load on 2 A catalog rating %.0f %%" % (I, I * Rc * 1e3, 2 * I * Rc * 1e3, I * I * Rc * 1e3, 100 * I / 2.0))
    pitch, pad_w = 2.54, 2.0
    print("  pad pitch %.2f, pad width %.1f -> edge gap (creepage on the board face) %.2f mm vs IPC-2221 0-15 V external 0.1 mm: x%.1f" % (pitch, pad_w, pitch - pad_w, (pitch - pad_w) / 0.1))
    print("  pogo plunger 1.067, pad tip margin each side %.2f mm vs lateral stack +-(0.15 dovetail + 0.2 block) = 0.35" % (pad_w / 2 - 1.067 / 2))
