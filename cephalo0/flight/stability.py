"""Open-loop stability about hover, no steering input: linearise rigid.Vehicle (central differences of the full blade-element model),
eigenvalues, and what the centre of gravity height and the net rotor spin momentum do.  python3 stability.py  (about 1 minute)
Writes stability_out.txt, stability.json, stability_cg.png."""
import sys, os, json, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import rigid, params as PR

def lat_sub(A):
    """Lateral (roll) sub-system: states y, phi, v, p  and the longitudinal (pitch) x, theta, u, q (identical by symmetry up to gyro coupling)."""
    return A

def eig_table(A, tol=1e-6):
    w, v = np.linalg.eig(A)
    idx = np.argsort(-w.real)
    rows = []
    for i in idx:
        lam = w[i]
        if abs(lam) < 1e-3: continue
        # dominant states of the eigenvector
        vec = np.abs(v[:, i]) / (np.abs(v[:, i]).max())
        dom = [rigid.NAMES[j] for j in np.argsort(-vec)[:3]]
        rows.append((lam, dom))
    return rows

def fmt(lam):
    if abs(lam.imag) < 1e-6: return f"{lam.real:+8.3f}"
    return f"{lam.real:+8.3f} {lam.imag:+8.3f}j"

def run(label, V, out):
    A, B, f0 = V.jacobian(z=5.0)
    rows = eig_table(A)
    out.append(f"--- {label}: z_cg {V.z_cg*1e3:.0f} mm (rotor A plane {(PR.Z_A-V.z_cg)*1e3:+.0f} mm, B {(PR.Z_B-V.z_cg)*1e3:+.0f} mm from the CG), net spin momentum h = {V.h0:+.3f} N m s, I_t {V.I_t:.4f} kg m2")
    for lam, dom in rows:
        if lam.imag < -1e-9: continue
        extra = ""
        if abs(lam.imag) > 1e-6:
            extra = f"  f {abs(lam.imag)/2/math.pi:5.2f} Hz, " + (f"doubling time {math.log(2)/lam.real:6.2f} s" if lam.real > 0 else f"damped, time const {-1/lam.real:6.2f} s")
        else:
            extra = ("  doubling time %6.2f s" % (math.log(2) / lam.real)) if lam.real > 1e-6 else ("  time const %6.3f s" % (-1 / lam.real))
        out.append(f"   {fmt(lam):>22s}  [{', '.join(dom)}] {extra}")
    return A, rows

if __name__ == "__main__":
    out = []
    res = {}
    V0 = rigid.Vehicle(ballast_h0=True)
    A, rows = run("design (h = 0 by ballast)", V0, out)
    # derivatives of interest
    iu, iq, ip, iph, ith, iv = 6, 10, 9, 5, 4, 7
    d = dict(Mu=A[iq, iu], Mq=A[iq, iq], Xu=A[iu, iu], Xq=A[iu, iq], Lv=A[ip, iv], Lp=A[ip, ip], Mv_cross=A[iq, iv], Mp_cross=A[iq, ip], Mtheta=A[iq, ith], Mphi=A[iq, iph],
             Mw=A[iq, 8], Zw=A[8, 8], Yr=A[7, 11], Nr=A[11, 11], dTdOmA=None)
    out.append("derivatives about hover per unit state (SI): " + ", ".join(f"{k} {v:+.4g}" for k, v in d.items() if v is not None))
    res["derivs"] = d
    V1 = rigid.Vehicle(ballast_h0=False)
    run("as built from the mass list (no ballast), h nonzero", V1, out)
    # CG height sweep
    sweep = []
    out.append("")
    out.append("CG height sweep (rotor A plane z=-78 mm, rotor B plane z=-21 mm, in the 300 mm ball whose centre is z=0), h = 0:")
    out.append(f"{'z_cg mm':>8s} {'A->CG mm':>9s} {'B->CG mm':>9s} {'max Re(lambda)':>15s} {'pitch/roll modes (Re, Im)':>40s}")
    for zc in (-0.130, -0.100, -0.080, -0.060, -0.040, -0.020, 0.0, 0.03):
        V = rigid.Vehicle(ballast_h0=True, z_cg=zc)
        A_, _, _ = V.jacobian(z=5.0)
        w = np.linalg.eigvals(A_)
        w = w[np.abs(w) > 1e-3]
        wc = w[(w.imag > 1e-6)]
        top = w[np.argmax(w.real)]
        # attitude/translation modes: all eigenvalues except rotor speeds and heave
        mods = sorted([x for x in w if abs(x.imag) > 1e-6 and x.imag > 0], key=lambda x: -x.real)[:2]
        sweep.append(dict(z_cg=zc, maxre=float(top.real), modes=[[float(m.real), float(m.imag)] for m in mods]))
        out.append(f"{zc*1e3:8.0f} {(PR.Z_A-zc)*1e3:9.0f} {(PR.Z_B-zc)*1e3:9.0f} {top.real:15.3f} " + "   ".join(f"({m.real:+.2f}, {m.imag:+.2f})" for m in mods))
    res["cg_sweep"] = sweep
    # net spin momentum sweep: ballast to h = h_set
    out.append("")
    out.append("net spin momentum h = I_A OmA - I_B OmB (N m s) at the design CG:")
    hs = []
    for hset in (0.0, 0.25, 0.5, 1.0, 2.0):
        V = rigid.Vehicle(ballast_h0=True)
        V.I_B = (V.I_A * V.OmA0 - hset) / V.OmB0
        A_, _, _ = V.jacobian(z=5.0)
        w = np.linalg.eigvals(A_); w = w[np.abs(w) > 1e-3]
        mods = sorted([x for x in w if x.imag > 1e-6], key=lambda x: -x.real)[:3]
        nut = hset / V.I_t
        hs.append(dict(h=hset, nutation_rad_s=nut, modes=[[float(m.real), float(m.imag)] for m in mods]))
        out.append(f"   h {hset:4.2f}: nutation h/I_t = {nut:5.2f} rad/s ({nut/2/math.pi:4.2f} Hz);  top modes " + "  ".join(f"({m.real:+.2f}, {m.imag:+.2f}j)" for m in mods))
    res["h_sweep"] = hs
    txt = "\n".join(out); print(txt)
    open(os.path.join(HERE, "stability_out.txt"), "w").write(txt + "\n")
    json.dump(res, open(os.path.join(HERE, "stability.json"), "w"), indent=1, default=float)
