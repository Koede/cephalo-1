"""Compiled 500 Hz controller step (numba): wanted body wrench -> hoof forces -> joint torques inside the motor envelope."""
import numpy as np
from math import sin, cos, atan2, sqrt, acos, pi
from numba import njit
D = pi / 180


@njit(cache=True, fastmath=True)
def ik(g, x, y, z, fold):
    # g: piv(3) a(3) L1 L2 L3 L4 c abd_max q0lo q0hi q1lo q1hi
    tx = x - g[0] - g[3]; ty = y - g[1] - g[4]; tz = z - g[2] - g[5]; ay = g[4]; az = g[5]; L1, L2, L3, L4, c = g[6], g[7], g[8], g[9], g[10]
    Pz = az - sqrt(max(ty * ty + tz * tz - ay * ay, 1e-6)); abd = (atan2(tz, ty) - atan2(Pz - az, -ay) + pi) % (2 * pi) - pi
    Ax = -L3 * sin(c) - L4 * sin(c + fold); Az = -L1 - L3 * cos(c) - L4 * cos(c + fold); a = sqrt(Ax * Ax + Az * Az); al = atan2(-Ax, -Az); rho = sqrt(tx * tx + Pz * Pz); be = atan2(-tx, -Pz)
    ga = acos(min(1., max(-1., (rho * rho + a * a - L2 * L2) / (2 * rho * a)))); bb = 1e9; b0 = b1 = 0.
    for k in range(2):
        gg = ga if k == 0 else -ga; q0 = (al - be - gg + pi) % (2 * pi) - pi; vx = tx + a * sin(al - q0); vz = Pz + a * cos(al - q0); q1 = (atan2(-vx, -vz) + q0 + pi) % (2 * pi) - pi
        bad = max(g[14] - q1, 0) + max(q1 - g[15], 0) + max(g[12] - q0, 0) + max(q0 - g[13], 0)
        if bad < bb: bb, b0, b1 = bad, q0, q1
    return min(g[11], max(-g[11], abd)), min(g[13], max(g[12], b0)), min(g[15], max(g[14], b1))


@njit(cache=True, fastmath=True)
def nn(H, g, x, sweeps):
    """min 1/2 x'Hx - g'x, x >= 0: cyclic coordinate descent, warm started."""
    n = len(g)
    for s in range(sweeps):
        ch = 0.0
        for i in range(n):
            r = g[i]
            for k in range(n): r -= H[i, k] * x[k]
            v = x[i] + r / H[i, i]
            if v < 0: v = 0.
            dx = v - x[i]
            if dx != 0.: x[i] = v; ch = max(ch, abs(dx))
        if ch < 2e-3: break
    return s


@njit(cache=True, fastmath=True)
def nnls_as(H, g, x):
    """exact active-set solve of the same problem from the warm start (Lawson-Hanson on the normal equations)."""
    n = len(g); P = x > 0; it = 0
    while it < 40:
        it += 1; idx = np.where(P)[0]
        if len(idx):
            Hs = np.empty((len(idx), len(idx))); gs = np.empty(len(idx))
            for a in range(len(idx)):
                gs[a] = g[idx[a]]
                for b in range(len(idx)): Hs[a, b] = H[idx[a], idx[b]]
            z = np.linalg.solve(Hs, gs)
            if z.min() <= 0:                                             # step back to the first bound
                al = 1.0
                for a in range(len(idx)):
                    if z[a] <= 0: al = min(al, x[idx[a]] / max(x[idx[a]] - z[a], 1e-12))
                for a in range(len(idx)):
                    i = idx[a]; x[i] += al * (z[a] - x[i])
                    if x[i] <= 1e-9: x[i] = 0.; P[i] = False
                continue
            for i in range(n): x[i] = 0.
            for a in range(len(idx)): x[idx[a]] = z[a]
        w = g - H @ x; k = -1; m = 1e-7
        for i in range(n):
            if not P[i] and w[i] > m: m = w[i]; k = i
        if k < 0: break
        P[k] = True; x[k] = 1e-9
    return it


@njit(cache=True, fastmath=True)
def step(q, qd, R, pos, v0, wl, com, sites, J, bias, FM4, fcon, gasv, gasT, con, cd, vd, ad, th, thd, tha, ro, rod, roa, qv, qa, fold, fp, ph, geo, sgn, GEN, pk, rt, wf, G9, M, gain, st_dz, lam, land, has, x, mon, tau, dqo, Fd, mu_k):
    kpj, kdj, kpst, kdst, kpc, kdc, kpr, kdr, wtau, seek, dive = gain; dt = 0.002
    w = R @ wl; rx = com - pos; vc = np.array([v0[0] + w[1] * rx[2] - w[2] * rx[1], v0[1] + w[2] * rx[0] - w[0] * rx[2], v0[2] + w[0] * rx[1] - w[1] * rx[0]])
    wr = np.empty(6)
    for i in range(3): wr[i] = M * (min(5., max(-5., ad[i] + kpc * (cd[i] - com[i]) + kdc * (vd[i] - vc[i]))) + (G9 if i == 2 else 0.))
    c, s = cos(th), sin(th); cr, sr = cos(ro), sin(ro); Rd = np.array([[c, s * sr, s * cr], [0., cr, -sr], [-s, c * sr, c * cr]]); E = R @ Rd.T; e = np.array([-.5 * (E[2, 1] - E[1, 2]), -.5 * (E[0, 2] - E[2, 0]), -.5 * (E[1, 0] - E[0, 1])])
    for i in range(3): wr[3 + i] = kpr * e[i] - kdr * w[i]
    wr[4] += kdr * thd + 2.2 * tha; wr[3] += kdr * rod + 1.1 * roa; mon[0] = max(mon[0], sqrt(e[0] ** 2 + e[1] ** 2 + e[2] ** 2)); mon[13] = sqrt(e[0] ** 2 + e[1] ** 2 + e[2] ** 2)
    sc = np.array([1 / (M * 9.8), 1 / (M * 9.8), 1.2649 / (M * 9.8), 5.4772 / 60, 5.4772 / 60, 3.1623 / 60]); B = np.zeros((38, 16)); b = np.zeros(38)
    for i in range(6): b[i] = wr[i] * sc[i]
    for j in range(4):
        if con[j]:
            lam[j] = min(lam[j] + .04, 1.) if abs(fcon[j]) > 2 else min(lam[j], .3); S = min(lam[j], ph[j]) if abs(fcon[j]) > 2 else .02; r = sites[j] - com
            for g in range(4):
                f0, f1, f2 = GEN[g]; k = 4 * j + g; B[0, k] = f0 * sc[0]; B[1, k] = f1 * sc[1]; B[2, k] = f2 * sc[2]; B[3, k] = (r[1] * f2 - r[2] * f1) * sc[3]; B[4, k] = (r[2] * f0 - r[0] * f2) * sc[4]; B[5, k] = (r[0] * f1 - r[1] * f0) * sc[5]
                B[6 + k, k] = 4e-4 / max(S, .02)
                for a in range(4): B[22 + 4 * j + a, k] = wtau * (J[j, 0, a] * f0 + J[j, 1, a] * f1 + J[j, 2, a] * f2) / rt[j, a]
        else:
            lam[j] = 0.
            for g in range(4): B[6 + 4 * j + g, 4 * j + g] = 1.; x[4 * j + g] = 0.
    H = B.T @ B; gg = B.T @ b; nnls_as(H, gg, x)
    P = 0.; sat = False
    for j in range(4):
        for i in range(3): Fd[j, i] = x[4 * j] * GEN[0, i] + x[4 * j + 1] * GEN[1, i] + x[4 * j + 2] * GEN[2, i] + x[4 * j + 3] * GEN[3, i]
        planted = con[j] and abs(fcon[j]) > 2; ft = np.empty(3)
        if con[j]:
            if planted:
                if not has[j]: land[j] = sites[j]; has[j] = True
                for i in range(3): land[j, i] += min(.004, max(-.004, sites[j, i] - land[j, i])) * .02
                st_dz[j] = 0.
            else: st_dz[j] = min(max(st_dz[j] - seek * dt, -.12), -dive)
            for i in range(3): ft[i] = land[j, i] if has[j] else fp[j, i]
            ft[2] += st_dz[j]
        else:
            has[j] = False; st_dz[j] = 0.
            for i in range(3): ft[i] = fp[j, i]
        ge = geo[j]; ex = max(abs(q[j, 2] - ge[10] - fold[j] - th) - 15 * D, 0.); u = np.array([ft[0] - pos[0], ft[1] - pos[1], ft[2] - pos[2] + .024 * cos(ex) + .024 * sin(ex)])
        px = R[0, 0] * u[0] + R[1, 0] * u[1] + R[2, 0] * u[2]; py = R[0, 1] * u[0] + R[1, 1] * u[1] + R[2, 1] * u[2]; pz = R[0, 2] * u[0] + R[1, 2] * u[1] + R[2, 2] * u[2]
        a0, a2, a3 = ik(ge, px, py * sgn[j], pz, fold[j]); kp, kd = (kpst, kdst) if planted and fcon[j] > 0 else (kpj, kdj)          # a hoof that only just bounced off keeps its place firmly
        dq = (a0, 0., a2, a3)
        for a in range(4):
            k_ = max(kp, 150.) if a == 1 else (kp * .5 if a == 3 else kp); dqo[j, a] = dq[a]; tau[j, a] = bias[j, a] + k_ * (dq[a] - q[j, a]) + kd * (.42 if a == 3 else 1.) * (qv[j, a] - qd[j, a])
            if con[j]: tau[j, a] -= J[j, 0, a] * Fd[j, 0] + J[j, 1, a] * Fd[j, 1] + J[j, 2, a] * Fd[j, 2]
            else:
                for i in range(4): tau[j, a] += FM4[j, a, i] * qa[j, i]
        tau[j, 3] -= gasT[j]
        for a in range(4):
            lim = pk[j, a]
            if tau[j, a] * qd[j, a] > 0: lim *= min(1., max(0., (wf[j, a] - abs(qd[j, a])) / (.5 * wf[j, a])))
            if abs(tau[j, a]) > lim * 1.001: sat = True
            tau[j, a] = min(lim, max(-lim, tau[j, a])); I = abs(tau[j, a]) / mu_k[0, j, a]; P += tau[j, a] * qd[j, a] + I * I * mu_k[1, j, a]
            mon[16 + 4 * j + a] += tau[j, a] ** 2; mon[32 + 4 * j + a] = max(mon[32 + 4 * j + a], abs(tau[j, a]) / pk[j, a]); mon[48 + 4 * j + a] = max(mon[48 + 4 * j + a], abs(qd[j, a]) / wf[j, a])
    mon[1] += P * dt; mon[2] = max(mon[2], P / 39.6); mon[3] = min(mon[3], P / 39.6); mon[4] += sat
    h = sqrt((com[0] - cd[0]) ** 2 + (com[1] - cd[1]) ** 2); mon[5] = max(mon[5], h); mon[6] = max(mon[6], abs(com[2] - cd[2]))
    return mon[13] > .6 or com[2] < cd[2] - .16 or h > .25


@njit(cache=True, fastmath=True)
def pick(Z, C, tx0, ty0, x0, y0, zp, a, b):
    """best cell for a hoof wanted at (x0, y0): cost, x, y, z (10 mm map)."""
    nx, ny = Z.shape; i0 = min(max(int(round((x0 - tx0) / .01)), 0), nx - 1); j0 = min(max(int(round((y0 - ty0) / .01)), b), ny - 1 - b); m = 1e9; X = Y = z = 0.
    for i in range(max(i0 - a, 0), min(i0 + a, nx - 1) + 1):
        x = tx0 + i * .01
        for j in range(j0 - b, j0 + b + 1):
            y = ty0 + j * .01; d = abs(Z[i, j] - zp); c = C[i, j] + .35 * ((x - x0) / .05) ** 2 + .35 * ((y - y0) / .03) ** 2 + 3 * d + 80 * max(d - .13, 0.)
            if c < m: m = c; X = x; Y = y; z = Z[i, j]
    return m, X, Y, z


@njit(cache=True, fastmath=True)
def cycles(Z, C, tx0, ty0, xs, ss, rest, piv, fore, rx, rlo, rhi, hoof, lift):
    """cost of one gait cycle from body position xs[i] with stride ss[k]: footing of the four landings, and by how much the legs
    would run out of reach (best body height and pitch) in each of the four swings."""
    out = np.zeros((len(xs), len(ss)))
    for ii in range(len(xs)):
        X = xs[ii]
        for kk in range(len(ss)):
            S = ss[kk]; F = np.zeros((4, 3)); N = np.zeros((4, 3)); cost = 0.
            for l in range(4):
                xo = X + rest[l, 0] - S + S * (l + 1) / 4 + .375 * S; _, F[l, 0], F[l, 1], F[l, 2] = pick(Z, C, tx0, ty0, xo, rest[l, 1], Z[min(max(int(round((xo - tx0) / .01)), 0), Z.shape[0] - 1), int(round((rest[l, 1] - ty0) / .01))], 6, 3)
                c, N[l, 0], N[l, 1], N[l, 2] = pick(Z, C, tx0, ty0, xo + S, rest[l, 1], F[l, 2], 6, 3); cost += c
            for s in range(4):                                            # hoof s in the air
                Xb = X + S * (s + .5) / 4; best = 1e9; zt = max(F[s, 2], N[s, 2])
                for e in range(9):
                    u = e / 8.; i = min(max(int(round((F[s, 0] + (N[s, 0] - F[s, 0]) * u - tx0) / .01)), 0), Z.shape[0] - 1); j = int(round((F[s, 1] + (N[s, 1] - F[s, 1]) * u - ty0) / .01)); zt = max(zt, Z[i, j])
                for q in range(-7, 8):
                    th = q * .035; lo = -1e9; hi = 1e9
                    for l in range(4):
                        if l == s: f = .5 * (F[s, 0] + N[s, 0]); zf = zt + lift
                        else: f = N[l, 0] if l < s else F[l, 0]; zf = N[l, 2] if l < s else F[l, 2]
                        o = f - Xb - piv[l, 0]; r = 0 if fore[l] else 1; base = zf + hoof - piv[l, 2] + piv[l, 0] * th
                        lo = max(lo, base + np.interp(o, rx, rlo[r]) + .012)
                        if l != s: hi = min(hi, base + np.interp(o, rx, rhi[r]) - .012)
                    best = min(best, 700. * max(lo - hi, 0.) + 6. * th * th)
                cost += best
            out[ii, kk] = cost
    return out
