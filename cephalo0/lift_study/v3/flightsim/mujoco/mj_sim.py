"""MuJoCo flight test of the equal-leg sphere: rigid bodies from mj_model.py, aero from the study's coefficients,
autopilot ported from sim_core.js (altitude, velocity, heading hold, moving-mass attitude, yaw by motor torque)."""
import math, numpy as np, mujoco
from mj_model import build, COEF, SECT, R_BALL

G = 9.81
QMAX, PMAX = 7.5, 1150.0
WMAX = 0.8 * 3800 / 3 * 2 * math.pi / 60
ETA, P_AV = 0.83 * 0.96, 30.0


def quat_mul(a, b):
    w1, x1, y1, z1 = a; w2, x2, y2, z2 = b
    return np.array([w1*w2-x1*x2-y1*y2-z1*z2, w1*x2+x1*w2+y1*z2-z1*y2, w1*y2-x1*z2+y1*w2+z1*x2, w1*z2+x1*y2-y1*x2+z1*w2])


class Flight:
    def __init__(self, mass_scale=1.0, drag30=False, travel=0.03, batt_rotating=False, lone=2, gyro=True,
                 total=8.69, batt80=False, z0=3.0, spin_init=True, seed=0, ballast=(0, 0, 0), slider_m=None, sat_aware=True):
        xml, self.b = build(total=total, mass_scale=mass_scale, batt_rotating=batt_rotating, travel=travel, ballast=ballast, slider_m=slider_m)
        self.m = mujoco.MjModel.from_xml_string(xml)
        self.d = mujoco.MjData(self.m)
        m = self.m
        self.travel = travel
        self.M = float(sum(m.body_mass))
        self.cf = COEF['drag30' if drag30 else 'base']
        self.kT = np.array([c['kT'] for c in self.cf]); self.kQ = np.array([c['kQ'] for c in self.cf]); self.q = self.kQ / self.kT
        self.s = np.ones(3); self.s[lone] = -1
        self.Tmax = np.minimum.reduce([self.kT * WMAX**2, self.kT * QMAX / self.kQ, self.kT * (PMAX / self.kQ) ** (2 / 3)])
        self.bid = [m.body('rot_' + n[0]).id for n in SECT]
        self.jid = [m.joint('spin_' + n[0]).id for n in SECT]
        self.base = m.body('base').id
        self.dadr = [m.jnt_dofadr[j] for j in self.jid]
        # rotor axial inertia from the geometry
        self.Irot = []
        for b in self.bid:
            R = np.zeros(9); mujoco.mju_quat2Mat(R, m.body_iquat[b]); R = R.reshape(3, 3)
            I = R @ np.diag(m.body_inertia[b]) @ R.T
            # plus parallel axis for com offset (negligible, com on axis)
            self.Irot.append(float(I[2, 2]))
        self.d.qpos[2] = z0
        mujoco.mj_forward(m, self.d)
        # composite inertia of the whole vehicle about its com
        mujoco.mj_comPos(self.m, self.d); ci = self.d.crb[self.base]
        self.Izz = float(ci[2]); self.It = float(0.5 * (ci[0] + ci[1]))
        self.battWh = 100 * (0.8 if batt80 else 1.0) * 0.85
        self.Wh = 0.0
        self.gyro = gyro
        self.rng = np.random.default_rng(seed)
        self.ctl = dict(zHold=z0, Iz=0.0, Ivx=0.0, Ivy=0.0, psiT=0.0, tauI=np.zeros(2), TcF=None, Wd=np.zeros(3), T=np.zeros(3), tilt=0.0)
        self.slider = np.zeros(2)
        self.env = dict(wind=0.0, gust=0.0, dir=0.5)
        self.kLin, self.kQuad = 0.6 * (1.3 if drag30 else 1), 0.5 * 1.2 * 0.47 * math.pi * R_BALL**2 * (1.3 if drag30 else 1) + 0.01
        self.t = 0.0
        self.sat_aware = sat_aware
        self.Kv, self.Kth, self.Kw, self.ffdes = 0.15, 0.6, 3.0, True
        if spin_init:  # start at the hover trim
            W = self.allocate(self.M * G, 0.0)
            Wc = np.sqrt(W / self.kT)
            for i in range(3):
                self.d.qvel[self.dadr[i]] = self.s[i] * Wc[i]
            self.ctl['Wd'] = Wc.copy(); self.ctl['T'] = W.copy()
        # moving-mass authority at hover
        self.mb = float(m.body_mass[m.body('slider').id])

    # ---------------- allocation: sum T = Tc, sum s q T = Qc, least power
    def allocate(self, Tc, Qc):
        r = range(3); i0 = 1
        for k in range(60):
            f = 1 - 0.01 * k; tc, qc = Tc * f, Qc * f
            best, bc = None, 1e18
            j, kk = [x for x in r if x != i0]
            for n in range(81):
                T0 = self.Tmax[i0] * n / 80
                A = np.array([[1, 1], [self.s[j] * self.q[j], self.s[kk] * self.q[kk]]])
                bb = np.array([tc - T0, qc - self.s[i0] * self.q[i0] * T0])
                Tj, Tk = np.linalg.solve(A, bb)
                T = np.zeros(3); T[i0] = T0; T[j] = Tj; T[kk] = Tk
                if (T < 0).any() or (T > self.Tmax).any():
                    continue
                cost = sum(self.kQ[i] * (T[i] / self.kT[i]) ** 1.5 for i in r)
                u = T / self.Tmax
                cost += float(np.sum(4000 * np.clip(u - 0.92, 0, None) ** 2))
                if cost < bc: bc, best = cost, T
            if best is not None:
                return best
        return self.Tmax * 0.5

    def wind(self):
        t, g, w = self.t, self.env['gust'], self.env['wind']; ph = self.env['dir']
        gx = g * (0.6 * math.sin(0.8*t) + 0.4 * math.sin(2.3*t+1.0) + 0.25 * math.sin(5.1*t+2.0))
        gy = g * (0.6 * math.sin(0.6*t+0.7) + 0.4 * math.sin(1.9*t+2.5) + 0.25 * math.sin(4.3*t))
        gz = 0.4 * g * (math.sin(1.1*t+0.3) + 0.5 * math.sin(3.1*t))
        return np.array([w*math.cos(ph)+gx, w*math.sin(ph)+gy, gz])

    # ---------------- state helpers
    def state(self):
        d = self.d
        p = d.qpos[0:3].copy(); q = d.qpos[3:7].copy(); v = d.qvel[0:3].copy(); wb = d.qvel[3:6].copy()
        R = np.zeros(9); mujoco.mju_quat2Mat(R, q); R = R.reshape(3, 3)
        Wrel = np.array([self.s[i] * d.qvel[self.dadr[i]] for i in range(3)])  # positive when spinning in its own direction
        return p, v, R, wb, Wrel

    # ---------------- controller (500 Hz)
    def control(self, inp, dt):
        c = self.ctl; M = self.M
        p, v, R, wb, W = self.state()
        zb = R[:, 2]; xb = R[:, 0]
        tilt = math.acos(max(-1, min(1, zb[2]))); psi = math.atan2(xb[1], xb[0])
        if abs(inp.get('climb', 0)) > 0.06:
            vzc = inp['climb'] * (2.0 if inp['climb'] > 0 else 1.5); c['zHold'] = p[2]
        else:
            vzc = float(np.clip(0.6 * (c['zHold'] - p[2]), -0.8, 0.8))
        ez = vzc - v[2]
        c['Iz'] = float(np.clip(c['Iz'] + 0.5 * ez * dt, -0.4 * G, 0.4 * G)); az = 1.6 * ez + c['Iz']
        cp, sp = math.cos(psi), math.sin(psi); fw, rt = inp.get('fwd', 0), inp.get('right', 0)
        act = 1 if abs(fw) + abs(rt) > 0.02 else 0
        vcx = (fw * cp + rt * sp) * 3 * act; vcy = (fw * sp - rt * cp) * 3 * act
        ex, ey = vcx - v[0], vcy - v[1]
        c['Ivx'] = float(np.clip(c['Ivx'] + 0.15 * ex * dt, -1, 1)); c['Ivy'] = float(np.clip(c['Ivy'] + 0.15 * ey * dt, -1, 1))
        ax, ay = self.Kv * ex + c['Ivx'], self.Kv * ey + c['Ivy']
        amax = G * math.tan(math.radians(8)); am = math.hypot(ax, ay)
        if am > amax: ax *= amax / am; ay *= amax / am
        nd = np.array([ax, ay, G + np.clip(az, -0.6 * G, 0.8 * G)]); nd /= np.linalg.norm(nd)
        TcRaw = M * (G + np.clip(az, -0.6 * G, 0.8 * G)) / max(0.7, zb[2])
        c['TcF'] = TcRaw if c['TcF'] is None else c['TcF'] + (TcRaw - c['TcF']) * min(1, dt / 0.15)
        Tc = c['TcF']
        Tnow = max(float(np.sum(c['T'])), 0.2 * M * G)
        tauMax = self.mb * G * self.travel * Tnow / (M * G)
        Hz = float(np.sum(self.s * np.array(self.Irot) * W)) if self.gyro else 0.0
        eb = R.T @ np.cross(zb, nd)
        wlim = min(0.6, 0.85 * tauMax / max(abs(Hz), 0.5))
        wd = self.Kth * eb[:2]; nm = np.linalg.norm(wd)
        if nm > wlim: wd *= wlim / nm
        Kw = self.Kw
        aw = Kw * (wd - wb[:2])
        if not c.get('attSat'):
            c['tauI'] = np.clip(c['tauI'] + 0.15 * self.It * (wd - wb[:2]) * dt * Kw, -0.5 * tauMax, 0.5 * tauMax)
        wff = wd if self.ffdes else wb[:2]
        tx = self.It * aw[0] + wff[1] * Hz + c['tauI'][0]
        ty = self.It * aw[1] - wff[0] * Hz + c['tauI'][1]
        tm = math.hypot(tx, ty); c['attSat'] = tm > tauMax
        if tm > tauMax: tx *= tauMax / tm; ty *= tauMax / tm
        cy, cx = -tx / Tnow, ty / Tnow
        self.slider_cmd = np.clip(np.array([cx, cy]) * M / self.mb, -self.travel, self.travel)
        if abs(inp.get('yaw', 0)) > 0.06:
            rc = inp['yaw'] * 1.05; c['psiT'] = psi
        else:
            e = (c['psiT'] - psi + math.pi) % (2 * math.pi) - math.pi; rc = float(np.clip(1.5 * e, -1.05, 1.05))
        alpha = float(np.clip(5 * (rc - wb[2]), -4, 4))
        self.yawTq = -self.Izz * alpha
        T = self.allocate(Tc, 0.0)
        Wc = np.sqrt(T / self.kT)
        c['Wd'] = c['Wd'] + np.clip(Wc - c['Wd'], -10 * dt, 10 * dt)
        c['tilt'] = tilt; c['psi'] = psi; c['u'] = T / self.Tmax

    # ---------------- one physics step with aero and motors
    def step(self, inp, nsub=2):
        m, d = self.m, self.d; dt = m.opt.timestep
        self.control(inp, dt * nsub)
        c = self.ctl
        for _ in range(nsub):
            p, v, R, wb, W = self.state()
            # motor torques: speed loop + aero feed-forward, then one common yaw correction
            Qa = self.kQ * W**2
            base = Qa + np.array(self.Irot) * 8.0 * (c['Wd'] - W)
            if self.sat_aware:
                # motors cannot exceed QMAX: clip the speed loop first, then spread the yaw correction over the motors that still have room
                tmv = np.clip(base, 0.0, QMAX)
                for _ in range(4):
                    r = self.yawTq - float(np.sum(self.s * tmv))
                    free = ((r * self.s > 0) & (tmv < QMAX - 1e-9)) | ((r * self.s < 0) & (tmv > 1e-9))
                    if abs(r) < 1e-6 or not free.any(): break
                    tmv = np.clip(tmv + self.s * free * r / free.sum(), 0.0, QMAX)
            else:
                y = (self.yawTq - np.sum(self.s * base)) / 3
                tmv = np.clip(base + self.s * y, -QMAX, QMAX)
            for i, nm in enumerate(SECT):
                d.ctrl[i] = self.s[i] * tmv[i]
            d.ctrl[3] = self.slider_cmd[0] if False else 0  # placeholder, set below
            # slider with rate limit
            e = self.slider_cmd - self.slider
            self.slider += np.clip(e, -0.15 * dt, 0.15 * dt)
            d.ctrl[3], d.ctrl[4] = self.slider[0], self.slider[1]
            # aero: thrust along rotor axis at hub, reaction torque on the rotor body
            d.qfrc_applied[:] = 0
            T = self.kT * W**2; c['T'] = T
            for i, b in enumerate(self.bid):
                ax = d.xmat[b].reshape(3, 3)[:, 2]
                F = T[i] * ax
                mujoco.mj_applyFT(m, d, F, np.zeros(3), d.xpos[b], b, d.qfrc_applied)
                tq = -self.s[i] * Qa[i] * ax
                mujoco.mj_applyFT(m, d, np.zeros(3), tq, d.xpos[b], b, d.qfrc_applied)
            wnd = self.wind(); vr = v - wnd; sp = np.linalg.norm(vr)
            Fd = -(self.kLin + self.kQuad * sp) * vr
            com = d.subtree_com[self.base]
            mujoco.mj_applyFT(m, d, Fd, np.zeros(3), com, self.base, d.qfrc_applied)
            g = self.env['gust']
            if g or self.env['wind']:
                tq = np.array([0.03 * g * (math.sin(2.7*self.t+0.4) + 0.6 * math.sin(6.3*self.t)) + 0.01 * abs(self.env['wind']) * math.sin(0.9*self.t),
                               0.03 * g * (math.sin(2.1*self.t+1.4) + 0.6 * math.sin(5.7*self.t+0.8)) + 0.01 * abs(self.env['wind']) * math.cos(0.7*self.t), 0])
                mujoco.mj_applyFT(m, d, np.zeros(3), tq, com, self.base, d.qfrc_applied)
            Pel = P_AV + float(np.sum(np.maximum(0, tmv) * W / ETA)); self.Pel = Pel
            self.Wh += Pel * dt / 3600
            mujoco.mj_step(m, d)
            self.t += dt


def run(fl, script, T, record=0.5):
    log = []; nxt = 0.0; crash = None
    while fl.t < T:
        inp = script(fl.t)
        fl.step(inp)
        if fl.t >= nxt:
            nxt += record
            p, v, R, wb, W = fl.state()
            log.append((fl.t, p.copy(), v.copy(), math.degrees(fl.ctl['tilt']), math.degrees(fl.ctl['psi']), W * 60 / 2 / math.pi, fl.ctl['u'].copy(), fl.slider.copy() * 1000))
        if fl.d.qpos[2] < 0.3:
            crash = fl.t; break
        if abs(fl.d.qpos[0]) > 300 or not np.all(np.isfinite(fl.d.qpos)):
            crash = -fl.t; break
    return log, crash


if __name__ == '__main__':
    fl = Flight()
    print('M %.2f It %.3f Izz %.3f Irot %s' % (fl.M, fl.It, fl.Izz, [round(x, 3) for x in fl.Irot]))
    print('Tmax', fl.Tmax.round(1), 'H at hover trim %.2f' % float(np.sum(fl.s * np.array(fl.Irot) * np.sqrt(fl.allocate(fl.M*G, 0)/fl.kT))))
    log, crash = run(fl, lambda t: {}, 20, 2.0)
    for r in log: print('t %.0f p %s v %s tilt %.1f psi %.0f rpm %s u %s' % (r[0], r[1].round(2), r[2].round(2), r[3], r[4], r[5].round(0), r[6].round(2)))
    print('crash', crash)
