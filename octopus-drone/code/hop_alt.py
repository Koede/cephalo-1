"""Alternating-arm hopping: Cephalo-1 bounds forward on four legs while the other four arms fly.

Forest's numbering 1..8 = arms 0..7 here.  Legs: arms 0, 2, 4, 6 (Forest's 1, 3, 5, 7), a square stance.
Flyers: arms 1, 3, 5, 7 (Forest's 2, 4, 6, 8) in the candle pose (claw axes vertical, hubs r 0.30 m, 0.36 m above
the plate; quad-mode-and-power.md) + the EDF.  Every flyer sits between two legs, so the thrust centroid stays on
the body axis: unlike the rear-to-front hop (hop4) no arm has to change role in the air and the body stays level.
Spin pattern [+,-,-,+,+,-,-,+] gives the flyers -,+,-,+: rotor torques cancel.

  1 STAND      8 feet, EDF spools up.
  2 FLYERS UP  pairs 1+5 then 3+7 unfurl to the candle pose (v7 unfurl) while the robot stands on the remaining
               feet; the claw-props take a share of the weight so the 4 legs are not loaded alone.
  3 per hop (N_HOPS times):
     CROUCH / ABSORB  body sinks 6 cm on the 4 legs (after a landing this is the landing absorption itself)
     PUSH     legs extend (<= 130 deg/s) while the flyers + EDF carry 85 % of the push load: lift-off sensed
     AIR      CoM follows a minimum-jerk arc to the next spot; the 4 legs lift their feet, swing them forward along
              an arc in the body frame and reach for their next stand spots; the flyers lean (tentacle steering)
              for the forward speed
     TOUCH    each foot is felt (contact force) and latched where it lands; the body sinks 5 cm into the legs while
              its forward speed fades -> straight into the next crouch / push (bounding)
  4 FINAL      after the last landing the flyers hand their load to the feet and swing down in pairs; the robot
               stands on 8 feet, claw-props and EDF spool down.
python3 hop_alt.py [n_hops] [step_m]  -> hopalt.npz / hopalt.json
"""
import os, sys, json, time
for _k, _v in dict(CEPH_PROP="xl", CEPH_PACKS="1", CEPH_J1="STS3250", CEPH_CLAW_R="0.0953").items():
    os.environ.setdefault(_k, _v)
import numpy as np, mujoco
import cephalo4 as C
import body4 as B4
import hop_poses as HP
import hop4 as H4
from hop4 import QV, mj, path_up, Q_STAND, H_STAND

D = C.DEG
# arm groups (code numbers): default = the 4-leg bound; HA_MODE=two: hop on legs 0 + 4 with 6 arms flying
MODE = os.environ.get("HA_MODE", "four")
if MODE == "two":
    LEGS, FLY = [0, 4], [1, 2, 3, 5, 6, 7]
    FLY_PAIRS = [(1, 5), (2, 6), (3, 7)]
else:
    LEGS, FLY = [0, 2, 4, 6], [1, 3, 5, 7]
    FLY_PAIRS = [(1, 5), (3, 7)]
N_HOPS = int(sys.argv[1]) if (__name__ == "__main__" and len(sys.argv) > 1) else int(os.environ.get("HA_N", 4))
STEP = float(sys.argv[2]) if (__name__ == "__main__" and len(sys.argv) > 2) else float(os.environ.get("HA_STEP", 0.45))
EDF_CMD = 33.0
SHARE_STANCE = float(os.environ.get("HA_SHARE", 0.62))   # claw-props + EDF carry this share of the weight on 4 legs
PUSH_SHARE = float(os.environ.get("HA_PSHARE", 0.75))
PUSH_BOOST = float(os.environ.get("HA_BOOST", 0.2))
CROUCH_DZ = 0.06
T_PUSH = float(os.environ.get("HA_TPUSH", 0.45))
PUSH_DZ, PUSH_DX = 0.11, 0.05
V_LAUNCH = np.array([float(os.environ.get("HA_VLX", 0.45)), 0.0, float(os.environ.get("HA_VLZ", 0.55))])
T_AIR = float(os.environ.get("HA_TAIR", 0.80))
T_LEG = float(os.environ.get("HA_TLEG", 0.62))            # leg swing in the air
LIFT = float(os.environ.get("HA_LIFT", 0.12))
# big hops (HA_APEX > 0, default; HA_APEX=0 gives the first, low bounding hop): the CoM rises APEX above its lift-off height in T_UP, then falls to the touchdown in T_DN
APEX = float(os.environ.get("HA_APEX", 0.15))
A_XY = float(os.environ.get("HA_AXY", 1.6))          # horizontal acceleration cap in the air (lean)
T_UP, T_DN = float(os.environ.get("HA_TUP", 0.75)), float(os.environ.get("HA_TDN", 0.9))
V_LEG, A_LEG = float(os.environ.get("HA_VLEG", 150)) * D, float(os.environ.get("HA_ALEG", 1000)) * D
V_PUSH, A_PUSH = 130 * D, 1500 * D
ABSORB_DZ, T_ABS = 0.05, float(os.environ.get("HA_TABS", 0.48))
V_TDZ = float(os.environ.get("HA_VTDZ", -0.15))   # planned sink speed at touchdown
RELEASE = bool(int(os.environ.get('HA_RELEASE', 0)))
V_TDX = float(os.environ.get('HA_VTD', 0.10))     # planned forward speed at touchdown
CUSHION = float(os.environ.get('HA_CUSH', 0.10))  # extra thrust share right at touchdown
HEAD = np.radians(float(os.environ.get('HA_HEAD', -22.5)))   # hop heading: between legs 0 and 6, so two legs lead and two push
DIR = np.array([np.cos(HEAD), np.sin(HEAD), 0.0])
# flyer pose: candle for the 4-flyer bound (disc gaps), the rev 4 tulip flight pose for 6 flyers
Q_CANDLE = ({i: B4.Q_FLY.copy() for i in FLY} if MODE == "two" else
            {i: HP.solve_hub(i, HP.pol(0.30, 22.5 + 45 * i, 0.36))[0] for i in FLY})


class Seq:
    """Piecewise reference: the latest segment whose start time has passed."""
    def __init__(self, *segs): self.segs = list(segs)

    def at(self, t):
        seg = self.segs[0]
        for g in self.segs:
            if t >= g.t0: seg = g
        return seg.at(t)


class HopAlt(H4.Hop):
    def __init__(self):
        super().__init__()
        self.hop_k = 0; self.lean_x = None; self.evs = []

    def go(self, ph, t):
        self.phase = ph; self.t_ph = t; self.ev.setdefault(ph, t); self.evs.append((round(t, 3), ph, self.hop_k))
        print(f"  {t:6.2f} s  -> {ph} (hop {self.hop_k})")

    # ---------------------------------------------------------------- 100 Hz
    def control(self, t, dt):
        d = self.d
        self.sense()
        self.bat.step(self.edf, self.fan, self.load, dt, k_claw=B4.PROP_P["K"])
        self.fmax_eff = H4.PW.claw_max(B4.PROP, self.bat.V); self.edf_cap = min(C.EDF_MAX, self.bat.edf_max())
        self.bpitch = 0.0
        com = d.subtree_com[self.torso]
        if self.phase == "air":
            x, v, a = self.ref.at(t)
            acc = a[:2] + 4.0 * (x[:2] - com[:2]) + 5.0 * (v[:2] - d.qvel[:2]); n = np.linalg.norm(acc)
            self.axy = acc * (A_XY / n if n > A_XY else 1.0)
        else:
            self.axy = np.zeros(2)
        ph, e = self.phase, t - self.t_ph
        fl = []
        if ph == "stand":
            self.edf_target = EDF_CMD * mj((t - 0.2) / 0.6)
            self.stance_ik(range(8)); self.label = "STAND on 8 feet: EDF spools up"
            if t >= 0.9: self.go("flyers_up", t)
        elif ph == "flyers_up":
            self.winch_target = C.T_LINE["tight"] + (C.T_LINE["firm"] - C.T_LINE["tight"]) * mj(e / 0.5)
            for k, pr in enumerate(FLY_PAIRS):
                for i in pr:
                    u = float(np.clip((e - 0.9 * k) / H4.T_SW, 0, 1)); self.u[i] = u
                    if u <= 0: continue
                    if u >= 1:
                        self.q_nom[i] = Q_CANDLE[i]; fl.append(i)
                    else:
                        self.goal[i] = path_up(i, u, Q_STAND, Q_CANDLE[i])
                    if u > 0.12: self.stance[i] = False
            self.stance_ik([i for i in range(8) if self.stance[i]])
            self.label = "FLYERS UP: arms 1 + 5, then 3 + 7 unfurl"
            if e >= 0.9 * (len(FLY_PAIRS) - 1) + H4.T_SW and self.wgt[FLY].min() > 0.95:
                self.start_crouch(t)
        elif ph == "crouch":
            self.bp = self.crouch.at(t)[0]; self.stance_ik(LEGS); fl = FLY
            self.label = f"HOP {self.hop_k + 1}/{N_HOPS}: crouch on legs 0, 2, 4, 6"
            if e >= 0.6: self.start_push(t)
        elif ph == "push":
            self.bp = self.push.at(t)[0]; self.stance_ik(LEGS); fl = FLY
            self.label = f"HOP {self.hop_k + 1}/{N_HOPS}: push - legs extend, claw-props + EDF surge"
            fz = self.foot_f[LEGS].sum()
            self.calm = self.calm + 1 if (e > 0.12 and fz < 8.0) else 0
            if self.calm >= 2 or e > T_PUSH + 0.25: self.start_air(t)
        elif ph == "air":
            fl = FLY; self.air_legs(t)
            self.label = f"HOP {self.hop_k + 1}/{N_HOPS}: airborne - legs swing forward, flyers lean"
            eu = (t - self.t_ph - 0.04) / self.t_leg
            if eu > 0.55 and any(self.foot_f[i] > B4.FOOT_N for i in LEGS):
                self.start_touch_alt(t)
        elif ph == "touch":
            fl = FLY; self.touch_alt(t)
        elif ph == "final":
            self.final(t)
        if fl: self.gimbal([i for i in fl if not self.stance[i]])
        self.spine(dt)
        d.ctrl[:] = self.q_cmd.ravel()
        self.T_line += (self.winch_target - self.T_line) * min(1, dt / 0.15)

    # ---------------------------------------------------------------- hop phases
    def start_crouch(self, t):
        self.go("crouch", t)
        p = self.body_pose()[0]; p[2] = self.bp[2]; self.bp = p.copy(); self.x0 = p[:2].copy()
        self.crouch = QV(t, 0.6, self.bp, self.bp + np.array([0, 0, -CROUCH_DZ]))
        self.winch_target = C.T_LINE["tight"]

    def start_push(self, t):
        self.go("push", t); self.calm = 0
        p0 = self.bp.copy()
        self.push = QV(t, T_PUSH, p0, p0 + DIR * PUSH_DX + np.array([0, 0, PUSH_DZ]), v1=DIR * V_LAUNCH[0] + np.array([0, 0, V_LAUNCH[2]]))
        for i in LEGS: self.lim_v[i] = V_PUSH; self.lim_a[i] = A_PUSH
        self.winch_target = C.T_LINE["tight"]

    def start_air(self, t):
        self.go("air", t); self.t_air0 = t
        d = self.d; com = d.subtree_com[self.torso].copy(); v = d.qvel[:3].copy()
        p = self.body_pose()[0]; self.com_off = com - p
        self.x_land = self.x0 + DIR[:2] * STEP * (self.hop_k + 1)          # body xy at the next touchdown
        tgt = np.array([self.x_land[0] + self.com_off[0], self.x_land[1] + self.com_off[1], H_STAND + 0.02 + self.com_off[2]])
        if APEX > 0:
            T_air = T_UP + T_DN; z_ap = com[2] + APEX
            zs = Seq(QV(t, T_UP, [com[2]], [z_ap], v0=[v[2]]), QV(t + T_UP, T_DN, [z_ap], [tgt[2]], v1=[V_TDZ]))
            self.ref = H4.Ref3(QV(t, 0.85 * T_air, com[:2], tgt[:2], v0=v[:2], v1=DIR[:2] * V_TDX), zs)
            self.t_leg = T_air - 0.12
        else:
            self.ref = H4.Ref3(QV(t, 0.8 * T_AIR, com[:2], tgt[:2], v0=v[:2], v1=DIR[:2] * V_TDX),
                               QV(t, T_AIR, [com[2]], [tgt[2]], v0=[v[2]], v1=[V_TDZ]))
            self.t_leg = T_LEG
        self.stance[LEGS] = False
        fm = self.measured_feet()
        self.f0_rel = {i: fm[i] - p for i in LEGS}
        self.f1_rel = {i: np.array([B4.F_STAND[i][0], B4.F_STAND[i][1], -(H_STAND + 0.02) + 0.004]) for i in LEGS}
        self.q_air = {i: self.q_cmd[i].copy() for i in LEGS}
        for i in LEGS: self.lim_v[i] = V_LEG; self.lim_a[i] = A_LEG

    def air_legs(self, t):
        p, yaw, R = self.body_pose()
        u = float(np.clip((t - self.t_air0 - 0.04) / self.t_leg, 0, 1))
        for i in LEGS:
            if self.stance[i]: continue
            f = self.f0_rel[i] + (self.f1_rel[i] - self.f0_rel[i]) * mj(u)
            f = f + np.array([0, 0, LIFT * np.sin(np.pi * min(u / 0.8, 1.0))])
            if u >= 1.0: f = self.f1_rel[i] + np.array([0, 0, -0.025 * min((t - self.t_air0 - 0.04 - self.t_leg) / 0.5, 1.0)])
            self.q_air[i] = B4.ik(i, p + f, B4.DOWN, self.q_air[i], Q_STAND, p, R, iters=2)
            self.goal[i] = self.q_air[i]

    def start_touch_alt(self, t):
        self.go("touch", t)
        d = self.d; p = self.body_pose()[0]; v = d.qvel[:3].copy()
        self.bp = p.copy()
        self.absorb = QV(t, T_ABS, p, p + np.array([v[0] * 0.18, v[1] * 0.18, -ABSORB_DZ]), v0=v)
        self.ref = None; self.hop_k += 1
        self.winch_target = C.T_LINE["firm"]
        self.v_td = v.copy(); self.off_t = np.zeros(8); self.f_search = {}
        self.touch_v = getattr(self, "touch_v", []) + [v.copy()]

    def touch_alt(self, t):
        """Feet are latched only on felt contact; a foot that loses contact for 60 ms (bounce) is released and keeps
        reaching down for the floor.  The next push waits until all 4 feet carry load and the body has stopped sinking."""
        e = t - self.t_ph
        p, yaw, R = self.body_pose()
        for i in LEGS:
            if not self.stance[i] and self.foot_f[i] > B4.FOOT_N:
                self.stance[i] = True; self.latch([i]); self.q_ik[i] = self.q_cmd[i].copy(); self.off_t[i] = 0.0
                self.lim_v[i] = np.nan; self.lim_a[i] = np.nan
            elif self.stance[i]:
                self.off_t[i] = self.off_t[i] + B4.CTRL_DT if self.foot_f[i] < 0.5 else 0.0
                if self.off_t[i] > 0.06 and RELEASE:
                    self.stance[i] = False; self.q_air[i] = self.q_cmd[i].copy()
                    self.f_search[i] = self.feet[i] - p
        self.bp = self.absorb.at(t)[0]
        self.stance_ik([i for i in LEGS if self.stance[i]])
        for i in LEGS:
            if not self.stance[i]:
                f = self.f_search.get(i, self.f1_rel[i]) + np.array([0, 0, -0.06 * min(e / 0.5, 1.0)])
                self.q_air[i] = B4.ik(i, p + f, B4.DOWN, self.q_air[i], Q_STAND, p, R, iters=2); self.goal[i] = self.q_air[i]
        self.label = f"HOP {self.hop_k}/{N_HOPS}: touchdown - {int(self.stance[LEGS].sum())} feet felt, legs absorb"
        loaded = self.stance[LEGS].all() and self.foot_f[LEGS].sum() > 0.5 * (1 - SHARE_STANCE) * C.W_ROBOT and self.d.qvel[2] > -0.08
        if e >= T_ABS and loaded:
            if self.hop_k < N_HOPS:
                self.x0 = self.x0                                    # spots keep counting from the first stance
                self.start_push(t)
            else:
                self.go("final", t)
                p = self.body_pose()[0]; p[2] = self.bp[2]; self.bp = p.copy()
                self.spots = {i: np.array([B4.F_STAND[i][0] + p[0], B4.F_STAND[i][1] + p[1], 0.0]) for i in range(8)}
                self.ik_on = {}; self.q_rs = {i: self.q_cmd[i].copy() for i in FLY}
                self.rise = QV(t, 1.2, self.bp, np.array([p[0], p[1], H_STAND]))

    def final(self, t):
        e = t - self.t_ph
        self.bp = self.rise.at(t)[0]
        R = self.R_plan()
        self.stance_ik([i for i in range(8) if self.stance[i]])
        flyers = []
        for k, pr in enumerate(FLY_PAIRS):
            t_un = 0.3 + 1.6 * k
            for i in pr:
                if self.stance[i]: continue
                ee = e - t_un
                if ee < 0.5:
                    self.gate[i] = 1.0 - 0.85 * mj(ee / 0.5) if ee > 0 else 1.0
                    flyers.append(i); continue
                u = min((ee - 0.5) / H4.T_RD, 1.0); self.u[i] = 1 - u
                self.reach_down(i, u, self.q_rs[i], R, g0=0.15)
                if u <= 0.02: self.q_rs[i] = self.q_cmd[i].copy()
        if flyers: self.gimbal(flyers)
        n = int(self.stance.sum())
        self.label = f"LAND: flyers swing down onto the floor ({n} feet down)"
        if n == 8:
            if not hasattr(self, "t_all"): self.t_all = t
            ea = t - self.t_all
            self.edf_target = EDF_CMD * (1 - mj((ea - 0.2) / 1.0)); self.prop_fade = 1 - mj(ea / 0.8)
            self.winch_target = C.T_LINE["firm"] + (C.T_LINE["tight"] - C.T_LINE["firm"]) * mj((ea - 0.4) / 0.5)
            self.label = "STAND on 8 feet: claw-props and EDF spool down"
            if ea >= 1.0: self.fans_on = False
            if ea >= 1.8: self.phase = "done"

    # ---------------------------------------------------------------- thrust law on the ground
    def ground_wrench(self, t, ph, st, on, wgt, hubs, com, pb, ez, edf):
        if ph in ("air",) or len(st) == 0: return None
        Mt = C.M_ROBOT
        az = 0.0
        if ph == "crouch": az = self.crouch.at(t)[2][2]
        if ph == "push": az = self.push.at(t)[2][2]
        if ph == "touch": az = min(self.absorb.at(t)[2][2], 0.0)       # the legs, not the claw-props, stop the fall
        Weff = Mt * (C.G + az)
        if ph == "push":
            Weff += PUSH_BOOST * Mt * C.G * mj((t - self.t_ph) / 0.1); share = PUSH_SHARE
        elif ph == "touch":
            share = SHARE_STANCE + CUSHION * (1 - mj((t - self.t_ph) / T_ABS))     # claw-props cushion the landing
        elif ph == "final":
            nfly = sum(1 for i in FLY if not self.stance[i] and self.gate[i] > 0.5)
            share = 0.30 + (SHARE_STANCE - 0.30) * nfly / len(FLY)      # feet take over as flyers come down
        elif ph in ("stand", "flyers_up"):
            share = 0.30 + (SHARE_STANCE - 0.30) * float(np.clip(1 - self.stance[FLY].sum() / len(FLY), 0, 1))
        else:
            share = SHARE_STANCE
        Tb = Weff * share - edf * ez[2]
        Tb = float(np.clip(Tb, 3.0 * len(on), self.fmax_eff * wgt[on].sum())) * getattr(self, "prop_fade", 1.0)
        fm = self.feet[st]; xf = fm.mean(0)
        Ff = max(Weff - edf * ez[2] - Tb, 0.0)
        Mff = -np.cross(xf - com, np.array([0, 0, Ff]))
        return Tb, Mff, 40.0, 7.0, 4.0


if __name__ == "__main__":
    t0 = time.time(); H = HopAlt()
    print(f"robot {C.M_ROBOT:.2f} kg | legs {LEGS} | flyers {FLY} | {N_HOPS} hops x {STEP:.2f} m")
    fr = H.run(float(os.environ.get("HA_T", 30)))
    print(f"sim {H.d.time:.1f} s in {time.time() - t0:.0f} s wall | end phase {H.phase}")
    M = H.M
    for ph in M["servo"]:
        print(f"  {ph:9s} servo {M['servo'][ph]:.2f} | gear {M['gear'][ph]:.2f} | slip {M['slip'][ph]:4.1f} | att {M['att'].get(ph, 0):5.1f} | sat {M['sat'][ph]:.2f} s")
    com = np.array([f["com"] for f in fr])
    print(f"  travel {com[-1, 0] - com[0, 0]:.3f} m | apex CoM {com[:, 2].max():.3f} m | min pack {M['vmin']:.1f} V | belly {M['belly']:.0f} N")
    print("  touchdown velocities:", [np.round(v, 2).tolist() for v in getattr(H, "touch_v", [])])
    keys = [k for k in fr[0] if k not in ("label", "phase")]
    np.savez_compressed("hopalt.npz", **{k: np.array([f[k] for f in fr]) for k in keys}, label=np.array([f["label"] for f in fr]),
                        phase=np.array([f["phase"] for f in fr]))
    json.dump(dict(M=M, ev=H.ev, evs=H.evs, end=H.phase, n=N_HOPS, step=STEP), open("hopalt.json", "w"), indent=1)
