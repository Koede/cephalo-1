"""Cephalo-2 full-robot flight run for the part-swap loop (2026-12-03).

Cephalo-2 = rev 4 tentacles + hand3 (rev D, hub C) on ALL EIGHT arms + scabbard belly rotor in place of the EDF.
Built on body4h.py the same way hand3_fly.py builds the 2-hand robot, with these differences:
  * every arm carries hand3 (mass, COM, blade plane, ceiling, K, q/T from hand3_params / hand3e/);
  * the belly thrust unit is the scabbard rotor: ceiling ROTOR_T (54.8 N, est.) at >= 22.2 V, scaled (V/22.2)^1.5
    below, power K_ROTOR x T^1.5 (3.45 W/N^1.5, cephalo2-baseline.md).  Its reaction torque is NOT modelled (the
    EDF had none either), and the sim still spools it while the robot stands (the real rotor cannot spin until the
    legs leave its disc: blade-leg take-off not ported yet);
  * robot mass is set to the cephalo2-baseline.md budget (14.81 kg with 2 x 6S 5000) through an extra torso mass,
    then every swap adds its own delta.
Usage: python3 swaploop/c2fly.py <build.json> <program> <soc> <out.json>
The build file holds the swap parameters (see loop.py BASE).  Hand thrust level: mid unless the build says otherwise.
"""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
BUILD = json.load(open(sys.argv[1])); PROG = sys.argv[2]; SOC = float(sys.argv[3]); OUT = os.path.abspath(sys.argv[4])
sys.path.insert(0, ROOT); os.chdir(ROOT)
b = BUILD
os.environ.update(CEPH_PROP="xl", CEPH_PACKS=str(b["packs"]), CEPH_SOC=str(SOC), CEPH_J1=b.get("j1", "STS3250"),
                  CEPH_BELLY="scabbard", CEPH_MON_PLOT="0", CEPH_HAND_ARMS="0,1,2,3,4,5,6,7",
                  CEPH_MON_OUT=os.path.join(os.path.dirname(OUT), "mon_" + os.path.basename(OUT)[:-5]))
import numpy as np
import hand3_params as HP
LVL = b.get("hand_level", "mid")
T_H = HP.T[LVL] * b.get("hand_T_scale", 1.0); K_H = b.get("hand_K", HP.K_HAND)
os.environ["CEPH_HAND_K"] = str(K_H); os.environ["CEPH_HAND_T"] = str(T_H)
import power4 as PW
PW.R_PACK = b["pack_R"]; PW.M_PACK = b["pack_kg"]; PW.CAP_AH = b["pack_Ah"]
PW.EDF_K = b["rotor_K"]; PW.EDF_EXP = 1.5; PW.EDF_T_REF = b["rotor_T"] * (PW.V_REF / 22.2) ** 1.5
import cephalo4 as C
# servo swaps: per-joint servo names (SV gets any new entries from the build)
for n, v in b.get("sv_extra", {}).items(): C.SV[n] = tuple(v)
for n, v in b.get("clutch_extra", {}).items(): C.M_CLUTCH[n] = v
if b.get("servos"):
    C.SERVO[:] = b["servos"]
    C.STALL_S = np.array([C.SV[n][1] for n in C.SERVO]); C.RATED_S = np.array([C.SV[n][0] for n in C.SERVO])
    C.STALL = C.STALL_S * C.N_DRIVE; C.RATED = C.RATED_S * C.N_DRIVE; C.GEAR_LIMIT = 3.0 * C.STALL
    if b.get("armature"): C.ARMATURE_S = np.array(b["armature"]); C.ARMATURE = C.ARMATURE_S * C.N_DRIVE ** 2
C.LAM = b.get("lam", C.LAM)
if b.get("clutch_frac"):
    C.CLUTCH_FRAC[:] = b["clutch_frac"]
C.M_ARM = sum(v for _, v in C.arm_mass_table()); C.M_ROBOT = C.M_BODY + 8 * (C.M_ARM + C.M_WINCH); C.W_ROBOT = C.M_ROBOT * C.G
C.EDF_MAX = b["rotor_T"]
import monitor4
for n, v in b.get("servo_el_extra", {}).items(): monitor4.SERVO_EL[n] = tuple(v)
monitor4.BELLY_M.update(K=b["rotor_K"], T_ref=b["rotor_T"], V_ref=22.2, exp=1.5, esc=b.get("rotor_esc_A", 60.0))
for k, v in b.get("ratings", {}).items(): monitor4.RATING[k] = (v[0], monitor4.RATING[k][1], v[1])
if "rotor_esc_A" in b: monitor4.RATING["belly_A"] = (b["rotor_esc_A"], "A", b.get("rotor_esc_name", "rotor controller"))
monitor4.install()
import xlpod4; xlpod4.install()
import sim4 as S4
import body4h as B4
HANDS = list(range(8))
for i in HANDS:
    B4.HAND[i] = dict(T=T_H, K=K_H); B4.BO[i] = HP.BO_H; B4.QT[i] = HP.QT[LVL]
M_HAND = HP.M_HAND + b.get("hand_dkg", 0.0)
C.M_ROBOT += 8 * (M_HAND - C.M_POD)
# torso extra: bring the sim robot to the cephalo2-baseline budget, then the build's own torso delta
X = b["base_torso_extra"] + b.get("torso_dkg", 0.0)
S4.M_TORSO += X; C.M_ROBOT += X; C.W_ROBOT = C.M_ROBOT * C.G
B4.SIX_FAN_LOAD = (C.W_ROBOT - C.EDF_MAX) / (6 * B4.F_MAX)
_orig = S4.arm_xml
def arm_xml(i):
    x = _orig(i)
    a, bb = f"{C.M_POD * 0.8:.4f}", f"{C.M_POD * 0.2:.4f}"
    assert a in x and bb in x
    x = x.replace(f'mass="{a}"', f'mass="{M_HAND * (1 - HP.F_ROTOR):.4f}"').replace(f'mass="{bb}"', f'mass="{M_HAND * HP.F_ROTOR:.4f}"')
    old = f'fromto="{C.BLADE_OFF - 0.002:.4f} 0 0 {C.BLADE_OFF + 0.002:.4f} 0 0" size="{C.CLAW_R:.4f}"'
    assert old in x
    return x.replace(old, f'fromto="{HP.BO_H - 0.002:.4f} 0 0 {HP.BO_H + 0.002:.4f} 0 0" size="{HP.R_H:.4f}"')
S4.arm_xml = arm_xml
B4.SPIN[:] = [1, -1, 1, -1, 1, -1, 1, -1]            # eight hand rotors, alternating hands (mirror-image pairs): sum 0
# ---- hit test (program "hits"): sim4's impactor (0.2 kg sphere at 6 m/s) on hovering arms: a side hit on the rim of
# arm 2's rotor disc, 2.0 s after the take-off ends, and a radial hit along arm 6 toward the body 1.8 s later.
B4.PROGRAMS["hits"] = [("idle", 0.5), ("take_off", 0.80), ("idle", 5.0), ("land",), ("idle", 1.0)]
HIT_V = float(b.get("hit_v", 6.0)); HITS_LOG = []
_refl = B4.Body.reflexes
def reflexes(self, dt):
    _refl(self, dt)
    if PROG != "hits": return
    d = self.d; t = d.time
    if getattr(self, "_t_air", None) is None:
        if self.cur is not None and self.cur.name == "take off": self._seen_to = True
        if getattr(self, "_seen_to", False) and self.cur is not None and self.cur.name == "idle": self._t_air = t
        return
    for k, (dt_h, arm, kind) in enumerate(((2.0, 2, "side"), (3.8, 6, "radial"))):
        th = self._t_air + dt_h
        if t >= th and not any(h[0] == k for h in HITS_LOG):
            pc = d.geom(f"prop{arm}").xpos.copy(); ax = d.geom(f"prop{arm}").xmat.reshape(3, 3)
            az = np.radians(22.5 + 45 * arm)
            rad = np.array([np.cos(az), np.sin(az), 0]); tan = np.array([-np.sin(az), np.cos(az), 0])
            u = tan if kind == "side" else -rad
            start = pc - u * 0.18 + (rad * 0.6 * HP.R_H if kind == "side" else 0)
            d.qpos[self.imp_q:self.imp_q + 3] = start; d.qpos[self.imp_q + 3:self.imp_q + 7] = [1, 0, 0, 0]
            d.qvel[self.imp_d:self.imp_d + 3] = u * HIT_V; d.qvel[self.imp_d + 3:self.imp_d + 6] = 0
            HITS_LOG.append((k, float(t), arm, kind))
    if HITS_LOG and t > HITS_LOG[-1][1] + 0.25 and len(HITS_LOG) == 2:
        d.qpos[self.imp_q:self.imp_q + 3] = [0, 0, -5]; d.qvel[self.imp_d:self.imp_d + 6] = 0
B4.Body.reflexes = reflexes
print(f"robot {C.M_ROBOT:.3f} kg  W {C.W_ROBOT:.1f} N  hand T {T_H:.2f} N  rotor {C.EDF_MAX} N  packs {b['packs']} soc {SOC}")
P = B4.PROGRAMS[PROG]
start = "lying" if P[0][0] in ("rest", "get_up") else "stand"
B = B4.Body(P, start)
lf = [round(B.load_fraction(n), 3) for n in (6, 8)]
frames, stats = B.run()
t = np.array([f["t"] for f in frames]); fan = np.array([f["fan"] for f in frames]); V = np.array([f["V"] for f in frames])
I = np.array([f["I"] for f in frames]); edf = np.array([f["edf"] for f in frames])
air = np.array([f["air"] for f in frames]) > 0.5
ceil = np.array([[T_H * min(1, (v / 22.2) ** 1.5)] * 8 for v in V])
tilt = np.array([f["tilt"] for f in frames]); servo = np.array([f["servo_arm"] for f in frames])
z = np.array([f["qpos"][2] for f in frames])
# hover window: in the air, after the climb, before the landing (|vz| small)
vz = np.gradient(z, t)
hov = air & (np.abs(vz) < 0.05)
res = dict(prog=PROG, soc0=SOC, robot_kg=float(C.M_ROBOT), hand_T=T_H, load_frac_6_8=lf,
           min_V=float(V.min()), peak_pack_A=float(I.max()),
           fan_ratio_max=float((fan / ceil).max()), fan_ratio_air_mean=float((fan / ceil)[air].mean()) if air.any() else None,
           hover_fan_N=float(fan[hov].mean()) if hov.any() else None, hover_rotor_N=float(edf[hov].mean()) if hov.any() else None,
           hover_pack_A=float(I[hov].mean()) if hov.any() else None,
           tilt_max=float(tilt.max()), tilt_max_air=float(tilt[air].max()) if air.any() else None,
           servo_max=float(servo.max()), sat_max=int(max(f["sat"] for f in frames)), z_max=float(z.max()),
           air_s=float(air.sum() * np.median(np.diff(t))), soc_end=float(frames[-1]["soc"]), refused=bool(B.refused),
           t_end=float(t[-1]), hits=HITS_LOG, stats={k: {kk: (float(vv) if isinstance(vv, (int, float, np.floating)) else str(vv)) for kk, vv in s.items()} for k, s in stats.items()})
np.savez_compressed(OUT[:-5] + ".npz", t=t, fan=fan, V=V, I=I, edf=edf, tilt=tilt, servo=servo, z=z, air=air,
                    qpos=np.array([f["qpos"] for f in frames]))
json.dump(res, open(OUT, "w"), indent=1)
print(json.dumps({k: v for k, v in res.items() if k != "stats"}, indent=1))
